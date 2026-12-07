#include "console.h"
#include "can_bus.h"
#include "config.h"
#include "state.h"
#include "control.h"
#include <math.h>

void canCallback(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg);

ACAN2040 canBus(CAN_PIO_NUM, CAN_TX_PIN, CAN_RX_PIN, CAN_BITRATE, CAN_SYSCLK, canCallback);

volatile bool canMsgPending = false;
volatile bool canErrorFlag  = false;
struct can2040_msg lastRxMsg;

unsigned long lastHeartbeat    = 0;
bool          canHeartbeatOn   = CAN_HEARTBEAT_ENABLED;
unsigned long lastCanTxAttempt = 0;

void canInit() {
  canBus.begin();
}

// ============================================================
// CAN HELPERS
// ============================================================
static uint16_t getCANCmd(const struct can2040_msg &msg) {
  return (uint16_t)msg.data[0] | ((uint16_t)msg.data[1] << 8);
}

static void printCANFrame(const char *prefix, const struct can2040_msg &msg) {
  Console.print(prefix);
  Console.print(" ID=0x"); Console.print(msg.id, HEX);
  Console.print(" ["); Console.print(msg.dlc); Console.print("] ");
  for (uint8_t i = 0; i < msg.dlc; i++) {
    if (msg.data[i] < 16) Console.print("0");
    Console.print(msg.data[i], HEX); Console.print(" ");
  }
  Console.println();
}

static bool sendCAN(uint16_t cmd, uint8_t msgType, uint8_t param) {
  // Wait out the TX gap rather than dropping: an ACK is always followed ~2 ms
  // later by the PROCESSED reply (which carries the temperature / result), and
  // dropping it silently made every read look like "ACK only, no data".
  unsigned long since = millis() - lastCanTxAttempt;
  if (since < CAN_TX_GAP) delay(CAN_TX_GAP - since);
  lastCanTxAttempt = millis();
  if (!canBus.ok_to_send()) { Console.println("CAN not ready"); return false; }

  struct can2040_msg tx;
  tx.id      = cfg.canId;
  tx.dlc     = 8;
  tx.data[0] = cmd & 0xFF;
  tx.data[1] = (cmd >> 8) & 0xFF;
  tx.data[2] = msgType;
  tx.data[3] = tx.data[4] = tx.data[5] = tx.data[6] = 0x00;
  tx.data[7] = param;

  bool ok = canBus.send_message(&tx);
  if (ok) printCANFrame("TX", tx);
  else    Console.println("CAN send failed");
  return ok;
}

static void sendAck(uint16_t cmd, uint8_t param)       { sendCAN(cmd, MSG_ACK,       param); }
static void sendProcessed(uint16_t cmd, uint8_t param) { sendCAN(cmd, MSG_PROCESSED, param); }
void        sendHeartbeat()                             { sendCAN(0x0000, MSG_HEARTBEAT, 0x00); }

// ============================================================
// CAN CALLBACK (ISR context)
// ============================================================
void canCallback(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg) {
  (void)cd;
  if      (notify == CAN2040_NOTIFY_RX)    { lastRxMsg = *msg; canMsgPending = true; }
  else if (notify == CAN2040_NOTIFY_ERROR) { canErrorFlag = true; }
}

// ============================================================
// CAN MESSAGE HANDLER
// ============================================================
void handleCANMessage() {
  if (!canMsgPending) return;

  noInterrupts();
  struct can2040_msg msg = lastRxMsg;
  canMsgPending = false;
  interrupts();

  printCANFrame("RX", msg);

  bool targetedDirect    = (msg.id == cfg.canId);
  bool targetedBroadcast = (msg.id == CAN_ID_BROADCAST);
  if ((!targetedDirect && !targetedBroadcast) || msg.dlc < 8) return;
  if (msg.data[2] != MSG_REQUEST) return;

  uint16_t cmd   = getCANCmd(msg);
  uint8_t  param = msg.data[7];

  // Broadcast/discovery ID: only config commands are honored, so a
  // discovery frame can't trigger a run on every unit sharing the bus.
  if (targetedBroadcast && cmd != CMD_SET_CAN_ID && cmd != CMD_SET_POLARITY) {
    return;
  }

  sendAck(cmd, param);
  delay(2);

  switch (cmd) {

    case CMD_COOL_SIDE:
      startRun((float)param, COOL);
      sendProcessed(cmd, param);
      break;

    case CMD_HOT_SIDE:
      startRun((float)param, HEAT);
      sendProcessed(cmd, param);
      break;

    case CMD_SET_TEMPERATURE:
      targetTemp   = (float)param;
      pidIntegral  = 0.0f;
      pidDerivFilt = 0.0f;
      pidLastError = tempPeltier - targetTemp;   // avoid a derivative kick on the step
      Console.print("Target -> "); Console.println(targetTemp, 1);
      sendProcessed(cmd, param);
      break;

    case CMD_FAN_ON:
      fanManual = true; fanState = true;
      digitalWrite(FAN_PIN, HIGH);
      sendProcessed(cmd, 1);
      break;

    case CMD_FAN_OFF:
      fanManual = true; fanState = false;
      digitalWrite(FAN_PIN, LOW);
      sendProcessed(cmd, 0);
      break;

    case CMD_PELTIER_OFF:
      stopRun();
      sendProcessed(cmd, 0);
      break;

    case CMD_READ_TEMPERATURE: {
      uint8_t t = (tempPeltier < -50 || isnan(tempPeltier)) ? 0xFF
                : (uint8_t)constrain((int)round(tempPeltier), 0, 254);
      sendProcessed(cmd, t);
      break;
    }

    case CMD_READ_BOARD_TEMP: {
      uint8_t t = (tempBoard < -50 || isnan(tempBoard)) ? 0xFF
                : (uint8_t)constrain((int)round(tempBoard), 0, 254);
      sendProcessed(cmd, t);
      break;
    }

    case CMD_SET_CAN_ID: {
      uint16_t newId = (uint16_t)msg.data[3] | ((uint16_t)msg.data[4] << 8);
      if (newId >= 0x001 && newId <= 0x7FF) {
        // Reply on the OLD id first (host is still listening for it there),
        // then apply the change.
        sendProcessed(cmd, 0x01);
        delay(2);
        cfg.canId = newId;
        Console.print("CAN ID set via CAN bus to 0x"); Console.println(cfg.canId, HEX);
        Console.println("Not persisted yet -> type 'save' to keep after reboot");
      } else {
        sendProcessed(cmd, 0xEE);
      }
      break;
    }

    case CMD_SET_POLARITY:
      cfg.polarityInverted = (param != 0);
      Console.println(cfg.polarityInverted ? "H-bridge polarity INVERTED (via CAN)"
                                           : "H-bridge polarity NORMAL (via CAN)");
      Console.println("Not persisted yet -> type 'save' to keep after reboot");
      sendProcessed(cmd, param);
      break;

    case CMD_SET_HEARTBEAT:
      canHeartbeatOn = (param != 0);
      Console.println(canHeartbeatOn ? "CAN heartbeat ON (via CAN)" : "CAN heartbeat OFF (via CAN)");
      sendProcessed(cmd, canHeartbeatOn ? 1 : 0);
      break;

    case CMD_SET_HOLD_MODE:
      cfg.useBangBangHold = (param == 0);
      Console.print("Hold strategy (via CAN): ");
      Console.println(cfg.useBangBangHold ? "BANG-BANG" : "PID");
      Console.println("Takes effect on next run/heat. Not persisted -> 'save' to keep.");
      sendProcessed(cmd, cfg.useBangBangHold ? 0 : 1);
      break;

    default:
      sendProcessed(cmd, 0xEE);
      break;
  }
}
