#include "console.h"
#include "can_bus.h"
#include "config.h"
#include "state.h"
#include "control.h"
#include "fans.h"
#include <math.h>

// The status block sends the State enum as-is; keep the two in step.
static_assert(IDLE      == STATE_CODE_IDLE,      "State enum / STATE_CODE_* mismatch");
static_assert(RAMPING   == STATE_CODE_RAMPING,   "State enum / STATE_CODE_* mismatch");
static_assert(PID_HOLD  == STATE_CODE_PID_HOLD,  "State enum / STATE_CODE_* mismatch");
static_assert(BANG_HOLD == STATE_CODE_BANG_HOLD, "State enum / STATE_CODE_* mismatch");
static_assert(AUTOTUNE  == STATE_CODE_AUTOTUNE,  "State enum / STATE_CODE_* mismatch");
static_assert(MANUAL    == STATE_CODE_MANUAL,    "State enum / STATE_CODE_* mismatch");
static_assert((CAN_RX_QUEUE_LEN & (CAN_RX_QUEUE_LEN - 1)) == 0, "CAN_RX_QUEUE_LEN must be a power of two");
static_assert((CAN_TX_QUEUE_LEN & (CAN_TX_QUEUE_LEN - 1)) == 0, "CAN_TX_QUEUE_LEN must be a power of two");
static_assert(canUnitIdValid(DEFAULT_CAN_ID), "DEFAULT_CAN_ID must be inside 0x6A1-0x6A4");

void canCallback(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg);

ACAN2040 canBus(CAN_PIO_NUM, CAN_TX_PIN, CAN_RX_PIN, CAN_BITRATE, CAN_SYSCLK, canCallback);

unsigned long lastHeartbeat  = 0;
bool          canHeartbeatOn = CAN_HEARTBEAT_ENABLED;
bool          canDebug       = true;

volatile uint32_t canErrorCount  = 0;
volatile uint32_t canRxOverflows = 0;
uint32_t          canTxDrops     = 0;
uint32_t          canRxCount     = 0;
uint32_t          canTxCount     = 0;

// ============================================================
// RX QUEUE (filled in the CAN interrupt, drained by canService())
// ------------------------------------------------------------
// can2040 has no hardware acceptance filter: the interrupt sees EVERY frame
// on the bus (motors, pipettes, ...). The old single-slot mailbox let any
// of that traffic overwrite a pending request before loop() got to it.
// Now the interrupt keeps only standard 8-byte frames addressed to this
// unit (cfg.canId or the 0x6A0 discovery ID) and queues them.
// Single producer (ISR) / single consumer (loop) on the same core.
// ============================================================
static struct can2040_msg rxRing[CAN_RX_QUEUE_LEN];
static volatile uint8_t   rxHead = 0;   // written by the ISR
static volatile uint8_t   rxTail = 0;   // written by the loop

void canCallback(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg) {
  (void)cd;
  if (notify & CAN2040_NOTIFY_ERROR) { canErrorCount++; return; }
  if (notify != CAN2040_NOTIFY_RX) return;                 // TX confirmations

  uint32_t id = msg->id;
  if (id & (CAN2040_ID_EFF | CAN2040_ID_RTR)) return;      // extended / remote frames
  if (id != cfg.canId && id != CAN_ID_BROADCAST) return;   // not for us
  if (msg->dlc < 8) return;

  uint8_t next = (rxHead + 1) & (CAN_RX_QUEUE_LEN - 1);
  if (next == rxTail) { canRxOverflows++; return; }
  rxRing[rxHead] = *msg;
  rxHead = next;
}

static bool popRx(struct can2040_msg &out) {
  noInterrupts();
  bool have = (rxTail != rxHead);
  if (have) {
    out    = rxRing[rxTail];
    rxTail = (rxTail + 1) & (CAN_RX_QUEUE_LEN - 1);
  }
  interrupts();
  return have;
}

// ============================================================
// TX QUEUE (loop only)
// ------------------------------------------------------------
// Replies are queued here and pushed into can2040's own 4-frame transmit
// queue whenever it has room. Nothing blocks: the old code slept 20 ms
// before every transmit (and 2 ms between ACK and PROCESSED), stalling the
// control loop while new requests were arriving.
// ============================================================
static struct can2040_msg txRing[CAN_TX_QUEUE_LEN];
static uint8_t txHead = 0;
static uint8_t txTail = 0;
static unsigned long lastTxDropPrint = 0;
static uint32_t      errorsReported  = 0;
static unsigned long lastErrorPrint  = 0;

static void printCANFrame(const char *prefix, const struct can2040_msg &msg) {
  Console.print(prefix);
  Console.print(" ID=0x"); Console.print(msg.id & 0x7FF, HEX);
  Console.print(" ["); Console.print(msg.dlc); Console.print("] ");
  for (uint8_t i = 0; i < msg.dlc && i < 8; i++) {
    if (msg.data[i] < 16) Console.print("0");
    Console.print(msg.data[i], HEX); Console.print(" ");
  }
  Console.println();
}

static void pumpTx() {
  while (txTail != txHead) {
    if (!canBus.ok_to_send()) return;               // can2040 queue full; retry next loop
    struct can2040_msg *m = &txRing[txTail];
    if (!canBus.send_message(m)) return;
    canTxCount++;
    if (canDebug) printCANFrame("TX", *m);
    txTail = (txTail + 1) & (CAN_TX_QUEUE_LEN - 1);
  }
}

static void queueFrame(uint32_t id, uint16_t cmd, uint8_t msgType, uint8_t param,
                       uint8_t b3 = 0, uint8_t b4 = 0, uint8_t b5 = 0, uint8_t b6 = 0) {
  uint8_t next = (txHead + 1) & (CAN_TX_QUEUE_LEN - 1);
  if (next == txTail) {
    canTxDrops++;
    if (millis() - lastTxDropPrint >= 1000) {
      lastTxDropPrint = millis();
      Console.println("CAN TX queue full -> reply dropped (no other node ACKing the bus?)");
    }
    return;
  }
  struct can2040_msg &tx = txRing[txHead];
  tx.id      = id;
  tx.dlc     = 8;
  tx.data[0] = cmd & 0xFF;
  tx.data[1] = (cmd >> 8) & 0xFF;
  tx.data[2] = msgType;
  tx.data[3] = b3;
  tx.data[4] = b4;
  tx.data[5] = b5;
  tx.data[6] = b6;
  tx.data[7] = param;
  txHead = next;
  pumpTx();   // get it on the wire now if can2040 has room
}

// ============================================================
// HELPERS
// ============================================================
void canInit() {
  canBus.begin();
}

static uint8_t tempByte(float t) {
  if (t < -50.0f || isnan(t)) return RESULT_INVALID;
  return (uint8_t)constrain((int)roundf(t), 0, 254);
}

static uint8_t statusFlags() {
  uint8_t f = 0;
  if (reached.latched)     f |= STATUS_FLAG_REACHED;
  if (inBandNow)           f |= STATUS_FLAG_IN_BAND;
  if (currentMode == HEAT) f |= STATUS_FLAG_HEAT;
  if (fanState)            f |= STATUS_FLAG_FAN_ON;
  if (fanManual)           f |= STATUS_FLAG_FAN_MANUAL;
  if (fanCooldown.active && !fanManual) f |= STATUS_FLAG_FAN_COOLDOWN;
  return f;
}

static uint8_t targetByte() {
  if (!isRunState(state) && state != AUTOTUNE) return RESULT_INVALID;   // no target
  return (uint8_t)constrain((int)roundf(targetTemp), 0, 254);
}

static void queueStatus(uint32_t id, uint16_t cmd, uint8_t msgType) {
  queueFrame(id, cmd, msgType, tempByte(tempPeltier),
             (uint8_t)state, statusFlags(), runId, targetByte());
}

void sendHeartbeat() {
  queueStatus(canRspId(cfg.canId), 0x0000, MSG_HEARTBEAT);
}

void canSendTargetReached() {
  queueFrame(canRspId(cfg.canId), EVT_TARGET_REACHED, MSG_EVENT, tempByte(tempPeltier),
             targetByte(), statusFlags(), runId, 0);
}

void canPrintStats() {
  Console.print("CAN rx="); Console.print(canRxCount);
  Console.print(" tx="); Console.print(canTxCount);
  Console.print(" rxOverflow="); Console.print(canRxOverflows);
  Console.print(" txDrop="); Console.print(canTxDrops);
  Console.print(" errors="); Console.print(canErrorCount);
  Console.print(" txQueued="); Console.println((txHead - txTail) & (CAN_TX_QUEUE_LEN - 1));
  Console.print("IDs: request=0x"); Console.print(cfg.canId, HEX);
  Console.print(" ack=0x");      Console.print(canAckId(cfg.canId), HEX);
  Console.print(" response=0x"); Console.print(canRspId(cfg.canId), HEX);
  Console.print(" discovery=0x"); Console.print(CAN_ID_BROADCAST, HEX);
  Console.print(" (replies 0x"); Console.print(canAckId(CAN_ID_BROADCAST), HEX);
  Console.print("/0x"); Console.print(canRspId(CAN_ID_BROADCAST), HEX); Console.println(")");
}

// ============================================================
// REQUEST DISPATCH
// ============================================================
static void processRequest(const struct can2040_msg &msg) {
  bool targetedDirect    = (msg.id == cfg.canId);
  bool targetedBroadcast = (msg.id == CAN_ID_BROADCAST);
  if (!targetedDirect && !targetedBroadcast) return;   // ID changed since it was queued
  if (msg.data[2] != MSG_REQUEST) return;

  uint16_t cmd   = (uint16_t)msg.data[0] | ((uint16_t)msg.data[1] << 8);
  uint8_t  param = msg.data[7];

  // Broadcast/discovery ID: only config commands are honored, so a
  // discovery frame can't trigger a run on every unit sharing the bus.
  if (targetedBroadcast && cmd != CMD_SET_CAN_ID && cmd != CMD_SET_POLARITY) return;

  canRxCount++;
  if (canDebug) printCANFrame("RX", msg);

  // Replies go to the ACK / response IDs of the ID the request came in on.
  const uint32_t base  = targetedBroadcast ? CAN_ID_BROADCAST : cfg.canId;
  const uint32_t ackId = canAckId(base);
  const uint32_t rspId = canRspId(base);
  auto processed = [&](uint8_t result, uint8_t b3 = 0, uint8_t b4 = 0, uint8_t b5 = 0, uint8_t b6 = 0) {
    queueFrame(rspId, cmd, MSG_PROCESSED, result, b3, b4, b5, b6);
  };

  queueFrame(ackId, cmd, MSG_ACK, param);

  switch (cmd) {

    case CMD_COOL_SIDE:
    case CMD_HOT_SIDE: {
      if ((float)param > RUN_TARGET_MAX_C) { processed(RESULT_ERROR); break; }
      Mode m = (cmd == CMD_COOL_SIDE) ? COOL : HEAT;
      // A host retry after a lost PROCESSED must not restart the ramp: the
      // same mode + target while already running is acknowledged as-is.
      bool sameRun = isRunState(state) && currentMode == m &&
                     fabsf(targetTemp - (float)param) < 0.05f;
      if (sameRun) {
        Console.print("Already running to "); Console.print(targetTemp, 1);
        Console.println("C -> no restart");
      } else {
        startRun((float)param, m);
      }
      processed(param, 0, 0, runId);
      break;
    }

    case CMD_SET_TEMPERATURE:
      if (!isRunState(state) || (float)param > RUN_TARGET_MAX_C) { processed(RESULT_ERROR); break; }
      if (fabsf(targetTemp - (float)param) >= 0.05f) retarget((float)param);
      processed(param, 0, 0, runId);
      break;

    case CMD_FAN_ON:
      fanManual = true; fanState = true;
      setFans(true);
      processed(1);
      break;

    case CMD_FAN_OFF:
      fanManual = true; fanState = false;
      setFans(false);
      processed(0);
      break;

    case CMD_PELTIER_OFF:
      stopRun();
      processed(0);
      break;

    case CMD_READ_TEMPERATURE:
      processed(tempByte(tempPeltier));
      break;

    case CMD_READ_BOARD_TEMP:
      processed(tempByte(tempBoard));
      break;

    case CMD_SET_CAN_ID: {
      uint16_t newId = (uint16_t)msg.data[3] | ((uint16_t)msg.data[4] << 8);
      if (canUnitIdValid(newId)) {
        // The reply is queued with the OLD ids (the host is still listening
        // there); the change applies to everything after it.
        processed(0x01);
        cfg.canId = newId;
        Console.print("CAN ID set via CAN bus to 0x"); Console.println(cfg.canId, HEX);
        Console.println("Not persisted yet -> type 'save' to keep after reboot");
      } else {
        processed(RESULT_ERROR);
      }
      break;
    }

    case CMD_SET_POLARITY:
      // Swapping polarity mid-run would turn cooling into heating.
      if (state != IDLE) { processed(RESULT_ERROR); break; }
      cfg.polarityInverted = (param != 0);
      Console.println(cfg.polarityInverted ? "H-bridge polarity INVERTED (via CAN)"
                                           : "H-bridge polarity NORMAL (via CAN)");
      Console.println("Not persisted yet -> type 'save' to keep after reboot");
      processed(param);
      break;

    case CMD_SET_HEARTBEAT:
      canHeartbeatOn = (param != 0);
      Console.println(canHeartbeatOn ? "CAN heartbeat ON (via CAN)" : "CAN heartbeat OFF (via CAN)");
      processed(canHeartbeatOn ? 1 : 0);
      break;

    case CMD_SET_HOLD_MODE:
      cfg.useBangBangHold = (param == 0);
      Console.print("Hold strategy (via CAN): ");
      Console.println(cfg.useBangBangHold ? "BANG-BANG" : "PID");
      Console.println("Takes effect on next run/heat. Not persisted -> 'save' to keep.");
      processed(cfg.useBangBangHold ? 0 : 1);
      break;

    case CMD_READ_VERSION:
      processed(CAN_PROTOCOL_VERSION, FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH);
      break;

    case CMD_READ_STATUS:
      queueStatus(rspId, cmd, MSG_PROCESSED);
      break;

    case CMD_SET_REACHED_BAND: {
      float band = param / 10.0f;
      if (band < REACHED_BAND_MIN_C - 1e-4f || band > REACHED_BAND_MAX_C + 1e-4f) {
        processed(RESULT_ERROR);
        break;
      }
      reachedBand = band;
      Console.print("Reached band (via CAN) -> "); Console.print(reachedBand, 1); Console.println("C");
      processed(param);
      break;
    }

    default:
      processed(RESULT_ERROR);
      break;
  }
}

// ============================================================
// SERVICE (every loop)
// ============================================================
void canService() {
  struct can2040_msg msg;
  for (uint8_t n = 0; n < CAN_RX_QUEUE_LEN && popRx(msg); n++) {
    processRequest(msg);
  }
  pumpTx();

  uint32_t errs = canErrorCount;
  if (errs != errorsReported && millis() - lastErrorPrint >= 1000) {
    lastErrorPrint = millis();
    Console.print("CAN ERROR x"); Console.print(errs - errorsReported);
    Console.print(" (total "); Console.print(errs); Console.println(")");
    errorsReported = errs;
  }
}
