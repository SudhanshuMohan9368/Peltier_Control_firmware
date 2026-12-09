/****************************************************
 * Peltier Full Controller
 * RP2040 + MCP2562E (CAN) + 2x BTN8962 (H-Bridge)
 *
 * Control flow:
 *   IDLE    → bridge off, waiting for command
 *   RAMPING → PWM steps from PWM_START to PWM_MAX over ramp period,
 *             then HOLDS at PWM_MAX until temp is within
 *             PID_ENGAGE_OFFSET of target
 *   PID_HOLD→ PID maintains target temperature (useBangBangHold=false, default)
 *   BANG_HOLD→ ON/OFF hysteresis holds target (useBangBangHold=true)
 *
 * Temperature reading: 8-sample ADC average, Steinhart-Hart
 * H-Bridge:
 *   COOL → Q1_IN=PWM, Q2_IN=0 (or swapped, if cfg.polarityInverted)
 *   HEAT → Q1_IN=0,   Q2_IN=PWM
 *
 * CAN: runtime-configurable unit ID 0x6A1-0x6A4 (default 0x6A1) + fixed
 *      discovery ID 0x6A0, 500kbps, 8-byte frames. Replies: ACK on ID+0x10,
 *      PROCESSED / TARGET_REACHED event / heartbeat on ID+0x20 (protocol v2,
 *      can_protocol.h)
 * Serial: 115200 baud on USB and, identically, UART0 (TX=GP0, RX=GP1)
 * PID gains: runtime-tunable (cfg.kp/ki/kd), default Kp=30 Ki=1.0 Kd=0,
 *      or derived via relay-feedback autotune (see control.cpp)
 *
 * File layout: config.h (constants) / types.h (enums, Config struct) /
 * state.* (shared globals) / bridge.* (H-bridge) / control.* (PID, ramp,
 * bang-bang hold) / storage.* (EEPROM) / can_bus.* (CAN transport + command
 * dispatch) / serial_cmd.* (serial command parser) / ntc.* (temperature).
 ****************************************************/

#include "console.h"
#include <Arduino.h>
#include "config.h"
#include "types.h"
#include "state.h"
#include "storage.h"
#include "bridge.h"
#include "fans.h"
#include "control.h"
#include "can_bus.h"
#include "serial_cmd.h"
#include "ntc.h"
#include "ntc_math.h"

// ============================================================
// SETUP
// ============================================================
void setup() {
  Console.begin();
  delay(300);

  loadConfig();   // must run before canInit() so cfg.canId is valid

  pinMode(Q1_INH,       OUTPUT);
  pinMode(Q1_IN,        OUTPUT);
  pinMode(Q2_INH,       OUTPUT);
  pinMode(Q2_IN,        OUTPUT);
  fansInit();
  pinMode(LED_BLUE,     OUTPUT);
  pinMode(LED_RED,      OUTPUT);
  pinMode(CAN_STBY_PIN, OUTPUT);

  digitalWrite(CAN_STBY_PIN, LOW);
  digitalWrite(LED_RED,      HIGH);
  fanState = true;
  setFans(true);

  analogReadResolution(12);
  disableBridge();
  canInit();

  Console.print("=== Peltier Full Controller  fw ");
  Console.print(FW_VERSION_MAJOR); Console.print(".");
  Console.print(FW_VERSION_MINOR); Console.print(".");
  Console.print(FW_VERSION_PATCH);
  Console.print("  CAN protocol v"); Console.print(CAN_PROTOCOL_VERSION);
  Console.println(" ===");
  Console.print("PID: Kp="); Console.print(cfg.kp, 3);
  Console.print(" Ki="); Console.print(cfg.ki, 3);
  Console.print(" Kd="); Console.println(cfg.kd, 3);
  if (cfg.useBangBangHold) {
    Console.print("Control mode: BANG-BANG, hysteresis band=");
    Console.print(cfg.hysteresisBand, 2);
    Console.print("C, adaptive tuning=");
    Console.println(cfg.adaptiveTuningEnabled ? "ON" : "OFF");
  } else {
    Console.print("Control mode: PID, engage offset=");
    Console.print(PID_ENGAGE_OFFSET, 1); Console.println("C from target");
  }
  Console.println("Serial: run <C> | heat <C> | stop | temp <C> | fan_on | fan_off | fan_auto | status");
  Console.println("Config:  can_id <0x6A1-0x6A4> | invert_on | invert_off | save | config | version");
  Console.println("CAN:     reached_band <C> | can_stats | can_debug_on | can_debug_off | heartbeat_on | heartbeat_off");
  Console.println("Tuning:  autotune cool <C> | autotune heat <C> | adapt_on | adapt_off | adapt_reset | hold_bangbang | hold_pid");
  Console.println("Manual gains: kp <val> | ki <val> | kd <val> | band <val> | pid_default");
  Console.print("CAN ID: 0x"); Console.print(cfg.canId, HEX);
  Console.print(" (ACK 0x"); Console.print(canAckId(cfg.canId), HEX);
  Console.print(", response 0x"); Console.print(canRspId(cfg.canId), HEX);
  Console.print(")  Bitrate: 500kbps  Polarity: ");
  Console.println(cfg.polarityInverted ? "INVERTED" : "NORMAL");
  Console.print("CAN discovery ID (always listening, config-only): 0x");
  Console.println(CAN_ID_BROADCAST, HEX);
  Console.print("Target-reached band: "); Console.print(reachedBand, 1); Console.println("C");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  checkSerial();
  canService();

  // Raw reads are noisy (~0.3-0.5 C); every control loop and report reads
  // the smoothed value. A bad read (-999) passes through emaFilter() so the
  // downstream `tempPeltier > -500` guards still trip.
  float rawPeltier = readTemp(TEMP_PELTIER, PELTIER_R_NOMINAL, PELTIER_BETA);
  float rawBoard   = readTemp(TEMP_BOARD,   BOARD_R_NOMINAL,   BOARD_BETA);
  tempPeltier = emaFilter(tempPeltier, rawPeltier, TEMP_FILTER_ALPHA);
  tempBoard   = emaFilter(tempBoard,   rawBoard,   TEMP_FILTER_ALPHA);

  updateRamp();
  updatePIDHold();
  updateBangBangHold();
  updateAutotune();

  if (updateReached()) {
    Console.print("TARGET REACHED run="); Console.print(runId);
    Console.print(" T="); Console.print(tempPeltier, 1);
    Console.print("C target="); Console.print(targetTemp, 1); Console.println("C");
    canSendTargetReached();
  }

  // Auto fan: on during a run, kept on after it until the hot-side heat is
  // gone, and switched on again if the idle plate warms from stored heat
  // (fan_cooldown.h). Always evaluated so the room reference and run edges
  // are tracked even while a manual fan command is in force.
  bool wantFans = fanCooldown.update(state != IDLE, tempPeltier, tempBoard, millis());
  switch (fanCooldown.lastEvent) {
    case FanCooldownEvent::Started:
      Console.print("Fan cool-down: fans stay on until plate <= ");
      Console.print(fanCooldown.ambientRef + FC_PLATE_MARGIN_C, 1);
      Console.println("C and hot side cooled"); break;
    case FanCooldownEvent::Ended:
      Console.print("Fan cool-down done: P="); Console.print(tempPeltier, 1);
      Console.print("C B="); Console.print(tempBoard, 1); Console.println("C -> fans off"); break;
    case FanCooldownEvent::Woke:
      Console.print("Plate warming from hot side (P="); Console.print(tempPeltier, 1);
      Console.print("C B="); Console.print(tempBoard, 1); Console.println("C) -> fans on"); break;
    default: break;
  }
  if (!fanManual) {
    fanState = wantFans;
    setFans(fanState);
  }
  updateFans();

  digitalWrite(LED_BLUE, state != IDLE);

  if (canHeartbeatOn && millis() - lastHeartbeat > 1000) {
    lastHeartbeat = millis();
    sendHeartbeat();
  }

  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Console.print("["); Console.print(stateName(state)); Console.print("|"); Console.print(modeName(currentMode)); Console.print("]");
    Console.print(" PWM:"); Console.print(currentPWM);
    Console.print(" P:");   Console.print(tempPeltier, 1);
    Console.print("C B:");  Console.print(tempBoard, 1);
    Console.print("C T:");  Console.print(state != IDLE ? String(targetTemp, 1) : "--");
    Console.print("C Fan:"); Console.println(fanState ? ((fanCooldown.active && !fanManual) ? "ON(cool-down)" : "ON") : "OFF");
  }
}
