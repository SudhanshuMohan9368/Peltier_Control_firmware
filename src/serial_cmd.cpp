#include "console.h"
#include "serial_cmd.h"
#include "config.h"
#include "state.h"
#include "control.h"
#include "bridge.h"
#include "fans.h"
#include "can_bus.h"
#include "storage.h"
#include <Arduino.h>

// Same limits as CAN (can_protocol.h). Prints why on rejection.
static bool targetOk(float t) {
  if (t >= RUN_TARGET_MIN_C && t <= RUN_TARGET_MAX_C) return true;
  Console.print("Target out of range: must be "); Console.print(RUN_TARGET_MIN_C, 0);
  Console.print(" to "); Console.print(RUN_TARGET_MAX_C, 0); Console.println("C");
  return false;
}

static void printVersion() {
  Console.print("Firmware "); Console.print(FW_VERSION_MAJOR); Console.print(".");
  Console.print(FW_VERSION_MINOR); Console.print("."); Console.print(FW_VERSION_PATCH);
  Console.print("  CAN protocol v"); Console.println(CAN_PROTOCOL_VERSION);
}

void checkSerial() {
  while (Console.available()) {
    char c = Console.read();
    if (c == '\n' || c == '\r') {
      serialBuf.trim();
      serialBuf.toLowerCase();

      if (serialBuf.startsWith("run ")) {
        float t = serialBuf.substring(4).toFloat();
        if (targetOk(t)) startRun(t, COOL);

      } else if (serialBuf.startsWith("heat ")) {
        float t = serialBuf.substring(5).toFloat();
        if (targetOk(t)) startRun(t, HEAT);

      } else if (serialBuf.startsWith("pwmmax ")) {
        int v = (int)serialBuf.substring(7).toInt();
        pwmMax = constrain(v, 0, 255);
        if (currentPWM > pwmMax && state != IDLE) applyPWM(pwmMax);
        Console.print("PWM cap -> "); Console.print(pwmMax);
        Console.print("/255 ("); Console.print(pwmMax * 100 / 255); Console.println("%) - RAM only, resets on reboot");

      } else if (serialBuf.startsWith("pwm ")) {
        // pwm <0-255>  |  pwm cool <0-255>  |  pwm heat <0-255>   (0 = stop)
        String rest = serialBuf.substring(4);
        rest.trim();
        Mode m = currentMode;
        if (rest.startsWith("cool "))      { m = COOL; rest = rest.substring(5); }
        else if (rest.startsWith("heat ")) { m = HEAT; rest = rest.substring(5); }
        int v = constrain((int)rest.toInt(), 0, 255);
        if (v == 0) stopRun(); else startManual(v, m);

      } else if (serialBuf == "stop") {
        stopRun();

      } else if (serialBuf == "fan_on") {
        fanManual = true; fanState = true;
        setFans(true);
        Console.println("Fan ON");

      } else if (serialBuf == "fan_off") {
        fanManual = true; fanState = false;
        setFans(false);
        Console.println("Fan OFF");

      } else if (serialBuf == "fan_auto") {
        fanManual = false;
        Console.println("Fan AUTO");

      } else if (serialBuf.startsWith("temp ")) {
        float t = serialBuf.substring(5).toFloat();
        if (!isRunState(state)) {
          Console.println("Not running -> use run <C> or heat <C>");
        } else if (targetOk(t)) {
          retarget(t);
        }

      } else if (serialBuf == "status") {
        Console.print("State="); Console.print(stateName(state));
        Console.print(" Mode="); Console.print(modeName(currentMode));
        Console.print(" PWM=");  Console.print(currentPWM);
        Console.print(" Target="); Console.print(targetTemp, 1);
        Console.print("C P="); Console.print(tempPeltier, 1);
        Console.print("C B="); Console.print(tempBoard, 1);
        Console.print("C Run="); Console.print(runId);
        Console.print(" Reached="); Console.print(reached.latched ? "YES" : "NO");
        Console.print(" InBand="); Console.println(inBandNow ? "YES" : "NO");

      } else if (serialBuf.startsWith("can_id ")) {
        // Accepts decimal or 0x-prefixed hex, e.g. "can_id 1698" or "can_id 0x6A2"
        long newId = strtol(serialBuf.substring(7).c_str(), nullptr, 0);
        if (newId > 0 && canUnitIdValid((uint32_t)newId)) {
          cfg.canId = (uint32_t)newId;
          Console.print("CAN ID set to 0x"); Console.print(cfg.canId, HEX);
          Console.print(" (ACK 0x"); Console.print(canAckId(cfg.canId), HEX);
          Console.print(", response 0x"); Console.print(canRspId(cfg.canId), HEX); Console.println(")");
          Console.println("Not persisted yet -> type 'save' to keep after reboot");
        } else {
          Console.println("Invalid CAN ID: must be 0x6A1-0x6A4 (0x6B0-0x6C4 are reply IDs)");
        }

      } else if (serialBuf.startsWith("reached_band ")) {
        float b = serialBuf.substring(13).toFloat();
        if (b >= REACHED_BAND_MIN_C - 1e-4f && b <= REACHED_BAND_MAX_C + 1e-4f) {
          reachedBand = b;
          Console.print("Reached band -> "); Console.print(reachedBand, 1); Console.println("C (RAM only)");
        } else {
          Console.print("Invalid reached band: must be "); Console.print(REACHED_BAND_MIN_C, 1);
          Console.print("-"); Console.print(REACHED_BAND_MAX_C, 1); Console.println("C");
        }

      } else if (serialBuf == "version") {
        printVersion();

      } else if (serialBuf == "can_stats") {
        canPrintStats();

      } else if (serialBuf == "can_debug_on") {
        canDebug = true;
        Console.println("CAN frame printing ON");

      } else if (serialBuf == "can_debug_off") {
        canDebug = false;
        Console.println("CAN frame printing OFF");

      } else if (serialBuf == "heartbeat_on") {
        canHeartbeatOn = true;
        Console.println("CAN heartbeat ON (1 Hz)");

      } else if (serialBuf == "heartbeat_off") {
        canHeartbeatOn = false;
        Console.println("CAN heartbeat OFF");

      } else if ((serialBuf == "invert_on" || serialBuf == "invert_off") && state != IDLE) {
        Console.println("Stop first: polarity can only change while IDLE");

      } else if (serialBuf == "invert_on") {
        cfg.polarityInverted = true;
        Console.println("H-bridge polarity INVERTED (Q1/Q2 swapped for COOL/HEAT)");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf == "invert_off") {
        cfg.polarityInverted = false;
        Console.println("H-bridge polarity NORMAL (original wiring)");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf.startsWith("autotune ")) {
        String rest = serialBuf.substring(9);
        rest.trim();
        if (rest.startsWith("cool ")) {
          startAutotune(rest.substring(5).toFloat(), COOL);
        } else if (rest.startsWith("heat ")) {
          startAutotune(rest.substring(5).toFloat(), HEAT);
        } else {
          Console.println("Usage: autotune cool <C> | autotune heat <C>");
        }

      } else if (serialBuf == "adapt_on") {
        cfg.adaptiveTuningEnabled = true;
        Console.println("Adaptive hysteresis tuning ON");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf == "adapt_off") {
        cfg.adaptiveTuningEnabled = false;
        Console.println("Adaptive hysteresis tuning OFF");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf == "adapt_reset") {
        cfg.hysteresisBand = DEFAULT_HYSTERESIS_BAND;
        Console.print("Hysteresis band reset to "); Console.print(cfg.hysteresisBand, 2); Console.println("C");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf == "hold_bangbang") {
        cfg.useBangBangHold = true;
        Console.println("Hold strategy: BANG-BANG");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf == "hold_pid") {
        cfg.useBangBangHold = false;
        Console.println("Hold strategy: PID");
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf.startsWith("kp ")) {
        cfg.kp = serialBuf.substring(3).toFloat();
        Console.print("Kp -> "); Console.println(cfg.kp, 3);
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf.startsWith("ki ")) {
        cfg.ki = serialBuf.substring(3).toFloat();
        Console.print("Ki -> "); Console.println(cfg.ki, 3);
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf.startsWith("kd ")) {
        cfg.kd = serialBuf.substring(3).toFloat();
        Console.print("Kd -> "); Console.println(cfg.kd, 3);
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf == "pid_default") {
        cfg.kp = DEFAULT_KP;
        cfg.ki = DEFAULT_KI;
        cfg.kd = DEFAULT_KD;
        pidIntegral  = 0.0f;
        pidDerivFilt = 0.0f;
        Console.print("PID gains reset to defaults: Kp="); Console.print(cfg.kp, 3);
        Console.print(" Ki="); Console.print(cfg.ki, 3);
        Console.print(" Kd="); Console.println(cfg.kd, 3);
        Console.println("Not persisted yet -> type 'save' to keep after reboot");

      } else if (serialBuf.startsWith("band ")) {
        float b = serialBuf.substring(5).toFloat();
        if (b >= ADAPT_BAND_MIN && b <= ADAPT_BAND_MAX) {
          cfg.hysteresisBand = b;
          Console.print("Hysteresis band -> "); Console.print(cfg.hysteresisBand, 2); Console.println("C");
          Console.println("Not persisted yet -> type 'save' to keep after reboot");
        } else {
          Console.print("Invalid band: must be "); Console.print(ADAPT_BAND_MIN, 2);
          Console.print("-"); Console.print(ADAPT_BAND_MAX, 2); Console.println("C");
        }

      } else if (serialBuf == "save") {
        saveConfig();

      } else if (serialBuf == "config") {
        Console.print("CAN ID=0x"); Console.print(cfg.canId, HEX);
        Console.print(" Polarity="); Console.print(cfg.polarityInverted ? "INVERTED" : "NORMAL");
        Console.print(" Hold="); Console.print(cfg.useBangBangHold ? "BANG-BANG" : "PID");
        Console.print(" PWMmax="); Console.print(pwmMax);
        Console.print(" Heartbeat="); Console.print(canHeartbeatOn ? "ON" : "OFF");
        Console.print(" ReachedBand="); Console.print(reachedBand, 1); Console.println("C");
        Console.print("PID: Kp="); Console.print(cfg.kp, 3);
        Console.print(" Ki="); Console.print(cfg.ki, 3);
        Console.print(" Kd="); Console.println(cfg.kd, 3);
        Console.print("Hysteresis band="); Console.print(cfg.hysteresisBand, 2);
        Console.print("C  Adaptive tuning="); Console.println(cfg.adaptiveTuningEnabled ? "ON" : "OFF");

      } else if (serialBuf.length() > 0) {
        Console.println("Commands: run <C> | heat <C> | stop | temp <C> | fan_on | fan_off | fan_auto | status");
        Console.println("          can_id <0x6A1-0x6A4> | invert_on | invert_off | save | config | version");
        Console.println("          reached_band <C> | can_stats | can_debug_on | can_debug_off");
        Console.println("          pwmmax <0-255> | pwm <0-255> | pwm cool|heat <0-255> | heartbeat_on | heartbeat_off");
        Console.println("          autotune cool <C> | autotune heat <C>");
        Console.println("          adapt_on | adapt_off | adapt_reset | hold_bangbang | hold_pid");
        Console.println("          kp <val> | ki <val> | kd <val> | band <val> | pid_default");
      }

      serialBuf = "";
    } else {
      if (serialBuf.length() < 64) serialBuf += c;
    }
  }
}
