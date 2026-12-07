#include <Arduino.h>
#include "serial_cmd.h"
#include "config.h"
#include "state.h"
#include "control.h"
#include "storage.h"
#include "ntc_math.h"

// Returns false and prints an error if target is outside the safe setpoint window.
static bool checkTarget(float t) {
    if (t < TEMP_TARGET_MIN || t > TEMP_TARGET_MAX) {
        Serial.print("[ERR] setpoint "); Serial.print(t, 1);
        Serial.print("C out of range [");
        Serial.print((int)TEMP_TARGET_MIN); Serial.print(" to ");
        Serial.print((int)TEMP_TARGET_MAX); Serial.println("C]");
        return false;
    }
    return true;
}

const char* stateStr() {
    switch (fsmState) {
        case FSM_IDLE:     return "IDLE";
        case FSM_RAMPING:  return "RAMPING";
        case FSM_PID_HOLD: return autotune.active ? "AUTOTUNE" : "PID";
        case FSM_FAULT:    return "FAULT";
        default:           return "?";
    }
}

// Machine-readable status line — parsed by Python GUI / plotter.
void printStatus() {
    Serial.print("PWM:");      Serial.print(currentPWM);
    Serial.print(",PELTIER:"); Serial.print(tempPeltier, 1);
    Serial.print(",BOARD:");   Serial.print(tempBoard,   1);
    Serial.print(",AMBIENT:"); Serial.print(tempAmbient, 1);
    Serial.print(",TARGET:");  Serial.print(targetTemp,  1);
    Serial.print(",MODE:");    Serial.print(driveMode == MODE_COOL ? "COOL" : driveMode == MODE_HEAT ? "HEAT" : "STOP");
    Serial.print(",STATE:");   Serial.println(stateStr());
}

void handleSerial() {
    if (!Serial.available()) return;
    String line = Serial.readStringUntil('\n');
    line.trim();
    String lc = line; lc.toLowerCase();

    if (lc.startsWith("run ")) {
        // Auto-detect direction from current vs target temperature
        float t = line.substring(4).toFloat();
        if (checkTarget(t)) {
            targetTemp  = t;
            driveMode   = (tempPeltier > targetTemp) ? MODE_COOL : MODE_HEAT;
            pidIntegral = 0.0f;
            enterRamping();
            Serial.print("[CMD] run "); Serial.print(targetTemp, 1);
            Serial.print("C  dir=");
            Serial.println(driveMode == MODE_COOL ? "COOL" : "HEAT");
        }

    } else if (lc.startsWith("cool ")) {
        // Explicit cool — force COOL direction regardless of current temp
        float t = line.substring(5).toFloat();
        if (checkTarget(t)) {
            targetTemp  = t;
            driveMode   = MODE_COOL;
            pidIntegral = 0.0f;
            enterRamping();
            Serial.print("[CMD] cool -> "); Serial.print(targetTemp, 1); Serial.println("C");
        }

    } else if (lc.startsWith("heat ")) {
        // Explicit heat — force HEAT direction regardless of current temp
        float t = line.substring(5).toFloat();
        if (checkTarget(t)) {
            targetTemp  = t;
            driveMode   = MODE_HEAT;
            pidIntegral = 0.0f;
            enterRamping();
            Serial.print("[CMD] heat -> "); Serial.print(targetTemp, 1); Serial.println("C");
        }

    } else if (lc.startsWith("temp ")) {
        // Update target on-the-fly without restarting ramp.
        // If direction reverses while running, re-enters ramp automatically.
        float newT = line.substring(5).toFloat();
        if (checkTarget(newT)) {
            if (fsmState == FSM_RAMPING || fsmState == FSM_PID_HOLD) {
                DriveMode needed = (tempPeltier > newT) ? MODE_COOL : MODE_HEAT;
                targetTemp  = newT;
                pidIntegral = 0.0f;
                if (needed != driveMode) {
                    driveMode = needed;
                    enterRamping();
                    Serial.print("[CMD] temp -> "); Serial.print(targetTemp, 1);
                    Serial.print("C  dir reversed -> ");
                    Serial.println(driveMode == MODE_COOL ? "COOL" : "HEAT");
                } else {
                    Serial.print("[CMD] temp -> "); Serial.println(targetTemp, 1);
                }
            } else {
                targetTemp = newT;
                Serial.print("[CMD] temp -> "); Serial.println(targetTemp, 1);
            }
        }

    } else if (lc == "stop") {
        enterIdle();
        Serial.println("[CMD] stop");

    } else if (lc == "autotune") {
        startAutotune();

    } else if (lc == "autotune_cancel") {
        cancelAutotune();

    } else if (lc == "save_pid") {
        saveEeprom();

    } else if (lc == "clear_flash") {
        clearEeprom();

    } else if (lc == "status") {
        printStatus();
        Serial.print("  mode=");
        Serial.print(driveMode == MODE_STOP ? "STOP" : driveMode == MODE_COOL ? "COOL" : "HEAT");
        if (fsmState == FSM_FAULT) { Serial.print("  fault="); Serial.print(faultReason); }
        Serial.println();

    } else if (lc.startsWith("kp ")) {
        Kp = line.substring(3).toFloat();
        Serial.print("[PID] Kp="); Serial.println(Kp);

    } else if (lc.startsWith("ki ")) {
        Ki = line.substring(3).toFloat();
        Serial.print("[PID] Ki="); Serial.println(Ki);

    } else if (lc.startsWith("kd ")) {
        Kd = line.substring(3).toFloat();
        Serial.print("[PID] Kd="); Serial.println(Kd);

    } else if (lc == "fan_on") {
        fanMode = FAN_ON;   Serial.println("[FAN] manual ON");
    } else if (lc == "fan_off") {
        fanMode = FAN_OFF;  Serial.println("[FAN] manual OFF");
    } else if (lc == "fan_auto") {
        fanMode = FAN_AUTO; Serial.println("[FAN] AUTO");

    } else if (lc.startsWith("canid ")) {
        uint32_t newId = (uint32_t)strtoul(line.substring(6).c_str(), nullptr, 16);
        if (newId == 0x700 || newId == 0x701) {
            applyCanId(newId);
        } else {
            Serial.println("[ERR] canid: only 700 or 701 supported");
        }

    } else if (lc == "fault_clear") {
        if (fsmState == FSM_FAULT) {
            fsmState = FSM_IDLE;
            Serial.println("[CMD] fault cleared");
        }

    } else if (lc == "ntc_raw") {
        // Prints raw ADC count, computed NTC resistance, and temperature for all 3 channels.
        int   pins[]    = { TEMP_PELTIER,          TEMP_BOARD,          TEMP_AMBIENT          };
        float rNoms[]   = { NTC_R_NOMINAL_PELTIER, NTC_R_NOMINAL_BOARD, NTC_R_NOMINAL_AMBIENT };
        const char* names[] = { "PELTIER", "BOARD  ", "AMBIENT" };
        Serial.println("── NTC Raw Diagnostic ──────────────────────────────");
        Serial.print("  R_SERIES="); Serial.print((int)NTC_R_SERIES);
        Serial.print("  B="); Serial.print((int)NTC_B_COEFF); Serial.println();
        Serial.println("  Channel   R_nominal  ADC(raw)  R_computed   Temp");
        for (int i = 0; i < 3; i++) {
            uint32_t sum = 0;
            for (int s = 0; s < NTC_SAMPLES; s++) { sum += analogRead(pins[i]); delayMicroseconds(150); }
            float adc = (float)sum / NTC_SAMPLES;
            float r   = ntc_adc_to_resistance(adc, NTC_ADC_MAX, NTC_R_SERIES);
            float t   = (r > 0.0f) ? ntc_resistance_to_tempC(r, rNoms[i], NTC_B_COEFF, NTC_T_NOMINAL) : NAN;
            Serial.print("  "); Serial.print(names[i]);
            Serial.print("   "); Serial.print((int)rNoms[i]);
            Serial.print("     "); Serial.print((int)adc);
            Serial.print("      "); Serial.print((int)r); Serial.print(" Ω");
            Serial.print("   "); Serial.print(isnan(t) ? -999.0f : t, 1); Serial.println(" °C");
        }
        Serial.println("────────────────────────────────────────────────────");

    } else if (lc == "polarity") {
        Serial.print("[INFO] POLARITY_INVERTED="); Serial.println(POLARITY_INVERTED);
        Serial.println("       Change to 1 in config.h to swap bridge direction.");

    } else if (lc == "help") {
        Serial.println("── Commands ─────────────────────────────────────────────────");
        Serial.println("  run <temp>       start — auto-detects COOL or HEAT direction");
        Serial.println("  cool <temp>      force COOL to target °C");
        Serial.println("  heat <temp>      force HEAT to target °C");
        Serial.println("  temp <val>       update target live (re-ramps if direction reverses)");
        Serial.println("  stop             stop Peltier, disable bridge");
        Serial.println("  autotune         relay-feedback PID autotune (auto-saves on done)");
        Serial.println("  autotune_cancel  abort autotune");
        Serial.println("  save_pid         write PID gains + CAN ID to flash");
        Serial.println("  clear_flash      wipe flash, restore defaults");
        Serial.println("  status           print current state");
        Serial.println("  kp / ki / kd N   set PID gain live");
        Serial.println("  canid 700|701    set CAN ID (saves, active immediately)");
        Serial.println("  fan_on / fan_off / fan_auto");
        Serial.println("  fault_clear      clear fault state");
        Serial.println("  polarity         show polarity inversion flag");
        Serial.println("  ntc_raw          print ADC counts + resistance for all 3 NTC channels");
        Serial.println("─────────────────────────────────────────────────────────────");

    } else if (lc.length() > 0) {
        Serial.print("[ERR] Unknown: '"); Serial.print(line); Serial.println("'  (type 'help')");
    }
}
