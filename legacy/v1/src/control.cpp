#include <Arduino.h>
#include <math.h>
#include "control.h"
#include "config.h"
#include "state.h"
#include "bridge.h"
#include "storage.h"

// 10-unit steps at RAMP_STEP_MS each — 20 steps × 800 ms = ~16 s full ramp.
// Smaller steps reduce dI/dt per transition; prevents supply droop brownout.
static const uint8_t RAMP_STEPS[] = {
    30, 40, 50, 60, 70, 80, 90, 100,
    110, 120, 130, 140, 150, 160, 170,
    180, 190, 200, 210, 220
};
static const uint8_t RAMP_N = sizeof(RAMP_STEPS);

// ─── STATE MACHINE ───────────────────────────────────────────────────────────

void enterIdle() {
    disableBridge();
    fsmState       = FSM_IDLE;
    driveMode      = MODE_STOP;
    autotune.active = false;
    pidIntegral    = 0.0f;
    pidPrevError   = 0.0f;
}

void enterRamping() {
    disableBridge();
    unsigned long t = millis();
    while (millis() - t < DIR_SWITCH_DELAY_MS) { yield(); }

    fsmState     = FSM_RAMPING;
    rampIdx      = 0;
    rampLastMs   = millis();
    pidIntegral  = 0.0f;
    pidPrevError = 0.0f;
    currentPWM   = RAMP_STEPS[0];
    applyBridge();
}

void enterPidHold() {
    fsmState  = FSM_PID_HOLD;
    pidLastMs = millis();
    // Seed derivative with actual current error so the first PID tick doesn't
    // see a false spike from (current_error - 0).
    pidPrevError = (driveMode == MODE_COOL)
                 ? (tempPeltier - targetTemp)
                 : (targetTemp - tempPeltier);
}

void enterFault(const char* reason) {
    disableBridge();
    fsmState       = FSM_FAULT;
    faultReason    = reason;
    autotune.active = false;
    Serial.print("[FAULT] "); Serial.println(reason);
}

// ─── PWM RAMP ────────────────────────────────────────────────────────────────

void updateRamp() {
    if (fsmState != FSM_RAMPING) return;
    if (millis() - rampLastMs < RAMP_STEP_MS) return;
    rampLastMs = millis();

    rampIdx++;
    if (rampIdx >= RAMP_N) {
        currentPWM = RAMP_STEPS[RAMP_N - 1];
        applyBridge();
        enterPidHold();
        return;
    }
    currentPWM = RAMP_STEPS[rampIdx];
    applyBridge();
}

// ─── TWO-ZONE PID ────────────────────────────────────────────────────────────

void updatePID() {
    if (fsmState != FSM_PID_HOLD || autotune.active) return;

    unsigned long now = millis();
    float dt = (float)(now - pidLastMs) / 1000.0f;
    if (dt < (PID_INTERVAL_MS / 1000.0f)) return;
    pidLastMs = now;

    int prevPWM = currentPWM;

    float err = (driveMode == MODE_COOL)
              ? (tempPeltier - targetTemp)
              : (targetTemp  - tempPeltier);

    // Deadband — bridge off, reset integrator
    if (fabsf(err) < DEADBAND_DEFAULT) {
        currentPWM   = 0;
        pidIntegral  = 0.0f;
        pidPrevError = err;
        applyBridge();
        return;
    }

    // Full-range PID — Kp naturally provides high output when far from target
    // (e.g. Kp=8, err=26 → 208 PWM) without needing a separate blast zone.
    float newI = pidIntegral + err * dt;
    if (newI >  INTEGRAL_LIMIT) newI =  INTEGRAL_LIMIT;
    if (newI < -INTEGRAL_LIMIT) newI = -INTEGRAL_LIMIT;

    float deriv = (err - pidPrevError) / dt;
    pidPrevError = err;

    float out = Kp * err + Ki * newI + Kd * deriv;

    // Back-calculation anti-windup
    bool satH = (out >= PWM_MAX) && (newI > pidIntegral);
    bool satL = (out <= 0.0f)   && (newI < pidIntegral);
    if (!satH && !satL) pidIntegral = newI;

    if (out < 0.0f)    out = 0.0f;
    if (out > PWM_MAX) out = (float)PWM_MAX;
    int targetPWM = (int)out;

    // Rate-limit ONLY upward changes — fast current increases droop the supply.
    // Downward steps are safe and MUST be immediate: if we slow a drop from
    // 230→40 after approaching target, the Peltier overshoots massively.
    if (targetPWM > prevPWM + PID_DELTA_MAX) targetPWM = prevPWM + PID_DELTA_MAX;

    currentPWM = targetPWM;
    applyBridge();
}

// ─── RELAY-FEEDBACK AUTOTUNE ─────────────────────────────────────────────────

void startAutotune() {
    if (fsmState != FSM_PID_HOLD) {
        Serial.println("[AUTOTUNE] ERR: must be in PID_HOLD (send 'run <temp>' first)");
        return;
    }
    autotune           = AutotuneCtx();
    autotune.active    = true;
    autotune.relayHigh = true;
    autotune.startMs   = millis();
    autotune.lastFlipMs = millis();
    autotune.maxTemp   = tempPeltier;
    autotune.minTemp   = tempPeltier;
    currentPWM = AUTOTUNE_RELAY_PWM;
    applyBridge();
    Serial.println("[AUTOTUNE] Started");
}

void cancelAutotune() {
    if (!autotune.active) return;
    autotune.active = false;
    pidIntegral     = 0.0f;
    Serial.println("[AUTOTUNE] Cancelled");
}

void updateAutotune() {
    if (!autotune.active || fsmState != FSM_PID_HOLD) return;

    if (millis() - autotune.startMs > AUTOTUNE_TIMEOUT_MS) {
        Serial.println("[AUTOTUNE] Timeout");
        cancelAutotune();
        return;
    }

    if (tempPeltier > autotune.maxTemp) autotune.maxTemp = tempPeltier;
    if (tempPeltier < autotune.minTemp) autotune.minTemp = tempPeltier;

    bool flip = ( autotune.relayHigh && (tempPeltier < targetTemp - AUTOTUNE_NOISE_BAND))
             || (!autotune.relayHigh && (tempPeltier > targetTemp + AUTOTUNE_NOISE_BAND));
    if (!flip) return;

    unsigned long now   = millis();
    float halfPeriod_ms = (float)(now - autotune.lastFlipMs);
    autotune.lastFlipMs = now;
    autotune.relayHigh  = !autotune.relayHigh;
    currentPWM = autotune.relayHigh ? AUTOTUNE_RELAY_PWM : 0;
    applyBridge();

    float amplitude = (autotune.maxTemp - autotune.minTemp) / 2.0f;
    if (amplitude > 0.1f) {
        autotune.amplitudeSum += amplitude;
        autotune.periodSum_ms += halfPeriod_ms * 2.0f;
        autotune.cycles++;
    }
    autotune.maxTemp = tempPeltier;
    autotune.minTemp = tempPeltier;

    Serial.print("[AUTOTUNE] cycle="); Serial.print(autotune.cycles);
    Serial.print(" amp=");   Serial.print(amplitude, 2);
    Serial.print("°C halfT="); Serial.print(halfPeriod_ms / 1000.0f, 2); Serial.println("s");

    if (autotune.cycles >= AUTOTUNE_MIN_CYCLES) {
        float avgAmp   = autotune.amplitudeSum / autotune.cycles;
        float avgPer_s = (autotune.periodSum_ms / autotune.cycles) / 1000.0f;
        // Ku formula from relay-feedback method; thermal boost ×8/×4 per hardware findings.
        float Ku = 4.0f / (M_PI * avgAmp);
        Kp = 0.6f  * Ku * 8.0f;
        Ki = (1.2f * Ku / avgPer_s) * 4.0f;
        Kd = 0.075f * Ku * avgPer_s;
        Serial.print("[AUTOTUNE] Done  Ku="); Serial.print(Ku, 3);
        Serial.print(" Tu="); Serial.print(avgPer_s, 2); Serial.println("s");
        Serial.print("[AUTOTUNE] Kp="); Serial.print(Kp, 3);
        Serial.print(" Ki="); Serial.print(Ki, 4);
        Serial.print(" Kd="); Serial.println(Kd, 3);
        autotune.active = false;
        pidIntegral     = 0.0f;
        saveEeprom();
        Serial.println("[AUTOTUNE] Gains saved to flash.");
    }
}

// ─── FAN ─────────────────────────────────────────────────────────────────────

void updateFan() {
    bool on;
    switch (fanMode) {
        case FAN_ON:  on = true;  break;
        case FAN_OFF: on = false; break;
        default:      on = (fsmState == FSM_RAMPING || fsmState == FSM_PID_HOLD); break;
    }
    digitalWrite(FAN_PIN, on);
}

// ─── FAULT CHECK ─────────────────────────────────────────────────────────────

void checkFaults() {
    if (fsmState == FSM_FAULT) return;
    if (!isnan(tempPeltier) && tempPeltier > TEMP_PELTIER_MAX)
        enterFault("PELTIER OVERTEMP");
    else if (!isnan(tempBoard) && tempBoard > TEMP_BOARD_MAX)
        enterFault("BOARD OVERTEMP");
}
