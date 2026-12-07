#include "console.h"
#include "control.h"
#include "config.h"
#include "state.h"
#include "bridge.h"
#include "fans.h"
#include "autotune_math.h"
#include "adaptive.h"
#include <Arduino.h>

// ============================================================
// STATE TRANSITIONS
// ============================================================

// Bang-bang ON-phase overshoot tracking (see updateBangBangHold below).
static bool  bbInOnPhase    = false;
// True while a run has been requested but the fans are still soft-starting;
// updateRamp() releases the Peltier once fansReady().
static bool  peltierHeld    = false;
static float bbPhaseExtreme = 0.0f;

// A new target "epoch": clears the reached latch and gives the run a new id,
// so a TARGET_REACHED for the previous target can't satisfy the host's wait
// for this one. runId skips 0 on wrap (0 = nothing started since boot).
static void newRunEpoch() {
  reached.reset();
  inBandNow = false;
  runId = (runId == 255) ? 1 : (uint8_t)(runId + 1);
}

void startRun(float target, Mode mode) {
  newRunEpoch();
  targetTemp  = target;
  currentMode = mode;

  disableBridge();
  delay(20);

  pidIntegral  = 0.0f;
  pidLastError = 0.0f;
  bbInOnPhase  = false;
  state        = RAMPING;
  lastRampTick = millis();

  // Fans first (sequenced soft start), Peltier only once they are up.
  if (!fanManual) { fanState = true; setFans(true); }
  if (fansReady()) {
    peltierHeld = false;
    applyPWM(PWM_START);
  } else {
    peltierHeld = true;
    Console.println("Fans soft-starting -> Peltier waits");
  }

  Console.print("RAMP start -> target=");
  Console.print(targetTemp, 1);
  Console.print("C mode=");
  Console.print(modeName(currentMode));
  Console.print(" run=");
  Console.println(runId);
}

void retarget(float target) {
  newRunEpoch();
  targetTemp   = target;
  pidIntegral  = 0.0f;
  pidDerivFilt = 0.0f;
  pidLastError = tempPeltier - targetTemp;   // avoid a derivative kick on the step
  Console.print("Target -> "); Console.print(targetTemp, 1);
  Console.print("C run="); Console.println(runId);
}

bool updateReached() {
  if (!isRunState(state)) { inBandNow = false; return false; }
  inBandNow = inReachedBand(currentMode == HEAT, tempPeltier, targetTemp, reachedBand);
  return reached.update(inBandNow, millis(), REACHED_DWELL_MS);
}

void startManual(int pwm, Mode mode) {
  newRunEpoch();
  currentMode = mode;
  peltierHeld = false;
  disableBridge();
  delay(20);
  pidIntegral = 0.0f;
  bbInOnPhase = false;
  state       = MANUAL;
  applyPWM(pwm);
  Console.print("MANUAL drive -> PWM=");
  Console.print(currentPWM);
  Console.print("/255 mode=");
  Console.println(modeName(currentMode));
}

void stopRun() {
  state = IDLE;
  reached.reset();
  inBandNow   = false;
  peltierHeld = false;
  disableBridge();
  pidIntegral = 0.0f;
  Console.println("STOPPED");
}

// ============================================================
// PID
// ============================================================
void resetPID() {
  pidIntegral  = 0.0f;
  pidLastError = tempPeltier - targetTemp;
  pidDerivFilt = 0.0f;
  pidLastTime  = millis();
}

int computePID() {
  unsigned long now = millis();
  float dt = (now - pidLastTime) / 1000.0f;
  if (dt < 0.01f)      dt = 0.01f;
  if (dt > PID_DT_MAX) dt = PID_DT_MAX;   // a stalled loop must not lurch the integrator
  pidLastTime = now;

  float error = tempPeltier - targetTemp;
  if (currentMode == HEAT) error = -error;   // error > 0 always means "need more power"

  // Noise-filtered derivative on error.
  float rawDeriv = (error - pidLastError) / dt;
  pidDerivFilt  += PID_D_LPF_ALPHA * (rawDeriv - pidDerivFilt);
  pidLastError   = error;

  // Conditional integration (anti-windup): evaluate the output with the
  // integrator as it stands, and only keep integrating if doing so would
  // NOT push an already-railed output further into the rail. This is what
  // stops a wound-up loop from holding full power long past the setpoint.
  float provisional = cfg.kp * error + cfg.ki * pidIntegral + cfg.kd * pidDerivFilt;
  bool railedHigh = (provisional >= pwmMax) && (error > 0.0f);
  bool railedLow  = (provisional <= 0.0f)        && (error < 0.0f);
  if (!railedHigh && !railedLow) {
    // Clamp the integrator by how much PWM its term may command, so a small
    // Ki still has the authority to close a large steady-state offset.
    float iMax = (cfg.ki > 1e-6f) ? (PID_I_TERM_LIMIT / cfg.ki) : PID_I_TERM_LIMIT;
    pidIntegral = constrain(pidIntegral + error * dt, -iMax, iMax);
  }

  float out = cfg.kp * error + cfg.ki * pidIntegral + cfg.kd * pidDerivFilt;
  return (int)constrain(out, 0, pwmMax);
}

// ============================================================
// RAMP UPDATE
// ------------------------------------------------------------
// Climbs PWM to pwmMax. Once at max PWM, it no longer immediately
// hands off to the hold phase — it HOLDS full power until the temperature
// is within PID_ENGAGE_OFFSET degrees of target (approaching from the
// correct side) or the target is crossed, THEN engages the hold phase.
// This stops the hold phase from backing off power too early and never
// converging on the target.
// ============================================================
void updateRamp() {
  if (state != RAMPING) return;

  if (peltierHeld) {
    if (!fansReady()) return;
    peltierHeld  = false;
    lastRampTick = millis();
    applyPWM(PWM_START);
    Console.println("Fans up -> Peltier ramp start");
  }

  // Only evaluate the "at target" condition once we're at full PWM
  if (currentPWM >= pwmMax) {
    bool tempValid = (tempPeltier > -500.0f);  // guard against -999 bad read
    if (!tempValid) return;

    // Distance to target, positive while still approaching
    float err = (currentMode == COOL) ? (tempPeltier - targetTemp)
                                       : (targetTemp - tempPeltier);

    if (cfg.useBangBangHold) {
      // Bang-bang: stay at full PWM through the ramp-hold phase
      // until target is actually crossed, then hand off to the
      // hysteresis hold loop.
      if (err <= 0.0f) {
        applyPWM(0);
        state = BANG_HOLD;
        Console.print("Target crossed (");
        Console.print(tempPeltier, 1);
        Console.println("C) -> bang-bang hold, PWM OFF");
      }
      // else: keep holding full PWM, stay in RAMPING
      return;
    } else {
      // PID engage-near-target behavior
      if (err <= PID_ENGAGE_OFFSET) {
        resetPID();
        // Bumpless hand-off: preload the integrator so the first PID output
        // equals the PWM we were already driving. Starting it at zero made the
        // output collapse (255 -> ~55), the temperature rebound several
        // degrees, and the loop then spent a minute winding back up.
        if (cfg.ki > 1e-6f) {
          float iMax = PID_I_TERM_LIMIT / cfg.ki;
          pidIntegral = constrain((currentPWM - cfg.kp * err) / cfg.ki, -iMax, iMax);
        }
        pidLastError = err;
        lastPIDTick = millis();
        state = PID_HOLD;
        Console.print("Near target (");
        Console.print(tempPeltier, 1);
        Console.println("C) -> PID engaged");
      }
      // else: stay in RAMPING, holding pwmMax
      return;
    }
  }

  // Still climbing PWM towards max
  if (millis() - lastRampTick < PWM_RAMP_MS) return;

  lastRampTick = millis();
  int next = currentPWM + PWM_RAMP_STEP;

  if (next >= pwmMax) {
    applyPWM(pwmMax);
    Console.println("Ramp at full PWM -> holding until target reached");
  } else {
    applyPWM(next);
    Console.print("Ramp PWM: "); Console.println(currentPWM);
  }
}

// ============================================================
// BANG-BANG (HYSTERESIS) HOLD
// ------------------------------------------------------------
// Simple ON/OFF control once target has been reached once. The deadband is
// CENTERED on the setpoint (+/- half the band each side) so the setpoint is
// the average of the oscillation, not its floor, and so sensor noise near
// the target cannot chatter the turn-off:
//   COOL: PWM full ON  once temp >= target + band/2
//         PWM OFF       once temp <= target - band/2
//   HEAT: PWM full ON  once temp <= target - band/2
//         PWM OFF       once temp >= target + band/2
//
// Adaptive tuning (cfg.adaptiveTuningEnabled, default on): tracks the
// peak/trough temperature reached during each ON phase, and on the
// ON->OFF transition compares how far the plant overshot the trigger
// point before reversing. Persistent overshoot widens the band (thermal
// lag needs more margin); negligible overshoot narrows it (room for
// tighter control). See config.h / adaptive.h for the thresholds.
// ============================================================
void updateBangBangHold() {
  if (state != BANG_HOLD) return;

  bool tempValid = (tempPeltier > -500.0f);
  if (!tempValid) return;  // hold last PWM state on a bad read

  const float half = cfg.hysteresisBand * 0.5f;   // deadband is centered on target

  if (currentMode == COOL) {
    if (currentPWM == 0 && tempPeltier >= targetTemp + half) {
      applyPWM(pwmMax);
      bbInOnPhase    = true;
      bbPhaseExtreme = tempPeltier;
      Console.print("Bang-bang: temp "); Console.print(tempPeltier, 1);
      Console.println("C above band -> PWM ON");
    } else if (currentPWM > 0 && tempPeltier <= targetTemp - half) {
      if (bbInOnPhase && cfg.adaptiveTuningEnabled) {
        float overshoot = bbPhaseExtreme - (targetTemp + half);
        float newBand = adaptHysteresisBand(cfg.hysteresisBand, overshoot,
                                             ADAPT_STEP, ADAPT_BAND_MIN, ADAPT_BAND_MAX,
                                             ADAPT_OVERSHOOT_HIGH, ADAPT_OVERSHOOT_LOW);
        if (newBand != cfg.hysteresisBand) {
          Console.print("Adaptive: hysteresis band "); Console.print(cfg.hysteresisBand, 2);
          Console.print("C -> "); Console.print(newBand, 2);
          Console.print("C (overshoot "); Console.print(overshoot, 2); Console.println("C)");
          cfg.hysteresisBand = newBand;
        }
      }
      bbInOnPhase = false;
      applyPWM(0);
      Console.print("Bang-bang: temp "); Console.print(tempPeltier, 1);
      Console.println("C at/below target -> PWM OFF");
    } else if (currentPWM > 0 && tempPeltier > bbPhaseExtreme) {
      bbPhaseExtreme = tempPeltier;
    }
  } else { // HEAT
    if (currentPWM == 0 && tempPeltier <= targetTemp - half) {
      applyPWM(pwmMax);
      bbInOnPhase    = true;
      bbPhaseExtreme = tempPeltier;
      Console.print("Bang-bang: temp "); Console.print(tempPeltier, 1);
      Console.println("C below band -> PWM ON");
    } else if (currentPWM > 0 && tempPeltier >= targetTemp + half) {
      if (bbInOnPhase && cfg.adaptiveTuningEnabled) {
        float overshoot = (targetTemp - half) - bbPhaseExtreme;
        float newBand = adaptHysteresisBand(cfg.hysteresisBand, overshoot,
                                             ADAPT_STEP, ADAPT_BAND_MIN, ADAPT_BAND_MAX,
                                             ADAPT_OVERSHOOT_HIGH, ADAPT_OVERSHOOT_LOW);
        if (newBand != cfg.hysteresisBand) {
          Console.print("Adaptive: hysteresis band "); Console.print(cfg.hysteresisBand, 2);
          Console.print("C -> "); Console.print(newBand, 2);
          Console.print("C (overshoot "); Console.print(overshoot, 2); Console.println("C)");
          cfg.hysteresisBand = newBand;
        }
      }
      bbInOnPhase = false;
      applyPWM(0);
      Console.print("Bang-bang: temp "); Console.print(tempPeltier, 1);
      Console.println("C at/above target -> PWM OFF");
    } else if (currentPWM > 0 && tempPeltier < bbPhaseExtreme) {
      bbPhaseExtreme = tempPeltier;
    }
  }
}

// ============================================================
// PID UPDATE
// ============================================================
void updatePIDHold() {
  if (state != PID_HOLD) return;
  if (millis() - lastPIDTick < PID_INTERVAL) return;
  if (!(tempPeltier > -500.0f)) return;   // bad sensor read -> hold last PWM state

  lastPIDTick = millis();
  int pidOut = computePID();
  pidOut = constrain(pidOut, currentPWM - PID_DELTA_MAX, currentPWM + PID_DELTA_MAX);
  applyPWM(pidOut);
}

// ============================================================
// PID AUTOTUNE — relay-feedback (Astrom-Hagglund)
// ------------------------------------------------------------
// Drives a 0/pwmMax relay around the target (small AUTOTUNE_NOISE_BAND
// deadband to stop ADC jitter from chattering it). Each time the relay
// switches OFF->ON, one full oscillation period has completed: its
// duration and the temperature swing (peak-to-peak/2) seen during it are
// recorded. The first cycle is discarded as startup transient; once
// AUTOTUNE_MIN_CYCLES settled cycles are averaged, znFromRelay() (see
// autotune_math.h) derives PID gains, the thermal-system boost is applied,
// and the result is written to cfg.kp/ki/kd.
// ============================================================
static unsigned long atStartTime   = 0;
static unsigned long atCycleStartMs = 0;
static bool  atRelayOn    = false;
static int   atCycleIndex = 0;
static int   atSampleCount = 0;
static float atPeriodSumMs = 0.0f;
static float atAmpSum      = 0.0f;
static float atPeriodMax   = -1000.0f;
static float atPeriodMin   =  1000.0f;

static void finalizeAutotune() {
  float avgPeriodS = (atPeriodSumMs / atSampleCount) / 1000.0f;
  float avgAmp     = atAmpSum / atSampleCount;

  disableBridge();
  state = IDLE;

  if (avgPeriodS < AUTOTUNE_MIN_PERIOD_S) {
    Console.print("AUTOTUNE failed: measured period ");
    Console.print(avgPeriodS, 2);
    Console.println("s is too short to be thermal (sensor noise / relay chatter) -- nothing applied");
    return;
  }

  if (avgAmp < AUTOTUNE_MIN_AMPLITUDE) {
    Console.println("AUTOTUNE failed: oscillation amplitude too small to trust (check sensor/wiring/power)");
    return;
  }

  PIDGains gains = znFromRelay(pwmMax / 2.0f, avgAmp, avgPeriodS);
  if (gains.kp <= 0.0f) {
    Console.println("AUTOTUNE failed: could not compute valid gains");
    return;
  }

  float newKp = gains.kp * THERMAL_BOOST_KP;
  float newKi = gains.ki * THERMAL_BOOST_KI;
  float newKd = gains.kd;

  if (newKp > AUTOTUNE_MAX_KP || newKi > AUTOTUNE_MAX_KI) {
    Console.print("AUTOTUNE failed: computed gains out of physical range (Kp=");
    Console.print(newKp, 1); Console.print(" Ki="); Console.print(newKi, 1);
    Console.println(") -- not applied. Re-run; check sensor noise / relay band.");
    return;
  }

  cfg.kp = newKp;
  cfg.ki = newKi;
  cfg.kd = newKd;

  Console.print("AUTOTUNE complete: Pu="); Console.print(avgPeriodS, 1);
  Console.print("s amplitude="); Console.print(avgAmp, 2); Console.println("C");
  Console.print("New PID gains -> Kp="); Console.print(cfg.kp, 3);
  Console.print(" Ki="); Console.print(cfg.ki, 3);
  Console.print(" Kd="); Console.println(cfg.kd, 3);
  Console.println("Not persisted yet -> type 'save' to keep after reboot");
}

void startAutotune(float target, Mode mode) {
  newRunEpoch();
  targetTemp  = target;
  currentMode = mode;

  disableBridge();
  delay(20);

  state             = AUTOTUNE;
  atStartTime       = millis();
  atCycleStartMs    = millis();
  atRelayOn         = false;
  atCycleIndex      = 0;
  atSampleCount     = 0;
  atPeriodSumMs     = 0.0f;
  atAmpSum          = 0.0f;
  atPeriodMax       = tempPeltier;
  atPeriodMin       = tempPeltier;

  peltierHeld = false;
  if (!fanManual) { fanState = true; setFans(true); }

  Console.print("AUTOTUNE start -> target=");
  Console.print(targetTemp, 1);
  Console.print("C mode=");
  Console.println(modeName(currentMode));
  Console.println("Relay test running -- do not disturb the plant.");
}

void updateAutotune() {
  if (state != AUTOTUNE) return;

  if (millis() - atStartTime > AUTOTUNE_TIMEOUT_MS) {
    Console.println("AUTOTUNE aborted: timed out before enough oscillation cycles were measured");
    disableBridge();
    state = IDLE;
    return;
  }

  if (!fansReady()) return;              // fans still soft-starting, relay stays off
  if (!(tempPeltier > -500.0f)) return;  // bad sensor read, hold last output

  if (tempPeltier > atPeriodMax) atPeriodMax = tempPeltier;
  if (tempPeltier < atPeriodMin) atPeriodMin = tempPeltier;

  float err = (currentMode == COOL) ? (tempPeltier - targetTemp)
                                     : (targetTemp - tempPeltier);
  bool wantOn = atRelayOn ? (err > -AUTOTUNE_NOISE_BAND) : (err > AUTOTUNE_NOISE_BAND);

  if (wantOn != atRelayOn) {
    atRelayOn = wantOn;
    applyPWM(atRelayOn ? pwmMax : 0);

    if (atRelayOn) {
      unsigned long now = millis();

      if (atCycleIndex > 0) {
        unsigned long periodMs = now - atCycleStartMs;
        float amplitude = (atPeriodMax - atPeriodMin) / 2.0f;

        if (periodMs < AUTOTUNE_MIN_PERIOD_S * 1000.0f) {
          // Sub-thermal period => the relay is chattering on noise, not
          // tracking a real limit cycle. Throw away everything measured so
          // far and restart the transient count.
          Console.print("Autotune: ");
          Console.print(periodMs / 1000.0f, 2);
          Console.println("s cycle too fast to be thermal -> discarding, restarting measurement");
          atCycleIndex  = 0;      // becomes 1 again after the ++ below
          atSampleCount = 0;
          atPeriodSumMs = 0.0f;
          atAmpSum      = 0.0f;
        } else {
          // First settled cycle is still the startup transient -- discard it.
          if (atCycleIndex >= 2) {
            atPeriodSumMs += (float)periodMs;
            atAmpSum      += amplitude;
            atSampleCount++;
          }
          Console.print("Autotune cycle "); Console.print(atCycleIndex);
          Console.print(": period="); Console.print(periodMs / 1000.0f, 1);
          Console.print("s amplitude="); Console.print(amplitude, 2); Console.println("C");
        }
      }

      atCycleStartMs = now;
      atCycleIndex++;
      atPeriodMax = tempPeltier;
      atPeriodMin = tempPeltier;
    }
  }

  if (atSampleCount >= AUTOTUNE_MIN_CYCLES) {
    finalizeAutotune();
  }
}
