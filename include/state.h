#pragma once
#include <Arduino.h>
#include "types.h"
#include "reached_math.h"
#include "fan_cooldown.h"

// Shared runtime state — FSM, temperatures, PID, fan, and the persistent
// config struct. CAN-transport-specific globals live in can_bus.h instead.

extern State state;
extern Mode  currentMode;

extern float targetTemp;
extern int   currentPWM;
extern int   pwmMax;      // runtime PWM cap 0..255 (RAM only; default PWM_MAX_VAL)
extern float tempPeltier;
extern float tempBoard;

extern float pidIntegral;
extern float pidLastError;
extern float pidDerivFilt;
extern unsigned long pidLastTime;

extern unsigned long lastRampTick;
extern unsigned long lastPIDTick;
extern unsigned long lastPrint;

extern bool fanManual;
extern bool fanState;
extern FanCooldown fanCooldown;   // auto-mode fan run-on after a run + idle watch (fan_cooldown.h)

// Target-reached tracking (see reached_math.h / updateReached()).
// runId identifies the current target: it changes on every new run, new
// target, manual drive or autotune, so the host can tell a TARGET_REACHED
// event for its own request from a stale one. 0 = nothing started since boot.
extern uint8_t         runId;
extern float           reachedBand;   // degC, RAM only (default DEFAULT_REACHED_BAND_C)
extern ReachedDetector reached;
extern bool            inBandNow;

extern Config cfg;

extern String serialBuf;
