#pragma once
#include <Arduino.h>
#include "types.h"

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

extern Config cfg;

extern String serialBuf;
