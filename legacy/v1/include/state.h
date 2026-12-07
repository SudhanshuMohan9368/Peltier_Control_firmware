#pragma once
#include <stdint.h>
#include "config.h"
#include "types.h"

// All shared firmware state.  Defined in state.cpp; included wherever needed.

extern FsmState     fsmState;
extern DriveMode    driveMode;
extern FanMode      fanMode;

extern float        tempPeltier;
extern float        tempBoard;
extern float        tempAmbient;
extern float        targetTemp;

extern int          currentPWM;
extern uint8_t      rampIdx;
extern unsigned long rampLastMs;

extern float        Kp, Ki, Kd;
extern float        pidIntegral;
extern float        pidPrevError;
extern unsigned long pidLastMs;

extern const char*  faultReason;
extern AutotuneCtx  autotune;

extern uint32_t     myCanId;

extern unsigned long lastTempMs;
extern unsigned long lastHeartbeatMs;
extern unsigned long lastPrintMs;
extern unsigned long lastCanTxMs;
