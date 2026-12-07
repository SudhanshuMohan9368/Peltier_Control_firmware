#include "state.h"

FsmState     fsmState    = FSM_IDLE;
DriveMode    driveMode   = MODE_STOP;
FanMode      fanMode     = FAN_AUTO;

float        tempPeltier = 25.0f;
float        tempBoard   = 25.0f;
float        tempAmbient = 25.0f;
float        targetTemp  = 25.0f;

int          currentPWM  = 0;
uint8_t      rampIdx     = 0;
unsigned long rampLastMs = 0;

float        Kp = KP_DEFAULT;
float        Ki = KI_DEFAULT;
float        Kd = KD_DEFAULT;
float        pidIntegral  = 0.0f;
float        pidPrevError = 0.0f;
unsigned long pidLastMs   = 0;

const char*  faultReason = "";
AutotuneCtx  autotune;

uint32_t     myCanId = CAN_ID_DEFAULT;

unsigned long lastTempMs      = 0;
unsigned long lastHeartbeatMs = 0;
unsigned long lastPrintMs     = 0;
unsigned long lastCanTxMs     = 0;
