#pragma once
#include <stdint.h>

enum FsmState  : uint8_t { FSM_IDLE = 0, FSM_RAMPING, FSM_PID_HOLD, FSM_FAULT };
enum DriveMode : uint8_t { MODE_STOP = 0, MODE_COOL, MODE_HEAT };
enum FanMode   : uint8_t { FAN_AUTO  = 0, FAN_ON, FAN_OFF };

struct AutotuneCtx {
    bool          active        = false;
    bool          relayHigh     = false;
    float         maxTemp       = -999.0f;
    float         minTemp       =  999.0f;
    unsigned long startMs       = 0;
    unsigned long lastFlipMs    = 0;
    int           cycles        = 0;
    float         amplitudeSum  = 0.0f;
    float         periodSum_ms  = 0.0f;
};
