#pragma once
#include "types.h"

// FSM transitions
void startRun(float target, Mode mode);
void stopRun();
// Open-loop test drive: fixed duty (clamped to pwmMax), no PID, no target.
void startManual(int pwm, Mode mode);

// PID
void resetPID();
int  computePID();

// Per-loop updates, each a no-op unless the FSM is in the matching state
void updateRamp();
void updateBangBangHold();
void updatePIDHold();

// Relay-feedback (Astrom-Hagglund) PID autotune. startAutotune() puts the
// FSM into AUTOTUNE; updateAutotune() must be called every loop() and is a
// no-op otherwise. On success it writes cfg.kp/ki/kd (RAM only — `save` to
// persist) and returns the FSM to IDLE.
void startAutotune(float target, Mode mode);
void updateAutotune();
