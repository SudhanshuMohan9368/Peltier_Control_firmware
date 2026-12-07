#pragma once
#include "types.h"

// FSM transitions
void startRun(float target, Mode mode);
void stopRun();
// Open-loop test drive: fixed duty (clamped to pwmMax), no PID, no target.
void startManual(int pwm, Mode mode);
// Change the target of a run in progress (serial `temp`, CAN SET_TEMPERATURE).
// Starts a new run epoch: the reached latch clears and runId changes.
void retarget(float target);
// Call every loop. Returns true exactly once per run, when the Peltier has
// been inside the reached band for REACHED_DWELL_MS (see reached_math.h).
bool updateReached();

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
