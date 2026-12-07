#pragma once

// State machine transitions
void enterIdle();
void enterRamping();
void enterPidHold();
void enterFault(const char* reason);

// Per-loop updates (call from loop())
void updateRamp();
void updatePID();
void updateAutotune();
void updateFan();
void checkFaults();

// Autotune
void startAutotune();
void cancelAutotune();
