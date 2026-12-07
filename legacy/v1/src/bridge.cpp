#include <Arduino.h>
#include "bridge.h"
#include "config.h"
#include "state.h"

// Maps logical direction to physical bridge wiring.
// If POLARITY_INVERTED=1, swaps COOL⟷HEAT so the physical Peltier
// cold side actually cools regardless of which way it's wired.
static DriveMode physDir(DriveMode logical) {
#if POLARITY_INVERTED
    if (logical == MODE_COOL) return MODE_HEAT;
    if (logical == MODE_HEAT) return MODE_COOL;
#endif
    return logical;
}

void disableBridge() {
    digitalWrite(Q1_INH, LOW);
    digitalWrite(Q2_INH, LOW);
    analogWrite(Q1_IN, 0);
    analogWrite(Q2_IN, 0);
    currentPWM = 0;
}

// BTN8962TA truth table (per hardware reference doc):
//   COOL: Q1_IN = PWM (Q1 high-side switching), Q2_IN = 0 (Q2 low-side steady)
//   HEAT: Q1_IN = 0   (Q1 low-side steady),     Q2_IN = PWM (Q2 high-side switching)
void applyBridge() {
    if (driveMode == MODE_STOP || fsmState == FSM_IDLE || fsmState == FSM_FAULT) {
        disableBridge();
        return;
    }
    digitalWrite(Q1_INH, HIGH);
    digitalWrite(Q2_INH, HIGH);
    DriveMode phys = physDir(driveMode);
    if (phys == MODE_COOL) {
        analogWrite(Q1_IN, currentPWM);
        analogWrite(Q2_IN, 0);
    } else {
        analogWrite(Q1_IN, 0);
        analogWrite(Q2_IN, currentPWM);
    }
}
