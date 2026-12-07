#include "bridge.h"
#include "config.h"
#include "state.h"
#include <Arduino.h>

void disableBridge() {
  digitalWrite(Q1_INH, LOW);
  digitalWrite(Q2_INH, LOW);
  analogWrite(Q1_IN, 0);
  analogWrite(Q2_IN, 0);
  currentPWM = 0;
}

void applyPWM(int pwm) {
  currentPWM = constrain(pwm, 0, PWM_MAX_VAL);
  digitalWrite(Q1_INH, HIGH);
  digitalWrite(Q2_INH, HIGH);

  // Which physical output drives "COOL" depends on cfg.polarityInverted.
  // false (default) = original wiring: COOL -> Q1_IN, HEAT -> Q2_IN
  // true             = swapped wiring: COOL -> Q2_IN, HEAT -> Q1_IN
  // Use this instead of re-wiring the board or re-flashing firmware
  // if COOL/HEAT come out backwards on a given unit.
  bool coolDrivesQ1 = !cfg.polarityInverted;
  bool wantQ1 = (currentMode == COOL) ? coolDrivesQ1 : !coolDrivesQ1;

  if (wantQ1) {
    analogWrite(Q1_IN, currentPWM);
    analogWrite(Q2_IN, 0);
  } else {
    analogWrite(Q1_IN, 0);
    analogWrite(Q2_IN, currentPWM);
  }
}
