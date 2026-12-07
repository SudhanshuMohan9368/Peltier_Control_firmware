#pragma once

// H-bridge drive. applyPWM() reads cfg.polarityInverted on every call so a
// runtime polarity flip takes effect immediately, no reflash needed.
void disableBridge();
void applyPWM(int pwm);
