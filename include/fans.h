#pragma once

// Soft-start fan driver (FAN1_PIN, FAN2_PIN). Turning the fans on is
// sequenced to limit inrush: FAN1 ramps 0 -> full, then (after a short gap)
// FAN2 ramps 0 -> full, one after the other. Turning them off is immediate.
// The Peltier is held off until fansReady() so it never starts on top of the
// fan inrush.
void fansInit();          // pins as PWM outputs, both off
void setFans(bool on);    // request on (sequenced) / off (immediate); idempotent
void updateFans();        // call every loop(); advances the ramp
bool fansReady();         // true when fans are fully up, or not requested
