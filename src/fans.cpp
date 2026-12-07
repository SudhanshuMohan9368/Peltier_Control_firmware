#include "fans.h"
#include "config.h"
#include <Arduino.h>

static const uint8_t FAN_PINS[FAN_COUNT] = {FAN1_PIN, FAN2_PIN};
static uint8_t       lastDuty[FAN_COUNT] = {0, 0};
static bool          requested = false;
static unsigned long startMs   = 0;   // when the current off->on request began

static void writeDuty(int i, uint8_t duty) {
  if (duty == lastDuty[i]) return;
  lastDuty[i] = duty;
  analogWrite(FAN_PINS[i], duty);
}

void fansInit() {
  for (int i = 0; i < FAN_COUNT; i++) {
    pinMode(FAN_PINS[i], OUTPUT);
    lastDuty[i] = 1;          // force the first writeDuty(0) through
    writeDuty(i, 0);
  }
}

void setFans(bool on) {
  if (on == requested) return;
  requested = on;
  if (on) startMs = millis();
  else    for (int i = 0; i < FAN_COUNT; i++) writeDuty(i, 0);
}

void updateFans() {
  if (!requested) return;
  unsigned long t = millis() - startMs;
  for (int i = 0; i < FAN_COUNT; i++) {
    unsigned long begin = (unsigned long)i * (FAN_RAMP_MS + FAN_GAP_MS);
    unsigned long into  = (t > begin) ? (t - begin) : 0;
    writeDuty(i, into >= FAN_RAMP_MS ? 255 : (uint8_t)(into * 255UL / FAN_RAMP_MS));
  }
}

bool fansReady() {
  if (!requested) return true;
  unsigned long total = (unsigned long)(FAN_COUNT - 1) * (FAN_RAMP_MS + FAN_GAP_MS) + FAN_RAMP_MS;
  return (millis() - startMs) >= total;
}
