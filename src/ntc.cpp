#include "ntc.h"
#include "config.h"
#include "ntc_math.h"
#include <Arduino.h>

float readTemp(int pin, float R0, float beta) {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(pin);
    delayMicroseconds(100);
  }
  float adc = sum / 8.0f;
  return ntcAdcToCelsius(adc, NTC_PULLUP, ADC_MAX, R0, beta);
}
