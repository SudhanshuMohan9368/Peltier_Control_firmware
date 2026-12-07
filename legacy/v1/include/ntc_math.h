#pragma once
// Pure math for NTC Steinhart-Hart temperature conversion.
// No Arduino dependencies — safe to include in native unit tests.
#include <math.h>

inline float ntc_adc_to_resistance(float adc, float adcMax, float rSeries) {
    if (adc <= 1.0f || adc >= adcMax - 1.0f) return -1.0f;
    return rSeries * (adc / (adcMax - adc));
}

inline float ntc_resistance_to_tempC(float r, float rNominal, float beta, float tNominal) {
    if (r <= 0.0f) return -999.0f;
    float s = logf(r / rNominal) / beta + 1.0f / (tNominal + 273.15f);
    return (1.0f / s) - 273.15f;
}
