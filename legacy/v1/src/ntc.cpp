#include <Arduino.h>
#include "ntc.h"
#include "config.h"
#include "ntc_math.h"

// Returns temperature in °C or NAN if ADC is out of range.
// Averages NTC_SAMPLES readings with 150 µs spacing to reject noise.
float readNTC(int pin, float rNominal, float beta) {
    uint32_t sum = 0;
    for (int i = 0; i < NTC_SAMPLES; i++) {
        sum += (uint32_t)analogRead(pin);
        delayMicroseconds(150);
    }
    float adc = (float)sum / NTC_SAMPLES;
    float r = ntc_adc_to_resistance(adc, NTC_ADC_MAX, NTC_R_SERIES);
    if (r < 0.0f) return NAN;
    float t = ntc_resistance_to_tempC(r, rNominal, beta, NTC_T_NOMINAL);
    if (t < NTC_TEMP_MIN || t > NTC_TEMP_MAX) return NAN;   // floating pin or wrong NTC type
    return t;
}
