#pragma once
#include <math.h>

// Pure Steinhart-Hart conversion — no Arduino/analogRead dependency, so it
// can be exercised by native unit tests without hardware.
// Circuit: pullupOhms → ADC node → NTC → GND.
inline float ntcAdcToCelsius(float adcAvg, float pullupOhms, int adcMax,
                              float rNominal, float betaK) {
  if (adcAvg <= 1.0f || adcAvg >= adcMax - 1.0f) return -999.0f;
  float R = pullupOhms * (adcAvg / (adcMax - adcAvg));
  float s = log(R / rNominal) / betaK + 1.0f / (25.0f + 273.15f);
  return (1.0f / s) - 273.15f;
}

// Exponential-moving-average smoothing for the temperature signal. Call
// once per sample:
//   filtered = emaFilter(filtered, rawReading, alpha);
// A bad reading (<= -500 sentinel from ntcAdcToCelsius) is passed straight
// through so downstream validity checks still trip. The filter also
// re-seeds (returns raw) when the previous value is a sentinel, so it
// recovers cleanly from a dropout instead of crawling back up from -999.
inline float emaFilter(float prevFiltered, float raw, float alpha) {
  if (raw <= -500.0f) return raw;
  if (prevFiltered <= -500.0f) return raw;
  return prevFiltered + alpha * (raw - prevFiltered);
}
