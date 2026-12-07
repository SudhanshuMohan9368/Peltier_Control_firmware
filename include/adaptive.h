#pragma once

// Pure logic for adaptive hysteresis-band tuning — no Arduino dependency,
// native-testable. See config.h ADAPTIVE HYSTERESIS TUNING block for the
// reasoning; this function is just the clamp-and-step math.
//
// overshoot > overshootHigh -> band was too tight for the plant's actual
//   thermal lag -> widen it.
// overshoot < overshootLow  -> plant has headroom -> narrow it for
//   tighter control.
// otherwise (the dead zone between the two thresholds) -> leave it alone.
inline float adaptHysteresisBand(float currentBand, float overshoot,
                                  float step, float bandMin, float bandMax,
                                  float overshootHigh, float overshootLow) {
  float band = currentBand;

  if (overshoot > overshootHigh) {
    band += step;
  } else if (overshoot < overshootLow) {
    band -= step;
  }

  if (band < bandMin) band = bandMin;
  if (band > bandMax) band = bandMax;

  return band;
}
