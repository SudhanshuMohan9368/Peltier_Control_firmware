#pragma once

// "Target reached" detection — pure logic, no Arduino dependency, so it is
// covered by the native unit tests (pio test -e native).
//
// A run counts as having reached its target once the (filtered) Peltier
// temperature has stayed inside the reached band for a full dwell time:
//   COOL: temp <= target + band
//   HEAT: temp >= target - band
// The dwell stops one noisy sample from triggering it. The result latches:
// it fires exactly once per run, and stays reached even if the temperature
// later leaves the band (an overshoot or a disturbance does not "un-reach").
// reset() starts a new run (new target, stop, new mode).

constexpr float         DEFAULT_REACHED_BAND_C = 2.0f;
constexpr float         REACHED_BAND_MIN_C     = 0.1f;
constexpr float         REACHED_BAND_MAX_C     = 10.0f;
constexpr unsigned long REACHED_DWELL_MS       = 2000;

inline bool inReachedBand(bool heatMode, float temp, float target, float band) {
  if (temp <= -500.0f) return false;          // invalid-reading sentinel
  return heatMode ? (temp >= target - band) : (temp <= target + band);
}

struct ReachedDetector {
  bool          latched  = false;   // reached in this run
  bool          timing   = false;   // currently inside the band, dwell running
  unsigned long enteredMs = 0;

  void reset() { latched = false; timing = false; enteredMs = 0; }

  // Call every loop. Returns true exactly once: on the update where the
  // dwell completes. Uses unsigned subtraction, so millis() wrap is safe.
  bool update(bool inBand, unsigned long nowMs, unsigned long dwellMs) {
    if (latched) return false;
    if (!inBand) { timing = false; return false; }
    if (!timing) { timing = true; enteredMs = nowMs; }
    if (nowMs - enteredMs >= dwellMs) { latched = true; timing = false; return true; }
    return false;
  }
};
