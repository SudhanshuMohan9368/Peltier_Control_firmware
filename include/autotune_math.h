#pragma once

// Pure Ziegler-Nichols closed-loop (relay/ultimate-gain) tuning — no
// Arduino dependency, so it's exercised by native unit tests without
// hardware. The caller (control.cpp) applies the thermal-system boost
// multiplier (config.h THERMAL_BOOST_KP/KI) on top of these raw gains.

struct PIDGains {
  float kp;
  float ki;
  float kd;
};

// relayAmplitude:   half-amplitude of the relay's output swing (for a
//                   0..PWM_MAX_VAL bang-bang relay, that's PWM_MAX_VAL/2).
// processAmplitude: half peak-to-peak amplitude of the measured process
//                   variable (temperature) once oscillation has settled
//                   into a limit cycle.
// periodSeconds:    average oscillation period.
// Returns {0,0,0} if processAmplitude/period are too small to trust —
// e.g. no real oscillation measured (stuck sensor, dead bridge).
inline PIDGains znFromRelay(float relayAmplitude, float processAmplitude,
                             float periodSeconds) {
  constexpr float kPi = 3.14159265358979323846f;

  if (processAmplitude <= 0.01f || periodSeconds <= 0.0f) {
    return PIDGains{0.0f, 0.0f, 0.0f};
  }

  float ku = 4.0f * relayAmplitude / (kPi * processAmplitude);
  float kp = 0.6f * ku;
  float ti = periodSeconds / 2.0f;
  float td = periodSeconds / 8.0f;
  float ki = kp / ti;
  float kd = kp * td;

  return PIDGains{kp, ki, kd};
}
