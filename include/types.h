#pragma once
#include <cstdint>

enum State { IDLE, RAMPING, PID_HOLD, BANG_HOLD, AUTOTUNE, MANUAL };
enum Mode  { COOL = 0, HEAT = 1 };

struct Config {
  uint32_t magic;              // used to detect "never configured" / stale-layout flash
  uint32_t canId;               // 11-bit standard CAN ID (0x001-0x7FF)
  bool     polarityInverted;    // false = original wiring, true = swapped

  // PID gains — either hand-set or written by the relay-feedback autotune.
  float kp;
  float ki;
  float kd;

  // Bang-bang hold band. Adapted at runtime toward the plant's measured
  // thermal lag when adaptiveTuningEnabled (see adaptive.h).
  float hysteresisBand;
  bool  adaptiveTuningEnabled;

  // Which hold strategy runs once ramp reaches target: true = bang-bang
  // (default, always-on), false = PID (uses kp/ki/kd above).
  bool  useBangBangHold;
};

// Pure, no-Arduino-dependency helpers — shared by serial "status", the
// periodic loop print, and CAN debug output so the three don't drift.
inline const char* stateName(State s) {
  switch (s) {
    case IDLE:      return "IDLE";
    case RAMPING:   return "RAMP";
    case BANG_HOLD: return "BANG";
    case PID_HOLD:  return "PID";
    case AUTOTUNE:  return "AUTO";
    case MANUAL:    return "MAN";
  }
  return "?";
}

// A closed-loop run toward a target (what cool/heat start). AUTOTUNE and
// MANUAL drive the bridge too, but have no "reached" target.
inline bool isRunState(State s) {
  return s == RAMPING || s == PID_HOLD || s == BANG_HOLD;
}

inline const char* modeName(Mode m) {
  return m == COOL ? "COOL" : "HEAT";
}
