#pragma once

// Fan cool-down after a run, and an idle watch — pure logic, no Arduino
// dependency, so it is covered by the native unit tests (pio test -e native).
//
// Why: while cooling, the hot side / board reaches ~50-55 C. If the fans stop
// together with the Peltier, that stored heat flows back through the unpowered
// module and pushes the plate well above room temperature (measured on Beluga
// 2026-12-09: plates 8 C -> 34 C with fans off, vs 8 C -> 27 C with fans on).
//
// Behaviour (auto fan mode only; a manual fan command overrides it):
//   * Run start: the plate temperature is taken as the room reference,
//     clamped to FC_AMBIENT_MIN_C..FC_AMBIENT_MAX_C (a plate still warm from
//     a previous run counts as 26 C; an air-conditioned room as itself).
//   * During a run: fans on.
//   * Run stops: fans KEEP running (cool-down) until the heat is gone:
//       - plate <= ref + FC_PLATE_MARGIN_C and board <= ref + FC_BOARD_MARGIN_C, or
//       - board - plate <= FC_EQUAL_DELTA_C after FC_EQUAL_MIN_MS
//         (hot side has caught up with the plate, e.g. in a room warmer than 26 C), or
//       - FC_MAX_MS has passed (safety: never run forever).
//   * Idle, fans off: if the plate climbs above ref + FC_WAKE_RISE_C while the
//     board is hotter than the plate by FC_WAKE_BOARD_DELTA_C (heat flowing
//     back from the hot side), the cool-down starts again.
//   * Invalid readings (<= -500 C sentinel): only the time limit ends a
//     cool-down, and the idle watch does nothing.

constexpr float         FC_AMBIENT_MAX_C      = 26.0f;
constexpr float         FC_AMBIENT_MIN_C      = 18.0f;
constexpr float         FC_PLATE_MARGIN_C     = 1.0f;
constexpr float         FC_BOARD_MARGIN_C     = 4.0f;
constexpr float         FC_EQUAL_DELTA_C      = 2.5f;
constexpr unsigned long FC_EQUAL_MIN_MS       = 120000UL;    // 2 min
constexpr unsigned long FC_MAX_MS             = 1800000UL;   // 30 min
constexpr float         FC_WAKE_RISE_C        = 2.0f;
constexpr float         FC_WAKE_BOARD_DELTA_C = 3.0f;

enum class FanCooldownEvent { None, Started, Ended, Woke };

struct FanCooldown {
  float         ambientRef = FC_AMBIENT_MAX_C;   // room reference, degC
  bool          active     = false;              // cool-down running (fans on while idle)
  bool          wasRunning = false;
  unsigned long startMs    = 0;
  FanCooldownEvent lastEvent = FanCooldownEvent::None;   // what the last update() did

  static bool valid(float t) { return t > -500.0f; }

  // Call every loop. running = FSM not IDLE. Returns true if the fans should
  // be on (in auto mode).
  bool update(bool running, float plate, float board, unsigned long now) {
    lastEvent = FanCooldownEvent::None;

    if (running) {
      if (!wasRunning) {                       // run just started: capture room reference
        if (valid(plate)) {
          ambientRef = plate < FC_AMBIENT_MIN_C ? FC_AMBIENT_MIN_C
                     : plate > FC_AMBIENT_MAX_C ? FC_AMBIENT_MAX_C : plate;
        } else {
          ambientRef = FC_AMBIENT_MAX_C;
        }
      }
      wasRunning = true;
      active     = false;
      return true;
    }

    if (wasRunning) {                          // run just stopped: keep the fans on
      wasRunning = false;
      active     = true;
      startMs    = now;
      lastEvent  = FanCooldownEvent::Started;
      return true;
    }

    const bool readingsOk = valid(plate) && valid(board);

    if (active) {
      const unsigned long elapsed = now - startMs;   // wrap-safe
      bool done = elapsed >= FC_MAX_MS;
      if (readingsOk) {
        if (plate <= ambientRef + FC_PLATE_MARGIN_C && board <= ambientRef + FC_BOARD_MARGIN_C) done = true;
        if (elapsed >= FC_EQUAL_MIN_MS && board - plate <= FC_EQUAL_DELTA_C) done = true;
      }
      if (done) {
        active    = false;
        lastEvent = FanCooldownEvent::Ended;
      }
      return active;
    }

    // Idle watch: plate warming above room because the hot side is still hot.
    if (readingsOk && plate > ambientRef + FC_WAKE_RISE_C && board > plate + FC_WAKE_BOARD_DELTA_C) {
      active    = true;
      startMs   = now;
      lastEvent = FanCooldownEvent::Woke;
      return true;
    }
    return false;
  }
};
