#pragma once
#include <Arduino.h>

// ============================================================
// PINS
// ============================================================
#define Q1_INH        12
#define Q1_IN         13
#define Q2_INH        10
#define Q2_IN         11
#define FAN1_PIN      16   // board rev 3: two fan MOSFET drivers (AO3400, low-side)
#define FAN2_PIN      17
// Fan soft-start (see fans.h): each fan ramps 0->full over FAN_RAMP_MS, FAN2
// starting FAN_GAP_MS after FAN1 reaches full. The Peltier waits for this.
constexpr int           FAN_COUNT   = 2;
constexpr unsigned long FAN_RAMP_MS = 1500;
constexpr unsigned long FAN_GAP_MS  = 500;
#define LED_BLUE      25
#define LED_RED       24
#define TEMP_PELTIER  A0
#define TEMP_BOARD    A1
#define CAN_STBY_PIN   4

// ============================================================
// NTC
// Circuit: 3.3V → 10.4kΩ pullup → ADC → NTC → GND
// ============================================================
constexpr float NTC_PULLUP        = 10400.0f;
constexpr int   ADC_MAX           = 4095;
constexpr float PELTIER_R_NOMINAL = 100000.0f;
constexpr float PELTIER_BETA      = 3950.0f;
// Board NTC (rev 3): TDK NTCG164LH104HT1, 100k @ 25C. B25/50 = 4485K
// (B25/85 = 4550K per distributor listings) - same R at 25C either way.
constexpr float BOARD_R_NOMINAL   = 100000.0f;
constexpr float BOARD_BETA        = 4485.0f;

// ============================================================
// TEMPERATURE SIGNAL FILTER
// ------------------------------------------------------------
// The raw NTC reading carries ~0.3-0.5 C of sample-to-sample noise. That
// was enough to false-trigger the bang-bang turn-off (target crossing with
// no margin) and to make the relay autotune "measure" a sub-second limit
// cycle that was really just the loop rate. Every consumer of tempPeltier/
// tempBoard now sees an exponential-moving-average-smoothed value instead:
//   filtered += TEMP_FILTER_ALPHA * (raw - filtered)
// See emaFilter() in ntc_math.h, applied once per loop() iteration.
// Smaller alpha = heavier smoothing + more lag. The plant time constant is
// tens of seconds, so the sub-second lag this adds is negligible.
// ============================================================
constexpr float TEMP_FILTER_ALPHA = 0.1f;

// ============================================================
// PWM / RAMP
// ============================================================
constexpr int PWM_START     = 40;
constexpr int PWM_MAX_VAL   = 250;
constexpr int PWM_RAMP_STEP = 20;
constexpr int PWM_RAMP_MS   = 1000;

// ============================================================
// CONTROL MODE
// ------------------------------------------------------------
// true  -> simple ON/OFF (hysteresis / bang-bang) hold once at
//          full PWM. No PID math involved in the hold phase.
// false -> PID hold behavior, using cfg.kp/ki/kd (hand-set or
//          written by the relay-feedback autotune).
// Runtime-selectable (cfg.useBangBangHold, serial hold_pid/hold_bangbang or
// CAN CMD_SET_HOLD_MODE) — these are only the power-on defaults for a
// blank/never-configured flash sector. Default is PID: bang-bang always
// oscillates by +/- band around the setpoint; the PID hold loop (now with
// anti-windup + a filtered signal) actually settles on target.
// ============================================================
constexpr bool  DEFAULT_USE_BANG_BANG_HOLD = false;
constexpr float DEFAULT_HYSTERESIS_BAND    = 1.0f;

// Only used when cfg.useBangBangHold = false: PWM holds at max until
// temp is within this many degrees of target before PID engages.
constexpr float PID_ENGAGE_OFFSET = 1.5f;

// ============================================================
// PID — default gains (Kp=30, Ki=1.0, Kd=0), overridable at runtime via
// cfg.kp/ki/kd (hand-set with the `kp`/`ki`/`kd` serial commands, reset
// with `pid_default`, or written by the relay-feedback autotune below).
// The constants below are loop shape, not gain, and are not touched by
// autotune.
// ============================================================
constexpr float DEFAULT_KP = 30.0f;
constexpr float DEFAULT_KI =  1.0f;
constexpr float DEFAULT_KD =  0.0f;

// The integral term supplies the *steady* PWM a fixed thermal load needs at
// zero error. For this plant that can be most of the 0..250 span, so the
// integrator is bounded by its PWM contribution (Ki * integral), NOT by a
// raw unitless cap — a small Ki with a small raw cap can't close a large
// offset, which is what left the plate stuck ~8 C above target at half
// power. PID_I_TERM_LIMIT is that contribution ceiling in PWM counts;
// computePID() derives the raw integral clamp as PID_I_TERM_LIMIT / Ki.
// Conditional integration in computePID() (stop integrating while the
// output is railed) is the primary anti-windup; this is the envelope.
constexpr float PID_I_TERM_LIMIT = 250.0f;
// Max PWM change per PID_INTERVAL. Rate-limits thermal/electrical shock
// and derivative kick; loose enough not to dominate the response.
constexpr int   PID_DELTA_MAX = 25;
constexpr int   PID_INTERVAL  = 500;
// Upper clamp on the PID timestep (seconds). A slow loop iteration (a CAN
// or serial burst) must not dump a huge error*dt lump into the integrator.
constexpr float PID_DT_MAX    = 1.0f;
// Derivative-term low-pass (EMA) coefficient. The derivative amplifies
// sensor noise; this smooths it. Smaller = more smoothing.
constexpr float PID_D_LPF_ALPHA = 0.3f;

// ============================================================
// PID AUTOTUNE — relay-feedback (Astrom-Hagglund) method.
// ------------------------------------------------------------
// Drives a 0/PWM_MAX_VAL relay around the target temperature, measures
// the resulting limit-cycle oscillation's period and amplitude, then
// derives PID gains via classic Ziegler-Nichols closed-loop tuning
// (see include/autotune_math.h).
//
// THERMAL_BOOST_KP/KI: raw ZN gains under-tune systems with a long
// thermal time constant/dead time (a TEC + heatsink is exactly that) —
// this multiplier is the same empirical correction the v1 firmware
// found necessary on real hardware (Kp x8, Ki x4). Kd is left unboosted.
// ============================================================
constexpr int          AUTOTUNE_MIN_CYCLES    = 6;     // settled cycles required before accepting a result
constexpr unsigned long AUTOTUNE_TIMEOUT_MS   = 8UL * 60UL * 1000UL;
// Relay switching deadband. MUST sit above the filtered sensor noise
// floor, otherwise the relay chatters on noise and the run "measures" a
// limit cycle that is really just the loop rate — this produced
// Kp~1900 / Ki~15000 on real hardware.
constexpr float        AUTOTUNE_NOISE_BAND    = 0.5f;
constexpr float        AUTOTUNE_MIN_AMPLITUDE = 0.3f;  // below this, treat as "not really oscillating"
// A TEC + heatsink limit cycle is never faster than several seconds. A
// measured period shorter than this is noise, not thermal dynamics:
// updateAutotune() discards it and restarts; finalizeAutotune() rejects
// the run outright.
constexpr float        AUTOTUNE_MIN_PERIOD_S  = 5.0f;
// Physical-plausibility backstop on the final (post-boost) gains. NOT a
// tuning target — a valid tune lands well under these. Tripping one means
// the measurement was garbage and nothing is applied.
constexpr float        AUTOTUNE_MAX_KP        = 1000.0f;
constexpr float        AUTOTUNE_MAX_KI        = 200.0f;
constexpr float        THERMAL_BOOST_KP       = 8.0f;
constexpr float        THERMAL_BOOST_KI       = 4.0f;

// ============================================================
// ADAPTIVE HYSTERESIS TUNING (self-tuning bang-bang band)
// ------------------------------------------------------------
// Only active while cfg.useBangBangHold is set (PID hold is the default).
// When bang-bang IS in use, this is the runtime "smart" part: after
// each ON-phase, if the plant overshot the trigger point by more than
// ADAPT_OVERSHOOT_HIGH degrees before reversing (real thermal lag), widen
// the band a little; if overshoot was negligible (< ADAPT_OVERSHOOT_LOW),
// narrow it. Small step + a dead zone between the two thresholds means it
// takes several cycles to converge, so one noisy reading can't swing it.
// See include/adaptive.h for the pure logic and cfg.adaptiveTuningEnabled
// to toggle it at runtime.
// ============================================================
constexpr bool  DEFAULT_ADAPTIVE_TUNING_ENABLED = true;
constexpr float ADAPT_STEP           = 0.1f;
constexpr float ADAPT_BAND_MIN       = 0.3f;
constexpr float ADAPT_BAND_MAX       = 3.0f;
constexpr float ADAPT_OVERSHOOT_HIGH = 0.3f;
constexpr float ADAPT_OVERSHOOT_LOW  = 0.05f;

// ============================================================
// CAN
// ============================================================
constexpr uint8_t  CAN_PIO_NUM = 0;
constexpr uint8_t  CAN_TX_PIN  = 2;
constexpr uint8_t  CAN_RX_PIN  = 3;
constexpr uint32_t CAN_BITRATE = 500000UL;
constexpr uint32_t CAN_SYSCLK  = F_CPU;

constexpr unsigned long CAN_TX_GAP = 20;

// Fixed discovery/broadcast CAN ID — every unit always listens on this ID
// in addition to its own cfg.canId, regardless of how cfg.canId is set.
// Solves the chicken-and-egg problem of reconfiguring a deployed unit's
// CAN ID without already knowing it. ONLY config commands (CMD_SET_CAN_ID /
// CMD_SET_POLARITY) are honored when addressed to this ID — everything else
// is ignored here so a discovery frame can't accidentally trigger a
// COOL/HEAT run on every unit sharing the bus.
constexpr uint32_t CAN_ID_BROADCAST = 0x700;

// CAN payload command IDs
constexpr uint16_t CMD_COOL_SIDE        = 0x0201;
constexpr uint16_t CMD_HOT_SIDE         = 0x0200;
constexpr uint16_t CMD_SET_TEMPERATURE  = 0x01FE;
constexpr uint16_t CMD_FAN_ON           = 0x01FD;
constexpr uint16_t CMD_FAN_OFF          = 0x01FC;
constexpr uint16_t CMD_PELTIER_OFF      = 0x01FB;
constexpr uint16_t CMD_READ_TEMPERATURE = 0x01FA;
constexpr uint16_t CMD_READ_BOARD_TEMP  = 0x01F9;
// Config commands, usable via cfg.canId or CAN_ID_BROADCAST.
// CMD_SET_CAN_ID payload: data[3..4] = new ID, little-endian (11-bit, 0x001-0x7FF)
// CMD_SET_POLARITY payload: data[7] (param) = 0 normal / nonzero inverted
constexpr uint16_t CMD_SET_CAN_ID       = 0x01F8;
constexpr uint16_t CMD_SET_POLARITY     = 0x01F7;
// CMD_SET_HOLD_MODE payload: data[7] (param) = 0 bang-bang / nonzero PID.
// Mirrors serial hold_bangbang/hold_pid — sets cfg.useBangBangHold only,
// takes effect on the next run/heat. Honored on cfg.canId only (NOT the
// broadcast ID). PROCESSED param echoes the resulting mode (0/1).
constexpr uint16_t CMD_SET_HOLD_MODE    = 0x01F6;

constexpr uint8_t MSG_REQUEST   = 0x00;
constexpr uint8_t MSG_ACK       = 0x01;
constexpr uint8_t MSG_PROCESSED = 0x02;
constexpr uint8_t MSG_HEARTBEAT = 0x03;

// ============================================================
// PERSISTENT CONFIG (flash-emulated EEPROM)
// ------------------------------------------------------------
// CONFIG_MAGIC bumped 0xC0FFEE02 -> 0xC0FFEE03 because the Config struct
// grew (PID gains, hysteresis band, adaptive/hold-mode flags). This is
// required, not cosmetic: without it, EEPROM.get() would read a
// magic-matching-but-undersized old struct, leaving the new fields
// (kp/ki/kd/hysteresisBand/...) populated with whatever garbage/blank-flash
// bytes happened to follow — silently applying nonsense PID gains. Bumping
// forces loadConfig() to detect the mismatch and rewrite clean defaults.
//
// 0xC0FFEE03 -> 0xC0FFEE04: struct layout is UNCHANGED, but a bad autotune
// had persisted Kp~1900 / Ki~15000 to real hardware and the loop-stability
// rework also changed the default hold mode (bang-bang -> PID) and default
// gains (20/0.4 -> 30/1.0). Bumping wipes any stale saved config to the new
// sane defaults on the first boot after flashing, so the fix can't be
// silently defeated by leftover flash contents. Re-`save` to keep a
// deliberate CAN ID / polarity after updating.
// ============================================================
constexpr uint32_t CONFIG_MAGIC   = 0xC0FFEE04;
constexpr uint32_t DEFAULT_CAN_ID = 0x701;
constexpr int      EEPROM_SIZE    = 64;   // bytes reserved in flash
