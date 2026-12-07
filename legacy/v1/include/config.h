#pragma once

// ─── POLARITY ────────────────────────────────────────────────────────────────
// 0 = default wiring.  1 = Peltier wired backwards (heats when it should cool).
// Swaps bridge drive direction in firmware; no hardware change needed.
#define POLARITY_INVERTED  0

// ─── PIN MAP ─────────────────────────────────────────────────────────────────
#define Q1_INH        12
#define Q1_IN         13
#define Q2_INH        10
#define Q2_IN         11
#define FAN_PIN       17
#define LED_RED       24
#define LED_BLUE      25
#define TEMP_PELTIER  A0   // GPIO26
#define TEMP_BOARD    A1   // GPIO27
#define TEMP_AMBIENT  A2   // GPIO28
#define CAN_TX_PIN     2
#define CAN_RX_PIN     3
#define CAN_STBY_PIN   4

// ─── NTC — pull-up 10.4kΩ to 3.3V ──────────────────────────────────────────
// Peltier sensor: 100kΩ B=3950  (different sensor type on cold-plate)
// Board / Ambient: 10kΩ  B=3950
#define NTC_R_SERIES          10400.0f   // measured pull-up resistor
#define NTC_R_NOMINAL_PELTIER 100000.0f  // 100kΩ NTC on peltier surface
#define NTC_R_NOMINAL_BOARD    10000.0f  // 10kΩ NTC on PCB
#define NTC_R_NOMINAL_AMBIENT  10000.0f  // 10kΩ NTC ambient
#define NTC_T_NOMINAL             25.0f
#define NTC_B_COEFF             3950.0f
#define NTC_ADC_MAX             4095.0f
#define NTC_SAMPLES               32

// ─── TEMPERATURE FAULT LIMITS ────────────────────────────────────────────────
#define TEMP_PELTIER_MAX   85.0f
#define TEMP_BOARD_MAX     70.0f

// ─── NTC SANITY RANGE ────────────────────────────────────────────────────────
// Readings outside this window → NAN (sensor disconnected, floating pin, or wrong type).
// -66°C on a floating pin is a known symptom (ADC near rail but not fully clipped).
#define NTC_TEMP_MIN  -40.0f
#define NTC_TEMP_MAX  130.0f

// ─── SETPOINT LIMITS ─────────────────────────────────────────────────────────
// Reject any target outside this range from serial or CAN.
#define TEMP_TARGET_MIN  -30.0f
#define TEMP_TARGET_MAX   80.0f

// ─── PWM SOFT-START RAMP (prevents inrush current) ───────────────────────────
// Slow ramp critical: Peltier is a low-resistance load (~1-3 Ω).
// Fast steps cause supply voltage droop that brownouts the MCU.
// 10-unit steps at 800 ms each → ~16 s full ramp, smooth dI/dt.
#define RAMP_STEP_MS       800
#define PWM_FREQ_HZ      10000   // 10 kHz

// ─── DIRECTION SWITCH DEAD-TIME ──────────────────────────────────────────────
#define DIR_SWITCH_DELAY_MS   50

// ─── TWO-ZONE CONTROL ────────────────────────────────────────────────────────
#define BLAST_ABOVE       2.0f
#define DEADBAND_DEFAULT  0.5f
#define PWM_BLAST          230
#define PWM_MIN             40
#define PWM_MAX            230
#define PID_INTERVAL_MS    500

// ─── PID DEFAULTS ────────────────────────────────────────────────────────────
#define KP_DEFAULT       8.0f
#define KI_DEFAULT       0.5f
#define KD_DEFAULT       2.0f
#define INTEGRAL_LIMIT  80.0f
// Max PWM change per PID tick (500 ms). Prevents large current transients when
// switching zones (blast→PID, PID→deadband). Reference code uses 10.
#define PID_DELTA_MAX   10

// ─── AUTOTUNE ────────────────────────────────────────────────────────────────
#define AUTOTUNE_RELAY_PWM    230
#define AUTOTUNE_NOISE_BAND   0.8f
#define AUTOTUNE_MIN_CYCLES     4
#define AUTOTUNE_TIMEOUT_MS 600000UL

// ─── WATCHDOG + CAN HEALTH ───────────────────────────────────────────────────
// Watchdog resets the board if loop() stalls (hardware hang, infinite loop, etc.)
// CAN TX fail limit: if the board's own heartbeat can't get an ACK N times in a
// row, the bus is physically dead → go idle for safety.  Host going quiet is NOT
// detected here — we detect cable pull / bus loss via TX-ACK failure.
#define WATCHDOG_MS         8000   // 8 s stall → hardware reset
#define CAN_BUS_FAIL_LIMIT     5   // 5 consecutive heartbeat TX failures → idle

// ─── CAN ─────────────────────────────────────────────────────────────────────
// CAN ID defaults to 0x700 and can be changed via serial 'canid' or CMD_SET_CANID.
#define CAN_ID_DEFAULT    0x700UL

// ─── CAN COMMAND CODES ───────────────────────────────────────────────────────
#define CMD_SET_TARGET      0x0100   // PARAM = target °C cast as int8
#define CMD_SET_MODE        0x0101   // PARAM: 0=STOP  1=COOL  2=HEAT
#define CMD_FAN             0x0102   // PARAM: 0=OFF  1=ON  2=AUTO
#define CMD_SET_PID         0x0103   // (future: multi-byte PID upload)
#define CMD_SET_CANID       0x0104   // PARAM: 0=0x700  1=0x701
#define CMD_READ_STATE      0x0215   // Request STATUS frame
#define CMD_AUTOTUNE_START  0x01F4
#define CMD_AUTOTUNE_STATUS 0x01F3

// ─── CAN MESSAGE TYPES (Byte 2) ──────────────────────────────────────────────
#define MSG_COMMAND    0x00
#define MSG_ACK        0x01
#define MSG_PROCESSED  0x02
#define MSG_HEARTBEAT  0x03
#define MSG_STATUS     0x04

// ─── EEPROM LAYOUT ───────────────────────────────────────────────────────────
#define EEPROM_MAGIC_ADDR    0   // uint8:  0xAB = valid
#define EEPROM_KP_ADDR       1   // float   4 bytes
#define EEPROM_KI_ADDR       5   // float   4 bytes
#define EEPROM_KD_ADDR       9   // float   4 bytes
#define EEPROM_TARGET_ADDR  13   // float   4 bytes
#define EEPROM_MODE_ADDR    17   // uint8
#define EEPROM_CANID_ADDR   18   // uint8:  0=0x700  1=0x701
#define EEPROM_SIZE         19
#define EEPROM_MAGIC        0xAB
