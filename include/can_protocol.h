#pragma once
#include <stdint.h>

// ============================================================
// CAN PROTOCOL (v2) — pure definitions, no Arduino dependency, so the
// native unit tests and the host tools can share the exact same numbers.
// Keep in sync with COMMANDS.md and beluga_machine/peltier/.
// ============================================================

// ---- Versions (CMD_READ_VERSION) -----------------------------------
// CAN_PROTOCOL_VERSION changes whenever the bus format changes in a way an
// older host client would misread. v1 = everything on one ID (cfg.canId);
// v2 = separate ACK / RESPONSE IDs, events, status, version.
// 2.2.0 = same frame format (protocol 2), IDs moved to the Beluga 0x6Ax block.
constexpr uint8_t FW_VERSION_MAJOR     = 2;
constexpr uint8_t FW_VERSION_MINOR     = 3;
constexpr uint8_t FW_VERSION_PATCH     = 0;
constexpr uint8_t CAN_PROTOCOL_VERSION = 2;

// ---- Arbitration IDs (Beluga production block) -----------------------
// Same pattern as the Beluga miscellaneous board (request 0x6A5, reply
// 0x6B5). Each unit owns three 11-bit IDs, every ID has ONE transmitter:
//   request   cfg.canId           host  -> board   (0x6A1 / 0x6A2)
//   ACK       cfg.canId + 0x10    board -> host    (0x6B1 / 0x6B2)
//   response  cfg.canId + 0x20    board -> host    (0x6C1 / 0x6C2)
//             PROCESSED replies, TARGET_REACHED events, heartbeat
// Unit IDs are limited to 0x6A1-0x6A4: that keeps clear of the
// miscellaneous board (0x6A5 / 0x6B5) and the heater (0x6A7), and no unit's
// request ID can land on another unit's ACK/response ID.
//
// 0x6A0 is the fixed discovery ID: every unit always listens on it (config
// commands only) and answers it on 0x6B0 (ACK) / 0x6C0 (response).
constexpr uint32_t CAN_ID_BROADCAST = 0x6A0;
constexpr uint32_t CAN_UNIT_ID_MIN  = 0x6A1;
constexpr uint32_t CAN_UNIT_ID_MAX  = 0x6A4;
constexpr uint32_t CAN_ACK_OFFSET   = 0x10;
constexpr uint32_t CAN_RSP_OFFSET   = 0x20;

constexpr uint32_t canAckId(uint32_t requestId) { return requestId + CAN_ACK_OFFSET; }
constexpr uint32_t canRspId(uint32_t requestId) { return requestId + CAN_RSP_OFFSET; }
constexpr bool     canUnitIdValid(uint32_t id)  { return id >= CAN_UNIT_ID_MIN && id <= CAN_UNIT_ID_MAX; }

// Boards flashed with 2.1.0 saved 0x701-0x70F. Map those onto the new block
// (0x701 -> 0x6A1, 0x702 -> 0x6A2, ...) so two boards don't both fall back
// to the default ID. Returns 0 when there is no mapping.
constexpr uint32_t LEGACY_UNIT_ID_MIN = 0x701;
constexpr uint32_t canMigrateLegacyId(uint32_t id) {
  return (id >= LEGACY_UNIT_ID_MIN && id <= LEGACY_UNIT_ID_MIN + (CAN_UNIT_ID_MAX - CAN_UNIT_ID_MIN))
           ? CAN_UNIT_ID_MIN + (id - LEGACY_UNIT_ID_MIN) : 0;
}

// ---- Frame layout (all frames 8 bytes) ---------------------------------
//   data[0..1] cmd, little-endian
//   data[2]    msgType (MSG_*)
//   data[3..6] command-specific (see each command); 0 when unused
//   data[7]    param / result
// runId, wherever it appears, is always data[5].
constexpr uint8_t MSG_REQUEST   = 0x00;   // host -> board
constexpr uint8_t MSG_ACK       = 0x01;   // board -> host, on the ACK ID
constexpr uint8_t MSG_PROCESSED = 0x02;   // board -> host, on the response ID
constexpr uint8_t MSG_HEARTBEAT = 0x03;   // board -> host, on the response ID
constexpr uint8_t MSG_EVENT     = 0x04;   // board -> host, on the response ID, unsolicited

// ---- Result codes in data[7] -------------------------------------------
constexpr uint8_t RESULT_ERROR   = 0xEE;  // unknown command or rejected value/state
constexpr uint8_t RESULT_INVALID = 0xFF;  // temperature reading not valid

// ---- Commands (host -> board) --------------------------------------------
constexpr uint16_t CMD_HOT_SIDE         = 0x0200;  // data[7] = target degC
constexpr uint16_t CMD_COOL_SIDE        = 0x0201;  // data[7] = target degC
constexpr uint16_t CMD_SET_TEMPERATURE  = 0x01FE;  // data[7] = new target degC (running only)
constexpr uint16_t CMD_FAN_ON           = 0x01FD;
constexpr uint16_t CMD_FAN_OFF          = 0x01FC;
constexpr uint16_t CMD_PELTIER_OFF      = 0x01FB;
constexpr uint16_t CMD_READ_TEMPERATURE = 0x01FA;
constexpr uint16_t CMD_READ_BOARD_TEMP  = 0x01F9;
constexpr uint16_t CMD_SET_CAN_ID       = 0x01F8;  // data[3..4] = new ID LE (0x6A1-0x6A4)
constexpr uint16_t CMD_SET_POLARITY     = 0x01F7;  // data[7] = 0 normal / nonzero inverted (IDLE only)
constexpr uint16_t CMD_SET_HOLD_MODE    = 0x01F6;  // data[7] = 0 bang-bang / nonzero PID
constexpr uint16_t CMD_SET_HEARTBEAT    = 0x01F5;  // data[7] = 0 off / nonzero on
constexpr uint16_t CMD_READ_VERSION     = 0x01F4;  // reply: [3]=major [4]=minor [5]=patch [7]=protocol
constexpr uint16_t CMD_READ_STATUS      = 0x01F3;  // reply: status block (below)
constexpr uint16_t CMD_SET_REACHED_BAND = 0x01F2;  // data[7] = band in 0.1 degC (1-100)

// ---- Events (board -> host, MSG_EVENT, response ID) -----------------------
// TARGET_REACHED: sent once per run when the Peltier temperature has stayed
// inside the reached band for REACHED_DWELL_MS.
//   [3] = target degC   [4] = status flags   [5] = runId   [7] = temp degC
constexpr uint16_t EVT_TARGET_REACHED   = 0x0300;

// ---- Status block (READ_STATUS reply, and the heartbeat payload) ----------
//   [3] = FSM state (STATE_CODE_*)   [4] = status flags   [5] = runId
//   [6] = target degC (0xFF while not running)   [7] = Peltier temp degC (0xFF invalid)
constexpr uint8_t STATE_CODE_IDLE      = 0;
constexpr uint8_t STATE_CODE_RAMPING   = 1;
constexpr uint8_t STATE_CODE_PID_HOLD  = 2;
constexpr uint8_t STATE_CODE_BANG_HOLD = 3;
constexpr uint8_t STATE_CODE_AUTOTUNE  = 4;
constexpr uint8_t STATE_CODE_MANUAL    = 5;

constexpr uint8_t STATUS_FLAG_REACHED    = 0x01;  // target reached in this run (latched)
constexpr uint8_t STATUS_FLAG_IN_BAND    = 0x02;  // temperature inside the reached band right now
constexpr uint8_t STATUS_FLAG_HEAT       = 0x04;  // mode HEAT (clear = COOL)
constexpr uint8_t STATUS_FLAG_FAN_ON     = 0x08;
constexpr uint8_t STATUS_FLAG_FAN_MANUAL = 0x10;
constexpr uint8_t STATUS_FLAG_FAN_COOLDOWN = 0x20;  // fw 2.3.0+: idle, fans running on to clear hot-side heat

// ---- Run target limits ------------------------------------------------------
// The CAN byte is unsigned, so CAN targets are 0..RUN_TARGET_MAX_C. Serial
// may also go below 0 down to RUN_TARGET_MIN_C.
constexpr float RUN_TARGET_MIN_C = -10.0f;
constexpr float RUN_TARGET_MAX_C = 100.0f;
