# peltier_command_list.py
"""
CAN command codes and constants for the Peltier controller board
(RP2040 + 2x BTN8962 half-bridge, "Peltier Controller Firmware v2", CAN protocol v2).
Mirrors include/can_protocol.h in the firmware.

IDs (11-bit standard). Every ID has exactly one transmitter:

    request   unit ID          host  -> board   0x701 / 0x702 / ... (0x701-0x70F)
    ACK       unit ID + 0x10   board -> host    0x711 / 0x712 / ...
    response  unit ID + 0x20   board -> host    0x721 / 0x722 / ...
              PROCESSED replies, TARGET_REACHED events, heartbeat

0x700 is the discovery ID (config commands only); it is answered on 0x710 / 0x720.

Frame layout (8 bytes):

    byte 0-1  cmd      little-endian command code
    byte 2    msgType  0 REQUEST, 1 ACK, 2 PROCESSED, 3 HEARTBEAT, 4 EVENT
    byte 3-6  command-specific, 0 when unused (runId is always byte 5)
    byte 7    param / result
"""

CAN_PROTOCOL_VERSION = 2          # what this client speaks; checked by PeltierClient.check_version()

# ---- IDs --------------------------------------------------------------------
PELTIER_BROADCAST_ID = 0x700      # discovery: SET_CAN_ID / SET_POLARITY only. Never a unit ID
PELTIER_UNIT_ID_MIN = 0x701
PELTIER_UNIT_ID_MAX = 0x70F
PELTIER_ACK_OFFSET = 0x10
PELTIER_RSP_OFFSET = 0x20


def peltier_unit_id_valid(node_id: int) -> bool:
    return PELTIER_UNIT_ID_MIN <= node_id <= PELTIER_UNIT_ID_MAX


def peltier_ack_id(node_id: int) -> int:
    return node_id + PELTIER_ACK_OFFSET


def peltier_rsp_id(node_id: int) -> int:
    return node_id + PELTIER_RSP_OFFSET


class PeltierCommand:
    HOT_SIDE            = 0x0200   # param = target degC (0-100); PROCESSED: echo, byte 5 = runId
    COOL_SIDE           = 0x0201   # param = target degC (0-100); PROCESSED: echo, byte 5 = runId
    SET_TEMPERATURE     = 0x01FE   # param = new target degC, only while running (else 0xEE)
    FAN_ON              = 0x01FD
    FAN_OFF             = 0x01FC
    PELTIER_OFF         = 0x01FB   # stop the run, bridge off
    READ_TEMPERATURE    = 0x01FA   # PROCESSED param = Peltier temp, whole degC (0xFF = invalid)
    READ_BOARD_TEMP     = 0x01F9   # PROCESSED param = board temp,   whole degC (0xFF = invalid)
    SET_CAN_ID          = 0x01F8   # bytes 3-4 = new ID (0x701-0x70F). RAM only until serial 'save'
    SET_POLARITY        = 0x01F7   # param 0 normal / 1 inverted. Only while IDLE (else 0xEE)
    SET_HOLD_MODE       = 0x01F6   # param 0 bang-bang / 1 PID
    SET_HEARTBEAT       = 0x01F5   # param 0 off / 1 on (1 Hz status frame, off by default)
    READ_VERSION        = 0x01F4   # PROCESSED: byte 3/4/5 = fw major/minor/patch, param = protocol
    READ_STATUS         = 0x01F3   # PROCESSED: status block (see below)
    SET_REACHED_BAND    = 0x01F2   # param = band in 0.1 degC (1-100 = 0.1-10.0 C)


class PeltierEvent:
    # MSG_EVENT on the response ID, sent once per run when the temperature has
    # stayed in the reached band for 2 s:
    #   byte 3 = target degC, 4 = status flags, 5 = runId, 7 = temp degC
    TARGET_REACHED      = 0x0300


class PeltierMsgType:
    REQUEST     = 0x00
    ACK         = 0x01
    PROCESSED   = 0x02
    HEARTBEAT   = 0x03
    EVENT       = 0x04


class PeltierResult:
    INVALID_READING = 0xFF   # temperature not valid / no target
    ERROR           = 0xEE   # PROCESSED param for an unknown command, a rejected value or wrong state


# ---- Status block (READ_STATUS reply and heartbeat) ---------------------------
#   byte 3 = state, 4 = flags, 5 = runId, 6 = target degC (0xFF = none), 7 = temp degC (0xFF = invalid)
class PeltierState:
    IDLE      = 0
    RAMPING   = 1
    PID_HOLD  = 2
    BANG_HOLD = 3
    AUTOTUNE  = 4
    MANUAL    = 5


PELTIER_RUN_STATES = (PeltierState.RAMPING, PeltierState.PID_HOLD, PeltierState.BANG_HOLD)

peltier_state_label = {
    PeltierState.IDLE: "IDLE",
    PeltierState.RAMPING: "RAMP",
    PeltierState.PID_HOLD: "PID",
    PeltierState.BANG_HOLD: "BANG",
    PeltierState.AUTOTUNE: "AUTO",
    PeltierState.MANUAL: "MAN",
}


class PeltierStatusFlag:
    REACHED    = 0x01   # target reached in this run (latched)
    IN_BAND    = 0x02   # temperature inside the reached band right now
    HEAT       = 0x04   # mode HEAT (clear = COOL)
    FAN_ON     = 0x08
    FAN_MANUAL = 0x10


# Node IDs (CanNodeID.PELTIER_0 / PELTIER_1) and peltier_label live in
# beluga_machine_config.config, next to the other devices.

peltier_command_label = {
    PeltierCommand.HOT_SIDE: "HOT_SIDE",
    PeltierCommand.COOL_SIDE: "COOL_SIDE",
    PeltierCommand.SET_TEMPERATURE: "SET_TEMPERATURE",
    PeltierCommand.FAN_ON: "FAN_ON",
    PeltierCommand.FAN_OFF: "FAN_OFF",
    PeltierCommand.PELTIER_OFF: "PELTIER_OFF",
    PeltierCommand.READ_TEMPERATURE: "READ_TEMPERATURE",
    PeltierCommand.READ_BOARD_TEMP: "READ_BOARD_TEMP",
    PeltierCommand.SET_CAN_ID: "SET_CAN_ID",
    PeltierCommand.SET_POLARITY: "SET_POLARITY",
    PeltierCommand.SET_HOLD_MODE: "SET_HOLD_MODE",
    PeltierCommand.SET_HEARTBEAT: "SET_HEARTBEAT",
    PeltierCommand.READ_VERSION: "READ_VERSION",
    PeltierCommand.READ_STATUS: "READ_STATUS",
    PeltierCommand.SET_REACHED_BAND: "SET_REACHED_BAND",
    PeltierEvent.TARGET_REACHED: "TARGET_REACHED",
}
