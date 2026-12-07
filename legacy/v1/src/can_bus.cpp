#include <Arduino.h>
#include <RP2040PIO_CAN.h>
#include "can_bus.h"
#include "config.h"
#include "state.h"
#include "control.h"
#include "storage.h"

// ─── CAN INIT ────────────────────────────────────────────────────────────────

void can_init() {
    CAN.setRX(CAN_RX_PIN);
    CAN.setTX(CAN_TX_PIN);
    if (!CAN.begin(CanBitRate::BR_500k)) {
        Serial.println("[CAN] Init FAILED");
    } else {
        Serial.println("[CAN] OK @ 500k");
    }
}

// ─── TX HELPERS ──────────────────────────────────────────────────────────────

// Sends one 8-byte frame using the spec layout:
//   [0-1] cmd LE  [2] msgType  [3-4] temp×10 LE  [5] PWM  [6] FSM state  [7] param
bool can_send(uint16_t cmd, uint8_t msgType, uint8_t param) {
    if (millis() - lastCanTxMs < 4) return false;  // 4 ms min gap between frames
    lastCanTxMs = millis();

    int16_t tempRaw = (int16_t)(tempPeltier * 10.0f);

    CanMsg m;
    m.id          = CanStandardId(myCanId);
    m.data_length = 8;
    m.data[0] = (uint8_t)(cmd & 0xFF);
    m.data[1] = (uint8_t)((cmd >> 8) & 0xFF);
    m.data[2] = msgType;
    m.data[3] = (uint8_t)( tempRaw & 0xFF);
    m.data[4] = (uint8_t)((tempRaw >> 8) & 0xFF);
    m.data[5] = (uint8_t)currentPWM;
    m.data[6] = (uint8_t)fsmState;
    m.data[7] = param;
    return (CAN.write(m) > 0);
}

void can_send_ack(uint16_t cmd, uint8_t param)       { can_send(cmd,    MSG_ACK,       param); }
void can_send_processed(uint16_t cmd, uint8_t param) { can_send(cmd,    MSG_PROCESSED, param); }
bool can_send_heartbeat()                             { return can_send(0x0000, MSG_HEARTBEAT, (uint8_t)fsmState); }
void can_send_status()                               { can_send(CMD_READ_STATE, MSG_STATUS, (uint8_t)fsmState); }

// ─── RX COMMAND HANDLER ──────────────────────────────────────────────────────

void can_handle() {
    while (CAN.available()) {
        CanMsg msg = CAN.read();

        // Software filter: only process frames addressed to this board
        if (msg.getStandardId() != myCanId) continue;
        if (msg.data_length < 8)            continue;
        if (msg.data[2] != MSG_COMMAND)     continue;

        uint16_t cmd   = (uint16_t)msg.data[0] | ((uint16_t)msg.data[1] << 8);
        uint8_t  param = msg.data[7];

        can_send_ack(cmd, param);
        delay(6);   // > 4 ms rate limiter so PROCESSED is not suppressed

        switch (cmd) {

            case CMD_SET_TARGET: {
                float newT = (float)(int8_t)param;   // signed: 0xFF = -1°C
                if (newT < TEMP_TARGET_MIN || newT > TEMP_TARGET_MAX) {
                    can_send_processed(cmd, 0xEE);   // 0xEE = rejected
                    break;
                }
                if (fsmState == FSM_RAMPING || fsmState == FSM_PID_HOLD) {
                    DriveMode needed = (tempPeltier > newT) ? MODE_COOL : MODE_HEAT;
                    targetTemp  = newT;
                    pidIntegral = 0.0f;
                    if (needed != driveMode) {
                        driveMode = needed;
                        enterRamping();
                    }
                } else {
                    targetTemp  = newT;
                    pidIntegral = 0.0f;
                }
                can_send_processed(cmd, param);
                break;
            }

            case CMD_SET_MODE:
                if (param == 0) {
                    enterIdle();
                } else {
                    driveMode = (param == 2) ? MODE_HEAT : MODE_COOL;
                    if (fsmState == FSM_IDLE || fsmState == FSM_FAULT)
                        enterRamping();
                }
                can_send_processed(cmd, param);
                break;

            case CMD_FAN:
                fanMode = (param == 0) ? FAN_OFF : (param == 1) ? FAN_ON : FAN_AUTO;
                can_send_processed(cmd, param);
                break;

            case CMD_READ_STATE:
                can_send_status();
                break;

            case CMD_SET_CANID: {
                // ACK/PROCESSED go out on the OLD ID, then the board switches.
                uint32_t newId = (param == 1) ? 0x701UL : 0x700UL;
                can_send_processed(cmd, param);
                delay(5);
                applyCanId(newId);
                break;
            }

            case CMD_AUTOTUNE_START:
                startAutotune();
                can_send_processed(cmd, 0x00);
                break;

            case CMD_AUTOTUNE_STATUS:
                can_send_processed(cmd, autotune.active ? (uint8_t)autotune.cycles : 0xFF);
                break;

            case CMD_SET_PID:
                can_send_processed(cmd, 0xEE);   // reserved for future use
                break;

            default:
                can_send_processed(cmd, 0xEE);
                break;
        }
    }
}
