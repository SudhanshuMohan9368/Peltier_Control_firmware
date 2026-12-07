#pragma once
#include <stdint.h>

void can_init();
bool can_send(uint16_t cmd, uint8_t msgType, uint8_t param);
void can_send_ack(uint16_t cmd, uint8_t param);
void can_send_processed(uint16_t cmd, uint8_t param);
bool can_send_heartbeat();   // returns false if TX failed (bus lost)
void can_send_status();
void can_handle();
