#pragma once
#include <Arduino.h>
#include <ACAN2040.h>

// CAN transport globals — separate from state.h because these are specific
// to the ACAN2040/can2040 driver, not the controller's FSM state.
extern ACAN2040 canBus;
extern volatile bool canMsgPending;
extern volatile bool canErrorFlag;
extern struct can2040_msg lastRxMsg;
extern unsigned long lastHeartbeat;
extern bool canHeartbeatOn;   // runtime on/off (CMD_SET_HEARTBEAT / serial heartbeat_on|off)
extern unsigned long lastCanTxAttempt;

void canInit();               // starts the PIO CAN peripheral
void handleCANMessage();      // drains canMsgPending, dispatches commands
void sendHeartbeat();
