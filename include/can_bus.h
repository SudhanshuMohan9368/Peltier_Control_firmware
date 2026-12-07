#pragma once
#include <Arduino.h>
#include <ACAN2040.h>

// CAN transport globals — separate from state.h because these are specific
// to the ACAN2040/can2040 driver, not the controller's FSM state.
// Protocol (IDs, commands, frame layout): can_protocol.h / COMMANDS.md.
extern ACAN2040 canBus;
extern unsigned long lastHeartbeat;
extern bool canHeartbeatOn;   // runtime on/off (CMD_SET_HEARTBEAT / serial heartbeat_on|off)
extern bool canDebug;         // print every RX/TX frame on the console (serial can_debug_on|off)

// Diagnostics counters (serial `can_stats`).
extern volatile uint32_t canErrorCount;   // can2040 error notifications (bit/stuff/CRC errors seen)
extern volatile uint32_t canRxOverflows;  // frames for us dropped because the RX queue was full
extern uint32_t          canTxDrops;      // replies dropped because the TX queue was full
extern uint32_t          canRxCount;      // frames for us processed
extern uint32_t          canTxCount;      // frames handed to can2040

void canInit();               // starts the PIO CAN peripheral
void canService();            // call every loop: process received requests, push queued TX
void sendHeartbeat();         // status block on the response ID
void canSendTargetReached();  // EVT_TARGET_REACHED on the response ID
void canPrintStats();         // serial `can_stats`
