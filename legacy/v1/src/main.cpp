#include <Arduino.h>
#include "config.h"
#include "state.h"
#include "bridge.h"
#include "ntc.h"
#include "control.h"
#include "storage.h"
#include "serial_cmd.h"
#include "can_bus.h"

static uint8_t canFailCount    = 0;
static bool    canEverConnected = false;   // true once any heartbeat TX succeeds

void setup() {
    Serial.begin(115200);
    delay(500);
    rp2040.wdt_begin(WATCHDOG_MS);

    pinMode(Q1_INH,       OUTPUT);
    pinMode(Q1_IN,        OUTPUT);
    pinMode(Q2_INH,       OUTPUT);
    pinMode(Q2_IN,        OUTPUT);
    pinMode(FAN_PIN,      OUTPUT);
    pinMode(LED_RED,      OUTPUT);
    pinMode(LED_BLUE,     OUTPUT);
    pinMode(CAN_STBY_PIN, OUTPUT);

    digitalWrite(CAN_STBY_PIN, LOW);   // Enable MCP2562E transceiver
    analogReadResolution(12);
    analogWriteFreq(PWM_FREQ_HZ);
    analogWriteRange(255);

    disableBridge();
    digitalWrite(FAN_PIN, LOW);
    digitalWrite(LED_RED,  HIGH);
    digitalWrite(LED_BLUE, LOW);

    loadEeprom();    // may override myCanId from EEPROM
    can_init();

    Serial.println("=== Peltier Controller v1 ===");
    Serial.print("CAN ID : 0x"); Serial.println(myCanId, HEX);
    Serial.print("Kp="); Serial.print(Kp);
    Serial.print("  Ki="); Serial.print(Ki);
    Serial.print("  Kd="); Serial.println(Kd);
    Serial.print("POLARITY_INVERTED="); Serial.println(POLARITY_INVERTED);

    // Startup NTC sanity check — reports disconnected or wrong sensors immediately.
    {
        float tp = readNTC(TEMP_PELTIER, NTC_R_NOMINAL_PELTIER, NTC_B_COEFF);
        float tb = readNTC(TEMP_BOARD,   NTC_R_NOMINAL_BOARD,   NTC_B_COEFF);
        float ta = readNTC(TEMP_AMBIENT, NTC_R_NOMINAL_AMBIENT, NTC_B_COEFF);
        if (!isnan(tp)) tempPeltier = tp;
        if (!isnan(tb)) tempBoard   = tb;
        if (!isnan(ta)) tempAmbient = ta;
        Serial.print("[NTC] PELTIER=");
        isnan(tp) ? Serial.print("FAULT") : Serial.print(String(tp,1)+"C");
        Serial.print("  BOARD=");
        isnan(tb) ? Serial.print("FAULT") : Serial.print(String(tb,1)+"C");
        Serial.print("  AMBIENT=");
        isnan(ta) ? Serial.println("n/c")  : Serial.println(String(ta,1)+"C");
        if (isnan(tp) || isnan(tb))
            Serial.println("[WARN] sensor fault — fix before running");
    }

    Serial.println("Type 'help' for commands.");
}

void loop() {
    rp2040.wdt_reset();   // kick watchdog — proves loop() is alive
    handleSerial();
    can_handle();

    // Read all three NTC channels every 200 ms
    if (millis() - lastTempMs >= 200) {
        lastTempMs = millis();
        float t;
        t = readNTC(TEMP_PELTIER, NTC_R_NOMINAL_PELTIER, NTC_B_COEFF); if (!isnan(t)) tempPeltier = t;
        t = readNTC(TEMP_BOARD,   NTC_R_NOMINAL_BOARD,   NTC_B_COEFF); if (!isnan(t)) tempBoard   = t;
        t = readNTC(TEMP_AMBIENT, NTC_R_NOMINAL_AMBIENT, NTC_B_COEFF); if (!isnan(t)) tempAmbient = t;
        checkFaults();
    }

    updateRamp();
    updatePID();
    updateAutotune();
    updateFan();

    // LEDs: blue = running, red = fault
    digitalWrite(LED_BLUE, fsmState == FSM_RAMPING || fsmState == FSM_PID_HOLD);
    digitalWrite(LED_RED,  fsmState == FSM_FAULT);

    // Heartbeat every 1 s + CAN bus health via TX-ACK monitoring.
    // CAN protocol requires any live node to ACK every frame.  If write()
    // fails it means nobody is on the bus (cable pulled, host powered off).
    // Host going quiet (no new commands) does NOT trigger this — only
    // physical bus loss does, because the host still ACKs our heartbeat.
    if (millis() - lastHeartbeatMs >= 1000) {
        lastHeartbeatMs = millis();
        bool txOk = can_send_heartbeat();
        if (txOk) {
            canEverConnected = true;
            canFailCount     = 0;
        } else if (canEverConnected) {
            // Only count failures if the bus was previously live.
            // Serial-only mode (no CAN bus ever connected) never triggers this.
            if (++canFailCount >= CAN_BUS_FAIL_LIMIT) {
                canFailCount = 0;
                if (fsmState != FSM_IDLE && fsmState != FSM_FAULT) {
                    enterIdle();
                    Serial.println("[CAN] bus lost -> IDLE");
                }
            }
        }
    }

    // Serial status line every 1 s
    if (millis() - lastPrintMs >= 1000) {
        lastPrintMs = millis();
        printStatus();
    }
}
