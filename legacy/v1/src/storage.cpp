#include <Arduino.h>
#include <EEPROM.h>
#include "storage.h"
#include "config.h"
#include "state.h"

void loadEeprom() {
    EEPROM.begin(EEPROM_SIZE);
    if (EEPROM.read(EEPROM_MAGIC_ADDR) != EEPROM_MAGIC) {
        Serial.println("[EEPROM] No saved data — using defaults");
        return;
    }
    EEPROM.get(EEPROM_KP_ADDR,     Kp);
    EEPROM.get(EEPROM_KI_ADDR,     Ki);
    EEPROM.get(EEPROM_KD_ADDR,     Kd);
    EEPROM.get(EEPROM_TARGET_ADDR, targetTemp);

    uint8_t idSel = EEPROM.read(EEPROM_CANID_ADDR);
    if (idSel == 1) myCanId = 0x701;

    Serial.print("[EEPROM] Kp="); Serial.print(Kp);
    Serial.print(" Ki="); Serial.print(Ki);
    Serial.print(" Kd="); Serial.print(Kd);
    Serial.print(" target="); Serial.print(targetTemp, 1);
    Serial.print(" canId=0x"); Serial.println(myCanId, HEX);
}

void saveEeprom() {
    EEPROM.write(EEPROM_MAGIC_ADDR, EEPROM_MAGIC);
    EEPROM.put(EEPROM_KP_ADDR,     Kp);
    EEPROM.put(EEPROM_KI_ADDR,     Ki);
    EEPROM.put(EEPROM_KD_ADDR,     Kd);
    EEPROM.put(EEPROM_TARGET_ADDR, targetTemp);
    EEPROM.write(EEPROM_CANID_ADDR, (myCanId == 0x701) ? 1 : 0);
    EEPROM.commit();
    Serial.println("[EEPROM] Saved");
}

void clearEeprom() {
    for (int i = 0; i < EEPROM_SIZE; i++) EEPROM.write(i, 0xFF);
    EEPROM.commit();
    Kp = KP_DEFAULT; Ki = KI_DEFAULT; Kd = KD_DEFAULT;
    myCanId = CAN_ID_DEFAULT;
    Serial.println("[EEPROM] Cleared — defaults restored");
}

void applyCanId(uint32_t newId) {
    myCanId = newId;
    saveEeprom();
    Serial.print("[CANID] Active: 0x"); Serial.println(myCanId, HEX);
}
