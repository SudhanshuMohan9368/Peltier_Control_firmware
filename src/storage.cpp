#include "console.h"
#include "storage.h"
#include "config.h"
#include "state.h"
#include <EEPROM.h>
#include <Arduino.h>

void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, cfg);
  if (cfg.magic != CONFIG_MAGIC) {
    // First boot, flash never written, or an old/incompatible struct
    // layout (see CONFIG_MAGIC comment in config.h) — fall back to defaults
    cfg.magic                 = CONFIG_MAGIC;
    cfg.canId                  = DEFAULT_CAN_ID;
    cfg.polarityInverted       = false;
    cfg.kp                     = DEFAULT_KP;
    cfg.ki                     = DEFAULT_KI;
    cfg.kd                     = DEFAULT_KD;
    cfg.hysteresisBand         = DEFAULT_HYSTERESIS_BAND;
    cfg.adaptiveTuningEnabled  = DEFAULT_ADAPTIVE_TUNING_ENABLED;
    cfg.useBangBangHold        = DEFAULT_USE_BANG_BANG_HOLD;
    EEPROM.put(0, cfg);
    EEPROM.commit();
    Console.println("Config: no saved config found, using defaults");
  }
  // Unit IDs live in 0x6A1-0x6A4 since 2.2.0. A saved 2.1.0 ID
  // (0x701-0x704) maps across (0x701 -> 0x6A1, 0x702 -> 0x6A2); anything
  // else falls back to the default. RAM only; `save` makes it permanent.
  if (!canUnitIdValid(cfg.canId)) {
    uint32_t migrated = canMigrateLegacyId(cfg.canId);
    uint32_t newId    = migrated ? migrated : DEFAULT_CAN_ID;
    Console.print("Config: saved CAN ID 0x"); Console.print(cfg.canId, HEX);
    Console.print(migrated ? " (2.1.0 ID) -> mapped to 0x" : " is outside 0x6A1-0x6A4 -> using 0x");
    Console.print(newId, HEX);
    Console.println(" (RAM only, 'save' to keep)");
    cfg.canId = newId;
  }
}

void saveConfig() {
  EEPROM.put(0, cfg);
  EEPROM.commit();
  Console.println("Config saved to flash");
}
