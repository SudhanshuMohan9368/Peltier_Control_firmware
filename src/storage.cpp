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
}

void saveConfig() {
  EEPROM.put(0, cfg);
  EEPROM.commit();
  Console.println("Config saved to flash");
}
