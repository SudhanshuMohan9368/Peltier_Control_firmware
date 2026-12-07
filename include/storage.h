#pragma once

// Flash-emulated EEPROM persistence for cfg (CAN ID + polarity).
// loadConfig() must run before canBus.begin() / canInit() so cfg.canId is
// valid by the time CAN traffic starts flowing.
// Nothing is written to flash until saveConfig() is explicitly called —
// normal runtime changes only live in RAM, to avoid wearing out the flash
// sector on every change.
void loadConfig();
void saveConfig();
