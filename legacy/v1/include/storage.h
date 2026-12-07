#pragma once
#include <stdint.h>

void loadEeprom();
void saveEeprom();
void clearEeprom();
void applyCanId(uint32_t newId);
