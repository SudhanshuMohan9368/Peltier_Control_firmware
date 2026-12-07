#pragma once

// rNominal = NTC resistance at 25°C (100000 for peltier sensor, 10000 for board/ambient)
float readNTC(int pin, float rNominal, float beta);
