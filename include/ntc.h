#pragma once

// 8-sample ADC average, converted via ntc_math.h. Returns -999.0f on a
// bad/out-of-range reading (open or shorted probe).
float readTemp(int pin, float R0, float beta);
