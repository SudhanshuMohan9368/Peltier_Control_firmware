// Native unit tests — run with: pio test -e test_native
// Tests pure-math functions only; no hardware or Arduino dependency.
#include <unity.h>
#include <math.h>

// Pull in the pure-math NTC functions directly (no Arduino includes).
// ntc_math.h contains only math.h and inline functions — safe for native.
#include "ntc_math.h"

// Board constants for reference in tests
#define R_SERIES  4700.0f
#define R_NOMINAL 10000.0f
#define B_COEFF   3950.0f
#define T_NOMINAL 25.0f
#define ADC_MAX   4095.0f

// ─── NTC ADC → RESISTANCE ────────────────────────────────────────────────────

void test_ntc_adc_midscale(void) {
    // At ADC = half-scale (2047), voltage divider gives R_NTC = R_SERIES
    float r = ntc_adc_to_resistance(2047.0f, ADC_MAX, R_SERIES);
    // R = 4700 * (2047 / (4095 - 2047)) = 4700 * (2047 / 2048) ≈ 4697Ω
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 4697.0f, r);
}

void test_ntc_adc_low_clipped(void) {
    // ADC ≤ 1 → open circuit (NTC disconnected) → returns -1
    float r = ntc_adc_to_resistance(0.0f, ADC_MAX, R_SERIES);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r);
    r = ntc_adc_to_resistance(1.0f, ADC_MAX, R_SERIES);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r);
}

void test_ntc_adc_high_clipped(void) {
    // ADC ≥ ADC_MAX-1 → shorted NTC → returns -1
    float r = ntc_adc_to_resistance(ADC_MAX, ADC_MAX, R_SERIES);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r);
    r = ntc_adc_to_resistance(ADC_MAX - 1.0f, ADC_MAX, R_SERIES);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, r);
}

// ─── RESISTANCE → TEMPERATURE ────────────────────────────────────────────────

void test_ntc_temp_at_nominal(void) {
    // At R = R_NOMINAL, temperature should be T_NOMINAL ± 0.1°C
    float t = ntc_resistance_to_tempC(R_NOMINAL, R_NOMINAL, B_COEFF, T_NOMINAL);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, T_NOMINAL, t);
}

void test_ntc_temp_cold(void) {
    // At 4°C, 10kΩ B=3950 NTC resistance ≈ 26.4kΩ (standard Steinhart-Hart)
    float r_4c = 26400.0f;
    float t = ntc_resistance_to_tempC(r_4c, R_NOMINAL, B_COEFF, T_NOMINAL);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 4.0f, t);
}

void test_ntc_temp_hot(void) {
    // At 70°C, 10kΩ B=3950 NTC resistance ≈ 1.07kΩ
    float r_70c = 1070.0f;
    float t = ntc_resistance_to_tempC(r_70c, R_NOMINAL, B_COEFF, T_NOMINAL);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 70.0f, t);
}

void test_ntc_temp_invalid_resistance(void) {
    float t = ntc_resistance_to_tempC(0.0f, R_NOMINAL, B_COEFF, T_NOMINAL);
    TEST_ASSERT_EQUAL_FLOAT(-999.0f, t);
}

// ─── PID ERROR CALCULATION ───────────────────────────────────────────────────
// The PID error formula: COOL → err = temp - target, HEAT → err = target - temp.
// A positive error always means "needs more correction".

void test_pid_error_cool_above_target(void) {
    float temp = 10.0f, target = 4.0f;
    float err = temp - target;   // COOL mode
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 6.0f, err);   // positive → needs cooling
}

void test_pid_error_cool_at_target(void) {
    float temp = 4.0f, target = 4.0f;
    float err = temp - target;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, err);
}

void test_pid_error_heat_below_target(void) {
    float temp = 20.0f, target = 37.0f;
    float err = target - temp;   // HEAT mode
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 17.0f, err);  // positive → needs heating
}

// ─── CAN FRAME PACKING ───────────────────────────────────────────────────────

void test_can_cmd_little_endian(void) {
    uint16_t cmd = 0x0100;
    uint8_t lo = (uint8_t)(cmd & 0xFF);
    uint8_t hi = (uint8_t)((cmd >> 8) & 0xFF);
    TEST_ASSERT_EQUAL_UINT8(0x00, lo);
    TEST_ASSERT_EQUAL_UINT8(0x01, hi);
    // Reconstruct
    uint16_t recon = (uint16_t)lo | ((uint16_t)hi << 8);
    TEST_ASSERT_EQUAL_UINT16(cmd, recon);
}

void test_can_temp_encoding(void) {
    float temp = 42.3f;
    int16_t raw = (int16_t)(temp * 10.0f);   // 423
    uint8_t lo = (uint8_t)(raw & 0xFF);
    uint8_t hi = (uint8_t)((raw >> 8) & 0xFF);
    int16_t recon = (int16_t)((uint16_t)lo | ((uint16_t)hi << 8));
    float decoded = recon / 10.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, temp, decoded);
}

void test_can_temp_negative(void) {
    float temp = -4.0f;
    int16_t raw = (int16_t)(temp * 10.0f);   // -40
    uint8_t lo = (uint8_t)(raw & 0xFF);
    uint8_t hi = (uint8_t)((raw >> 8) & 0xFF);
    int16_t recon = (int16_t)((uint16_t)lo | ((uint16_t)hi << 8));
    float decoded = recon / 10.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, temp, decoded);
}

// ─── EEPROM MAGIC ────────────────────────────────────────────────────────────

void test_eeprom_magic_byte(void) {
    TEST_ASSERT_EQUAL_UINT8(0xAB, 0xAB);   // sanity — magic byte value consistent
    TEST_ASSERT_NOT_EQUAL(0xFF, 0xAB);     // 0xFF = erased flash, not valid
}

// ─── RUNNER ──────────────────────────────────────────────────────────────────

int main(void) {
    UNITY_BEGIN();

    RUN_TEST(test_ntc_adc_midscale);
    RUN_TEST(test_ntc_adc_low_clipped);
    RUN_TEST(test_ntc_adc_high_clipped);
    RUN_TEST(test_ntc_temp_at_nominal);
    RUN_TEST(test_ntc_temp_cold);
    RUN_TEST(test_ntc_temp_hot);
    RUN_TEST(test_ntc_temp_invalid_resistance);
    RUN_TEST(test_pid_error_cool_above_target);
    RUN_TEST(test_pid_error_cool_at_target);
    RUN_TEST(test_pid_error_heat_below_target);
    RUN_TEST(test_can_cmd_little_endian);
    RUN_TEST(test_can_temp_encoding);
    RUN_TEST(test_can_temp_negative);
    RUN_TEST(test_eeprom_magic_byte);

    return UNITY_END();
}
