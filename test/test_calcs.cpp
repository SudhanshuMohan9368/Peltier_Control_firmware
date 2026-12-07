// Native unit tests for the hardware-independent logic pulled out of
// main.cpp during the modular split. Runs on the host, no board needed:
//   pio test -e native
#include <unity.h>
#include "ntc_math.h"
#include "types.h"
#include "autotune_math.h"
#include "adaptive.h"

void setUp() {}
void tearDown() {}

void test_ntc_at_r_nominal_reads_25c() {
  // Steinhart-Hart reduces to T=T0 when R=R0 (ln(1)=0). Solve the ADC
  // value that makes the pullup divider read exactly R=PELTIER_R_NOMINAL:
  //   adc = R * adcMax / (pullup + R)
  const float pullup = 10400.0f;
  const int   adcMax  = 4095;
  const float r0      = 100000.0f;
  const float beta     = 3950.0f;
  const float adc = r0 * adcMax / (pullup + r0);

  float t = ntcAdcToCelsius(adc, pullup, adcMax, r0, beta);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 25.0f, t);
}

void test_ntc_open_probe_returns_sentinel() {
  float t = ntcAdcToCelsius(0.0f, 10400.0f, 4095, 100000.0f, 3950.0f);
  TEST_ASSERT_EQUAL_FLOAT(-999.0f, t);
}

void test_ntc_shorted_probe_returns_sentinel() {
  float t = ntcAdcToCelsius(4095.0f, 10400.0f, 4095, 100000.0f, 3950.0f);
  TEST_ASSERT_EQUAL_FLOAT(-999.0f, t);
}

// --- ntc_math.h: EMA temperature filter ---

void test_ema_passes_sentinel_through() {
  // a bad reading must reach the caller so `> -500` guards still trip
  TEST_ASSERT_EQUAL_FLOAT(-999.0f, emaFilter(25.0f, -999.0f, 0.1f));
}

void test_ema_reseeds_after_sentinel() {
  // previous value is a sentinel -> take the raw reading as-is
  TEST_ASSERT_EQUAL_FLOAT(20.0f, emaFilter(-999.0f, 20.0f, 0.1f));
}

void test_ema_smooths_toward_new_reading() {
  // 20 + 0.1 * (30 - 20) = 21.0
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 21.0f, emaFilter(20.0f, 30.0f, 0.1f));
}

void test_ema_alpha_one_is_passthrough() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 30.0f, emaFilter(20.0f, 30.0f, 1.0f));
}

void test_state_names() {
  TEST_ASSERT_EQUAL_STRING("IDLE", stateName(IDLE));
  TEST_ASSERT_EQUAL_STRING("RAMP", stateName(RAMPING));
  TEST_ASSERT_EQUAL_STRING("PID",  stateName(PID_HOLD));
  TEST_ASSERT_EQUAL_STRING("BANG", stateName(BANG_HOLD));
}

void test_mode_names() {
  TEST_ASSERT_EQUAL_STRING("COOL", modeName(COOL));
  TEST_ASSERT_EQUAL_STRING("HEAT", modeName(HEAT));
}

// --- autotune_math.h: relay-feedback Ziegler-Nichols gain calculation ---

void test_zn_from_relay_known_values() {
  // relay half-amplitude 125 (PWM_MAX_VAL/2), measured process
  // half-amplitude 1.0C, measured period 60s:
  //   ku = 4*125/(pi*1)      ~= 159.15
  //   kp = 0.6*ku            ~= 95.49
  //   ti = 60/2 = 30, td = 60/8 = 7.5
  //   ki = kp/ti             ~= 3.183
  //   kd = kp*td             ~= 716.2
  PIDGains g = znFromRelay(125.0f, 1.0f, 60.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 95.49f, g.kp);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.183f, g.ki);
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 716.2f, g.kd);
}

void test_zn_from_relay_rejects_zero_amplitude() {
  PIDGains g = znFromRelay(125.0f, 0.0f, 60.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.kp);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.ki);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.kd);
}

void test_zn_from_relay_rejects_zero_period() {
  PIDGains g = znFromRelay(125.0f, 1.0f, 0.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, g.kp);
}

// --- adaptive.h: hysteresis-band self-tuning ---

void test_adapt_band_widens_on_high_overshoot() {
  float band = adaptHysteresisBand(1.0f, 0.5f, 0.1f, 0.3f, 3.0f, 0.3f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.1f, band);
}

void test_adapt_band_narrows_on_low_overshoot() {
  float band = adaptHysteresisBand(1.0f, 0.01f, 0.1f, 0.3f, 3.0f, 0.3f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.9f, band);
}

void test_adapt_band_holds_in_dead_zone() {
  float band = adaptHysteresisBand(1.0f, 0.1f, 0.1f, 0.3f, 3.0f, 0.3f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, band);
}

void test_adapt_band_clamps_to_max() {
  float band = adaptHysteresisBand(2.95f, 0.5f, 0.1f, 0.3f, 3.0f, 0.3f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, band);
}

void test_adapt_band_clamps_to_min() {
  float band = adaptHysteresisBand(0.35f, 0.01f, 0.1f, 0.3f, 3.0f, 0.3f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.3f, band);
}

int main(int argc, char **argv) {
  UNITY_BEGIN();
  RUN_TEST(test_ntc_at_r_nominal_reads_25c);
  RUN_TEST(test_ntc_open_probe_returns_sentinel);
  RUN_TEST(test_ntc_shorted_probe_returns_sentinel);
  RUN_TEST(test_ema_passes_sentinel_through);
  RUN_TEST(test_ema_reseeds_after_sentinel);
  RUN_TEST(test_ema_smooths_toward_new_reading);
  RUN_TEST(test_ema_alpha_one_is_passthrough);
  RUN_TEST(test_state_names);
  RUN_TEST(test_mode_names);
  RUN_TEST(test_zn_from_relay_known_values);
  RUN_TEST(test_zn_from_relay_rejects_zero_amplitude);
  RUN_TEST(test_zn_from_relay_rejects_zero_period);
  RUN_TEST(test_adapt_band_widens_on_high_overshoot);
  RUN_TEST(test_adapt_band_narrows_on_low_overshoot);
  RUN_TEST(test_adapt_band_holds_in_dead_zone);
  RUN_TEST(test_adapt_band_clamps_to_max);
  RUN_TEST(test_adapt_band_clamps_to_min);
  return UNITY_END();
}
