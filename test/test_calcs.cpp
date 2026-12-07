// Native unit tests for the hardware-independent logic pulled out of
// main.cpp during the modular split. Runs on the host, no board needed:
//   pio test -e native
#include <unity.h>
#include "ntc_math.h"
#include "types.h"
#include "autotune_math.h"
#include "adaptive.h"
#include "can_protocol.h"
#include "reached_math.h"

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

// --- can_protocol.h: v2 ID scheme ---

void test_can_reply_ids_offsets() {
  TEST_ASSERT_EQUAL_HEX32(0x6B1, canAckId(0x6A1));
  TEST_ASSERT_EQUAL_HEX32(0x6C1, canRspId(0x6A1));
  TEST_ASSERT_EQUAL_HEX32(0x6B2, canAckId(0x6A2));
  TEST_ASSERT_EQUAL_HEX32(0x6C2, canRspId(0x6A2));
  TEST_ASSERT_EQUAL_HEX32(0x6B0, canAckId(CAN_ID_BROADCAST));
  TEST_ASSERT_EQUAL_HEX32(0x6C0, canRspId(CAN_ID_BROADCAST));
}

void test_can_unit_id_range() {
  TEST_ASSERT_FALSE(canUnitIdValid(0x6A0));   // discovery
  TEST_ASSERT_TRUE(canUnitIdValid(0x6A1));
  TEST_ASSERT_TRUE(canUnitIdValid(0x6A4));
  TEST_ASSERT_FALSE(canUnitIdValid(0x6A5));   // miscellaneous board
  TEST_ASSERT_FALSE(canUnitIdValid(0x6A7));   // heater
  TEST_ASSERT_FALSE(canUnitIdValid(0x6B1));   // reply IDs
  TEST_ASSERT_FALSE(canUnitIdValid(0x6C1));
  TEST_ASSERT_FALSE(canUnitIdValid(0x701));   // 2.1.0 IDs are no longer valid
  TEST_ASSERT_FALSE(canUnitIdValid(0x001));
}

void test_can_ids_clear_of_other_beluga_boards() {
  // Nothing a Peltier unit transmits or listens on may be a Beluga
  // miscellaneous-board (0x6A5 / 0x6B5) or heater (0x6A7 / 0x6B7) ID.
  const uint32_t others[] = {0x6A5, 0x6B5, 0x6A7, 0x6B7};
  for (uint32_t u = CAN_ID_BROADCAST; u <= CAN_UNIT_ID_MAX; u++) {
    for (uint32_t o : others) {
      TEST_ASSERT_NOT_EQUAL(o, u);
      TEST_ASSERT_NOT_EQUAL(o, canAckId(u));
      TEST_ASSERT_NOT_EQUAL(o, canRspId(u));
    }
  }
}

void test_can_legacy_id_migration() {
  TEST_ASSERT_EQUAL_HEX32(0x6A1, canMigrateLegacyId(0x701));
  TEST_ASSERT_EQUAL_HEX32(0x6A2, canMigrateLegacyId(0x702));
  TEST_ASSERT_EQUAL_HEX32(0x6A4, canMigrateLegacyId(0x704));
  TEST_ASSERT_EQUAL_HEX32(0, canMigrateLegacyId(0x705));   // no slot left -> default
  TEST_ASSERT_EQUAL_HEX32(0, canMigrateLegacyId(0x700));
  TEST_ASSERT_EQUAL_HEX32(0, canMigrateLegacyId(0x123));
  TEST_ASSERT_TRUE(canUnitIdValid(canMigrateLegacyId(0x702)));
}

void test_can_no_unit_reply_collides_with_a_request() {
  // No unit's ACK/response ID may equal any unit's request ID or discovery.
  for (uint32_t a = CAN_UNIT_ID_MIN; a <= CAN_UNIT_ID_MAX; a++) {
    for (uint32_t b = CAN_UNIT_ID_MIN; b <= CAN_UNIT_ID_MAX; b++) {
      TEST_ASSERT_NOT_EQUAL(b, canAckId(a));
      TEST_ASSERT_NOT_EQUAL(b, canRspId(a));
      if (a != b) TEST_ASSERT_NOT_EQUAL(canAckId(b), canRspId(a));
    }
    TEST_ASSERT_NOT_EQUAL(CAN_ID_BROADCAST, canAckId(a));
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(0x7FF, canRspId(a));
  }
}

// --- reached_math.h: target-reached band + dwell ---

void test_reached_band_cool_and_heat() {
  TEST_ASSERT_TRUE(inReachedBand(false, 6.0f, 4.0f, 2.0f));    // COOL: <= target+band
  TEST_ASSERT_FALSE(inReachedBand(false, 6.1f, 4.0f, 2.0f));
  TEST_ASSERT_TRUE(inReachedBand(false, 1.0f, 4.0f, 2.0f));    // colder than target counts
  TEST_ASSERT_TRUE(inReachedBand(true, 58.0f, 60.0f, 2.0f));   // HEAT: >= target-band
  TEST_ASSERT_FALSE(inReachedBand(true, 57.9f, 60.0f, 2.0f));
  TEST_ASSERT_FALSE(inReachedBand(false, -999.0f, 4.0f, 2.0f)); // invalid reading never counts
}

void test_reached_needs_full_dwell() {
  ReachedDetector d;
  TEST_ASSERT_FALSE(d.update(true, 1000, 2000));
  TEST_ASSERT_FALSE(d.update(true, 2999, 2000));
  TEST_ASSERT_TRUE(d.update(true, 3000, 2000));
  TEST_ASSERT_TRUE(d.latched);
}

void test_reached_restarts_dwell_when_leaving_band() {
  ReachedDetector d;
  d.update(true, 0, 2000);
  d.update(false, 1500, 2000);                 // noise spike out of band
  TEST_ASSERT_FALSE(d.update(true, 1600, 2000));
  TEST_ASSERT_FALSE(d.update(true, 3500, 2000));
  TEST_ASSERT_TRUE(d.update(true, 3600, 2000));
}

void test_reached_fires_once_and_latches() {
  ReachedDetector d;
  d.update(true, 0, 2000);
  TEST_ASSERT_TRUE(d.update(true, 2000, 2000));
  TEST_ASSERT_FALSE(d.update(true, 5000, 2000));   // no second event
  TEST_ASSERT_FALSE(d.update(false, 6000, 2000));  // leaving the band does not un-reach
  TEST_ASSERT_TRUE(d.latched);
  d.reset();
  TEST_ASSERT_FALSE(d.latched);
}

void test_reached_survives_millis_wrap() {
  ReachedDetector d;
  d.update(true, 0xFFFFFF00UL, 2000);
  TEST_ASSERT_FALSE(d.update(true, 0x00000100UL, 2000));   // 512 ms later
  TEST_ASSERT_TRUE(d.update(true, 0x00000800UL, 2000));    // 2304 ms later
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
  RUN_TEST(test_can_reply_ids_offsets);
  RUN_TEST(test_can_unit_id_range);
  RUN_TEST(test_can_ids_clear_of_other_beluga_boards);
  RUN_TEST(test_can_legacy_id_migration);
  RUN_TEST(test_can_no_unit_reply_collides_with_a_request);
  RUN_TEST(test_reached_band_cool_and_heat);
  RUN_TEST(test_reached_needs_full_dwell);
  RUN_TEST(test_reached_restarts_dwell_when_leaving_band);
  RUN_TEST(test_reached_fires_once_and_latches);
  RUN_TEST(test_reached_survives_millis_wrap);
  return UNITY_END();
}
