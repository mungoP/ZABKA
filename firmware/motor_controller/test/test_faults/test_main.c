/**
 * @file test_main.c
 * @brief Fault thresholds (README "Motors and safety limits"), I2t timing,
 *        derating, NTC conversion, the first-fault latch and the FAULT-state
 *        phase-short hysteresis.
 */
#include <math.h>

#include "control/mc_analog.h"
#include "control/mc_board.h"
#include "control/mc_faults.h"
#include "unity.h"

void setUp(void) {}

void tearDown(void) {}

static void test_faults_limits_match_readme(void)
{
    const mc_motor_limits_t *a = &mc_motor_limits[ZC_VARIANT_170KV];
    const mc_motor_limits_t *b = &mc_motor_limits[ZC_VARIANT_240KV];
    TEST_ASSERT_EQUAL_FLOAT(8.0f, a->i_cont);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, a->i_limit);
    TEST_ASSERT_EQUAL_FLOAT(672.0f, a->i2t_limit);
    TEST_ASSERT_EQUAL_FLOAT(25.0f, a->i_trip);
    TEST_ASSERT_EQUAL_FLOAT(11.0f, b->i_cont);
    TEST_ASSERT_EQUAL_FLOAT(27.0f, b->i_limit);
    TEST_ASSERT_EQUAL_FLOAT(1216.0f, b->i2t_limit);
    TEST_ASSERT_EQUAL_FLOAT(34.0f, b->i_trip);
    /* I2T_LIMIT = (I_LIMIT^2 - I_CONT^2) * 2 s */
    TEST_ASSERT_EQUAL_FLOAT((a->i_limit * a->i_limit - a->i_cont * a->i_cont) * 2.0f, a->i2t_limit);
    TEST_ASSERT_EQUAL_FLOAT((b->i_limit * b->i_limit - b->i_cont * b->i_cont) * 2.0f, b->i2t_limit);
    TEST_ASSERT_EQUAL_FLOAT(58.0f, MC_VBUS_OV_V);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, MC_VBUS_UV_V);
    TEST_ASSERT_EQUAL_FLOAT(53.0f, MC_VBUS_REGEN_V);
    TEST_ASSERT_EQUAL_FLOAT(100.0f, MC_FET_TEMP_TRIP_C);
}

static void test_faults_phase_current_trip(void)
{
    const float trip = mc_motor_limits[ZC_VARIANT_170KV].i_trip;
    const float ok[3] = {24.9f, -12.0f, -12.9f};
    const float hi[3] = {1.0f, -25.1f, 24.1f};
    const float nan3[3] = {NAN, 0.0f, 0.0f};
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_phase_currents(ok, trip));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_OVERCURRENT, mc_check_phase_currents(hi, trip));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_OVERCURRENT, mc_check_phase_currents(nan3, trip));
}

static void test_faults_adc_rail(void)
{
    TEST_ASSERT_EQUAL_INT(MC_FAULT_CURRENT_SENSE, mc_check_adc_rail(49));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_adc_rail(50));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_adc_rail(2048));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_adc_rail(4045));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_CURRENT_SENSE, mc_check_adc_rail(4046));
}

static void test_faults_vbus_scale_and_limits(void)
{
    /* README: 47.7 counts/V, OV 58 V = 2768 counts, UV 30 V = 1432 counts. */
    const float k = mc_vbus_scale(3.3f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f / 47.7f * 47.7f, k * 47.7f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 58.0f, 2768.0f * k);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 30.0f, 1432.0f * k);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_vbus_ov(57.9f));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_VBUS_OV, mc_check_vbus_ov(58.1f));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_VBUS_OV, mc_check_vbus_ov(NAN));
}

static void test_faults_current_scale(void)
{
    /* ~41 counts/A, positive current reads BELOW mid-scale. */
    const float k = mc_current_scale(3.3f);
    TEST_ASSERT_TRUE(k < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 41.3f, -1.0f / k);
}

static void test_faults_ntc_matches_readme_counts(void)
{
    /* README "Voltage and temperature limits". */
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, mc_ntc_celsius(380, MC_FET_NTC_BETA));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 80.0f, mc_ntc_celsius(598, MC_FET_NTC_BETA));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, mc_ntc_celsius(267, MC_MOTOR_NTC_BETA));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 80.0f, mc_ntc_celsius(462, MC_MOTOR_NTC_BETA));
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 25.0f, mc_ntc_celsius(2048, MC_FET_NTC_BETA));
    TEST_ASSERT_TRUE(isnan(mc_ntc_celsius(4060, MC_FET_NTC_BETA)));
    TEST_ASSERT_TRUE(isnan(mc_ntc_celsius(3, MC_FET_NTC_BETA)));
}

static void test_faults_vdda_from_vrefint(void)
{
    /* VREFINT_CAL is taken at 3.0 V; at VDDA = 3.3 V the reading is cal * 3.0 / 3.3. */
    const uint16_t cal = 1655;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.3f, mc_vdda_from_vrefint((uint16_t)(1655.0f * 3.0f / 3.3f), cal));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.1f, mc_vdda_from_vrefint((uint16_t)(1655.0f * 3.0f / 3.1f), cal));
    TEST_ASSERT_EQUAL_FLOAT(MC_VDDA_NOMINAL, mc_vdda_from_vrefint(0, cal));
    TEST_ASSERT_EQUAL_FLOAT(MC_VDDA_NOMINAL, mc_vdda_from_vrefint(100, cal)); /* implausible */
}

static void test_faults_slow_checks(void)
{
    mc_slow_meas_t m = {
        .vbus = 48.0f, .fet_raw = 2048, .motor_raw = 4095, .fet_c = 25.0f, .motor_c = NAN,
        .motor_ntc_fitted = false, .power_stage_active = true,
    };
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_slow(&m)); /* open J3 ignored when not fitted */
    m.motor_ntc_fitted = true;
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NTC, mc_check_slow(&m));
    m.motor_ntc_fitted = false;

    m.vbus = 29.0f;
    TEST_ASSERT_EQUAL_INT(MC_FAULT_VBUS_UV, mc_check_slow(&m));
    m.power_stage_active = false; /* UV only matters with the power stage on */
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_check_slow(&m));
    m.vbus = 59.0f; /* OV matters in every state */
    TEST_ASSERT_EQUAL_INT(MC_FAULT_VBUS_OV, mc_check_slow(&m));
    m.vbus = 48.0f;

    m.fet_raw = 4060;
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NTC, mc_check_slow(&m));
    m.fet_raw = 380;
    m.fet_c = 100.2f;
    TEST_ASSERT_EQUAL_INT(MC_FAULT_FET_OVERTEMP, mc_check_slow(&m));
    m.fet_c = NAN; /* unreadable temperature must not pass */
    TEST_ASSERT_EQUAL_INT(MC_FAULT_FET_OVERTEMP, mc_check_slow(&m));
    m.fet_c = 60.0f;
    m.motor_ntc_fitted = true;
    m.motor_raw = 260;
    m.motor_c = 101.0f;
    TEST_ASSERT_EQUAL_INT(MC_FAULT_MOTOR_OVERTEMP, mc_check_slow(&m));
}

static void test_faults_i2t_trips_after_about_two_seconds_at_limit(void)
{
    for (int v = 0; v < ZC_VARIANT_COUNT; v++)
    {
        const mc_motor_limits_t *lim = &mc_motor_limits[v];
        mc_i2t_t m = {0};
        float t = 0.0f;
        while (mc_i2t_fraction(&m, lim) < 1.0f && t < 10.0f)
        {
            mc_i2t_update(&m, lim->i_limit * lim->i_limit, lim->i_cont, MC_TS);
            t += MC_TS;
        }
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, t);
    }
}

static void test_faults_i2t_never_charges_at_or_below_continuous(void)
{
    const mc_motor_limits_t *lim = &mc_motor_limits[ZC_VARIANT_170KV];
    mc_i2t_t m = {0};
    for (int k = 0; k < 200000; k++)
    {
        mc_i2t_update(&m, lim->i_cont * lim->i_cont, lim->i_cont, MC_TS);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.accum);
    /* Cooling: charge to half, then idle drains it. */
    m.accum = 0.5f * lim->i2t_limit;
    for (int k = 0; k < 200000; k++)
    {
        mc_i2t_update(&m, 0.0f, lim->i_cont, MC_TS);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.accum);
    /* NaN current counts as huge, not as zero. */
    mc_i2t_update(&m, NAN, lim->i_cont, MC_TS);
    TEST_ASSERT_TRUE(m.accum > 0.0f);
}

static void test_faults_i2t_derates_to_continuous(void)
{
    const mc_motor_limits_t *lim = &mc_motor_limits[ZC_VARIANT_240KV];
    mc_i2t_t m = {.accum = 0.0f};
    TEST_ASSERT_EQUAL_FLOAT(lim->i_limit, mc_i2t_current_limit(&m, lim));
    m.accum = 0.5f * lim->i2t_limit;
    TEST_ASSERT_EQUAL_FLOAT(lim->i_limit, mc_i2t_current_limit(&m, lim));
    m.accum = 0.75f * lim->i2t_limit;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f * (lim->i_limit + lim->i_cont), mc_i2t_current_limit(&m, lim));
    m.accum = 1.2f * lim->i2t_limit;
    TEST_ASSERT_EQUAL_FLOAT(lim->i_cont, mc_i2t_current_limit(&m, lim));
}

static void test_faults_temperature_and_regen_derating(void)
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f, mc_temp_derate(79.0f, 80.0f, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, mc_temp_derate(90.0f, 80.0f, 100.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc_temp_derate(100.0f, 80.0f, 100.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc_temp_derate(NAN, 80.0f, 100.0f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, mc_regen_scale(50.4f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, mc_regen_scale(55.5f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc_regen_scale(58.0f));
}

static void test_faults_latch_first_wins(void)
{
    mc_fault_latch_t latch;
    mc_fault_latch_init(&latch);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_fault_latch_get(&latch));
    TEST_ASSERT_FALSE(mc_fault_latch_set(&latch, MC_FAULT_NONE));
    TEST_ASSERT_TRUE(mc_fault_latch_set(&latch, MC_FAULT_ENCODER));
    TEST_ASSERT_FALSE(mc_fault_latch_set(&latch, MC_FAULT_OVERCURRENT));
    TEST_ASSERT_EQUAL_INT(MC_FAULT_ENCODER, mc_fault_latch_get(&latch));
}

static void test_faults_codes_are_stable(void)
{
    /* LED blink counts and the CAN fault byte: never renumber. */
    TEST_ASSERT_EQUAL_INT(1, MC_FAULT_OVERCURRENT);
    TEST_ASSERT_EQUAL_INT(2, MC_FAULT_VBUS_OV);
    TEST_ASSERT_EQUAL_INT(7, MC_FAULT_ENCODER);
    TEST_ASSERT_EQUAL_INT(9, MC_FAULT_DRIVER_NFAULT);
    TEST_ASSERT_EQUAL_INT(13, MC_FAULT_WATCHDOG);
    TEST_ASSERT_EQUAL_INT(14, MC_FAULT_HARDFAULT);
    TEST_ASSERT_EQUAL_INT(18, MC_FAULT_COUNT);
}

static void test_faults_phase_short_hysteresis(void)
{
    mc_phase_short_t ps = {0};
    for (uint32_t k = 0; k < MC_PHASE_SHORT_QUALIFY - 1U; k++)
    {
        TEST_ASSERT_FALSE(mc_phase_short_update(&ps, 66.0f));
    }
    /* One dip below 65 V restarts the qualification. */
    TEST_ASSERT_FALSE(mc_phase_short_update(&ps, 64.0f));
    for (uint32_t k = 0; k < MC_PHASE_SHORT_QUALIFY - 1U; k++)
    {
        TEST_ASSERT_FALSE(mc_phase_short_update(&ps, 66.0f));
    }
    TEST_ASSERT_TRUE(mc_phase_short_update(&ps, 66.0f));
    TEST_ASSERT_TRUE(mc_phase_short_update(&ps, 62.0f)); /* between OFF and ON: hold */
    TEST_ASSERT_TRUE(mc_phase_short_update(&ps, NAN));   /* bad sample: hold */
    TEST_ASSERT_FALSE(mc_phase_short_update(&ps, 59.0f));
    TEST_ASSERT_FALSE(mc_phase_short_update(&ps, 66.0f)); /* must qualify again */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_faults_limits_match_readme);
    RUN_TEST(test_faults_phase_current_trip);
    RUN_TEST(test_faults_adc_rail);
    RUN_TEST(test_faults_vbus_scale_and_limits);
    RUN_TEST(test_faults_current_scale);
    RUN_TEST(test_faults_ntc_matches_readme_counts);
    RUN_TEST(test_faults_vdda_from_vrefint);
    RUN_TEST(test_faults_slow_checks);
    RUN_TEST(test_faults_i2t_trips_after_about_two_seconds_at_limit);
    RUN_TEST(test_faults_i2t_never_charges_at_or_below_continuous);
    RUN_TEST(test_faults_i2t_derates_to_continuous);
    RUN_TEST(test_faults_temperature_and_regen_derating);
    RUN_TEST(test_faults_latch_first_wins);
    RUN_TEST(test_faults_codes_are_stable);
    RUN_TEST(test_faults_phase_short_hysteresis);
    return UNITY_END();
}
