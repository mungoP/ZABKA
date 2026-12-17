/**
 * @file test_main.c
 * @brief Battery guard (core/src/battery.c): the median pack estimate, stale
 *        and missing readings, the hold timers, the latches and the
 *        disabled (bench) mode.
 *
 * Voltages are typed in as 10 mV units, the way INFO page 2 carries VBUS.
 * With the defaults (12 cells, 3500 / 3300 mV per cell) the warning level is
 * a pack of 42.00 V and the cut-off 39.60 V.
 */
#include <string.h>

#include "bridge/battery.h"
#include "unity.h"

#define V_FULL   4800U /* 48.00 V, 4.000 V/cell */
#define V_WARN   4150U /* 41.50 V, 3.458 V/cell: below the warning, above the cut-off */
#define V_CUTOFF 3900U /* 39.00 V, 3.250 V/cell: below both */

static br_battery_t g_bat;
static uint32_t g_now;

void setUp(void)
{
    br_battery_config_t c;
    br_battery_default_config(&c);
    br_battery_init(&g_bat, &c);
    g_now = 5000;
}

void tearDown(void) {}

/* ---- helpers --------------------------------------------------------------------------- */

/** Every slot reads v now. */
static void all(uint16_t v)
{
    for (unsigned i = 0; i < BR_BATTERY_SLOTS; i++)
    {
        br_battery_sample(&g_bat, i, v, g_now);
    }
}

/** One 5 ms cycle later, every slot reads v, then the update runs. */
static void step(uint16_t v)
{
    g_now += 5U;
    all(v);
    br_battery_update(&g_bat, g_now);
}

/**
 * The pack reads v from now until ms later: an update now and then one every
 * 5 ms cycle, each with fresh readings (as while STOPPED). The level starts
 * counting from now, so hold(v, a) then hold(v, b) is the same as
 * hold(v, a + b), and a level held for exactly its hold time trips.
 */
static void hold(uint16_t v, uint32_t ms)
{
    all(v);
    br_battery_update(&g_bat, g_now);
    for (uint32_t t = 0; t < ms; t += 5U)
    {
        step(v);
    }
}

/* ---- defaults -------------------------------------------------------------------------- */

static void test_defaults(void)
{
    TEST_ASSERT_EQUAL_UINT8(12, g_bat.cfg.cells);
    TEST_ASSERT_EQUAL_UINT16(3500, g_bat.cfg.warn_mv);
    TEST_ASSERT_EQUAL_UINT16(3300, g_bat.cfg.cutoff_mv);
    TEST_ASSERT_TRUE(g_bat.cfg.enabled);
    TEST_ASSERT_TRUE(g_bat.cfg.cutoff_hold_ms >= g_bat.cfg.warn_hold_ms);
    TEST_ASSERT_FALSE(g_bat.known);
    TEST_ASSERT_FALSE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
}

/* ---- the estimate ---------------------------------------------------------------------- */

static void test_unknown_without_readings(void)
{
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);
    TEST_ASSERT_EQUAL_UINT8(0, g_bat.sources);
    TEST_ASSERT_EQUAL_UINT16(0, g_bat.pack_x100);
    TEST_ASSERT_EQUAL_UINT16(0, g_bat.cell_mv);
}

static void test_zero_reading_is_no_data(void)
{
    br_battery_sample(&g_bat, 0, 0, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);

    /* A 0 after a real reading doesn't replace it either. */
    br_battery_sample(&g_bat, 0, V_FULL, g_now);
    br_battery_sample(&g_bat, 0, 0, g_now + 10U);
    br_battery_update(&g_bat, g_now + 10U);
    TEST_ASSERT_TRUE(g_bat.known);
    TEST_ASSERT_EQUAL_UINT16(V_FULL, g_bat.pack_x100);
}

static void test_slot_out_of_range_ignored(void)
{
    br_battery_sample(&g_bat, BR_BATTERY_SLOTS, V_FULL, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);
}

static void test_median_one_slot(void)
{
    br_battery_sample(&g_bat, 7, 4740, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_TRUE(g_bat.known);
    TEST_ASSERT_EQUAL_UINT8(1, g_bat.sources);
    TEST_ASSERT_EQUAL_UINT16(4740, g_bat.pack_x100);
    TEST_ASSERT_EQUAL_UINT16(3950, g_bat.cell_mv); /* 47.40 V / 12 */
}

static void test_median_two_slots_is_their_mean(void)
{
    br_battery_sample(&g_bat, 0, 4700, g_now);
    br_battery_sample(&g_bat, 9, 4801, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT8(2, g_bat.sources);
    TEST_ASSERT_EQUAL_UINT16(4750, g_bat.pack_x100); /* (4700 + 4801) / 2, truncated */
}

static void test_median_three_slots_ignores_one_outlier(void)
{
    br_battery_sample(&g_bat, 2, 4800, g_now);
    br_battery_sample(&g_bat, 3, 100, g_now); /* a board reading nonsense low */
    br_battery_sample(&g_bat, 4, 4790, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT16(4790, g_bat.pack_x100);

    br_battery_sample(&g_bat, 3, 65535, g_now); /* ...or nonsense high */
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT16(4800, g_bat.pack_x100);
}

static void test_median_ten_slots(void)
{
    /* Unsorted, with four bad boards: two far low, two far high. */
    const uint16_t v[BR_BATTERY_SLOTS] = {4805, 1200, 4795, 6000, 4800, 4810, 900, 4790, 6500, 4802};
    for (unsigned i = 0; i < BR_BATTERY_SLOTS; i++)
    {
        br_battery_sample(&g_bat, i, v[i], g_now);
    }
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT8(10, g_bat.sources);
    /* Sorted: 900 1200 4790 4795 4800 4802 4805 4810 6000 6500 -> (4800 + 4802) / 2. */
    TEST_ASSERT_EQUAL_UINT16(4801, g_bat.pack_x100);
    TEST_ASSERT_EQUAL_UINT16(4000, g_bat.cell_mv); /* 48.01 V / 12 = 4000.8, truncated */
    /* The stored readings are untouched by the sort. */
    TEST_ASSERT_EQUAL_HEX16_ARRAY(v, g_bat.vbus_x100, BR_BATTERY_SLOTS);
}

static void test_stale_readings_dropped(void)
{
    br_battery_sample(&g_bat, 0, 3000, g_now); /* will go stale */
    g_now += 1000U;
    br_battery_sample(&g_bat, 1, 4800, g_now);
    br_battery_sample(&g_bat, 2, 4810, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT8(3, g_bat.sources);
    TEST_ASSERT_EQUAL_UINT16(4800, g_bat.pack_x100);

    /* Slot 0 is now exactly BR_BATTERY_SAMPLE_MAX_AGE_MS old: still in. */
    g_now += BR_BATTERY_SAMPLE_MAX_AGE_MS - 1000U;
    br_battery_sample(&g_bat, 1, 4800, g_now);
    br_battery_sample(&g_bat, 2, 4810, g_now);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT8(3, g_bat.sources);

    /* 1 ms later it's out, and the median is of the two fresh ones. */
    g_now += 1U;
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT8(2, g_bat.sources);
    TEST_ASSERT_EQUAL_UINT16(4805, g_bat.pack_x100);
    TEST_ASSERT_EQUAL_UINT16(0, g_bat.vbus_x100[0]); /* dropped for good */

    /* Everything stale: unknown again, all outputs 0. */
    g_now += BR_BATTERY_SAMPLE_MAX_AGE_MS;
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);
    TEST_ASSERT_EQUAL_UINT16(0, g_bat.pack_x100);
    TEST_ASSERT_EQUAL_UINT16(0, g_bat.cell_mv);
}

static void test_reading_stamped_after_update_clock_is_fresh(void)
{
    /* The CAN task stamped it 2 ms "after" the cycle task read its clock. */
    br_battery_sample(&g_bat, 0, V_FULL, g_now + 2U);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_TRUE(g_bat.known);
}

static void test_freshness_survives_clock_wrap(void)
{
    g_now = 0xFFFFFF00U;
    br_battery_sample(&g_bat, 0, V_FULL, g_now);
    g_now += 0x200U; /* wraps past zero: 512 ms old */
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_TRUE(g_bat.known);
    g_now += BR_BATTERY_SAMPLE_MAX_AGE_MS;
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);
}

/* ---- the levels and hold timers -------------------------------------------------------- */

static void test_full_pack_never_trips(void)
{
    hold(V_FULL, 10000U);
    TEST_ASSERT_FALSE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
}

static void test_level_boundaries(void)
{
    /* 42.00 V is exactly 3500 mV/cell: not below the warning. */
    hold(4200U, BR_BATTERY_WARN_HOLD_MS + 100U);
    TEST_ASSERT_EQUAL_UINT16(3500, g_bat.cell_mv);
    TEST_ASSERT_FALSE(g_bat.low);
    /* 41.99 V is 3499.17 mV/cell: below. */
    hold(4199U, BR_BATTERY_WARN_HOLD_MS + 5U);
    TEST_ASSERT_TRUE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
    /* 39.60 V is exactly 3300 mV/cell: not below the cut-off. */
    hold(3960U, BR_BATTERY_CUTOFF_HOLD_MS + 100U);
    TEST_ASSERT_FALSE(g_bat.cutoff);
    hold(3959U, BR_BATTERY_CUTOFF_HOLD_MS + 5U);
    TEST_ASSERT_TRUE(g_bat.cutoff);
}

static void test_brief_dips_do_not_trip(void)
{
    /* Sag while stepping: 1 s down at cut-off level, 0.5 s back up, over and
     * over. Each dip is shorter than either hold. */
    for (unsigned k = 0; k < 20U; k++)
    {
        hold(V_CUTOFF, BR_BATTERY_WARN_HOLD_MS - 500U);
        hold(V_FULL, 500U);
    }
    TEST_ASSERT_FALSE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
}

static void test_one_reading_above_restarts_the_timer(void)
{
    hold(V_WARN, BR_BATTERY_WARN_HOLD_MS - 10U);
    step(V_FULL); /* a single update above the level */
    hold(V_WARN, BR_BATTERY_WARN_HOLD_MS - 10U);
    TEST_ASSERT_FALSE(g_bat.low);
    hold(V_WARN, 10U);
    TEST_ASSERT_TRUE(g_bat.low);
}

static void test_sustained_warning_sets_low_only(void)
{
    hold(V_WARN, BR_BATTERY_WARN_HOLD_MS - 5U);
    TEST_ASSERT_FALSE(g_bat.low);
    hold(V_WARN, 5U);
    TEST_ASSERT_TRUE(g_bat.low);
    hold(V_WARN, 10000U);
    TEST_ASSERT_FALSE(g_bat.cutoff); /* 3.46 V/cell never cuts off */
}

static void test_sustained_cutoff_sets_both(void)
{
    hold(V_CUTOFF, BR_BATTERY_WARN_HOLD_MS);
    TEST_ASSERT_TRUE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
    hold(V_CUTOFF, BR_BATTERY_CUTOFF_HOLD_MS - BR_BATTERY_WARN_HOLD_MS - 5U);
    TEST_ASSERT_FALSE(g_bat.cutoff);
    hold(V_CUTOFF, 5U);
    TEST_ASSERT_TRUE(g_bat.cutoff);
    TEST_ASSERT_TRUE(g_bat.low);
}

static void test_cutoff_alone_implies_low(void)
{
    /* Warning hold longer than the cut-off's: the cut-off still raises low. */
    br_battery_config_t c;
    br_battery_default_config(&c);
    c.warn_hold_ms = 60000U;
    c.cutoff_hold_ms = 100U;
    br_battery_init(&g_bat, &c);
    hold(V_CUTOFF, 100U);
    TEST_ASSERT_TRUE(g_bat.cutoff);
    TEST_ASSERT_TRUE(g_bat.low);
}

static void test_very_low_readings_trip(void)
{
    /* A deeply discharged pack (2.0 V/cell, below the boards' own 30 V
     * undervoltage) is real, not "implausible". */
    hold(2400U, BR_BATTERY_CUTOFF_HOLD_MS);
    TEST_ASSERT_TRUE(g_bat.cutoff);
}

static void test_flags_latch_until_reinit(void)
{
    hold(V_CUTOFF, BR_BATTERY_CUTOFF_HOLD_MS);
    TEST_ASSERT_TRUE(g_bat.cutoff);
    /* The pack recovers at rest, or the readings stop: still latched. */
    hold(V_FULL, 10000U);
    TEST_ASSERT_TRUE(g_bat.low);
    TEST_ASSERT_TRUE(g_bat.cutoff);
    g_now += 60000U;
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);
    TEST_ASSERT_TRUE(g_bat.cutoff);
    /* Only a reboot clears them. */
    setUp();
    TEST_ASSERT_FALSE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
}

static void test_warning_latches_too(void)
{
    hold(V_WARN, BR_BATTERY_WARN_HOLD_MS);
    TEST_ASSERT_TRUE(g_bat.low);
    hold(V_FULL, 10000U); /* resting pack bounces back above 3.5 V */
    TEST_ASSERT_TRUE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);
}

static void test_unknown_gap_restarts_the_timers(void)
{
    hold(V_CUTOFF, BR_BATTERY_WARN_HOLD_MS - 100U);
    /* The readings go stale for a while (no answers). */
    g_now += BR_BATTERY_SAMPLE_MAX_AGE_MS + 1U;
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_FALSE(g_bat.known);
    /* Low again, but only briefly: the time before the gap doesn't count. */
    hold(V_CUTOFF, BR_BATTERY_WARN_HOLD_MS - 100U);
    TEST_ASSERT_FALSE(g_bat.low);
}

static void test_stale_low_reading_cannot_hold_a_trip(void)
{
    /* One board read low once and then went quiet; the others are fine. */
    br_battery_sample(&g_bat, 0, V_CUTOFF, g_now);
    for (uint32_t t = 0; t < 10000U; t += 5U)
    {
        g_now += 5U;
        for (unsigned i = 1; i < BR_BATTERY_SLOTS; i++)
        {
            br_battery_sample(&g_bat, i, V_FULL, g_now);
        }
        br_battery_update(&g_bat, g_now);
    }
    TEST_ASSERT_FALSE(g_bat.low);
    TEST_ASSERT_EQUAL_UINT16(V_FULL, g_bat.pack_x100);
}

static void test_minority_of_low_boards_cannot_trip(void)
{
    /* 4 of 10 boards read cut-off level for a long time; the pack is fine. */
    for (uint32_t t = 0; t < 10000U; t += 5U)
    {
        g_now += 5U;
        for (unsigned i = 0; i < BR_BATTERY_SLOTS; i++)
        {
            br_battery_sample(&g_bat, i, i < 4U ? V_CUTOFF : V_FULL, g_now);
        }
        br_battery_update(&g_bat, g_now);
    }
    TEST_ASSERT_FALSE(g_bat.low);
}

/* ---- disabled (bench) ------------------------------------------------------------------ */

static void test_disabled_reports_but_never_trips(void)
{
    br_battery_set_enabled(&g_bat, false);
    hold(3600U, 20000U); /* a 36 V bench supply: 3.0 V/cell */
    TEST_ASSERT_TRUE(g_bat.known);
    TEST_ASSERT_EQUAL_UINT16(3600, g_bat.pack_x100);
    TEST_ASSERT_EQUAL_UINT16(3000, g_bat.cell_mv);
    TEST_ASSERT_FALSE(g_bat.low);
    TEST_ASSERT_FALSE(g_bat.cutoff);

    /* Turning it back on starts the hold from then, not from the past. */
    br_battery_set_enabled(&g_bat, true);
    hold(3600U, BR_BATTERY_WARN_HOLD_MS - 5U);
    TEST_ASSERT_FALSE(g_bat.low);
    hold(3600U, 5U);
    TEST_ASSERT_TRUE(g_bat.low);
}

static void test_zero_cells_does_not_divide_by_zero(void)
{
    br_battery_config_t c;
    br_battery_default_config(&c);
    c.cells = 0;
    br_battery_init(&g_bat, &c);
    all(4800U);
    br_battery_update(&g_bat, g_now);
    TEST_ASSERT_EQUAL_UINT16(48000, g_bat.cell_mv); /* treated as 1 cell */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults);
    RUN_TEST(test_unknown_without_readings);
    RUN_TEST(test_zero_reading_is_no_data);
    RUN_TEST(test_slot_out_of_range_ignored);
    RUN_TEST(test_median_one_slot);
    RUN_TEST(test_median_two_slots_is_their_mean);
    RUN_TEST(test_median_three_slots_ignores_one_outlier);
    RUN_TEST(test_median_ten_slots);
    RUN_TEST(test_stale_readings_dropped);
    RUN_TEST(test_reading_stamped_after_update_clock_is_fresh);
    RUN_TEST(test_freshness_survives_clock_wrap);
    RUN_TEST(test_full_pack_never_trips);
    RUN_TEST(test_level_boundaries);
    RUN_TEST(test_brief_dips_do_not_trip);
    RUN_TEST(test_one_reading_above_restarts_the_timer);
    RUN_TEST(test_sustained_warning_sets_low_only);
    RUN_TEST(test_sustained_cutoff_sets_both);
    RUN_TEST(test_cutoff_alone_implies_low);
    RUN_TEST(test_very_low_readings_trip);
    RUN_TEST(test_flags_latch_until_reinit);
    RUN_TEST(test_warning_latches_too);
    RUN_TEST(test_unknown_gap_restarts_the_timers);
    RUN_TEST(test_stale_low_reading_cannot_hold_a_trip);
    RUN_TEST(test_minority_of_low_boards_cannot_trip);
    RUN_TEST(test_disabled_reports_but_never_trips);
    RUN_TEST(test_zero_cells_does_not_divide_by_zero);
    return UNITY_END();
}
