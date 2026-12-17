/**
 * @file battery.c
 * @brief Battery guard: see battery.h.
 */
#include "bridge/battery.h"

#include <string.h>

void br_battery_default_config(br_battery_config_t *c)
{
    c->cells = (uint8_t)BR_BATTERY_CELLS;
    c->warn_mv = (uint16_t)BR_BATTERY_WARN_MV;
    c->cutoff_mv = (uint16_t)BR_BATTERY_CUTOFF_MV;
    c->warn_hold_ms = BR_BATTERY_WARN_HOLD_MS;
    c->cutoff_hold_ms = BR_BATTERY_CUTOFF_HOLD_MS;
    c->max_age_ms = BR_BATTERY_SAMPLE_MAX_AGE_MS;
    c->enabled = true;
}

void br_battery_init(br_battery_t *bat, const br_battery_config_t *cfg)
{
    memset(bat, 0, sizeof *bat);
    bat->cfg = *cfg;
    if (bat->cfg.cells == 0U)
    {
        bat->cfg.cells = 1U; /* never divide by zero, whatever the caller passed */
    }
}

void br_battery_set_enabled(br_battery_t *bat, bool enabled)
{
    bat->cfg.enabled = enabled;
}

void br_battery_sample(br_battery_t *bat, unsigned slot, uint16_t vbus_x100, uint32_t now_ms)
{
    if (slot >= BR_BATTERY_SLOTS || vbus_x100 == 0U)
    {
        return;
    }
    bat->vbus_x100[slot] = vbus_x100;
    bat->vbus_ms[slot] = now_ms;
}

/*
 * Signed difference, as in targets_fresh() (bridge.c): a reading stamped by
 * the CAN task a moment after the cycle task read its clock is fresh, and the
 * 49.7-day wrap is handled. A stale reading is dropped for good, so it can't
 * look fresh again 24.8 days later.
 */
static bool reading_fresh(const br_battery_t *bat, unsigned slot, uint32_t now_ms)
{
    return (int32_t)(now_ms - bat->vbus_ms[slot]) <= (int32_t)bat->cfg.max_age_ms;
}

/** Median of n values (n >= 1), sorted in place. Even n: mean of the middle two. */
static uint16_t median(uint16_t *v, unsigned n)
{
    for (unsigned i = 1; i < n; i++) /* insertion sort: at most 10 values */
    {
        const uint16_t x = v[i];
        unsigned j = i;
        while (j > 0U && v[j - 1U] > x)
        {
            v[j] = v[j - 1U];
            j--;
        }
        v[j] = x;
    }
    if ((n & 1U) != 0U)
    {
        return v[n / 2U];
    }
    return (uint16_t)(((uint32_t)v[n / 2U - 1U] + v[n / 2U]) / 2U);
}

/**
 * One hold timer. Returns true once `below` has held on every call for at
 * least hold_ms; any call with `below` false restarts it.
 */
static bool held(bool below, bool *pending, uint32_t *since, uint32_t now_ms, uint32_t hold_ms)
{
    if (!below)
    {
        *pending = false;
        return false;
    }
    if (!*pending)
    {
        *pending = true;
        *since = now_ms;
    }
    return (uint32_t)(now_ms - *since) >= hold_ms;
}

void br_battery_update(br_battery_t *bat, uint32_t now_ms)
{
    uint16_t v[BR_BATTERY_SLOTS];
    unsigned n = 0;
    for (unsigned i = 0; i < BR_BATTERY_SLOTS; i++)
    {
        if (bat->vbus_x100[i] == 0U)
        {
            continue;
        }
        if (!reading_fresh(bat, i, now_ms))
        {
            bat->vbus_x100[i] = 0U;
            continue;
        }
        v[n++] = bat->vbus_x100[i];
    }

    bat->sources = (uint8_t)n;
    if (n == 0U)
    {
        /* Unknown: report nothing, decide nothing. The timers restart, so a
         * dip seen before the gap and one after it never add up to a hold. */
        bat->known = false;
        bat->pack_x100 = 0U;
        bat->cell_mv = 0U;
        bat->below_warn = false;
        bat->below_cutoff = false;
        return;
    }

    bat->known = true;
    bat->pack_x100 = median(v, n);
    /* Truncating is exact for the comparisons below: floor(x) < level iff
     * x < level, for a whole-mV level. */
    const uint32_t cell = (uint32_t)bat->pack_x100 * 10U / bat->cfg.cells;
    bat->cell_mv = (uint16_t)(cell > 0xFFFFU ? 0xFFFFU : cell);

    const bool guard_on = bat->cfg.enabled;
    if (held(guard_on && bat->cell_mv < bat->cfg.warn_mv, &bat->below_warn, &bat->below_warn_ms, now_ms,
             bat->cfg.warn_hold_ms))
    {
        bat->low = true;
    }
    if (held(guard_on && bat->cell_mv < bat->cfg.cutoff_mv, &bat->below_cutoff, &bat->below_cutoff_ms, now_ms,
             bat->cfg.cutoff_hold_ms))
    {
        bat->cutoff = true;
    }
    if (bat->cutoff)
    {
        bat->low = true;
    }
}

bool br_battery_below_cutoff_now(const br_battery_t *bat)
{
    return bat->cfg.enabled && bat->known && bat->cell_mv < bat->cfg.cutoff_mv;
}
