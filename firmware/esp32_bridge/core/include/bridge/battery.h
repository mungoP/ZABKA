/**
 * @file battery.h
 * @brief Battery guard: pack voltage from the motor boards' VBUS readings,
 *        a latched "sit down" warning and a latched cut-off.
 *
 * The pack (12S Li-ion, two 6S packs in series, 36-50.4 V) feeds the motor
 * boards directly. The BMS is not on the robot while it walks, so nothing
 * measures individual cells. Every motor board measures the pack voltage on
 * its VBUS input and reports it in INFO page 2 (can_protocol.h); this module
 * turns those readings into one pack estimate and decides when to warn and
 * when to cut off. No ESP-IDF in here: the host tests (test/test_battery)
 * run it directly.
 *
 * Estimate: the median of the latest reading from each board, counting only
 * readings at most max_age_ms old. The median keeps one board with a bad
 * divider or a noisy ADC from tripping (or masking) anything: with 10 boards,
 * 4 of them can read wrong in either direction and the estimate still sits
 * between two good ones. The cell voltage is pack / cells, an AVERAGE: the
 * bridge can't see a single weak cell, which is why the levels are well above
 * the cells' real limit and the pack is charged to ~80 % before walking.
 *
 * Levels: the average cell must sit below the warning level continuously for
 * warn_hold_ms to set low, and below the cut-off level for cutoff_hold_ms to
 * set cutoff. The hold times ride out the sag while the legs pull current
 * (a step, a landing); the readings are single ADC samples, so they include
 * that sag and the PWM ripple. A reading above a level restarts its timer.
 * Any reading below a level counts, however low: a deeply discharged pack
 * must trip, so no low value is thrown out as "implausible". A reading of 0
 * means the board has nothing to report and is ignored.
 *
 * Both flags latch until reboot. A resting pack recovers a few hundred mV
 * per cell once the load comes off, so an unlatched warning would let the Pi
 * stand back up, sag, sit, recover... on a nearly empty pack.
 */
#ifndef BRIDGE_BATTERY_H
#define BRIDGE_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

#include "zabka/bridge_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Defaults (docs/system_architecture.md, "Power") --------------------------------- */

#define BR_BATTERY_CELLS     12U   /**< 12S: two 6S packs in series */
#define BR_BATTERY_WARN_MV   3500U /**< average cell below this: sit down (ZB_IN_BATTERY_LOW) */
#define BR_BATTERY_CUTOFF_MV 3300U /**< average cell below this: latch STOPPED (ZB_STOP_BATTERY) */
/** The warning needs the cell below BR_BATTERY_WARN_MV this long, unbroken. */
#define BR_BATTERY_WARN_HOLD_MS 2000U
/** The cut-off needs the cell below BR_BATTERY_CUTOFF_MV this long, unbroken. */
#define BR_BATTERY_CUTOFF_HOLD_MS 3000U
/**
 * A board's reading drops out of the median when it is older than this.
 * Each board is asked every 500 ms while RUNNING and every 50 ms while
 * STOPPED (bridge.h), so this rides out three missed answers.
 */
#define BR_BATTERY_SAMPLE_MAX_AGE_MS 2000U

/** One reading slot per joint slot (one motor board each). */
#define BR_BATTERY_SLOTS ZB_JOINTS

typedef struct
{
    uint8_t cells;           /**< cells in series; 0 is treated as 1 */
    uint16_t warn_mv;        /**< per cell */
    uint16_t cutoff_mv;      /**< per cell */
    uint32_t warn_hold_ms;   /**< below warn_mv this long sets low */
    uint32_t cutoff_hold_ms; /**< below cutoff_mv this long sets cutoff */
    uint32_t max_age_ms;     /**< older readings leave the median */
    bool enabled;            /**< false: estimate and report only, never set low/cutoff */
} br_battery_config_t;

/**
 * Guard state. Read the outputs directly; change it only through the
 * functions below.
 */
typedef struct
{
    br_battery_config_t cfg;

    /* Latest reading per slot. */
    uint16_t vbus_x100[BR_BATTERY_SLOTS]; /**< 10 mV; 0 = no reading yet */
    uint32_t vbus_ms[BR_BATTERY_SLOTS];   /**< when it arrived */

    /* Outputs of the last br_battery_update(). */
    bool known;         /**< at least one fresh reading: pack_x100/cell_mv are real */
    uint8_t sources;    /**< fresh readings in the median */
    uint16_t pack_x100; /**< pack, 10 mV (0 when unknown) */
    uint16_t cell_mv;   /**< average cell, mV (0 when unknown) */
    bool low;           /**< latched: average cell below warn_mv for warn_hold_ms */
    bool cutoff;        /**< latched: below cutoff_mv for cutoff_hold_ms (implies low) */

    /* Hold timers. */
    bool below_warn;
    uint32_t below_warn_ms;
    bool below_cutoff;
    uint32_t below_cutoff_ms;
} br_battery_t;

/** Fill c with the BR_BATTERY_* defaults, guard enabled. */
void br_battery_default_config(br_battery_config_t *c);

/** Start with no readings, nothing latched. */
void br_battery_init(br_battery_t *bat, const br_battery_config_t *cfg);

/**
 * Turn the guard on or off. Off still estimates and reports; it only stops
 * low/cutoff from being set. Meant for start-up (a bench supply below the
 * cut-off); it does not clear a flag that has already latched.
 */
void br_battery_set_enabled(br_battery_t *bat, bool enabled);

/**
 * Store one board's VBUS reading (INFO page 2, 10 mV). A reading of 0 is
 * ignored, and so is a slot out of range.
 */
void br_battery_sample(br_battery_t *bat, unsigned slot, uint16_t vbus_x100, uint32_t now_ms);

/**
 * Recompute the estimate from the fresh readings and run the hold timers.
 * Call once per cycle. With no fresh reading the estimate is unknown: the
 * outputs read 0, the timers restart, and latched flags stay as they are.
 */
void br_battery_update(br_battery_t *bat, uint32_t now_ms);

/**
 * True when the guard is on and the last estimate is already below the
 * cut-off, hold time or not. ARM checks this so a reboot on a flat pack
 * can't stand the robot up for the cut-off hold time before it trips.
 */
bool br_battery_below_cutoff_now(const br_battery_t *bat);

#ifdef __cplusplus
}
#endif

#endif /* BRIDGE_BATTERY_H */
