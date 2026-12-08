/**
 * @file mc_faults.h
 * @brief Fault codes, safety limits, fault checks, I2t model and derating.
 *
 * Every limit comes from firmware/motor_controller/README.md, "Motors and
 * safety limits". Voltage and temperature limits can be overridden at build
 * time (e.g. -DMC_VBUS_UV_V=10.0f for a low-voltage bench supply); the motor
 * current limits cannot.
 */
#ifndef CONTROL_MC_FAULTS_H
#define CONTROL_MC_FAULTS_H

/* stdint.h first, in its own block so clang-format keeps it there: newlib's
 * stdatomic.h uses int_least8_t etc. without including it. GCC never sees
 * that header (its own stdatomic.h wins), but clangd does. */
#include <stdint.h>

#include <stdatomic.h>
#include <stdbool.h>

#include "zabka/can_protocol.h"

/**
 * Fault codes. The number is also the LED blink count and the CAN fault byte,
 * so never renumber; only append.
 */
typedef enum
{
    MC_FAULT_NONE = 0,
    MC_FAULT_OVERCURRENT = 1,    /**< a phase above I_TRIP_A in the 20 kHz ISR */
    MC_FAULT_VBUS_OV = 2,        /**< VBUS above VBUS_OV_V */
    MC_FAULT_VBUS_UV = 3,        /**< VBUS below VBUS_UV_V with the power stage active */
    MC_FAULT_FET_OVERTEMP = 4,   /**< TH1 above FET_TEMP_TRIP */
    MC_FAULT_MOTOR_OVERTEMP = 5, /**< J3 NTC above MOTOR_TEMP_TRIP (only if fitted) */
    MC_FAULT_I2T = 6,            /**< I2t accumulator above I2T_LIMIT */
    MC_FAULT_ENCODER = 7,        /**< AS5047P bad frames / diagnostics */
    MC_FAULT_CURRENT_SENSE = 8,  /**< ADC rail or offset out of range */
    MC_FAULT_DRIVER_NFAULT = 9,  /**< nFAULT -> TIM1_BKIN hardware break */
    MC_FAULT_DRIVER_STATUS = 10, /**< STATUS: VDS_P, THSD, VCC_UVLO, RESET, or unlocked while armed */
    MC_FAULT_DRIVER_I2C = 11,    /**< 3 failed STATUS reads in a row while armed */
    MC_FAULT_NTC = 12,           /**< FET NTC (or fitted motor NTC) open or shorted */
    MC_FAULT_WATCHDOG = 13,      /**< came up after an IWDG reset */
    MC_FAULT_HARDFAULT = 14,     /**< HardFault / MemManage / BusFault / UsageFault */
    MC_FAULT_SYSTEM = 15,        /**< NMI, clock failure, flash ECC, TIM1 system break */
    MC_FAULT_ISR_OVERRUN = 16,   /**< control ISR missed a PWM period */
    MC_FAULT_INTERNAL = 17,      /**< firmware consistency check failed */
    MC_FAULT_COUNT
} mc_fault_t;

/* ---- Motor current limits (README "Current limits") ------------------- */

typedef struct
{
    float i_cont;    /**< A, continuous; I2t cools toward this */
    float i_limit;   /**< A, clamp on the commanded current vector */
    float i2t_limit; /**< A^2*s, (I_LIMIT^2 - I_CONT^2) * 2 s */
    float i_trip;    /**< A, instantaneous phase-current fault */
    float kt;        /**< N*m/A (motor side), 8.27/KV estimate */
} mc_motor_limits_t;

/** Indexed by zc_variant_t. */
extern const mc_motor_limits_t mc_motor_limits[ZC_VARIANT_COUNT];

/* ---- Voltage, temperature and sensor limits (README) ------------------ */

#ifndef MC_VBUS_REGEN_V
#define MC_VBUS_REGEN_V 53.0f /**< start cutting braking current */
#endif
#ifndef MC_VBUS_OV_V
#define MC_VBUS_OV_V 58.0f
#endif
#ifndef MC_VBUS_UV_V
#define MC_VBUS_UV_V 30.0f /**< fault only while the power stage is active */
#endif
/** FAULT-state exception: phase short (all low sides on) to stop the motor
 *  pumping the bus toward the STSPIN32G4's 75 V maximum (DS13630 Table 2). */
#ifndef MC_VBUS_PHASE_SHORT_ON_V
#define MC_VBUS_PHASE_SHORT_ON_V 65.0f
#endif
#ifndef MC_VBUS_PHASE_SHORT_OFF_V
#define MC_VBUS_PHASE_SHORT_OFF_V 60.0f
#endif
/** Samples (20 kHz) VBUS must stay above the ON level before shorting: 1 ms. */
#define MC_PHASE_SHORT_QUALIFY 20U

#ifndef MC_FET_TEMP_WARN_C
#define MC_FET_TEMP_WARN_C 80.0f
#endif
#ifndef MC_FET_TEMP_TRIP_C
#define MC_FET_TEMP_TRIP_C 100.0f
#endif
#ifndef MC_MOTOR_TEMP_WARN_C
#define MC_MOTOR_TEMP_WARN_C 80.0f
#endif
#ifndef MC_MOTOR_TEMP_TRIP_C
#define MC_MOTOR_TEMP_TRIP_C 100.0f
#endif

#define MC_ADC_RAIL_LOW   50U   /**< current-sense reading below this: saturated */
#define MC_ADC_RAIL_HIGH  4045U /**< ... or above this */
#define MC_NTC_OPEN_RAW   4050U /**< NTC to GND with pull-up: open reads full scale */
#define MC_NTC_SHORT_RAW  10U   /**< shorted reads ~0 */

/* ---- Stop-state behaviour ---------------------------------------------- */

/** DAMPING: torque = -MC_DAMPING_KD * velocity (joint side, N*m*s/rad), with
 *  the current clamped to I_CONT_A. "Small Kd" per the roadmap. */
#ifndef MC_DAMPING_KD
#define MC_DAMPING_KD 1.0f
#endif
/** ARMED with no valid COMMAND for this long -> DAMPING. */
#define MC_CAN_TIMEOUT_MS 50U

/* ---- First-fault latch ------------------------------------------------- */

/** Holds the first fault since boot. Safe from any context (ISR, fault handler). */
typedef struct
{
    atomic_uint code;
} mc_fault_latch_t;

void mc_fault_latch_init(mc_fault_latch_t *latch);

/** Record a fault if none is recorded yet. @return true if this call won. */
bool mc_fault_latch_set(mc_fault_latch_t *latch, mc_fault_t code);

mc_fault_t mc_fault_latch_get(mc_fault_latch_t *latch);

/* ---- I2t ---------------------------------------------------------------- */

typedef struct
{
    float accum; /**< A^2*s above the continuous rating, >= 0 */
} mc_i2t_t;

/** accum += (i^2 - i_cont^2) * dt, floored at 0. */
void mc_i2t_update(mc_i2t_t *m, float i_sq, float i_cont, float dt);

/** accum / limit (0 = cold, 1 = trip). */
float mc_i2t_fraction(const mc_i2t_t *m, const mc_motor_limits_t *lim);

/**
 * Current clamp from the I2t state: I_LIMIT up to half the budget, then a
 * linear ramp down to I_CONT at the full budget. Holding the clamp at I_CONT
 * stops the accumulator growing, so normal saturation derates instead of
 * faulting; the fault still catches current the clamp does not control.
 */
float mc_i2t_current_limit(const mc_i2t_t *m, const mc_motor_limits_t *lim);

/* ---- Derating ------------------------------------------------------------ */

/** 1 at or below warn, 0 at or above trip, linear between. NaN -> 0. */
float mc_temp_derate(float t_c, float warn_c, float trip_c);

/** Braking-current scale: 1 at or below VBUS_REGEN_V, 0 at VBUS_OV_V. */
float mc_regen_scale(float vbus);

/* ---- Checks -------------------------------------------------------------- */

/** Any phase above i_trip in magnitude (or non-finite) -> OVERCURRENT. */
mc_fault_t mc_check_phase_currents(const float i_abc[3], float i_trip);

/** Saturated current-sense reading -> CURRENT_SENSE. */
mc_fault_t mc_check_adc_rail(uint16_t raw);

/** VBUS above OV -> VBUS_OV (any state; checked at 20 kHz). */
mc_fault_t mc_check_vbus_ov(float vbus);

typedef struct
{
    float vbus;
    uint16_t fet_raw;
    uint16_t motor_raw;
    float fet_c;
    float motor_c;
    bool motor_ntc_fitted;
    bool power_stage_active; /**< ARMED, DAMPING or CALIBRATING */
} mc_slow_meas_t;

/** 1 kHz checks: VBUS UV (active only), NTC open/short, over-temperature. */
mc_fault_t mc_check_slow(const mc_slow_meas_t *m);

/* ---- FAULT-state phase short ------------------------------------------- */

typedef struct
{
    bool active;
    uint32_t over_count;
} mc_phase_short_t;

/**
 * Call every control period while in FAULT. Turns on after VBUS has been
 * above MC_VBUS_PHASE_SHORT_ON_V for MC_PHASE_SHORT_QUALIFY samples in a row,
 * off again once VBUS drops below MC_VBUS_PHASE_SHORT_OFF_V.
 * @return true while the phase short should be applied.
 */
bool mc_phase_short_update(mc_phase_short_t *ps, float vbus);

#endif /* CONTROL_MC_FAULTS_H */
