/**
 * @file mc_calib.h
 * @brief Motor calibration, run step by step from the 20 kHz control ISR.
 *
 * Sequence (about 7.5 s; the joint must be free to turn about 10 degrees):
 *  1. R_LOW / R_HIGH: an integral-only loop sets the d-axis voltage at
 *     theta = 0 to hold I/2 and then I. R = dV / dI between the two points,
 *     which cancels the (roughly constant) dead-time voltage error.
 *  2. L: on top of the I operating point, the voltage steps +-V_L every two
 *     periods. Over a period where the applied voltage did not change,
 *     di = V_L * Ts / L. L = V_L * Ts / mean(sign * di).
 *  3. ALIGN: closed-loop d-axis current I at theta = 0 for 0.5 s.
 *  4. SWEEP_FWD1: the commanded angle turns 4 electrical revolutions forward.
 *     Pole pairs = 4 * 2*pi / |encoder travel|, direction = sign of travel.
 *  5. SWEEP_BWD + SWEEP_FWD2: back and forth again, averaging the electrical
 *     offset as a unit vector, so rotor lag in each direction cancels.
 * Results: pole pairs, direction, offset, phase R and L.
 */
#ifndef CONTROL_MC_CALIB_H
#define CONTROL_MC_CALIB_H

#include <stdbool.h>
#include <stdint.h>

#include "control/mc_math.h"
#include "control/mc_pi.h"

typedef enum
{
    MC_CAL_PHASE_IDLE = 0,
    MC_CAL_PHASE_R_LOW,
    MC_CAL_PHASE_R_HIGH,
    MC_CAL_PHASE_L,
    MC_CAL_PHASE_ALIGN,
    MC_CAL_PHASE_SWEEP_FWD1,
    MC_CAL_PHASE_SWEEP_BWD,
    MC_CAL_PHASE_SWEEP_FWD2,
    MC_CAL_PHASE_DONE,
    MC_CAL_PHASE_FAILED,
} mc_cal_phase_t;

/** Result codes, reported in INFO page 1 byte 7. */
typedef enum
{
    MC_CAL_OK = 0,
    MC_CAL_ERR_CURRENT = 1,    /**< could not reach the test current (open phase?) */
    MC_CAL_ERR_R = 2,          /**< resistance out of range */
    MC_CAL_ERR_L = 3,          /**< inductance out of range */
    MC_CAL_ERR_ENCODER = 4,    /**< encoder invalid during the sweep */
    MC_CAL_ERR_NO_MOTION = 5,  /**< rotor did not follow the field */
    MC_CAL_ERR_POLE_PAIRS = 6, /**< not MC_EXPECTED_POLE_PAIRS */
    MC_CAL_ERR_OFFSET = 7,     /**< offset samples inconsistent */
    MC_CAL_ERR_ABORTED = 8,    /**< DISABLE or a fault stopped it */
    MC_CAL_NOT_RUN = 255,
} mc_cal_result_t;

/* Timing, in control periods at 20 kHz. */
#define MC_CAL_R_SETTLE   6000U  /**< 0.3 s */
#define MC_CAL_R_AVERAGE  2000U  /**< 0.1 s */
#define MC_CAL_L_SAMPLES  4000U  /**< 0.2 s */
#define MC_CAL_ALIGN      10000U /**< 0.5 s */
#define MC_CAL_SWEEP_EREV 4.0f   /**< electrical revolutions per sweep */
#define MC_CAL_SWEEP_HZ   2.0f   /**< electrical revolutions per second */
#define MC_CAL_R_KI       20.0f  /**< V/(A*s), integral-only loop for the R step */
#define MC_CAL_L_VOLTS    0.5f   /**< +- step for the L measurement */
#define MC_CAL_PI_BW_HZ   200.0f /**< current loop bandwidth during align/sweep */

typedef struct
{
    /* Settings. */
    float i_cal;
    float ts;

    /* Progress. */
    mc_cal_phase_t phase;
    mc_cal_result_t result;
    uint32_t n;

    /* R measurement. */
    float vd;
    float acc_v;
    float acc_i;
    float v1, i1, v2, i2;

    /* L measurement. */
    float i_last;
    int8_t s_prev; /**< sign applied by the previous ISR */
    int8_t s_prev2;
    float acc_di;
    uint32_t n_di;

    /* Align / sweeps. */
    mc_current_pi_t pi;
    float theta_cmd;
    float mech_start;
    uint32_t enc_bad;
    float acc_sin, acc_cos;
    uint32_t n_off;

    /* Results. */
    float r_phase;
    float l_phase;
    uint8_t pole_pairs;
    int8_t dir;
    float offset;
    float pp_measured; /**< raw pole-pair estimate, for diagnostics */
} mc_calib_t;

/** Start a run with test current i_cal (A) and control period ts (s). */
void mc_calib_start(mc_calib_t *cal, float i_cal, float ts);

/** Stop a running calibration (DISABLE, fault). */
void mc_calib_abort(mc_calib_t *cal);

/**
 * One control period.
 * @param i_abc       measured phase currents (A)
 * @param enc_valid   this period brought a valid angle
 * @param mech_single mechanical angle of the last good frame (rad, single turn)
 * @param mech_multi  multi-turn mechanical position (rad)
 * @param vbus        bus voltage (V)
 * @param v_out       voltage vector to apply (alpha/beta, V)
 * @return phase after the step; DONE or FAILED end the run (apply zero voltage).
 */
mc_cal_phase_t mc_calib_step(mc_calib_t *cal, const float i_abc[3], bool enc_valid, float mech_single,
                             float mech_multi, float vbus, mc_ab_t *v_out);

#endif /* CONTROL_MC_CALIB_H */
