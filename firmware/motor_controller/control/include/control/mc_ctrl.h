/**
 * @file mc_ctrl.h
 * @brief The control core as the hardware sees it: one call per PWM period
 *        (mc_ctrl_fast) and one per millisecond (mc_ctrl_slow).
 *
 * board/ and app/ only move numbers in and out: raw ADC counts and the encoder
 * frame go in; a PWM mode, three duties and an optional fault to trip come
 * out. Everything in between is here, in plain C, so it runs in the host tests.
 *
 * Concurrency (Cortex-M4, single core, nested interrupts):
 *  - mc_ctrl_fast() runs in the control ISR (highest priority after the TIM1
 *    break). It is the ONLY writer of `state`, the estimators and the
 *    published measurements.
 *  - mc_ctrl_slow() runs in a lower-priority 1 kHz interrupt.
 *  - The CAN receive interrupt (between the two) posts requests and commands.
 *  - The main loop changes `cfg` only while IDLE (config, calibration save).
 *  Requests are an atomic bit mask; COMMAND frames go through a two-slot
 *  mailbox that relies on the consumer (control ISR) preempting the producer
 *  (CAN ISR), never the other way round.
 */
#ifndef CONTROL_MC_CTRL_H
#define CONTROL_MC_CTRL_H

/* stdint.h first, in its own block so clang-format keeps it there: newlib's
 * stdatomic.h uses int_least8_t etc. without including it. GCC never sees
 * that header (its own stdatomic.h wins), but clangd does. */
#include <stdint.h>

#include <stdatomic.h>
#include <stdbool.h>

#include "control/as5047p.h"
#include "control/mc_calib.h"
#include "control/mc_config.h"
#include "control/mc_faults.h"
#include "control/mc_math.h"
#include "control/mc_pi.h"
#include "control/mc_pll.h"
#include "control/mc_supervisor.h"
#include "zabka/can_protocol.h"

#define MC_PLL_BW_HZ            400.0f /**< velocity estimator bandwidth */
#define MC_CURRENT_BW_HZ        1000.0f /**< current loop bandwidth (from measured R, L) */
#define MC_PRECHARGE_PERIODS    20U    /**< 1 ms low sides on before the first PWM (1 uF via 100-200 Ohm) */
#define MC_CAL_CURRENT_FRACTION 0.5f   /**< calibration current = this x I_CONT_A */

typedef enum
{
    MC_PWM_OFF = 0,       /**< MOE = 0: all six gate inputs driven low (OSSI = 1, OIS = 0) */
    MC_PWM_LOW_SIDES = 1, /**< MOE = 1, every high side off and every low side on */
    MC_PWM_ACTIVE = 2,    /**< MOE = 1, centre-aligned PWM at the given duties */
} mc_pwm_mode_t;

typedef struct
{
    uint16_t i_raw[3]; /**< phase U, V, W current-sense ADC counts (injected, at the PWM peak) */
    uint16_t vbus_raw; /**< VBUS ADC counts (injected, same trigger) */
    uint16_t enc_frame; /**< 16-bit frame received from the AS5047P this period */
    bool enc_xfer_ok;   /**< SPI transfer completed */
} mc_fast_in_t;

typedef struct
{
    mc_pwm_mode_t mode;
    float duty[3];   /**< high-side on fraction, MC_PWM_ACTIVE only */
    mc_fault_t trip; /**< not NONE: kill the outputs now (board_fault_trip) */
} mc_fast_out_t;

typedef struct
{
    uint16_t fet_raw;     /**< TH1 (PA4, ADC2_IN17) */
    uint16_t motor_raw;   /**< J3 (PC0, ADC1_IN6) */
    uint16_t vrefint_raw; /**< VREFINT (ADC1_IN18) */
    uint16_t vrefint_cal; /**< factory VREFINT_CAL */
} mc_slow_in_t;

/** COMMAND mailbox: CAN ISR writes, control ISR reads. */
typedef struct
{
    zc_command_t buf[2];
    atomic_uint published; /**< index of the slot readers use */
    atomic_uint seq;       /**< bumped on every post */
} mc_cmd_mailbox_t;

typedef struct
{
    /* Configuration (main loop writes only while IDLE). */
    mc_config_t cfg;
    const mc_motor_limits_t *lim;
    float ts;

    /* Shared with other contexts. */
    mc_fault_latch_t *latch;
    atomic_uint requests;
    atomic_bool driver_ready;
    volatile float zero_request_value;
    mc_cmd_mailbox_t mbox;

    /* Current-sense chain. */
    float i_offset[3];
    bool offsets_ok;
    volatile float i_scale;    /**< A per count, signed */
    volatile float vbus_scale; /**< V per count */

    /* State, written only by mc_ctrl_fast(). */
    volatile zc_state_t state;
    uint32_t precharge_left;

    /* Estimators. */
    mc_encoder_t enc;
    mc_pll_t pll;

    /* Control. */
    mc_current_pi_t pi;
    float duty_prev[3];
    mc_calib_t cal;
    mc_i2t_t i2t;
    mc_phase_short_t ps;
    zc_command_t cmd;
    uint32_t cmd_seq;

    /* Joint zero (never stored in flash). */
    volatile bool zeroed;
    float zero_mech;
    float zero_joint;

    /* Published by mc_ctrl_fast(). */
    volatile float vbus;
    volatile float pos_joint;
    volatile float vel_joint;
    volatile float id;
    volatile float iq;
    volatile float i2t_frac;
    volatile bool derating;
    atomic_uint cal_done_seq;
    volatile uint8_t cal_result;

    /* Published by mc_ctrl_slow(). */
    volatile float temp_derate;
    volatile float fet_c;
    volatile float motor_c;

    /* mc_ctrl_slow() private. */
    uint32_t ms_since_cmd;
    uint32_t slow_seq_seen;
    zc_state_t slow_prev_state;

    /* Main loop private: last calibration result it has handled. */
    uint32_t cal_seen_seq;
} mc_ctrl_t;

/**
 * Initialise. Leaves BOOT for IDLE, or for FAULT if boot_fault is set (watchdog
 * or HardFault before this boot) or the latch already holds a fault.
 * Current offsets must still be set with mc_ctrl_set_offsets() before arming.
 */
void mc_ctrl_init(mc_ctrl_t *c, const mc_config_t *cfg, mc_fault_latch_t *latch, mc_fault_t boot_fault);

/** Main loop, IDLE only: switch to a new configuration (CONFIG, calibration). */
void mc_ctrl_apply_config(mc_ctrl_t *c, const mc_config_t *cfg);

/** Store zero-current offsets (counts). @return CURRENT_SENSE if out of range. */
mc_fault_t mc_ctrl_set_offsets(mc_ctrl_t *c, const float offsets[3]);

/** Command word for the next encoder SPI transfer. Call once per transfer. */
uint16_t mc_ctrl_encoder_command(mc_ctrl_t *c);

/** One PWM period. Control ISR only. */
void mc_ctrl_fast(mc_ctrl_t *c, const mc_fast_in_t *in, mc_fast_out_t *out);

/** One millisecond. @return a fault to trip, or NONE. */
mc_fault_t mc_ctrl_slow(mc_ctrl_t *c, const mc_slow_in_t *in);

/* ---- Called from the CAN ISR / main loop -------------------------------- */

void mc_ctrl_post(mc_ctrl_t *c, uint32_t requests);
void mc_ctrl_post_zero(mc_ctrl_t *c, float joint_rad);
void mc_ctrl_post_command(mc_ctrl_t *c, const zc_command_t *cmd);
void mc_ctrl_set_driver_ready(mc_ctrl_t *c, bool ready);

/** Snapshot of the arming conditions, for ACK decisions. */
mc_conditions_t mc_ctrl_conditions(mc_ctrl_t *c);

/** Fill a STATE reply from the latest published values. */
void mc_ctrl_state_reply(mc_ctrl_t *c, zc_state_reply_t *r);

/**
 * Main loop: if calibration finished since the last call, copy its result into
 * cfg (on success) and return true. *result gets the result code.
 */
bool mc_ctrl_take_calibration(mc_ctrl_t *c, mc_config_t *cfg, mc_cal_result_t *result);

/* ---- Exposed for the tests ------------------------------------------------ */

/**
 * Three-shunt reconstruction: the phase with the highest duty had the
 * shortest low-side window around the sample, so replace its reading with
 * minus the sum of the other two.
 * @return index of the phase that was replaced.
 */
int mc_reconstruct_currents(const float meas[3], const float duty_prev[3], float out[3]);

#endif /* CONTROL_MC_CTRL_H */
