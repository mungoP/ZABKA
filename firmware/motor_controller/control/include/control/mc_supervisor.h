/**
 * @file mc_supervisor.h
 * @brief Board state machine: IDLE, ARMED, DAMPING, FAULT, CALIBRATING.
 *
 *            CALIBRATE ok          done / failed / DISABLE
 *   IDLE ------------------> CALIBRATING ------------------> IDLE
 *    |  ENABLE ok (precharge)
 *    v
 *   ARMED --- DISABLE / CAN timeout ---> DAMPING
 *     ^                                    |
 *     +------------- ENABLE ok ------------+
 *
 *   any state --- measured fault ---> FAULT (latched; CLEAR reboots)
 *
 * - IDLE: PWM off. Power-up state, and the only state that writes flash.
 * - ARMED: impedance control from COMMAND frames.
 * - DAMPING: current-controlled, NOT a phase short. Kp = 0, small Kd, current
 *   clamped to I_CONT_A, every fault check still active. If damping cannot run
 *   (encoder or current sense failed) that is a measured fault -> FAULT.
 * - FAULT: all six gates off. Exception, handled in mc_ctrl: if VBUS keeps
 *   rising past ~65 V the low sides are switched on (phase short).
 *
 * The functions here are pure: the control ISR owns the state variable and is
 * the only place it changes; other contexts post requests.
 */
#ifndef CONTROL_MC_SUPERVISOR_H
#define CONTROL_MC_SUPERVISOR_H

#include <stdbool.h>
#include <stdint.h>

#include "zabka/can_protocol.h"

/* Requests posted to the control ISR (bit mask). */
#define MC_REQ_ENABLE    0x01U
#define MC_REQ_DISABLE   0x02U
#define MC_REQ_TIMEOUT   0x04U
#define MC_REQ_CALIBRATE 0x08U
#define MC_REQ_ZERO      0x10U

typedef struct
{
    bool configured;   /**< node ID and variant set */
    bool calibrated;   /**< motor calibration stored */
    bool zeroed;       /**< ZERO received since power-up */
    bool driver_ready; /**< gate driver configured, STATUS healthy */
    bool offsets_ok;   /**< current-sense offsets measured and in range */
    bool encoder_ok;   /**< encoder has an angle and has not failed */
    bool vbus_ok;      /**< VBUS within [UV, OV] */
    bool fault;        /**< a fault is latched */
} mc_conditions_t;

/* Precondition checks; the CAN handler uses them for its ACK, the control ISR
 * re-checks them when it applies the request. */
zc_ack_t mc_sup_check_enable(zc_state_t state, const mc_conditions_t *c);
zc_ack_t mc_sup_check_calibrate(zc_state_t state, const mc_conditions_t *c);
zc_ack_t mc_sup_check_zero(zc_state_t state, const mc_conditions_t *c);
/** CLEAR reboots: refused in ARMED, DAMPING, CALIBRATING and during the phase short. */
zc_ack_t mc_sup_check_clear(zc_state_t state, bool phase_short);
zc_ack_t mc_sup_check_config(zc_state_t state);

typedef struct
{
    zc_state_t next;
    bool start_precharge;   /**< bootstrap pre-charge before the first PWM */
    bool start_calibration;
    bool abort_calibration;
    bool reset_command;     /**< drop any old COMMAND (zero gains until a new one) */
} mc_transition_t;

/**
 * Next state from the current one, the pending requests and the conditions.
 * Priority: fault > DISABLE/timeout > ENABLE > CALIBRATE.
 * @param calib_finished calibration reported DONE or FAILED this period.
 */
mc_transition_t mc_sup_next(zc_state_t state, uint32_t requests, const mc_conditions_t *c, bool calib_finished);

#endif /* CONTROL_MC_SUPERVISOR_H */
