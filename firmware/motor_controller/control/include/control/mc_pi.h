/**
 * @file mc_pi.h
 * @brief dq current controller: two PI loops sharing one voltage-vector limit,
 *        with conditional-integration anti-windup.
 */
#ifndef CONTROL_MC_PI_H
#define CONTROL_MC_PI_H

#include "control/mc_math.h"

typedef struct
{
    float kp;      /**< V/A */
    float ki;      /**< V/(A*s) */
    float integ_d; /**< V */
    float integ_q; /**< V */
} mc_current_pi_t;

/**
 * Gains for a first-order closed loop of bandwidth bw_hz on an R-L plant:
 * kp = L * wc, ki = R * wc (pole-zero cancellation).
 */
void mc_current_pi_tune(mc_current_pi_t *pi, float r_ohm, float l_h, float bw_hz);

void mc_current_pi_reset(mc_current_pi_t *pi);

/**
 * One controller step.
 * The integrators only advance when the resulting vector stays inside vmax
 * (conditional integration), so a long saturation cannot wind them up. The
 * output vector is always limited to |v| <= vmax.
 * @param saturated  optional, set true when the output was limited.
 */
mc_dq_t mc_current_pi_step(mc_current_pi_t *pi, mc_dq_t ref, mc_dq_t meas, float vmax, float ts,
                           bool *saturated);

#endif /* CONTROL_MC_PI_H */
