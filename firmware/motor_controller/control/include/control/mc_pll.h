/**
 * @file mc_pll.h
 * @brief Second-order angle tracking loop (type-II PLL) for velocity.
 *
 * Differencing a 14-bit encoder at 20 kHz quantises velocity to
 * 2*pi/16384 * 20000 = 7.7 rad/s per count, so velocity comes from this loop.
 * Critically damped: kp = 2*w, ki = w^2, w = 2*pi*bandwidth.
 */
#ifndef CONTROL_MC_PLL_H
#define CONTROL_MC_PLL_H

#include <stdbool.h>

typedef struct
{
    float pos; /**< rad, single turn, [0, 2*pi) */
    float vel; /**< rad/s */
    float kp;
    float ki;
    bool locked; /**< false until the first valid measurement */
} mc_pll_t;

void mc_pll_init(mc_pll_t *pll, float bandwidth_hz);

/**
 * Advance one step. With meas_valid = false the loop coasts on its velocity
 * (one bad encoder frame does not disturb the estimate).
 */
void mc_pll_update(mc_pll_t *pll, float meas_rad, bool meas_valid, float ts);

#endif /* CONTROL_MC_PLL_H */
