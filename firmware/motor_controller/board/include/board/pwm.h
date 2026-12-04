/**
 * @file pwm.h
 * @brief TIM1 three-phase PWM, break input and the fast output kill.
 */
#ifndef BOARD_PWM_H
#define BOARD_PWM_H

#include <stdbool.h>

#include "control/mc_ctrl.h"

/** Channels on with MOE = 0 (all six gate inputs driven low), counter running,
 *  ADC trigger point set, debug freeze on. Break interrupt NOT yet enabled. */
void board_pwm_init(void);

/** Apply the control output. Control ISR only. */
void board_pwm_apply(mc_pwm_mode_t mode, const float duty[3]);

/** Software break + MOE clear: all six gate inputs low within a few clock
 *  cycles. Safe from any context, including fault handlers. */
void board_pwm_kill(void);

/** Clear BIF/SBIF and enable the break interrupt, once the gate driver has
 *  released nFAULT. @return false if a break is still active. */
bool board_pwm_arm_break_irq(void);

/** nFAULT (PE15) is low, i.e. the gate driver reports a fault. */
bool board_pwm_nfault_low(void);

#endif /* BOARD_PWM_H */
