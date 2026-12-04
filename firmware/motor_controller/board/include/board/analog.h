/**
 * @file analog.h
 * @brief Op-amps, ADC1/ADC2 calibration, injected current/VBUS sampling and
 *        the slow regular channels (NTCs, VREFINT).
 *
 * Injected (TIM1 TRGO2, every PWM period, at the counter peak):
 *   ADC1: rank 1 IN3 = PA2 = OPAMP1 out (phase U), rank 2 IN12 = PB1 = OPAMP3 out (W)
 *   ADC2: rank 1 IN3 = PA6 = OPAMP2 out (phase V), rank 2 IN1 = PA0 (VBUS)
 *   (channel map: DS13630 Rev 3 Table 6, RM0440 Rev 9 Section 11.3.8, Table 71)
 * Regular (software start, 1 kHz):
 *   ADC1 IN6 = PC0 (motor NTC) and IN18 = VREFINT, alternating
 *   ADC2 IN17 = PA4 (FET NTC)
 */
#ifndef BOARD_ANALOG_H
#define BOARD_ANALOG_H

#include <stdbool.h>
#include <stdint.h>

#include "control/mc_ctrl.h"

/** @return false if an ADC failed to calibrate or become ready. */
bool board_analog_init(void);

/** Enable the end-of-injected-sequence interrupt (the control ISR). */
void board_analog_start_isr(void);

/** Read the injected results. Control ISR only. */
void board_analog_read_injected(uint16_t i_raw[3], uint16_t *vbus_raw);

/** True if a new injected sequence finished since the ISR started (overrun). */
bool board_analog_overrun(void);

/** 1 kHz: collect the last regular results and start the next conversions. */
void board_analog_slow(mc_slow_in_t *out);

#endif /* BOARD_ANALOG_H */
