/**
 * @file mc_board.h
 * @brief Hardware constants of the ZABKA motor board that the control core
 *        needs for unit conversion. Numbers only; no registers, no HAL.
 *
 * Sources: pcb/motor_board schematic (netlist exported with kicad-cli),
 * firmware/motor_controller/README.md, DS13630 Rev 3, RM0440 Rev 9.
 */
#ifndef CONTROL_MC_BOARD_H
#define CONTROL_MC_BOARD_H

/* ---- PWM (TIM1, Core/Src/tim.c) ---------------------------------------- */

/** TIM1 kernel clock: APB2 timer clock = 170 MHz (motor_controller.ioc). */
#define MC_TIM_CLK_HZ 170000000.0f
/** TIM1 ARR. Center-aligned mode 1: one PWM period is 2*ARR counts
 *  (RM0440 Section 29.3.4, center-aligned counting 0..ARR..0). */
#define MC_PWM_ARR 4249U
/** Control period = PWM period: 2 * 4249 / 170 MHz = 49.99 us (20.005 kHz). */
#define MC_TS (2.0f * (float)MC_PWM_ARR / MC_TIM_CLK_HZ)

/**
 * Duty limits. Low-side shunts are only valid while the low-side FET is on,
 * which is centred on the counter peak where the ADC samples. 0.94 leaves a
 * low-side window of at least 6 % of 50 us = 3 us around the sample point
 * for the dead time (200 ns TIM1 + up to 150 ns driver, DS13630 Table 5 tDT),
 * op-amp settling and two 0.45 us conversions. Re-check on the scope at bring-up.
 */
#define MC_DUTY_MAX 0.94f
#define MC_DUTY_MIN 0.0f

/* ---- Current sense (R108/R208/R308 + OPAMP1..3, standalone mode) ------- */

/** Shunt: 1 mOhm (README "Current limits"). */
#define MC_SHUNT_OHM 0.001f
/** Differential amplifier: R110/R109 = 49.9k/1.5k with a matched 1.5k/(100k||100k)
 *  divider on the + input, so Vout = 1.647 V + 33.27 * V(SHUNT_TOP). */
#define MC_CSA_GAIN 33.27f
/**
 * Sign: R108 runs from SHUNT_TOP (low-side FET source) to PGND. Current
 * leaving the half-bridge into the motor flows PGND -> shunt -> FET while the
 * low side conducts, so V(SHUNT_TOP) < 0 and the ADC reads below mid-scale.
 * Positive phase current = inverter -> motor, so amps = -(counts - offset) * k.
 * To be confirmed on a resistive load at bring-up (roadmap branch 2, stage 1).
 */
#define MC_CSA_SIGN (-1.0f)
/** Expected zero-current reading: 1.647 V of a 3.3 V, 12-bit ADC. */
#define MC_CSA_OFFSET_NOMINAL 2044.0f
/** Offsets further than this from nominal mean a broken sense chain. */
#define MC_CSA_OFFSET_TOLERANCE 200.0f

/* ---- ADC ---------------------------------------------------------------- */

#define MC_ADC_FULL_SCALE 4095.0f
/** VDDA assumed when no VREFINT reading is available yet. */
#define MC_VDDA_NOMINAL 3.3f
/** VREFINT_CAL was measured at VDDA = 3.0 V (stm32g4xx_ll_adc.h VREFINT_CAL_VREF). */
#define MC_VREFINT_CAL_VDDA 3.0f

/* ---- VBUS (PA0, R11 75k / R12 3k) -------------------------------------- */

#define MC_VBUS_DIVIDER ((75.0f + 3.0f) / 3.0f)

/* ---- NTCs: 10k pull-up to 3V3, NTC to GND (ratiometric) ---------------- */

#define MC_NTC_PULLUP_OHM 10000.0f
#define MC_NTC_R25_OHM    10000.0f
#define MC_FET_NTC_BETA   3380.0f /**< TH1, assumed (README) */
#define MC_MOTOR_NTC_BETA 3950.0f /**< J3, if fitted (README) */

/* ---- Encoder ------------------------------------------------------------ */

/** AS5047P: 14-bit absolute angle (datasheet v2-00, ANGLECOM register). */
#define MC_ENC_CPR 16384U

/** Both motor variants are 14 pole pairs (README "Motor data"). Calibration
 *  fails if it measures anything else. */
#define MC_EXPECTED_POLE_PAIRS 14U

#endif /* CONTROL_MC_BOARD_H */
