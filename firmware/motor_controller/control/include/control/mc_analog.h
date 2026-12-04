/**
 * @file mc_analog.h
 * @brief ADC count conversions: VDDA from VREFINT, phase current, VBUS, NTC.
 */
#ifndef CONTROL_MC_ANALOG_H
#define CONTROL_MC_ANALOG_H

#include <stdint.h>

/**
 * VDDA from a VREFINT reading: VDDA = 3.0 V * VREFINT_CAL / reading
 * (RM0440 Rev 9 Section 21.4.33 "Monitoring the internal voltage reference").
 * Returns MC_VDDA_NOMINAL for an implausible reading (outside 2.6..3.7 V).
 */
float mc_vdda_from_vrefint(uint16_t vrefint_raw, uint16_t vrefint_cal);

/** Amps per ADC count, signed so that positive = inverter -> motor. */
float mc_current_scale(float vdda);

/** Volts of VBUS per ADC count. */
float mc_vbus_scale(float vdda);

/**
 * NTC temperature (deg C) from a ratiometric reading: NTC to GND, 10 kOhm
 * pull-up. Beta equation around 25 C. NaN for an open or shorted reading.
 */
float mc_ntc_celsius(uint16_t raw, float beta);

#endif /* CONTROL_MC_ANALOG_H */
