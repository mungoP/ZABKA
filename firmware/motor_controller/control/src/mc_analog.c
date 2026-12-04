#include "control/mc_analog.h"

#include <math.h>

#include "control/mc_board.h"
#include "control/mc_faults.h"

float mc_vdda_from_vrefint(uint16_t vrefint_raw, uint16_t vrefint_cal)
{
    if (vrefint_raw == 0U || vrefint_cal == 0U)
    {
        return MC_VDDA_NOMINAL;
    }
    const float vdda = MC_VREFINT_CAL_VDDA * (float)vrefint_cal / (float)vrefint_raw;
    return (vdda > 2.6f && vdda < 3.7f) ? vdda : MC_VDDA_NOMINAL;
}

float mc_current_scale(float vdda)
{
    return MC_CSA_SIGN * vdda / (MC_ADC_FULL_SCALE * MC_SHUNT_OHM * MC_CSA_GAIN);
}

float mc_vbus_scale(float vdda)
{
    return vdda / MC_ADC_FULL_SCALE * MC_VBUS_DIVIDER;
}

float mc_ntc_celsius(uint16_t raw, float beta)
{
    if (raw > MC_NTC_OPEN_RAW || raw < MC_NTC_SHORT_RAW)
    {
        return NAN;
    }
    const float r = MC_NTC_PULLUP_OHM * (float)raw / (MC_ADC_FULL_SCALE - (float)raw);
    const float inv_t = 1.0f / 298.15f + logf(r / MC_NTC_R25_OHM) / beta;
    return 1.0f / inv_t - 273.15f;
}
