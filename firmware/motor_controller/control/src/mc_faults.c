#include "control/mc_faults.h"

#include "control/mc_math.h"

/* README "Current limits" and "Motor data". */
const mc_motor_limits_t mc_motor_limits[ZC_VARIANT_COUNT] = {
    [ZC_VARIANT_170KV] = {.i_cont = 8.0f, .i_limit = 20.0f, .i2t_limit = 672.0f, .i_trip = 25.0f, .kt = 0.049f},
    [ZC_VARIANT_240KV] = {.i_cont = 11.0f, .i_limit = 27.0f, .i2t_limit = 1216.0f, .i_trip = 34.0f, .kt = 0.034f},
};

void mc_fault_latch_init(mc_fault_latch_t *latch)
{
    atomic_init(&latch->code, (unsigned)MC_FAULT_NONE);
}

bool mc_fault_latch_set(mc_fault_latch_t *latch, mc_fault_t code)
{
    if (code == MC_FAULT_NONE)
    {
        return false;
    }
    unsigned expected = (unsigned)MC_FAULT_NONE;
    return atomic_compare_exchange_strong(&latch->code, &expected, (unsigned)code);
}

mc_fault_t mc_fault_latch_get(mc_fault_latch_t *latch)
{
    return (mc_fault_t)atomic_load(&latch->code);
}

void mc_i2t_update(mc_i2t_t *m, float i_sq, float i_cont, float dt)
{
    if (!mc_isfinite(i_sq))
    {
        i_sq = 1.0e6f; /* treat garbage as huge so it trips rather than hides */
    }
    m->accum += (i_sq - i_cont * i_cont) * dt;
    if (m->accum < 0.0f)
    {
        m->accum = 0.0f;
    }
}

float mc_i2t_fraction(const mc_i2t_t *m, const mc_motor_limits_t *lim)
{
    return m->accum / lim->i2t_limit;
}

float mc_i2t_current_limit(const mc_i2t_t *m, const mc_motor_limits_t *lim)
{
    const float f = mc_i2t_fraction(m, lim);
    if (f <= 0.5f)
    {
        return lim->i_limit;
    }
    const float k = mc_clampf((f - 0.5f) * 2.0f, 0.0f, 1.0f);
    return lim->i_limit - (lim->i_limit - lim->i_cont) * k;
}

float mc_temp_derate(float t_c, float warn_c, float trip_c)
{
    if (!mc_isfinite(t_c))
    {
        return 0.0f;
    }
    if (t_c <= warn_c)
    {
        return 1.0f;
    }
    if (t_c >= trip_c)
    {
        return 0.0f;
    }
    return (trip_c - t_c) / (trip_c - warn_c);
}

float mc_regen_scale(float vbus)
{
    if (!mc_isfinite(vbus))
    {
        return 0.0f;
    }
    if (vbus <= MC_VBUS_REGEN_V)
    {
        return 1.0f;
    }
    if (vbus >= MC_VBUS_OV_V)
    {
        return 0.0f;
    }
    return (MC_VBUS_OV_V - vbus) / (MC_VBUS_OV_V - MC_VBUS_REGEN_V);
}

mc_fault_t mc_check_phase_currents(const float i_abc[3], float i_trip)
{
    for (int k = 0; k < 3; k++)
    {
        /* !(|i| <= trip) also trips on NaN. */
        if (!(mc_absf(i_abc[k]) <= i_trip))
        {
            return MC_FAULT_OVERCURRENT;
        }
    }
    return MC_FAULT_NONE;
}

mc_fault_t mc_check_adc_rail(uint16_t raw)
{
    return (raw < MC_ADC_RAIL_LOW || raw > MC_ADC_RAIL_HIGH) ? MC_FAULT_CURRENT_SENSE : MC_FAULT_NONE;
}

mc_fault_t mc_check_vbus_ov(float vbus)
{
    return !(vbus <= MC_VBUS_OV_V) ? MC_FAULT_VBUS_OV : MC_FAULT_NONE;
}

static bool ntc_broken(uint16_t raw)
{
    return raw > MC_NTC_OPEN_RAW || raw < MC_NTC_SHORT_RAW;
}

mc_fault_t mc_check_slow(const mc_slow_meas_t *m)
{
    if (mc_check_vbus_ov(m->vbus) != MC_FAULT_NONE)
    {
        return MC_FAULT_VBUS_OV;
    }
    if (m->power_stage_active && !(m->vbus >= MC_VBUS_UV_V))
    {
        return MC_FAULT_VBUS_UV;
    }
    if (ntc_broken(m->fet_raw) || (m->motor_ntc_fitted && ntc_broken(m->motor_raw)))
    {
        return MC_FAULT_NTC;
    }
    if (!(m->fet_c < MC_FET_TEMP_TRIP_C))
    {
        return MC_FAULT_FET_OVERTEMP;
    }
    if (m->motor_ntc_fitted && !(m->motor_c < MC_MOTOR_TEMP_TRIP_C))
    {
        return MC_FAULT_MOTOR_OVERTEMP;
    }
    return MC_FAULT_NONE;
}

bool mc_phase_short_update(mc_phase_short_t *ps, float vbus)
{
    if (!mc_isfinite(vbus))
    {
        return ps->active; /* hold the last decision on a bad sample */
    }
    if (ps->active)
    {
        if (vbus < MC_VBUS_PHASE_SHORT_OFF_V)
        {
            ps->active = false;
            ps->over_count = 0U;
        }
    }
    else if (vbus > MC_VBUS_PHASE_SHORT_ON_V)
    {
        if (++ps->over_count >= MC_PHASE_SHORT_QUALIFY)
        {
            ps->active = true;
        }
    }
    else
    {
        ps->over_count = 0U;
    }
    return ps->active;
}
