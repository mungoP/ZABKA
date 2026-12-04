#include "control/mc_pll.h"

#include "control/mc_math.h"

void mc_pll_init(mc_pll_t *pll, float bandwidth_hz)
{
    const float w = MC_2PI * bandwidth_hz;
    pll->pos = 0.0f;
    pll->vel = 0.0f;
    pll->kp = 2.0f * w;
    pll->ki = w * w;
    pll->locked = false;
}

void mc_pll_update(mc_pll_t *pll, float meas_rad, bool meas_valid, float ts)
{
    if (meas_valid && !pll->locked)
    {
        pll->pos = mc_wrap_2pi(meas_rad);
        pll->vel = 0.0f;
        pll->locked = true;
        return;
    }
    pll->pos += pll->vel * ts;
    if (meas_valid)
    {
        const float err = mc_wrap_pm_pi(meas_rad - pll->pos);
        pll->pos += pll->kp * ts * err;
        pll->vel += pll->ki * ts * err;
    }
    pll->pos = mc_wrap_2pi(pll->pos);
    if (!mc_isfinite(pll->vel))
    {
        pll->vel = 0.0f;
        pll->locked = false;
    }
}
