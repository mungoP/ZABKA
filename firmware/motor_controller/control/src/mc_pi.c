#include "control/mc_pi.h"

void mc_current_pi_tune(mc_current_pi_t *pi, float r_ohm, float l_h, float bw_hz)
{
    const float wc = MC_2PI * bw_hz;
    pi->kp = l_h * wc;
    pi->ki = r_ohm * wc;
}

void mc_current_pi_reset(mc_current_pi_t *pi)
{
    pi->integ_d = 0.0f;
    pi->integ_q = 0.0f;
}

mc_dq_t mc_current_pi_step(mc_current_pi_t *pi, mc_dq_t ref, mc_dq_t meas, float vmax, float ts,
                           bool *saturated)
{
    const float ed = ref.d - meas.d;
    const float eq = ref.q - meas.q;
    const float next_d = mc_clampf(pi->integ_d + pi->ki * ts * ed, -vmax, vmax);
    const float next_q = mc_clampf(pi->integ_q + pi->ki * ts * eq, -vmax, vmax);

    mc_dq_t v = {.d = pi->kp * ed + next_d, .q = pi->kp * eq + next_q};
    const float mag2 = v.d * v.d + v.q * v.q;
    const bool sat = !(mag2 <= vmax * vmax);
    if (!sat)
    {
        /* Inside the limit: accept the new integrator state. */
        pi->integ_d = next_d;
        pi->integ_q = next_q;
    }
    else
    {
        /* Saturated: hold the integrators, limit the proportional + held sum. */
        v.d = pi->kp * ed + pi->integ_d;
        v.q = pi->kp * eq + pi->integ_q;
        (void)mc_dq_limit(&v, vmax);
    }
    if (!mc_isfinite(v.d) || !mc_isfinite(v.q))
    {
        mc_current_pi_reset(pi);
        v.d = 0.0f;
        v.q = 0.0f;
    }
    if (saturated != 0)
    {
        *saturated = sat;
    }
    return v;
}
