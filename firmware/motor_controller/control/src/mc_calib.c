#include "control/mc_calib.h"

#include <math.h>
#include <string.h>

#include "control/mc_board.h"

/* Voltage authority during calibration: a quarter of the bus. */
#define CAL_V_FRACTION 0.25f
/* More than this many periods without a valid angle during the sweeps fails (5 ms). */
#define CAL_MAX_ENC_BAD 100U

static void fail(mc_calib_t *cal, mc_cal_result_t why)
{
    cal->phase = MC_CAL_PHASE_FAILED;
    cal->result = why;
}

void mc_calib_start(mc_calib_t *cal, float i_cal, float ts)
{
    memset(cal, 0, sizeof *cal);
    cal->i_cal = i_cal;
    cal->ts = ts;
    cal->phase = MC_CAL_PHASE_R_LOW;
    cal->result = MC_CAL_NOT_RUN;
    cal->dir = 1;
}

void mc_calib_abort(mc_calib_t *cal)
{
    if (cal->phase != MC_CAL_PHASE_IDLE && cal->phase != MC_CAL_PHASE_DONE && cal->phase != MC_CAL_PHASE_FAILED)
    {
        fail(cal, MC_CAL_ERR_ABORTED);
    }
}

static mc_ab_t current_loop(mc_calib_t *cal, mc_ab_t iab, float vmax)
{
    float s;
    float c;
    mc_sincos(cal->theta_cmd, &s, &c);
    const mc_dq_t ref = {.d = cal->i_cal, .q = 0.0f};
    const mc_dq_t v = mc_current_pi_step(&cal->pi, ref, mc_park(iab, s, c), vmax, cal->ts, NULL);
    return mc_inv_park(v, s, c);
}

static void step_r(mc_calib_t *cal, mc_ab_t iab, float vmax, mc_ab_t *v)
{
    const float target = (cal->phase == MC_CAL_PHASE_R_LOW) ? 0.5f * cal->i_cal : cal->i_cal;
    cal->vd = mc_clampf(cal->vd + MC_CAL_R_KI * (target - iab.alpha) * cal->ts, -vmax, vmax);
    v->alpha = cal->vd;
    v->beta = 0.0f;
    cal->n++;
    if (cal->n <= MC_CAL_R_SETTLE)
    {
        return;
    }
    cal->acc_v += cal->vd;
    cal->acc_i += iab.alpha;
    if (cal->n < MC_CAL_R_SETTLE + MC_CAL_R_AVERAGE)
    {
        return;
    }
    const float v_avg = cal->acc_v / (float)MC_CAL_R_AVERAGE;
    const float i_avg = cal->acc_i / (float)MC_CAL_R_AVERAGE;
    if (!(mc_absf(i_avg - target) <= 0.1f * target))
    {
        fail(cal, MC_CAL_ERR_CURRENT);
        return;
    }
    cal->n = 0U;
    cal->acc_v = 0.0f;
    cal->acc_i = 0.0f;
    if (cal->phase == MC_CAL_PHASE_R_LOW)
    {
        cal->v1 = v_avg;
        cal->i1 = i_avg;
        cal->phase = MC_CAL_PHASE_R_HIGH;
        return;
    }
    cal->v2 = v_avg;
    cal->i2 = i_avg;
    const float r = (cal->v2 - cal->v1) / (cal->i2 - cal->i1);
    if (!(r >= 0.005f && r <= 2.0f))
    {
        fail(cal, MC_CAL_ERR_R);
        return;
    }
    cal->r_phase = r;
    cal->phase = MC_CAL_PHASE_L;
    cal->i_last = iab.alpha;
    cal->s_prev = 0;
    cal->s_prev2 = 0;
    cal->acc_di = 0.0f;
    cal->n_di = 0U;
}

static void step_l(mc_calib_t *cal, mc_ab_t iab, mc_ab_t *v)
{
    /* The period that just ended carried the previous two ISRs' outputs
     * (first half: s_prev2, second half: s_prev). Use it only if both match. */
    if (cal->s_prev != 0 && cal->s_prev == cal->s_prev2)
    {
        cal->acc_di += (float)cal->s_prev * (iab.alpha - cal->i_last);
        cal->n_di++;
    }
    cal->i_last = iab.alpha;
    const int8_t s_now = ((cal->n / 2U) % 2U == 0U) ? (int8_t)1 : (int8_t)-1;
    v->alpha = cal->v2 + (float)s_now * MC_CAL_L_VOLTS;
    v->beta = 0.0f;
    cal->s_prev2 = cal->s_prev;
    cal->s_prev = s_now;
    cal->n++;
    if (cal->n < MC_CAL_L_SAMPLES)
    {
        return;
    }
    const float mean_di = (cal->n_di > 0U) ? cal->acc_di / (float)cal->n_di : 0.0f;
    const float l = (mean_di > 0.0f) ? MC_CAL_L_VOLTS * cal->ts / mean_di : 0.0f;
    if (!(l >= 2.0e-6f && l <= 5.0e-3f))
    {
        fail(cal, MC_CAL_ERR_L);
        return;
    }
    cal->l_phase = l;
    mc_current_pi_tune(&cal->pi, cal->r_phase, cal->l_phase, MC_CAL_PI_BW_HZ);
    mc_current_pi_reset(&cal->pi);
    cal->theta_cmd = 0.0f;
    cal->n = 0U;
    cal->phase = MC_CAL_PHASE_ALIGN;
}

static void finish_fwd1(mc_calib_t *cal, float mech_multi)
{
    const float total = MC_2PI * MC_CAL_SWEEP_EREV;
    const float travel = mech_multi - cal->mech_start;
    if (!(mc_absf(travel) >= 0.25f * total / (float)MC_EXPECTED_POLE_PAIRS))
    {
        fail(cal, MC_CAL_ERR_NO_MOTION);
        return;
    }
    cal->pp_measured = total / mc_absf(travel);
    const float pp_round = (float)(uint32_t)(cal->pp_measured + 0.5f);
    if (mc_absf(cal->pp_measured - pp_round) > 0.25f || (uint32_t)pp_round != MC_EXPECTED_POLE_PAIRS)
    {
        fail(cal, MC_CAL_ERR_POLE_PAIRS);
        return;
    }
    cal->pole_pairs = (uint8_t)pp_round;
    cal->dir = (travel > 0.0f) ? (int8_t)1 : (int8_t)-1;
    cal->acc_sin = 0.0f;
    cal->acc_cos = 0.0f;
    cal->n_off = 0U;
    cal->phase = MC_CAL_PHASE_SWEEP_BWD;
}

static void finish_fwd2(mc_calib_t *cal)
{
    if (cal->n_off == 0U)
    {
        fail(cal, MC_CAL_ERR_OFFSET);
        return;
    }
    const float ms = cal->acc_sin / (float)cal->n_off;
    const float mc = cal->acc_cos / (float)cal->n_off;
    /* Mean of unit vectors: close to 1 when every sample agreed. */
    if (!(ms * ms + mc * mc >= 0.8f * 0.8f))
    {
        fail(cal, MC_CAL_ERR_OFFSET);
        return;
    }
    cal->offset = atan2f(ms, mc);
    cal->phase = MC_CAL_PHASE_DONE;
    cal->result = MC_CAL_OK;
}

static void step_sweep(mc_calib_t *cal, mc_ab_t iab, bool enc_valid, float mech_single, float mech_multi,
                       float vmax, mc_ab_t *v)
{
    const float dtheta = MC_2PI * MC_CAL_SWEEP_HZ * cal->ts;
    const uint32_t steps = (uint32_t)(MC_CAL_SWEEP_EREV / (MC_CAL_SWEEP_HZ * cal->ts) + 0.5f);

    cal->theta_cmd += (cal->phase == MC_CAL_PHASE_SWEEP_BWD) ? -dtheta : dtheta;
    *v = current_loop(cal, iab, vmax);

    if (!enc_valid)
    {
        if (++cal->enc_bad > CAL_MAX_ENC_BAD)
        {
            fail(cal, MC_CAL_ERR_ENCODER);
            return;
        }
    }
    else if (cal->phase != MC_CAL_PHASE_SWEEP_FWD1)
    {
        float s;
        float c;
        const float phi = (float)cal->dir * (float)cal->pole_pairs * mech_single - cal->theta_cmd;
        mc_sincos(phi, &s, &c);
        cal->acc_sin += s;
        cal->acc_cos += c;
        cal->n_off++;
    }

    if (++cal->n < steps)
    {
        return;
    }
    cal->n = 0U;
    switch (cal->phase)
    {
    case MC_CAL_PHASE_SWEEP_FWD1:
        finish_fwd1(cal, mech_multi);
        break;
    case MC_CAL_PHASE_SWEEP_BWD:
        cal->phase = MC_CAL_PHASE_SWEEP_FWD2;
        break;
    default:
        finish_fwd2(cal);
        break;
    }
}

mc_cal_phase_t mc_calib_step(mc_calib_t *cal, const float i_abc[3], bool enc_valid, float mech_single,
                             float mech_multi, float vbus, mc_ab_t *v_out)
{
    const mc_ab_t iab = mc_clarke(i_abc[0], i_abc[1], i_abc[2]);
    const float vmax = mc_minf(CAL_V_FRACTION * vbus, mc_svpwm_vmax(vbus, MC_DUTY_MAX));
    mc_ab_t v = {0.0f, 0.0f};

    switch (cal->phase)
    {
    case MC_CAL_PHASE_R_LOW:
    case MC_CAL_PHASE_R_HIGH:
        step_r(cal, iab, vmax, &v);
        break;
    case MC_CAL_PHASE_L:
        step_l(cal, iab, &v);
        break;
    case MC_CAL_PHASE_ALIGN:
        v = current_loop(cal, iab, vmax);
        if (++cal->n >= MC_CAL_ALIGN)
        {
            cal->mech_start = mech_multi;
            cal->enc_bad = 0U;
            cal->n = 0U;
            cal->phase = MC_CAL_PHASE_SWEEP_FWD1;
        }
        break;
    case MC_CAL_PHASE_SWEEP_FWD1:
    case MC_CAL_PHASE_SWEEP_BWD:
    case MC_CAL_PHASE_SWEEP_FWD2:
        step_sweep(cal, iab, enc_valid, mech_single, mech_multi, vmax, &v);
        break;
    default:
        break;
    }

    if (cal->phase == MC_CAL_PHASE_DONE || cal->phase == MC_CAL_PHASE_FAILED)
    {
        v.alpha = 0.0f;
        v.beta = 0.0f;
    }
    *v_out = v;
    return cal->phase;
}
