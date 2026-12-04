#include "control/mc_ctrl.h"

#include <math.h>
#include <string.h>

#include "control/mc_analog.h"
#include "control/mc_board.h"

static bool power_stage_active(zc_state_t s)
{
    return s == ZC_STATE_ARMED || s == ZC_STATE_DAMPING || s == ZC_STATE_CALIBRATING;
}

static void select_limits(mc_ctrl_t *c)
{
    const unsigned v = (unsigned)c->cfg.variant;
    c->lim = &mc_motor_limits[v < (unsigned)ZC_VARIANT_COUNT ? v : (unsigned)ZC_VARIANT_170KV];
    if (c->cfg.calibrated)
    {
        mc_current_pi_tune(&c->pi, c->cfg.r_phase_ohm, c->cfg.l_phase_h, MC_CURRENT_BW_HZ);
    }
    else
    {
        c->pi.kp = 0.0f;
        c->pi.ki = 0.0f;
    }
    mc_current_pi_reset(&c->pi);
}

void mc_ctrl_init(mc_ctrl_t *c, const mc_config_t *cfg, mc_fault_latch_t *latch, mc_fault_t boot_fault)
{
    memset(c, 0, sizeof *c);
    c->cfg = *cfg;
    c->ts = MC_TS;
    c->latch = latch;
    atomic_init(&c->requests, 0U);
    atomic_init(&c->driver_ready, false);
    atomic_init(&c->mbox.published, 0U);
    atomic_init(&c->mbox.seq, 0U);
    atomic_init(&c->cal_done_seq, 0U);
    c->i_scale = mc_current_scale(MC_VDDA_NOMINAL);
    c->vbus_scale = mc_vbus_scale(MC_VDDA_NOMINAL);
    c->i_offset[0] = c->i_offset[1] = c->i_offset[2] = MC_CSA_OFFSET_NOMINAL;
    c->offsets_ok = false;
    c->temp_derate = 1.0f;
    c->fet_c = NAN;
    c->motor_c = NAN;
    c->duty_prev[0] = c->duty_prev[1] = c->duty_prev[2] = 0.5f;
    c->cal.phase = MC_CAL_PHASE_IDLE;
    c->cal_result = (uint8_t)MC_CAL_NOT_RUN;
    mc_encoder_init(&c->enc);
    mc_pll_init(&c->pll, MC_PLL_BW_HZ);
    select_limits(c);

    (void)mc_fault_latch_set(latch, boot_fault);
    c->state = (mc_fault_latch_get(latch) != MC_FAULT_NONE) ? ZC_STATE_FAULT : ZC_STATE_IDLE;
    c->slow_prev_state = c->state;
}

void mc_ctrl_apply_config(mc_ctrl_t *c, const mc_config_t *cfg)
{
    if (c->state != ZC_STATE_IDLE && c->state != ZC_STATE_FAULT && c->state != ZC_STATE_BOOT)
    {
        return; /* never swap limits or gains under a running power stage */
    }
    c->cfg = *cfg;
    select_limits(c);
}

mc_fault_t mc_ctrl_set_offsets(mc_ctrl_t *c, const float offsets[3])
{
    bool ok = true;
    for (int k = 0; k < 3; k++)
    {
        if (!(mc_absf(offsets[k] - MC_CSA_OFFSET_NOMINAL) <= MC_CSA_OFFSET_TOLERANCE))
        {
            ok = false;
        }
        c->i_offset[k] = offsets[k];
    }
    c->offsets_ok = ok;
    return ok ? MC_FAULT_NONE : MC_FAULT_CURRENT_SENSE;
}

uint16_t mc_ctrl_encoder_command(mc_ctrl_t *c)
{
    return mc_encoder_next_command(&c->enc);
}

int mc_reconstruct_currents(const float meas[3], const float duty_prev[3], float out[3])
{
    int worst = 0;
    for (int k = 1; k < 3; k++)
    {
        if (duty_prev[k] > duty_prev[worst])
        {
            worst = k;
        }
    }
    for (int k = 0; k < 3; k++)
    {
        out[k] = meas[k];
    }
    out[worst] = -(meas[(worst + 1) % 3] + meas[(worst + 2) % 3]);
    return worst;
}

static mc_conditions_t conditions(mc_ctrl_t *c, float vbus)
{
    const mc_conditions_t k = {
        .configured = c->cfg.configured,
        .calibrated = c->cfg.calibrated,
        .zeroed = c->zeroed,
        .driver_ready = atomic_load(&c->driver_ready),
        .offsets_ok = c->offsets_ok,
        .encoder_ok = c->enc.have_angle && !mc_encoder_failed(&c->enc),
        .vbus_ok = vbus >= MC_VBUS_UV_V && vbus <= MC_VBUS_OV_V,
        .fault = mc_fault_latch_get(c->latch) != MC_FAULT_NONE,
    };
    return k;
}

static void set_duties(float duty[3], float d)
{
    duty[0] = duty[1] = duty[2] = d;
}

/* Torque request (joint side, N*m) -> q-axis current, with every clamp. */
static float torque_to_iq(mc_ctrl_t *c, float tau_joint, float omega_e, float vbus, bool damping)
{
    const mc_motor_limits_t *lim = c->lim;
    float i_max = mc_minf(mc_i2t_current_limit(&c->i2t, lim), lim->i_limit * c->temp_derate);
    if (damping)
    {
        i_max = mc_minf(i_max, lim->i_cont);
    }
    float iq = tau_joint / (c->cfg.gear_ratio * lim->kt);
    if (!mc_isfinite(iq))
    {
        iq = 0.0f;
    }
    iq = mc_clampf(iq, -i_max, i_max);
    if (iq * omega_e < 0.0f) /* braking: energy flows into the bus */
    {
        iq *= mc_regen_scale(vbus);
    }
    c->derating = i_max < lim->i_limit || vbus > MC_VBUS_REGEN_V;
    return iq;
}

void mc_ctrl_fast(mc_ctrl_t *c, const mc_fast_in_t *in, mc_fast_out_t *out)
{
    const uint32_t req = atomic_exchange(&c->requests, 0U);
    const zc_state_t state = c->state;
    const bool power = power_stage_active(state);
    mc_fault_t trip = MC_FAULT_NONE;

    /* ---- Measurements -------------------------------------------------- */
    float i_meas[3];
    float i_abc[3];
    const float k_i = c->i_scale;
    for (int n = 0; n < 3; n++)
    {
        i_meas[n] = ((float)in->i_raw[n] - c->i_offset[n]) * k_i;
    }
    const int rebuilt = mc_reconstruct_currents(i_meas, c->duty_prev, i_abc);
    const mc_ab_t i_ab = mc_clarke(i_abc[0], i_abc[1], i_abc[2]);
    const float vbus = (float)in->vbus_raw * c->vbus_scale;

    const bool new_angle = mc_encoder_on_frame(&c->enc, in->enc_frame, in->enc_xfer_ok);
    const bool enc_failed = mc_encoder_failed(&c->enc);
    const float mech = mc_encoder_angle(&c->enc);
    const float mech_multi = mc_encoder_position(&c->enc);
    mc_pll_update(&c->pll, mech, new_angle, c->ts);

    mc_i2t_update(&c->i2t, power ? (i_ab.alpha * i_ab.alpha + i_ab.beta * i_ab.beta) : 0.0f, c->lim->i_cont, c->ts);

    /* ---- Fast fault checks (not in FAULT: never fight the phase short) -- */
    if (state != ZC_STATE_FAULT)
    {
        trip = mc_check_vbus_ov(vbus);
        if (trip == MC_FAULT_NONE && power)
        {
            trip = mc_check_phase_currents(i_abc, c->lim->i_trip);
            for (int n = 0; n < 3 && trip == MC_FAULT_NONE; n++)
            {
                /* The reconstructed phase's raw reading may be junk; skip it. */
                if (n != rebuilt)
                {
                    trip = mc_check_adc_rail(in->i_raw[n]);
                }
            }
            if (trip == MC_FAULT_NONE && enc_failed)
            {
                trip = MC_FAULT_ENCODER;
            }
            if (trip == MC_FAULT_NONE && mc_i2t_fraction(&c->i2t, c->lim) >= 1.0f)
            {
                trip = MC_FAULT_I2T;
            }
        }
        if (trip != MC_FAULT_NONE)
        {
            (void)mc_fault_latch_set(c->latch, trip);
        }
    }

    /* ---- State transitions (this is the only writer of c->state) ------ */
    const mc_conditions_t cond = conditions(c, vbus);
    const bool cal_finished = state == ZC_STATE_CALIBRATING &&
                              (c->cal.phase == MC_CAL_PHASE_DONE || c->cal.phase == MC_CAL_PHASE_FAILED);
    const mc_transition_t t = mc_sup_next(state, req, &cond, cal_finished);
    if (t.abort_calibration)
    {
        mc_calib_abort(&c->cal);
    }
    if (state == ZC_STATE_CALIBRATING && t.next != ZC_STATE_CALIBRATING)
    {
        c->cal_result = (uint8_t)c->cal.result;
        (void)atomic_fetch_add(&c->cal_done_seq, 1U);
    }
    if (t.start_calibration)
    {
        mc_calib_start(&c->cal, MC_CAL_CURRENT_FRACTION * c->lim->i_cont, c->ts);
    }
    if (t.start_precharge)
    {
        c->precharge_left = MC_PRECHARGE_PERIODS;
    }
    if (t.reset_command)
    {
        memset(&c->cmd, 0, sizeof c->cmd); /* zero gains, zero torque */
        c->cmd_seq = atomic_load(&c->mbox.seq);
    }
    if (t.next != state)
    {
        mc_current_pi_reset(&c->pi);
        c->ps.active = false;
        c->ps.over_count = 0U;
    }
    c->state = t.next;

    if ((req & MC_REQ_ZERO) != 0U && mc_sup_check_zero(t.next, &cond) == ZC_ACK_OK)
    {
        c->zero_mech = mech_multi;
        c->zero_joint = c->zero_request_value;
        c->zeroed = true;
    }

    const uint32_t seq = atomic_load(&c->mbox.seq);
    if (seq != c->cmd_seq)
    {
        c->cmd = c->mbox.buf[atomic_load(&c->mbox.published) & 1U];
        c->cmd_seq = seq;
    }

    /* ---- Kinematics ------------------------------------------------------ */
    const float dir = c->cfg.calibrated ? (float)c->cfg.enc_dir : 1.0f;
    const float pp = (float)c->cfg.pole_pairs;
    const float pos_joint = dir * (mech_multi - c->zero_mech) / c->cfg.gear_ratio + c->zero_joint;
    const float vel_joint = dir * c->pll.vel / c->cfg.gear_ratio;
    const float omega_e = dir * pp * c->pll.vel;
    /* The frame read this period was latched one period ago (AS5047P datasheet
     * Figure 15), so advance by one period for the current transform and a
     * further 1.5 for the voltage, which takes effect half a period from now
     * and lasts one period. */
    const float theta_m = new_angle ? mech : c->pll.pos;
    const float theta_e = dir * pp * theta_m - c->cfg.enc_offset_rad + omega_e * c->ts;
    float s_e;
    float c_e;
    mc_sincos(theta_e, &s_e, &c_e);
    const mc_dq_t i_dq = mc_park(i_ab, s_e, c_e);

    /* ---- Outputs ----------------------------------------------------------- */
    mc_pwm_mode_t mode = MC_PWM_OFF;
    float duty[3] = {0.5f, 0.5f, 0.5f};
    c->derating = false;

    switch (c->state)
    {
    case ZC_STATE_FAULT:
        if (mc_phase_short_update(&c->ps, vbus))
        {
            mode = MC_PWM_LOW_SIDES;
            set_duties(duty, 0.0f);
        }
        break;

    case ZC_STATE_ARMED:
    case ZC_STATE_DAMPING:
    case ZC_STATE_CALIBRATING:
        if (c->precharge_left > 0U)
        {
            /* Bootstrap pre-charge: low sides on (DS13630 Section 5.2.4.1). */
            c->precharge_left--;
            mode = MC_PWM_LOW_SIDES;
            set_duties(duty, 0.0f);
            break;
        }
        if (c->state == ZC_STATE_CALIBRATING)
        {
            mc_ab_t v;
            const mc_cal_phase_t ph = mc_calib_step(&c->cal, i_abc, new_angle, mech, mech_multi, vbus, &v);
            if (ph != MC_CAL_PHASE_DONE && ph != MC_CAL_PHASE_FAILED)
            {
                mc_svpwm(v, vbus, MC_DUTY_MIN, MC_DUTY_MAX, duty);
                mode = MC_PWM_ACTIVE;
            }
            break;
        }
        {
            float tau;
            const bool damping = c->state == ZC_STATE_DAMPING;
            if (damping)
            {
                tau = -MC_DAMPING_KD * vel_joint;
            }
            else
            {
                tau = c->cmd.kp * (c->cmd.p_des - pos_joint) + c->cmd.kd * (c->cmd.v_des - vel_joint) + c->cmd.t_ff;
            }
            const mc_dq_t ref = {.d = 0.0f, .q = torque_to_iq(c, tau, omega_e, vbus, damping)};
            const mc_dq_t v = mc_current_pi_step(&c->pi, ref, i_dq, mc_svpwm_vmax(vbus, MC_DUTY_MAX), c->ts, NULL);
            float s_v;
            float c_v;
            mc_sincos(theta_e + 1.5f * omega_e * c->ts, &s_v, &c_v);
            mc_svpwm(mc_inv_park(v, s_v, c_v), vbus, MC_DUTY_MIN, MC_DUTY_MAX, duty);
            mode = MC_PWM_ACTIVE;
        }
        break;

    default:
        break;
    }

    /* ---- Publish ----------------------------------------------------------- */
    c->duty_prev[0] = duty[0];
    c->duty_prev[1] = duty[1];
    c->duty_prev[2] = duty[2];
    c->vbus = vbus;
    c->pos_joint = pos_joint;
    c->vel_joint = vel_joint;
    c->id = i_dq.d;
    c->iq = i_dq.q;
    c->i2t_frac = mc_i2t_fraction(&c->i2t, c->lim);

    out->mode = mode;
    out->duty[0] = duty[0];
    out->duty[1] = duty[1];
    out->duty[2] = duty[2];
    out->trip = trip;
}

mc_fault_t mc_ctrl_slow(mc_ctrl_t *c, const mc_slow_in_t *in)
{
    const float vdda = mc_vdda_from_vrefint(in->vrefint_raw, in->vrefint_cal);
    c->i_scale = mc_current_scale(vdda);
    c->vbus_scale = mc_vbus_scale(vdda);

    const bool fitted = c->cfg.motor_ntc_fitted;
    const float fet_c = mc_ntc_celsius(in->fet_raw, MC_FET_NTC_BETA);
    const float motor_c = fitted ? mc_ntc_celsius(in->motor_raw, MC_MOTOR_NTC_BETA) : NAN;
    float derate = mc_temp_derate(fet_c, MC_FET_TEMP_WARN_C, MC_FET_TEMP_TRIP_C);
    if (fitted)
    {
        derate = mc_minf(derate, mc_temp_derate(motor_c, MC_MOTOR_TEMP_WARN_C, MC_MOTOR_TEMP_TRIP_C));
    }
    c->fet_c = fet_c;
    c->motor_c = motor_c;
    c->temp_derate = derate;

    const zc_state_t state = c->state;

    /* CAN timeout: ARMED and no new COMMAND for MC_CAN_TIMEOUT_MS. */
    const uint32_t seq = atomic_load(&c->mbox.seq);
    if (state == ZC_STATE_ARMED)
    {
        if (c->slow_prev_state != ZC_STATE_ARMED || seq != c->slow_seq_seen)
        {
            c->ms_since_cmd = 0U;
            c->slow_seq_seen = seq;
        }
        else if (++c->ms_since_cmd >= MC_CAN_TIMEOUT_MS)
        {
            mc_ctrl_post(c, MC_REQ_TIMEOUT);
            c->ms_since_cmd = 0U;
        }
    }
    c->slow_prev_state = state;

    if (state == ZC_STATE_FAULT)
    {
        return MC_FAULT_NONE; /* latched already; do not disturb a phase short */
    }
    const mc_slow_meas_t m = {
        .vbus = c->vbus,
        .fet_raw = in->fet_raw,
        .motor_raw = in->motor_raw,
        .fet_c = fet_c,
        .motor_c = motor_c,
        .motor_ntc_fitted = fitted,
        .power_stage_active = power_stage_active(state),
    };
    const mc_fault_t f = mc_check_slow(&m);
    if (f != MC_FAULT_NONE)
    {
        (void)mc_fault_latch_set(c->latch, f);
    }
    return f;
}

void mc_ctrl_post(mc_ctrl_t *c, uint32_t requests)
{
    (void)atomic_fetch_or(&c->requests, requests);
}

void mc_ctrl_post_zero(mc_ctrl_t *c, float joint_rad)
{
    c->zero_request_value = mc_isfinite(joint_rad) ? joint_rad : 0.0f;
    mc_ctrl_post(c, MC_REQ_ZERO);
}

void mc_ctrl_post_command(mc_ctrl_t *c, const zc_command_t *cmd)
{
    const unsigned slot = (atomic_load(&c->mbox.published) & 1U) ^ 1U;
    c->mbox.buf[slot] = *cmd;
    atomic_store(&c->mbox.published, slot);
    (void)atomic_fetch_add(&c->mbox.seq, 1U);
}

void mc_ctrl_set_driver_ready(mc_ctrl_t *c, bool ready)
{
    atomic_store(&c->driver_ready, ready);
}

mc_conditions_t mc_ctrl_conditions(mc_ctrl_t *c)
{
    return conditions(c, c->vbus);
}

void mc_ctrl_state_reply(mc_ctrl_t *c, zc_state_reply_t *r)
{
    const float fet = c->fet_c;
    const float motor = c->motor_c;
    float t = fet;
    if (mc_isfinite(motor) && !(motor <= t))
    {
        t = motor;
    }
    r->position = c->pos_joint;
    r->velocity = c->vel_joint;
    r->current = c->iq;
    r->fault = (uint8_t)mc_fault_latch_get(c->latch);
    r->temperature_c = t;
    r->state = c->state;
    r->flags = (uint8_t)((c->cfg.configured ? ZC_FLAG_CONFIGURED : 0U) | (c->cfg.calibrated ? ZC_FLAG_CALIBRATED : 0U) |
                         (c->zeroed ? ZC_FLAG_ZEROED : 0U) | (c->derating ? ZC_FLAG_DERATING : 0U));
}

bool mc_ctrl_take_calibration(mc_ctrl_t *c, mc_config_t *cfg, mc_cal_result_t *result)
{
    const uint32_t seq = atomic_load(&c->cal_done_seq);
    if (seq == c->cal_seen_seq)
    {
        return false;
    }
    c->cal_seen_seq = seq;
    *result = (mc_cal_result_t)c->cal_result;
    if (*result == MC_CAL_OK)
    {
        cfg->calibrated = true;
        cfg->pole_pairs = c->cal.pole_pairs;
        cfg->enc_dir = c->cal.dir;
        cfg->enc_offset_rad = mc_wrap_pm_pi(c->cal.offset);
        cfg->r_phase_ohm = c->cal.r_phase;
        cfg->l_phase_h = c->cal.l_phase;
    }
    return true;
}
