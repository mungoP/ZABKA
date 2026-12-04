/**
 * @file test_main.c
 * @brief Stop-state machine: the pure transition rules (mc_supervisor) and the
 *        whole control core (mc_ctrl) driven with synthetic ADC and encoder
 *        inputs, including a simulated R-L motor for the current loop.
 */
#include <math.h>
#include <string.h>

#include "control/mc_analog.h"
#include "control/mc_board.h"
#include "control/mc_ctrl.h"
#include "control/mc_supervisor.h"
#include "unity.h"

/* ---- Supervisor (pure) -------------------------------------------------------- */

static mc_conditions_t all_good(void)
{
    const mc_conditions_t c = {true, true, true, true, true, true, true, false};
    return c;
}

static void test_state_machine_enable_preconditions_in_order(void)
{
    mc_conditions_t c = all_good();
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.vbus_ok = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_VBUS_RANGE, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.encoder_ok = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_SENSOR_NOT_READY, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.driver_ready = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_DRIVER_NOT_READY, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.zeroed = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_NOT_ZEROED, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.calibrated = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_NOT_CALIBRATED, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.configured = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_NOT_CONFIGURED, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c.fault = true;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_FAULT, mc_sup_check_enable(ZC_STATE_IDLE, &c));
    c = all_good();
    TEST_ASSERT_EQUAL_INT(ZC_ACK_FAULT, mc_sup_check_enable(ZC_STATE_FAULT, &c));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_enable(ZC_STATE_CALIBRATING, &c));
}

static void test_state_machine_other_checks(void)
{
    mc_conditions_t c = all_good();
    c.calibrated = false;
    c.zeroed = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_calibrate(ZC_STATE_IDLE, &c));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_calibrate(ZC_STATE_DAMPING, &c));
    c.configured = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_NOT_CONFIGURED, mc_sup_check_calibrate(ZC_STATE_IDLE, &c));
    c = all_good();
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_zero(ZC_STATE_ARMED, &c));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_zero(ZC_STATE_DAMPING, &c));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_zero(ZC_STATE_IDLE, &c));
    c.encoder_ok = false;
    TEST_ASSERT_EQUAL_INT(ZC_ACK_SENSOR_NOT_READY, mc_sup_check_zero(ZC_STATE_IDLE, &c));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_clear(ZC_STATE_ARMED, false));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_clear(ZC_STATE_DAMPING, false));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_clear(ZC_STATE_CALIBRATING, false));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_clear(ZC_STATE_FAULT, false));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_clear(ZC_STATE_FAULT, true));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_clear(ZC_STATE_IDLE, false));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_config(ZC_STATE_IDLE));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_BAD_STATE, mc_sup_check_config(ZC_STATE_DAMPING));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_FAULT, mc_sup_check_config(ZC_STATE_FAULT));
}

static void test_state_machine_transitions(void)
{
    const mc_conditions_t ok = all_good();
    mc_transition_t t;

    t = mc_sup_next(ZC_STATE_IDLE, MC_REQ_ENABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, t.next);
    TEST_ASSERT_TRUE(t.start_precharge);
    TEST_ASSERT_TRUE(t.reset_command);

    t = mc_sup_next(ZC_STATE_IDLE, MC_REQ_ENABLE | MC_REQ_DISABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, t.next); /* disable wins */

    t = mc_sup_next(ZC_STATE_ARMED, MC_REQ_DISABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, t.next);
    t = mc_sup_next(ZC_STATE_ARMED, MC_REQ_TIMEOUT, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, t.next);
    t = mc_sup_next(ZC_STATE_ARMED, MC_REQ_ENABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, t.next);

    t = mc_sup_next(ZC_STATE_DAMPING, MC_REQ_ENABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, t.next);
    TEST_ASSERT_FALSE(t.start_precharge);
    t = mc_sup_next(ZC_STATE_DAMPING, MC_REQ_ENABLE | MC_REQ_TIMEOUT, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, t.next);
    t = mc_sup_next(ZC_STATE_DAMPING, MC_REQ_CALIBRATE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, t.next);

    t = mc_sup_next(ZC_STATE_IDLE, MC_REQ_CALIBRATE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_CALIBRATING, t.next);
    TEST_ASSERT_TRUE(t.start_calibration && t.start_precharge);
    t = mc_sup_next(ZC_STATE_CALIBRATING, MC_REQ_DISABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, t.next);
    TEST_ASSERT_TRUE(t.abort_calibration);
    t = mc_sup_next(ZC_STATE_CALIBRATING, 0, &ok, true);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, t.next);

    mc_conditions_t bad = ok;
    bad.zeroed = false;
    t = mc_sup_next(ZC_STATE_IDLE, MC_REQ_ENABLE, &bad, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, t.next);

    bad = ok;
    bad.fault = true;
    const zc_state_t from[] = {ZC_STATE_IDLE, ZC_STATE_ARMED, ZC_STATE_DAMPING, ZC_STATE_CALIBRATING, ZC_STATE_FAULT};
    for (size_t k = 0; k < sizeof from / sizeof from[0]; k++)
    {
        t = mc_sup_next(from[k], MC_REQ_ENABLE, &bad, false);
        TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, t.next);
    }
    t = mc_sup_next(ZC_STATE_CALIBRATING, 0, &bad, false);
    TEST_ASSERT_TRUE(t.abort_calibration);
    t = mc_sup_next(ZC_STATE_FAULT, MC_REQ_ENABLE, &ok, false);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, t.next); /* FAULT never clears itself */
}

/* ---- Whole control core ------------------------------------------------------- */

static mc_ctrl_t ctrl;
static mc_fault_latch_t latch;
static mc_fast_out_t last;

/* Simulated world. */
static uint16_t enc_raw = 1000;
static bool enc_broken;
static float vbus_v = 48.0f;
static bool plant_on;     /* simulate the R-L windings */
static float plant_i[3];  /* phase currents (A) */
static float forced_i[3]; /* currents to report when the plant is off */
static const float R = 0.12f;
static const float L = 60e-6f;

static uint16_t frame_for(uint16_t data)
{
    uint16_t f = (uint16_t)(data & AS5047P_DATA_MASK);
    return as5047p_parity_even(f) ? f : (uint16_t)(f | AS5047P_PARITY);
}

static uint16_t raw_for_current(float i)
{
    const float k = mc_current_scale(MC_VDDA_NOMINAL);
    float raw = MC_CSA_OFFSET_NOMINAL + i / k;
    raw = raw < 0.0f ? 0.0f : (raw > 4095.0f ? 4095.0f : raw);
    return (uint16_t)(raw + 0.5f);
}

static void plant_step(const mc_fast_out_t *o)
{
    float v[3] = {0.0f, 0.0f, 0.0f};
    if (o->mode == MC_PWM_ACTIVE)
    {
        const float mean = (o->duty[0] + o->duty[1] + o->duty[2]) / 3.0f;
        for (int k = 0; k < 3; k++)
        {
            v[k] = (o->duty[k] - mean) * vbus_v; /* star point floats */
        }
    }
    else if (o->mode == MC_PWM_OFF)
    {
        plant_i[0] = plant_i[1] = plant_i[2] = 0.0f; /* all off, no back-EMF */
        return;
    }
    /* Exact discretisation of di/dt = (v - R i) / L over one period. */
    const float a = expf(-R / L * MC_TS);
    for (int k = 0; k < 3; k++)
    {
        plant_i[k] = plant_i[k] * a + (1.0f - a) * v[k] / R;
    }
}

static void tick(int n)
{
    for (int k = 0; k < n; k++)
    {
        (void)mc_ctrl_encoder_command(&ctrl);
        mc_fast_in_t in;
        const float *i = plant_on ? plant_i : forced_i;
        for (int p = 0; p < 3; p++)
        {
            in.i_raw[p] = raw_for_current(i[p]);
        }
        in.vbus_raw = (uint16_t)(vbus_v / mc_vbus_scale(MC_VDDA_NOMINAL) + 0.5f);
        const bool diag = ctrl.enc.answer_reg == AS5047P_REG_DIAAGC;
        in.enc_frame = enc_broken ? 0x0001 : frame_for(diag ? (uint16_t)(AS5047P_DIAAGC_LF | 0x80U) : enc_raw);
        in.enc_xfer_ok = true;
        mc_ctrl_fast(&ctrl, &in, &last);
        if (plant_on)
        {
            plant_step(&last);
        }
    }
}

static void ms(int n)
{
    const mc_slow_in_t s = {.fet_raw = 2048, .motor_raw = 4095, .vrefint_raw = 1504, .vrefint_cal = 1655};
    for (int k = 0; k < n; k++)
    {
        tick(20);
        (void)mc_ctrl_slow(&ctrl, &s);
    }
}

static mc_config_t ready_config(void)
{
    mc_config_t c;
    mc_config_defaults(&c);
    c.configured = true;
    c.node_id = 3;
    c.variant = ZC_VARIANT_170KV;
    c.calibrated = true;
    c.pole_pairs = 14;
    c.enc_dir = 1;
    c.enc_offset_rad = 0.3f;
    c.r_phase_ohm = R;
    c.l_phase_h = L;
    return c;
}

static void boot(mc_fault_t boot_fault)
{
    mc_fault_latch_init(&latch);
    const mc_config_t c = ready_config();
    mc_ctrl_init(&ctrl, &c, &latch, boot_fault);
    const float off[3] = {MC_CSA_OFFSET_NOMINAL, MC_CSA_OFFSET_NOMINAL, MC_CSA_OFFSET_NOMINAL};
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_ctrl_set_offsets(&ctrl, off));
    mc_ctrl_set_driver_ready(&ctrl, true);
    ms(5); /* encoder primed, VBUS published */
}

static void arm(void)
{
    mc_ctrl_post_zero(&ctrl, 0.0f);
    tick(1);
    TEST_ASSERT_TRUE(ctrl.zeroed);
    TEST_ASSERT_EQUAL_INT(ZC_ACK_OK, mc_sup_check_enable(ctrl.state, &(mc_conditions_t){
                                                             true, true, true, true, true, true, true, false}));
    mc_ctrl_post(&ctrl, MC_REQ_ENABLE);
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, ctrl.state);
}

void setUp(void)
{
    enc_raw = 1000;
    enc_broken = false;
    vbus_v = 48.0f;
    plant_on = false;
    memset(plant_i, 0, sizeof plant_i);
    memset(forced_i, 0, sizeof forced_i);
    memset(&last, 0, sizeof last);
}

void tearDown(void) {}

static void test_state_machine_boots_idle_with_pwm_off(void)
{
    boot(MC_FAULT_NONE);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 48.0f, ctrl.vbus);
    const mc_conditions_t c = mc_ctrl_conditions(&ctrl);
    TEST_ASSERT_TRUE(c.encoder_ok && c.vbus_ok && c.offsets_ok && c.driver_ready);
    TEST_ASSERT_FALSE(c.zeroed);
}

static void test_state_machine_watchdog_boot_comes_up_in_fault(void)
{
    boot(MC_FAULT_WATCHDOG);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_WATCHDOG, mc_fault_latch_get(&latch));
    mc_ctrl_post(&ctrl, MC_REQ_ENABLE);
    ms(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
}

static void test_state_machine_enable_needs_zero_then_precharges(void)
{
    boot(MC_FAULT_NONE);
    mc_ctrl_post(&ctrl, MC_REQ_ENABLE);
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, ctrl.state); /* not zeroed */
    mc_ctrl_post_zero(&ctrl, 0.5f);
    tick(1);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, ctrl.pos_joint);
    mc_ctrl_post(&ctrl, MC_REQ_ENABLE);
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_LOW_SIDES, last.mode); /* bootstrap pre-charge */
    tick((int)MC_PRECHARGE_PERIODS - 1);
    TEST_ASSERT_EQUAL_INT(MC_PWM_LOW_SIDES, last.mode);
    tick(1);
    TEST_ASSERT_EQUAL_INT(MC_PWM_ACTIVE, last.mode);
}

static void test_state_machine_can_timeout_goes_to_damping(void)
{
    boot(MC_FAULT_NONE);
    arm();
    const zc_command_t cmd = {0};
    for (int k = 0; k < 40; k++) /* 200 Hz commands for 200 ms */
    {
        mc_ctrl_post_command(&ctrl, &cmd);
        ms(5);
    }
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, ctrl.state);
    /* Last command; the 1 kHz loop sees it on its next tick. */
    mc_ctrl_post_command(&ctrl, &cmd);
    ms(50);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, ctrl.state);
    ms(1); /* 50 ms without a command: TIMEOUT posted */
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, ctrl.state);
    /* DAMPING is current-controlled PWM, not a phase short and not off. */
    TEST_ASSERT_EQUAL_INT(MC_PWM_ACTIVE, last.mode);
    /* ENABLE clears it. */
    mc_ctrl_post(&ctrl, MC_REQ_ENABLE);
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_ACTIVE, last.mode);
}

static void test_state_machine_disable_goes_to_damping(void)
{
    boot(MC_FAULT_NONE);
    arm();
    ms(2);
    mc_ctrl_post(&ctrl, MC_REQ_DISABLE);
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_ACTIVE, last.mode);
}

static void test_state_machine_encoder_failure_in_damping_faults(void)
{
    boot(MC_FAULT_NONE);
    arm();
    ms(2);
    mc_ctrl_post(&ctrl, MC_REQ_DISABLE);
    ms(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, ctrl.state);
    enc_broken = true;
    bool tripped = false;
    for (uint32_t k = 0; k < AS5047P_MAX_CONSECUTIVE_BAD + 1U; k++)
    {
        tick(1);
        tripped = tripped || last.trip == MC_FAULT_ENCODER;
    }
    TEST_ASSERT_TRUE(tripped);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_ENCODER, mc_fault_latch_get(&latch));
    /* Encoder comes back: still FAULT (latched). */
    enc_broken = false;
    mc_ctrl_post(&ctrl, MC_REQ_ENABLE);
    ms(5);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
}

static void test_state_machine_encoder_failure_in_idle_only_blocks_arming(void)
{
    boot(MC_FAULT_NONE);
    enc_broken = true;
    ms(2);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_fault_latch_get(&latch));
    TEST_ASSERT_FALSE(mc_ctrl_conditions(&ctrl).encoder_ok);
}

static void test_state_machine_overcurrent_trips_to_fault(void)
{
    boot(MC_FAULT_NONE);
    arm();
    tick((int)MC_PRECHARGE_PERIODS + 1);
    forced_i[0] = 30.0f; /* > I_TRIP 25 A for the 170KV */
    forced_i[1] = -15.0f;
    forced_i[2] = -15.0f;
    tick(1);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_OVERCURRENT, last.trip);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
}

static void test_state_machine_external_fault_latch_is_obeyed(void)
{
    boot(MC_FAULT_NONE);
    arm();
    tick(30);
    /* e.g. the TIM1 break interrupt latched nFAULT from another context. */
    TEST_ASSERT_TRUE(mc_fault_latch_set(&latch, MC_FAULT_DRIVER_NFAULT));
    tick(1);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
}

static void test_state_machine_overvoltage_in_idle_faults(void)
{
    boot(MC_FAULT_NONE);
    vbus_v = 59.0f;
    tick(1);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_VBUS_OV, last.trip);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
}

static void test_state_machine_fault_phase_short_above_65v(void)
{
    boot(MC_FAULT_WATCHDOG);
    vbus_v = 62.0f;
    ms(2);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
    vbus_v = 66.0f;
    tick((int)MC_PHASE_SHORT_QUALIFY - 1);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
    tick(1);
    TEST_ASSERT_EQUAL_INT(MC_PWM_LOW_SIDES, last.mode);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, last.trip); /* never trips over its own short */
    vbus_v = 61.0f;
    ms(1);
    TEST_ASSERT_EQUAL_INT(MC_PWM_LOW_SIDES, last.mode);
    vbus_v = 59.0f;
    tick(1);
    TEST_ASSERT_EQUAL_INT(MC_PWM_OFF, last.mode);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
}

static void test_state_machine_undervoltage_only_when_active(void)
{
    boot(MC_FAULT_NONE);
    vbus_v = 24.0f; /* bench supply */
    ms(5);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_fault_latch_get(&latch));
    TEST_ASSERT_EQUAL_INT(ZC_ACK_VBUS_RANGE, mc_sup_check_enable(ctrl.state, &(mc_conditions_t){
                                                                    true, true, true, true, true, true,
                                                                    mc_ctrl_conditions(&ctrl).vbus_ok, false}));
    vbus_v = 48.0f;
    ms(1);
    arm();
    vbus_v = 25.0f;
    ms(2);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_FAULT, ctrl.state);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_VBUS_UV, mc_fault_latch_get(&latch));
}

static void test_state_machine_stale_command_dropped_on_enable(void)
{
    boot(MC_FAULT_NONE);
    const zc_command_t old = {.p_des = 1.0f, .kp = 100.0f};
    mc_ctrl_post_command(&ctrl, &old); /* arrives while IDLE */
    arm();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ctrl.cmd.kp);
    const zc_command_t fresh = {.t_ff = 1.0f};
    mc_ctrl_post_command(&ctrl, &fresh);
    tick(1);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, ctrl.cmd.t_ff);
}

static void test_state_machine_current_loop_tracks_torque_on_plant(void)
{
    /* Locked rotor, R-L windings: a feed-forward torque must turn into the
     * matching q-axis current, with d-axis current held at zero. */
    boot(MC_FAULT_NONE);
    plant_on = true;
    arm();
    const float tau = 2.0f; /* N*m at the joint */
    const zc_command_t cmd = {.t_ff = tau};
    for (int k = 0; k < 20; k++)
    {
        mc_ctrl_post_command(&ctrl, &cmd);
        ms(1);
    }
    const mc_motor_limits_t *lim = &mc_motor_limits[ZC_VARIANT_170KV];
    const float iq_expect = tau / (20.0f * lim->kt);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, iq_expect, ctrl.iq);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, ctrl.id);
    TEST_ASSERT_EQUAL_INT(MC_FAULT_NONE, mc_fault_latch_get(&latch));

    /* A huge torque request is clamped to I_LIMIT. */
    const zc_command_t big = {.t_ff = 30.0f}; /* posted directly, beyond the CAN range */
    for (int k = 0; k < 20; k++)
    {
        mc_ctrl_post_command(&ctrl, &big);
        ms(1);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.3f, lim->i_limit, ctrl.iq);

    /* DAMPING clamps the current to I_CONT. Spin the "encoder" so there is
     * velocity to damp. */
    mc_ctrl_post(&ctrl, MC_REQ_DISABLE);
    for (int k = 0; k < 400; k++)
    {
        enc_raw = (uint16_t)((enc_raw + 60U) % 16384U); /* ~460 rad/s motor, 23 rad/s joint */
        tick(1);
    }
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, ctrl.state);
    TEST_ASSERT_TRUE(ctrl.iq < 0.0f); /* opposes positive velocity */
    TEST_ASSERT_TRUE(fabsf(ctrl.iq) <= lim->i_cont + 0.3f);
}

static void test_state_machine_state_reply(void)
{
    boot(MC_FAULT_NONE);
    zc_state_reply_t r;
    mc_ctrl_state_reply(&ctrl, &r);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_IDLE, r.state);
    TEST_ASSERT_EQUAL_UINT8(ZC_FLAG_CONFIGURED | ZC_FLAG_CALIBRATED, r.flags);
    TEST_ASSERT_EQUAL_UINT8(0, r.fault);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 25.0f, r.temperature_c);
    arm();
    mc_ctrl_state_reply(&ctrl, &r);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, r.state);
    TEST_ASSERT_BITS_HIGH(ZC_FLAG_ZEROED, r.flags);
}

static void test_state_machine_config_change_refused_while_armed(void)
{
    boot(MC_FAULT_NONE);
    arm();
    mc_config_t other = ready_config();
    other.variant = ZC_VARIANT_240KV;
    mc_ctrl_apply_config(&ctrl, &other);
    TEST_ASSERT_EQUAL_PTR(&mc_motor_limits[ZC_VARIANT_170KV], ctrl.lim);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_state_machine_enable_preconditions_in_order);
    RUN_TEST(test_state_machine_other_checks);
    RUN_TEST(test_state_machine_transitions);
    RUN_TEST(test_state_machine_boots_idle_with_pwm_off);
    RUN_TEST(test_state_machine_watchdog_boot_comes_up_in_fault);
    RUN_TEST(test_state_machine_enable_needs_zero_then_precharges);
    RUN_TEST(test_state_machine_can_timeout_goes_to_damping);
    RUN_TEST(test_state_machine_disable_goes_to_damping);
    RUN_TEST(test_state_machine_encoder_failure_in_damping_faults);
    RUN_TEST(test_state_machine_encoder_failure_in_idle_only_blocks_arming);
    RUN_TEST(test_state_machine_overcurrent_trips_to_fault);
    RUN_TEST(test_state_machine_external_fault_latch_is_obeyed);
    RUN_TEST(test_state_machine_overvoltage_in_idle_faults);
    RUN_TEST(test_state_machine_fault_phase_short_above_65v);
    RUN_TEST(test_state_machine_undervoltage_only_when_active);
    RUN_TEST(test_state_machine_stale_command_dropped_on_enable);
    RUN_TEST(test_state_machine_current_loop_tracks_torque_on_plant);
    RUN_TEST(test_state_machine_state_reply);
    RUN_TEST(test_state_machine_config_change_refused_while_armed);
    return UNITY_END();
}
