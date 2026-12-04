/**
 * @file test_main.c
 * @brief Calibration against a simulated motor: R-L windings with a dead-time
 *        voltage error, a rotor that follows the stator field with friction
 *        lag, and a 14-bit encoder with known direction and offset.
 */
#include <math.h>
#include <string.h>

#include "control/mc_board.h"
#include "control/mc_calib.h"
#include "control/mc_math.h"
#include "unity.h"

typedef struct
{
    /* Truth. */
    float r;
    float l;
    int pp;
    int dir;          /* encoder counts up (+1) or down (-1) as theta_e advances */
    float mech0;      /* encoder reading when theta_e = 0 */
    float lag;        /* rad (electrical) the rotor trails the field when moving */
    float vdt;        /* dead-time voltage error, opposes the current */
    bool stuck;       /* rotor cannot move */
    bool open_phase;  /* no current can flow */

    /* State. */
    mc_ab_t i;
    mc_ab_t v_prev;
    float theta_r;    /* rotor electrical angle (continuous) */
    float target_prev;
} motor_t;

static motor_t m;
static mc_calib_t cal;

static void motor_reset(void)
{
    memset(&m, 0, sizeof m);
    m.r = 0.12f;
    m.l = 60e-6f;
    m.pp = 14;
    m.dir = -1;
    m.mech0 = 2.0f;
    m.lag = 0.08f;
    m.vdt = 0.25f;
}

/* Encoder: single-turn angle quantised to 14 bits, plus the unwrapped value. */
static void encoder(float *single, float *multi)
{
    const float mech = (float)m.dir * m.theta_r / (float)m.pp + m.mech0;
    const float lsb = MC_2PI / 16384.0f;
    const float q = floorf(mech / lsb) * lsb;
    *multi = q;
    *single = mc_wrap_2pi(q);
}

static void motor_step(mc_ab_t v_now)
{
    /* The interval up to the next sample carries half the previous output and
     * half the new one (CCRs reload at both counter extremes). */
    mc_ab_t v = {0.5f * (m.v_prev.alpha + v_now.alpha), 0.5f * (m.v_prev.beta + v_now.beta)};
    m.v_prev = v_now;
    const float imag = sqrtf(m.i.alpha * m.i.alpha + m.i.beta * m.i.beta);
    if (imag > 0.05f)
    {
        v.alpha -= m.vdt * m.i.alpha / imag;
        v.beta -= m.vdt * m.i.beta / imag;
    }
    if (m.open_phase)
    {
        m.i.alpha = m.i.beta = 0.0f;
    }
    else
    {
        const float a = expf(-m.r / m.l * MC_TS);
        m.i.alpha = m.i.alpha * a + (1.0f - a) * v.alpha / m.r;
        m.i.beta = m.i.beta * a + (1.0f - a) * v.beta / m.r;
    }
    /* Rotor follows the current vector (with lag when the vector moves). */
    if (!m.stuck && imag > 1.0f)
    {
        const float target = atan2f(m.i.beta, m.i.alpha);
        const float d = mc_wrap_pm_pi(target - m.target_prev);
        m.target_prev = target;
        float lag = 0.0f;
        if (d > 1e-5f)
        {
            lag = -m.lag;
        }
        else if (d < -1e-5f)
        {
            lag = m.lag;
        }
        /* Unwrapped rotor angle near the target. */
        m.theta_r += mc_wrap_pm_pi(target + lag - m.theta_r);
    }
}

static mc_cal_phase_t run(uint32_t max_steps)
{
    mc_calib_start(&cal, 4.0f, MC_TS);
    for (uint32_t k = 0; k < max_steps; k++)
    {
        float single;
        float multi;
        encoder(&single, &multi);
        const float i_abc[3] = {
            m.i.alpha,
            -0.5f * m.i.alpha + MC_SQRT3_BY_2 * m.i.beta,
            -0.5f * m.i.alpha - MC_SQRT3_BY_2 * m.i.beta,
        };
        mc_ab_t v;
        const mc_cal_phase_t ph = mc_calib_step(&cal, i_abc, true, single, multi, 24.0f, &v);
        if (ph == MC_CAL_PHASE_DONE || ph == MC_CAL_PHASE_FAILED)
        {
            return ph;
        }
        motor_step(v);
    }
    return cal.phase;
}

void setUp(void)
{
    motor_reset();
}

void tearDown(void) {}

static void check_success(void)
{
    TEST_ASSERT_EQUAL_INT(MC_CAL_PHASE_DONE, run(400000));
    TEST_ASSERT_EQUAL_INT(MC_CAL_OK, cal.result);
    TEST_ASSERT_FLOAT_WITHIN(0.05f * m.r, m.r, cal.r_phase); /* dead time cancelled */
    TEST_ASSERT_FLOAT_WITHIN(0.10f * m.l, m.l, cal.l_phase);
    TEST_ASSERT_EQUAL_UINT8(14, cal.pole_pairs);
    TEST_ASSERT_EQUAL_INT8(m.dir, cal.dir);
    /* theta_e = dir * pp * mech - offset, so offset = dir * pp * mech0. */
    const float expect = mc_wrap_pm_pi((float)m.dir * (float)m.pp * m.mech0);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.0f, mc_wrap_pm_pi(cal.offset - expect));
}

static void test_calibration_recovers_motor_parameters(void)
{
    check_success();
}

static void test_calibration_forward_encoder(void)
{
    m.dir = 1;
    m.mech0 = -0.7f;
    m.r = 0.077f;
    m.l = 35e-6f;
    check_success();
}

static void test_calibration_stuck_rotor_fails(void)
{
    m.stuck = true;
    TEST_ASSERT_EQUAL_INT(MC_CAL_PHASE_FAILED, run(400000));
    TEST_ASSERT_EQUAL_INT(MC_CAL_ERR_NO_MOTION, cal.result);
}

static void test_calibration_open_phase_fails(void)
{
    m.open_phase = true;
    TEST_ASSERT_EQUAL_INT(MC_CAL_PHASE_FAILED, run(400000));
    TEST_ASSERT_EQUAL_INT(MC_CAL_ERR_CURRENT, cal.result);
}

static void test_calibration_wrong_pole_count_fails(void)
{
    m.pp = 7;
    TEST_ASSERT_EQUAL_INT(MC_CAL_PHASE_FAILED, run(400000));
    TEST_ASSERT_EQUAL_INT(MC_CAL_ERR_POLE_PAIRS, cal.result);
}

static void test_calibration_abort(void)
{
    mc_calib_start(&cal, 4.0f, MC_TS);
    mc_calib_abort(&cal);
    TEST_ASSERT_EQUAL_INT(MC_CAL_PHASE_FAILED, cal.phase);
    TEST_ASSERT_EQUAL_INT(MC_CAL_ERR_ABORTED, cal.result);
    mc_ab_t v;
    const float i0[3] = {0};
    mc_calib_step(&cal, i0, true, 0.0f, 0.0f, 24.0f, &v);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v.alpha);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v.beta);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_calibration_recovers_motor_parameters);
    RUN_TEST(test_calibration_forward_encoder);
    RUN_TEST(test_calibration_stuck_rotor_fails);
    RUN_TEST(test_calibration_open_phase_fails);
    RUN_TEST(test_calibration_wrong_pole_count_fails);
    RUN_TEST(test_calibration_abort);
    return UNITY_END();
}
