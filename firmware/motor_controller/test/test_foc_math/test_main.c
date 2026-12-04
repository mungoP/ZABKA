/**
 * @file test_main.c
 * @brief FOC math: wrapping, fast sin/cos, Clarke/Park, SVPWM, PI anti-windup,
 *        three-shunt reconstruction.
 */
#include <math.h>

#include "control/mc_board.h"
#include "control/mc_ctrl.h"
#include "control/mc_math.h"
#include "control/mc_pi.h"
#include "unity.h"

void setUp(void) {}

void tearDown(void) {}

static void test_foc_math_wrap(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, mc_wrap_pm_pi(MC_2PI));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -MC_PI + 0.1f, mc_wrap_pm_pi(MC_PI + 0.1f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, mc_wrap_pm_pi(1.0f + 1000.0f * MC_2PI));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -1.0f, mc_wrap_pm_pi(-1.0f - 777.0f * MC_2PI));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc_wrap_pm_pi(NAN));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mc_wrap_pm_pi(INFINITY));
    for (float a = -50.0f; a < 50.0f; a += 0.37f)
    {
        const float w = mc_wrap_2pi(a);
        TEST_ASSERT_TRUE(w >= 0.0f && w < MC_2PI);
        const float p = mc_wrap_pm_pi(a);
        TEST_ASSERT_TRUE(p >= -MC_PI && p < MC_PI);
    }
}

static void test_foc_math_sincos_accuracy(void)
{
    float worst = 0.0f;
    for (float a = -40.0f; a < 40.0f; a += 0.001f)
    {
        float s;
        float c;
        mc_sincos(a, &s, &c);
        const float es = fabsf(s - sinf(a));
        const float ec = fabsf(c - cosf(a));
        worst = es > worst ? es : worst;
        worst = ec > worst ? ec : worst;
    }
    TEST_ASSERT_TRUE(worst < 3e-6f);
}

static void test_foc_math_clarke_park_round_trip(void)
{
    /* Balanced currents of amplitude 5 A at electrical angle th give id = 0,
     * iq = 5 when Park uses th + 90 deg ... check via inverse transforms. */
    for (float th = -3.0f; th < 3.0f; th += 0.25f)
    {
        const float a = 5.0f * cosf(th);
        const float b = 5.0f * cosf(th - 2.0943951f);
        const float c = 5.0f * cosf(th + 2.0943951f);
        const mc_ab_t ab = mc_clarke(a, b, c);
        /* Amplitude invariant: the vector length is the phase amplitude. */
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, sqrtf(ab.alpha * ab.alpha + ab.beta * ab.beta));
        float s;
        float co;
        mc_sincos(th, &s, &co);
        const mc_dq_t dq = mc_park(ab, s, co);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, dq.d);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, dq.q);
        const mc_ab_t back = mc_inv_park(dq, s, co);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, ab.alpha, back.alpha);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, ab.beta, back.beta);
        float abc[3];
        mc_inv_clarke(back, abc);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, a, abc[0]);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, b, abc[1]);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, c, abc[2]);
    }
}

static void test_foc_math_svpwm(void)
{
    float d[3];
    mc_svpwm((mc_ab_t){0.0f, 0.0f}, 48.0f, 0.0f, 0.94f, d);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, d[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, d[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, d[2]);

    /* At the linear limit every duty stays within [1 - dmax, dmax], and the
     * line-to-line voltages reproduce the commanded vector. */
    const float vbus = 48.0f;
    const float vmax = mc_svpwm_vmax(vbus, 0.94f);
    for (float th = 0.0f; th < MC_2PI; th += 0.05f)
    {
        const mc_ab_t v = {vmax * cosf(th), vmax * sinf(th)};
        mc_svpwm(v, vbus, 0.0f, 0.94f, d);
        float abc[3];
        mc_inv_clarke(v, abc);
        for (int k = 0; k < 3; k++)
        {
            TEST_ASSERT_TRUE(d[k] <= 0.94f + 1e-5f && d[k] >= 0.06f - 1e-5f);
        }
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, abc[0] - abc[1], (d[0] - d[1]) * vbus);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, abc[1] - abc[2], (d[1] - d[2]) * vbus);
    }
    /* Garbage in: zero volts out. */
    mc_svpwm((mc_ab_t){NAN, 1.0f}, vbus, 0.0f, 0.94f, d);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, d[0]);
    mc_svpwm((mc_ab_t){1.0f, 1.0f}, 0.0f, 0.0f, 0.94f, d);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, d[2]);
}

static void test_foc_math_dq_limit(void)
{
    mc_dq_t v = {3.0f, 4.0f};
    TEST_ASSERT_FALSE(mc_dq_limit(&v, 5.0f));
    TEST_ASSERT_TRUE(mc_dq_limit(&v, 2.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, v.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, v.q);
    v = (mc_dq_t){NAN, 1.0f};
    TEST_ASSERT_TRUE(mc_dq_limit(&v, 2.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v.d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v.q);
}

static void test_foc_math_pi_antiwindup(void)
{
    mc_current_pi_t pi;
    mc_current_pi_tune(&pi, 0.12f, 60e-6f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 60e-6f * MC_2PI * 1000.0f, pi.kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.12f * MC_2PI * 1000.0f, pi.ki);
    mc_current_pi_reset(&pi);

    /* Huge error held for a long time: output pinned at vmax, integrator bounded. */
    bool sat = false;
    mc_dq_t v = {0};
    for (int k = 0; k < 100000; k++)
    {
        v = mc_current_pi_step(&pi, (mc_dq_t){0.0f, 100.0f}, (mc_dq_t){0.0f, 0.0f}, 10.0f, MC_TS, &sat);
    }
    TEST_ASSERT_TRUE(sat);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, sqrtf(v.d * v.d + v.q * v.q));
    TEST_ASSERT_TRUE(fabsf(pi.integ_q) <= 10.0f);

    /* Error reverses: the output leaves saturation at once (no wind-up). */
    v = mc_current_pi_step(&pi, (mc_dq_t){0.0f, -100.0f}, (mc_dq_t){0.0f, 0.0f}, 10.0f, MC_TS, &sat);
    TEST_ASSERT_TRUE(v.q < 0.0f);
}

static void test_foc_math_three_shunt_reconstruction(void)
{
    const float meas[3] = {4.0f, -1.0f, 999.0f}; /* phase W reading is junk */
    const float duty[3] = {0.40f, 0.30f, 0.90f};
    float out[3];
    TEST_ASSERT_EQUAL_INT(2, mc_reconstruct_currents(meas, duty, out));
    TEST_ASSERT_EQUAL_FLOAT(4.0f, out[0]);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, out[1]);
    TEST_ASSERT_EQUAL_FLOAT(-3.0f, out[2]);
    const float duty_u[3] = {0.93f, 0.5f, 0.2f};
    const float meas_u[3] = {-50.0f, 2.0f, 1.0f};
    TEST_ASSERT_EQUAL_INT(0, mc_reconstruct_currents(meas_u, duty_u, out));
    TEST_ASSERT_EQUAL_FLOAT(-3.0f, out[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_foc_math_wrap);
    RUN_TEST(test_foc_math_sincos_accuracy);
    RUN_TEST(test_foc_math_clarke_park_round_trip);
    RUN_TEST(test_foc_math_svpwm);
    RUN_TEST(test_foc_math_dq_limit);
    RUN_TEST(test_foc_math_pi_antiwindup);
    RUN_TEST(test_foc_math_three_shunt_reconstruction);
    return UNITY_END();
}
