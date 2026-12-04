#include "control/mc_math.h"

float mc_wrap_pm_pi(float a)
{
    if (!mc_isfinite(a) || mc_absf(a) > 1.0e6f)
    {
        return 0.0f;
    }
    /* Remove whole turns by truncation, then fix up the last step. */
    const int32_t k = (int32_t)(a * MC_INV_2PI);
    a -= (float)k * MC_2PI;
    while (a >= MC_PI)
    {
        a -= MC_2PI;
    }
    while (a < -MC_PI)
    {
        a += MC_2PI;
    }
    return a;
}

float mc_wrap_2pi(float a)
{
    a = mc_wrap_pm_pi(a);
    if (a < 0.0f)
    {
        a += MC_2PI;
    }
    if (a >= MC_2PI) /* -tiny + 2*pi can round up to 2*pi */
    {
        a = 0.0f;
    }
    return a;
}

/* sin(x) for x in [-pi/2, pi/2]: Taylor series to x^11, error < 6e-8 + rounding. */
static float sin_poly(float x)
{
    const float x2 = x * x;
    float p = -2.50521084e-8f;       /* -1/11! */
    p = p * x2 + 2.75573192e-6f;     /*  1/9!  */
    p = p * x2 - 1.98412698e-4f;     /* -1/7!  */
    p = p * x2 + 8.33333333e-3f;     /*  1/5!  */
    p = p * x2 - 1.66666667e-1f;     /* -1/3!  */
    return x + x * x2 * p;
}

/* Fold any x in [-pi, pi) into [-pi/2, pi/2] with the same sine. */
static float fold(float x)
{
    if (x > MC_HALF_PI)
    {
        return MC_PI - x;
    }
    if (x < -MC_HALF_PI)
    {
        return -MC_PI - x;
    }
    return x;
}

void mc_sincos(float theta, float *s, float *c)
{
    const float x = mc_wrap_pm_pi(theta);
    float y = x + MC_HALF_PI; /* cos(x) = sin(x + pi/2) */
    if (y >= MC_PI)
    {
        y -= MC_2PI;
    }
    *s = sin_poly(fold(x));
    *c = sin_poly(fold(y));
}

mc_ab_t mc_clarke(float a, float b, float c)
{
    const mc_ab_t r = {
        .alpha = (2.0f * a - b - c) * (1.0f / 3.0f),
        .beta = (b - c) * MC_INV_SQRT3,
    };
    return r;
}

mc_dq_t mc_park(mc_ab_t ab, float s, float c)
{
    const mc_dq_t r = {
        .d = ab.alpha * c + ab.beta * s,
        .q = -ab.alpha * s + ab.beta * c,
    };
    return r;
}

mc_ab_t mc_inv_park(mc_dq_t dq, float s, float c)
{
    const mc_ab_t r = {
        .alpha = dq.d * c - dq.q * s,
        .beta = dq.d * s + dq.q * c,
    };
    return r;
}

void mc_inv_clarke(mc_ab_t ab, float abc[3])
{
    abc[0] = ab.alpha;
    abc[1] = -0.5f * ab.alpha + MC_SQRT3_BY_2 * ab.beta;
    abc[2] = -0.5f * ab.alpha - MC_SQRT3_BY_2 * ab.beta;
}

/*
 * Square root for vector limiting. On the Cortex-M4F this is one VSQRT.F32
 * (14 cycles), without libm's errno path. The host build (tests) uses libm.
 */
#if defined(__arm__) && defined(__ARM_FP) && defined(__GNUC__)
static float sqrt_f(float x)
{
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
}
#else
#include <math.h>
static float sqrt_f(float x)
{
    return sqrtf(x);
}
#endif

bool mc_dq_limit(mc_dq_t *v, float vmax)
{
    const float mag2 = v->d * v->d + v->q * v->q;
    if (!(vmax > 0.0f))
    {
        v->d = 0.0f;
        v->q = 0.0f;
        return true;
    }
    if (!(mag2 <= vmax * vmax)) /* also catches NaN */
    {
        if (!mc_isfinite(mag2))
        {
            v->d = 0.0f;
            v->q = 0.0f;
            return true;
        }
        const float k = vmax / sqrt_f(mag2);
        v->d *= k;
        v->q *= k;
        return true;
    }
    return false;
}

float mc_svpwm_vmax(float vbus, float duty_max)
{
    return (2.0f * duty_max - 1.0f) * vbus * MC_INV_SQRT3;
}

void mc_svpwm(mc_ab_t v, float vbus, float duty_min, float duty_max, float duty[3])
{
    if (!(vbus > 1.0f) || !mc_isfinite(v.alpha) || !mc_isfinite(v.beta))
    {
        duty[0] = duty[1] = duty[2] = 0.5f;
        return;
    }
    float abc[3];
    mc_inv_clarke(v, abc);
    const float vmax = mc_maxf(abc[0], mc_maxf(abc[1], abc[2]));
    const float vmin = mc_minf(abc[0], mc_minf(abc[1], abc[2]));
    const float offset = -0.5f * (vmax + vmin);
    const float inv_vbus = 1.0f / vbus;
    for (int i = 0; i < 3; i++)
    {
        duty[i] = mc_clampf(0.5f + (abc[i] + offset) * inv_vbus, duty_min, duty_max);
    }
}
