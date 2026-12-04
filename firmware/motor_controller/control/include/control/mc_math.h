/**
 * @file mc_math.h
 * @brief Single-precision FOC math: angle wrapping, fast sin/cos, Clarke/Park,
 *        space-vector PWM. Pure C, no HAL, no double precision.
 */
#ifndef CONTROL_MC_MATH_H
#define CONTROL_MC_MATH_H

#include <stdbool.h>
#include <stdint.h>

#define MC_PI          3.14159265358979f
#define MC_2PI         6.28318530717959f
#define MC_HALF_PI     1.57079632679490f
#define MC_INV_2PI     0.159154943091895f
#define MC_SQRT3       1.73205080756888f
#define MC_INV_SQRT3   0.577350269189626f
#define MC_SQRT3_BY_2  0.866025403784439f

typedef struct
{
    float alpha;
    float beta;
} mc_ab_t;

typedef struct
{
    float d;
    float q;
} mc_dq_t;

static inline float mc_clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float mc_absf(float x)
{
    return x < 0.0f ? -x : x;
}

static inline float mc_maxf(float a, float b)
{
    return a > b ? a : b;
}

static inline float mc_minf(float a, float b)
{
    return a < b ? a : b;
}

/** true if x is a finite number (not NaN, not +-inf). */
static inline bool mc_isfinite(float x)
{
    return (x == x) && (x - x == 0.0f);
}

/** Wrap to [-pi, pi). Exact for |a| < 1e6 rad; returns 0 for non-finite input. */
float mc_wrap_pm_pi(float a);

/** Wrap to [0, 2*pi). Same domain as mc_wrap_pm_pi(). */
float mc_wrap_2pi(float a);

/**
 * sin and cos of theta (any finite angle) by range reduction plus an odd
 * Taylor polynomial to x^11 on [-pi/2, pi/2]. Max error about 1e-6, roughly
 * 40 cycles on a Cortex-M4F, versus several hundred for newlib's sinf/cosf.
 */
void mc_sincos(float theta, float *s, float *c);

/** Amplitude-invariant Clarke transform from all three phase currents. */
mc_ab_t mc_clarke(float a, float b, float c);

/** Park transform, given sin/cos of the electrical angle. */
mc_dq_t mc_park(mc_ab_t ab, float s, float c);

/** Inverse Park transform. */
mc_ab_t mc_inv_park(mc_dq_t dq, float s, float c);

/** Inverse Clarke (amplitude invariant): phase voltages from alpha/beta. */
void mc_inv_clarke(mc_ab_t ab, float abc[3]);

/**
 * Limit the magnitude of a dq vector to vmax, keeping its direction.
 * @return true if the vector was limited.
 */
bool mc_dq_limit(mc_dq_t *v, float vmax);

/**
 * Largest voltage-vector magnitude that keeps every SVPWM duty inside
 * [1 - duty_max, duty_max]: (2*duty_max - 1) * vbus / sqrt(3).
 */
float mc_svpwm_vmax(float vbus, float duty_max);

/**
 * Space-vector PWM by min-max zero-sequence injection.
 * duty[i] = 0.5 + (v_i - (max + min) / 2) / vbus, clamped to [duty_min, duty_max].
 * Duty is the high-side on fraction of a center-aligned PWM period.
 * A non-finite input or vbus <= 1 V gives 50 % on every phase (zero voltage).
 */
void mc_svpwm(mc_ab_t v, float vbus, float duty_min, float duty_max, float duty[3]);

#endif /* CONTROL_MC_MATH_H */
