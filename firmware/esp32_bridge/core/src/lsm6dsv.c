/**
 * @file lsm6dsv.c
 * @brief LSM6DSV init sequence, sample decoding and the mounting axis map:
 *        see lsm6dsv.h (datasheet DS13476 Rev 5).
 */
#include "bridge/lsm6dsv.h"

/*
 * Filters. The Pi gets one sample per 5 ms STATE packet, i.e. 200 Hz, so
 * anything the chip passes above 100 Hz (motor and gearbox vibration, foot
 * impacts) would alias into the band the policy sees. Both bandwidths sit
 * below that:
 *   - Gyro: LPF1 on with LPF1_G_BW = 100. At 480 Hz ODR, LPF1 + LPF2 give
 *     94 Hz (Table 63), against 187 Hz for LPF2 alone (Table 20). The gyro
 *     feeds the policy's base_ang_vel directly, so keep its delay small rather
 *     than filtering harder.
 *   - Accel: low-pass path through LPF2 (HP_SLOPE_XL_EN = 0, LPF2_XL_EN = 1)
 *     at ODR/10 = 48 Hz (Table 68), against ODR/2 = 240 Hz from LPF1 alone.
 *     The accel mostly gives the gravity direction, which is slow, and it
 *     takes the full force of foot impacts, so it gets the tighter filter.
 * Both can be retuned here without touching anything else; the tests only
 * check the full scales, ODRs and the must-be-zero bits.
 */
const lsm6dsv_reg_t lsm6dsv_init[LSM6DSV_INIT_LEN] = {
    /* BDU: an axis's two bytes always come from the same sample. IF_INC: one
     * burst reads all 12. Both are the reset default (Table 23: CTRL3 = 44h),
     * written anyway so the read-back proves it. */
    {LSM6DSV_REG_CTRL3, LSM6DSV_CTRL3_BDU | LSM6DSV_CTRL3_IF_INC},
    {LSM6DSV_REG_CTRL6, LSM6DSV_LPF1_G_BW_100 | LSM6DSV_FS_G_2000DPS},
    {LSM6DSV_REG_CTRL7, LSM6DSV_CTRL7_LPF1_G_EN},
    {LSM6DSV_REG_CTRL8, LSM6DSV_HP_LPF2_XL_BW_ODR_10 | LSM6DSV_FS_XL_16G},
    {LSM6DSV_REG_CTRL9, LSM6DSV_CTRL9_LPF2_XL_EN},
    /* Last: leaving power-down starts the sensors with the settings above. */
    {LSM6DSV_REG_CTRL1, LSM6DSV_OP_MODE_HP | LSM6DSV_ODR_480HZ},
    {LSM6DSV_REG_CTRL2, LSM6DSV_OP_MODE_HP | LSM6DSV_ODR_480HZ},
};

/*
 * MOUNTING: SET THIS ONCE THE IMU IS FITTED. Body x, y, z are the axes of the
 * robot model's base link (software/policies/.../robot.urdf), the frame the
 * policy's base_ang_vel and projected_gravity are in. For each body axis, pick
 * the sensor axis that points the same way and its sign. To check it: with the
 * robot standing level, the up axis must read about +9.81 m/s^2 in
 * `python -m zabka_bridge monitor`; tip the nose down and the gyro axis about
 * which it pitches must match the URDF's sign. lsm6dsv_axes_valid() rejects
 * anything that isn't a rotation (the IMU then stays off), and the host tests
 * check this table.
 *
 * PLACEHOLDER: identity, i.e. sensor X, Y, Z = body x, y, z.
 */
const lsm6dsv_axes_t lsm6dsv_body_axes = {
    .axis = {0, 1, 2},
    .sign = {+1, +1, +1},
};

bool lsm6dsv_axes_valid(const lsm6dsv_axes_t *a)
{
    unsigned seen = 0;
    int sign = 1;
    for (unsigned i = 0; i < 3U; i++)
    {
        if (a->axis[i] > 2U || (seen & (1U << a->axis[i])) != 0U || (a->sign[i] != 1 && a->sign[i] != -1))
        {
            return false;
        }
        seen |= 1U << a->axis[i];
        sign *= a->sign[i];
    }
    /* Determinant of a signed permutation: the permutation's parity (odd =
     * -1, one per inversion) times the product of the signs. */
    for (unsigned i = 0; i < 3U; i++)
    {
        for (unsigned j = i + 1U; j < 3U; j++)
        {
            if (a->axis[i] > a->axis[j])
            {
                sign = -sign;
            }
        }
    }
    return sign == 1;
}

/* Two's complement, low byte first. Done in int32 so no out-of-range
 * conversion to int16_t is needed (that is implementation-defined in C). */
static int32_t get_s16(const uint8_t *p)
{
    const int32_t u = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
    return u >= 0x8000 ? u - 0x10000 : u;
}

static void remap(const lsm6dsv_axes_t *axes, const float s[3], float out[3])
{
    for (unsigned i = 0; i < 3U; i++)
    {
        const float v = s[axes->axis[i]];
        out[i] = axes->sign[i] < 0 ? -v : v;
    }
}

void lsm6dsv_decode(const uint8_t raw[LSM6DSV_OUT_LEN], const lsm6dsv_axes_t *axes, float gyro[3], float accel[3])
{
    /* Table 3 sensitivities, folded into one float factor each. */
    static const float k_gyro = LSM6DSV_GYRO_MDPS_PER_LSB * 0.001f * (3.14159265f / 180.0f); /* rad/s per LSB */
    static const float k_accel = LSM6DSV_ACCEL_MG_PER_LSB * 0.001f * LSM6DSV_STANDARD_G;    /* m/s^2 per LSB */
    float g[3];
    float a[3];
    for (unsigned i = 0; i < 3U; i++)
    {
        g[i] = (float)get_s16(&raw[2U * i]) * k_gyro;
        a[i] = (float)get_s16(&raw[6U + 2U * i]) * k_accel;
    }
    remap(axes, g, gyro);
    remap(axes, a, accel);
}
