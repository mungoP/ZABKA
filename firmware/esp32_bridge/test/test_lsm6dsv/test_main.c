/**
 * @file test_main.c
 * @brief LSM6DSV core (core/src/lsm6dsv.c): register constants, the init
 *        table, decode scaling and byte order, and the axis map.
 *
 * The expected numbers are typed in from the datasheet (DS13476 Rev 5) rather
 * than taken from the header's macros, so a wrong macro fails here.
 */
#include <string.h>

#include "bridge/lsm6dsv.h"
#include "unity.h"

void setUp(void) {}

void tearDown(void) {}

static const lsm6dsv_axes_t k_identity = {.axis = {0, 1, 2}, .sign = {1, 1, 1}};

/* Value written to reg by the init table; fails if it isn't written exactly once. */
static uint8_t init_value(uint8_t reg)
{
    int found = -1;
    for (unsigned i = 0; i < LSM6DSV_INIT_LEN; i++)
    {
        if (lsm6dsv_init[i].reg == reg)
        {
            TEST_ASSERT_EQUAL_INT_MESSAGE(-1, found, "register written twice");
            found = (int)i;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(found >= 0, "register not in the init table");
    return lsm6dsv_init[found].value;
}

static void put16(uint8_t *p, int16_t v)
{
    const uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
}

/* ---- constants ------------------------------------------------------------------------- */

static void test_addresses_and_ids(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x6A, LSM6DSV_ADDR_SA0_LOW);  /* 1101010b, Table 11 */
    TEST_ASSERT_EQUAL_HEX8(0x6B, LSM6DSV_ADDR_SA0_HIGH); /* 1101011b */
    TEST_ASSERT_EQUAL_HEX8(0x0F, LSM6DSV_REG_WHO_AM_I);
    TEST_ASSERT_EQUAL_HEX8(0x70, LSM6DSV_WHO_AM_I_VALUE);
    TEST_ASSERT_EQUAL_HEX8(0x10, LSM6DSV_REG_CTRL1);
    TEST_ASSERT_EQUAL_HEX8(0x11, LSM6DSV_REG_CTRL2);
    TEST_ASSERT_EQUAL_HEX8(0x12, LSM6DSV_REG_CTRL3);
    TEST_ASSERT_EQUAL_HEX8(0x15, LSM6DSV_REG_CTRL6);
    TEST_ASSERT_EQUAL_HEX8(0x16, LSM6DSV_REG_CTRL7);
    TEST_ASSERT_EQUAL_HEX8(0x17, LSM6DSV_REG_CTRL8);
    TEST_ASSERT_EQUAL_HEX8(0x18, LSM6DSV_REG_CTRL9);
    /* OUTX_L_G (22h) through OUTZ_H_A (2Dh), one contiguous block. */
    TEST_ASSERT_EQUAL_HEX8(0x22, LSM6DSV_REG_OUTX_L_G);
    TEST_ASSERT_EQUAL_UINT(0x2DU - 0x22U + 1U, LSM6DSV_OUT_LEN);
}

/* ---- init table ------------------------------------------------------------------------ */

static void test_init_table_values(void)
{
    /* Read off the register tables bit by bit. */
    TEST_ASSERT_EQUAL_HEX8(0x44, init_value(0x12)); /* CTRL3: BDU (bit 6), IF_INC (bit 2) */
    TEST_ASSERT_EQUAL_HEX8(0x44, init_value(0x15)); /* CTRL6: LPF1_G_BW 100, FS_G 0100 = 2000 dps */
    TEST_ASSERT_EQUAL_HEX8(0x01, init_value(0x16)); /* CTRL7: LPF1_G_EN */
    TEST_ASSERT_EQUAL_HEX8(0x23, init_value(0x17)); /* CTRL8: HP_LPF2_XL_BW 001, FS_XL 11 = 16 g */
    TEST_ASSERT_EQUAL_HEX8(0x08, init_value(0x18)); /* CTRL9: LPF2_XL_EN, low-pass path */
    TEST_ASSERT_EQUAL_HEX8(0x08, init_value(0x10)); /* CTRL1: high-performance, 480 Hz */
    TEST_ASSERT_EQUAL_HEX8(0x08, init_value(0x11)); /* CTRL2: high-performance, 480 Hz */
}

static void test_init_table_fields(void)
{
    const uint8_t ctrl3 = init_value(LSM6DSV_REG_CTRL3);
    TEST_ASSERT_TRUE((ctrl3 & 0x40U) != 0U); /* BDU */
    TEST_ASSERT_TRUE((ctrl3 & 0x04U) != 0U); /* IF_INC */
    TEST_ASSERT_EQUAL_HEX8(0, ctrl3 & 0x81U); /* not BOOT, not SW_RESET */

    TEST_ASSERT_EQUAL_HEX8(0x4, init_value(LSM6DSV_REG_CTRL6) & 0x0FU); /* FS_G: +-2000 dps */
    TEST_ASSERT_EQUAL_HEX8(0x3, init_value(LSM6DSV_REG_CTRL8) & 0x03U); /* FS_XL: +-16 g */
    TEST_ASSERT_EQUAL_HEX8(0, init_value(LSM6DSV_REG_CTRL8) & 0x08U);   /* XL_DualC_EN off */
    TEST_ASSERT_EQUAL_HEX8(0, init_value(LSM6DSV_REG_CTRL9) & 0x10U);   /* not the high-pass path */

    const uint8_t odr_regs[2] = {LSM6DSV_REG_CTRL1, LSM6DSV_REG_CTRL2};
    for (unsigned i = 0; i < 2U; i++)
    {
        const uint8_t v = init_value(odr_regs[i]);
        TEST_ASSERT_EQUAL_HEX8(0x0, (v >> 4) & 0x7U); /* OP_MODE 000: high-performance */
        TEST_ASSERT_EQUAL_HEX8(0x8, v & 0x0FU);       /* ODR 1000: 480 Hz */
    }
}

static void test_init_table_reserved_bits_zero(void)
{
    /* Bits each register table marks "must be set to 0". */
    static const struct
    {
        uint8_t reg;
        uint8_t zero;
    } k_zero[] = {
        {0x10, 0x80}, /* CTRL1, Table 49 */
        {0x11, 0x80}, /* CTRL2, Table 52 */
        {0x12, 0x3A}, /* CTRL3, Table 55 */
        {0x15, 0x80}, /* CTRL6, Table 61 */
        {0x16, 0xFE}, /* CTRL7, Table 64 */
        {0x17, 0x14}, /* CTRL8, Table 66 */
        {0x18, 0x84}, /* CTRL9, Table 69 */
    };
    TEST_ASSERT_EQUAL_UINT(LSM6DSV_INIT_LEN, sizeof k_zero / sizeof k_zero[0]);
    for (unsigned i = 0; i < sizeof k_zero / sizeof k_zero[0]; i++)
    {
        TEST_ASSERT_EQUAL_HEX8(0, init_value(k_zero[i].reg) & k_zero[i].zero);
    }
}

static void test_init_table_order_and_range(void)
{
    /* The ODRs go last, so the sensors start with their final full scale and
     * filters. */
    TEST_ASSERT_EQUAL_HEX8(LSM6DSV_REG_CTRL1, lsm6dsv_init[LSM6DSV_INIT_LEN - 2U].reg);
    TEST_ASSERT_EQUAL_HEX8(LSM6DSV_REG_CTRL2, lsm6dsv_init[LSM6DSV_INIT_LEN - 1U].reg);
    /* imu.c re-checks the table with one CTRL1..CTRL9 burst. */
    for (unsigned i = 0; i < LSM6DSV_INIT_LEN; i++)
    {
        TEST_ASSERT_TRUE(lsm6dsv_init[i].reg >= 0x10U && lsm6dsv_init[i].reg <= 0x18U);
    }
}

/* ---- decode ---------------------------------------------------------------------------- */

/* STATUS_REG 1Eh: XLDA bit 0, GDA bit 1 (Table 81). Both needed for a new sample. */
static void test_new_sample_needs_both_flags(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x1E, LSM6DSV_REG_STATUS);
    TEST_ASSERT_TRUE(lsm6dsv_new_sample(0x03));
    TEST_ASSERT_TRUE(lsm6dsv_new_sample(0xFF));
    TEST_ASSERT_FALSE(lsm6dsv_new_sample(0x00));
    TEST_ASSERT_FALSE(lsm6dsv_new_sample(0x01)); /* accel only */
    TEST_ASSERT_FALSE(lsm6dsv_new_sample(0x02)); /* gyro only */
    TEST_ASSERT_FALSE(lsm6dsv_new_sample(0xFC)); /* every other flag, TDA and GDA_EIS included */
}

static void test_decode_scaling(void)
{
    uint8_t raw[LSM6DSV_OUT_LEN] = {0};
    float g[3];
    float a[3];

    /* 70 mdps/LSB and 0.488 mg/LSB (Table 3). 1000 LSB = 70 dps = 1.2217305 rad/s;
     * 2048 LSB = 0.999424 g = 9.8010014 m/s^2. */
    put16(&raw[0], 1000);
    put16(&raw[10], 2048);
    lsm6dsv_decode(raw, &k_identity, g, a);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.2217305f, g[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.8010014f, a[2]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, g[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a[0]);

    /* Negative full scale: -32768 = -2293.76 dps = -40.033664 rad/s, and
     * -15.990784 g = -156.81602 m/s^2. Positive: 32767. */
    put16(&raw[2], -32768);
    put16(&raw[4], 32767);
    put16(&raw[6], -32768);
    put16(&raw[8], 32767);
    lsm6dsv_decode(raw, &k_identity, g, a);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -40.033664f, g[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 40.032443f, g[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -156.81602f, a[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 156.81124f, a[1]);

    /* One LSB either side of zero. */
    put16(&raw[0], -1);
    lsm6dsv_decode(raw, &k_identity, g, a);
    TEST_ASSERT_FLOAT_WITHIN(1e-8f, -0.0012217305f, g[0]);
}

static void test_decode_byte_order(void)
{
    /* Low byte first, gyro X Y Z then accel X Y Z. Every byte pair differs
     * from its swap, so a swapped decode or a shifted axis shows up. */
    const uint8_t raw[LSM6DSV_OUT_LEN] = {0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07, 0x0A, 0x09, 0xFE, 0xFF};
    const float want[6] = {258.0f, 772.0f, 1286.0f, 1800.0f, 2314.0f, -2.0f};
    const float kg = 70.0f * 0.001f * (3.14159265f / 180.0f);
    const float ka = 0.488f * 0.001f * 9.80665f;
    float g[3];
    float a[3];
    lsm6dsv_decode(raw, &k_identity, g, a);
    for (unsigned i = 0; i < 3U; i++)
    {
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, want[i] * kg, g[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, want[3U + i] * ka, a[i]);
    }
}

/* ---- axis map -------------------------------------------------------------------------- */

static void test_axis_remap_applied(void)
{
    /* Sensor turned 90 degrees about z: body x = sensor Y, body y = -sensor X. */
    const lsm6dsv_axes_t rot = {.axis = {1, 0, 2}, .sign = {1, -1, 1}};
    TEST_ASSERT_TRUE(lsm6dsv_axes_valid(&rot));
    uint8_t raw[LSM6DSV_OUT_LEN];
    for (unsigned i = 0; i < 6U; i++)
    {
        put16(&raw[2U * i], (int16_t)(100 * (int)(i + 1U))); /* gyro 100,200,300; accel 400,500,600 */
    }
    float g0[3];
    float a0[3];
    float g[3];
    float a[3];
    lsm6dsv_decode(raw, &k_identity, g0, a0);
    lsm6dsv_decode(raw, &rot, g, a);
    TEST_ASSERT_EQUAL_FLOAT(g0[1], g[0]);
    TEST_ASSERT_EQUAL_FLOAT(-g0[0], g[1]);
    TEST_ASSERT_EQUAL_FLOAT(g0[2], g[2]);
    TEST_ASSERT_EQUAL_FLOAT(a0[1], a[0]);
    TEST_ASSERT_EQUAL_FLOAT(-a0[0], a[1]);
    TEST_ASSERT_EQUAL_FLOAT(a0[2], a[2]);
}

/* Determinant of the 3x3 matrix with M[i][axis[i]] = sign[i], by cofactors. */
static int det_of(const lsm6dsv_axes_t *x)
{
    int m[3][3] = {{0}};
    for (unsigned i = 0; i < 3U; i++)
    {
        m[i][x->axis[i]] = x->sign[i];
    }
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

static void test_axes_validation(void)
{
    TEST_ASSERT_TRUE(lsm6dsv_axes_valid(&lsm6dsv_body_axes)); /* the compiled-in mounting */
    TEST_ASSERT_TRUE(lsm6dsv_axes_valid(&k_identity));

    /* All 48 signed permutations: exactly the 24 with determinant +1 pass. */
    static const uint8_t perms[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
    unsigned valid = 0;
    for (unsigned p = 0; p < 6U; p++)
    {
        for (unsigned s = 0; s < 8U; s++)
        {
            lsm6dsv_axes_t x;
            memcpy(x.axis, perms[p], 3);
            for (unsigned i = 0; i < 3U; i++)
            {
                x.sign[i] = (int8_t)(((s >> i) & 1U) != 0U ? -1 : 1);
            }
            const bool ok = lsm6dsv_axes_valid(&x);
            TEST_ASSERT_EQUAL(det_of(&x) == 1, ok);
            valid += ok ? 1U : 0U;
        }
    }
    TEST_ASSERT_EQUAL_UINT(24, valid);

    /* Not permutations, or bad signs. */
    const lsm6dsv_axes_t bad[] = {
        {.axis = {0, 0, 2}, .sign = {1, 1, 1}},  /* sensor X used twice */
        {.axis = {0, 1, 3}, .sign = {1, 1, 1}},  /* no such axis */
        {.axis = {0, 1, 2}, .sign = {1, 0, 1}},  /* zero sign */
        {.axis = {0, 1, 2}, .sign = {1, 2, 1}},  /* scale, not a sign */
        {.axis = {0, 1, 2}, .sign = {1, 1, -1}}, /* mirror: one axis flipped */
    };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++)
    {
        TEST_ASSERT_FALSE(lsm6dsv_axes_valid(&bad[i]));
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_addresses_and_ids);
    RUN_TEST(test_init_table_values);
    RUN_TEST(test_init_table_fields);
    RUN_TEST(test_init_table_reserved_bits_zero);
    RUN_TEST(test_init_table_order_and_range);
    RUN_TEST(test_new_sample_needs_both_flags);
    RUN_TEST(test_decode_scaling);
    RUN_TEST(test_decode_byte_order);
    RUN_TEST(test_axis_remap_applied);
    RUN_TEST(test_axes_validation);
    return UNITY_END();
}
