/**
 * @file test_main.c
 * @brief CAN codec: identifiers, pack/unpack round trips, saturation, NaN,
 *        config validation and INFO pages (firmware/common/include/zabka/can_protocol.h).
 */
#include <math.h>
#include <string.h>

#include "unity.h"
#include "zabka/can_protocol.h"

void setUp(void) {}

void tearDown(void) {}

/* Half an LSB of a field. */
static float half_lsb(float lo, float hi, unsigned bits)
{
    return 0.501f * (hi - lo) / (float)((1UL << bits) - 1UL); /* + float rounding */
}

static void test_can_protocol_ids(void)
{
    TEST_ASSERT_EQUAL_HEX16(0x053, ZC_ID(ZC_FN_COMMAND, 3));
    TEST_ASSERT_EQUAL_HEX16(0x010, ZC_ID(ZC_FN_DISABLE, ZC_NODE_BROADCAST));
    TEST_ASSERT_EQUAL_HEX16(0x07F, ZC_ID(ZC_FN_CONFIG, ZC_NODE_SETUP));
    TEST_ASSERT_EQUAL_UINT8(ZC_FN_STATE, ZC_ID_FN(ZC_ID(ZC_FN_STATE, 9)));
    TEST_ASSERT_EQUAL_UINT8(9, ZC_ID_NODE(ZC_ID(ZC_FN_STATE, 9)));
    /* Every ID fits in 11 bits and every reply loses arbitration to every command. */
    TEST_ASSERT_TRUE(ZC_ID(ZC_FN_ACK, 15) <= 0x7FF);
    TEST_ASSERT_TRUE(ZC_ID(ZC_FN_QUERY, 15) < ZC_ID(ZC_FN_STATE, 0));
    TEST_ASSERT_TRUE(ZC_ID(ZC_FN_DISABLE, 15) < ZC_ID(ZC_FN_ENABLE, 0));
}

static void test_can_protocol_command_round_trip(void)
{
    const zc_command_t cases[] = {
        {0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {1.2345f, -3.21f, 37.5f, 0.42f, -4.4f},
        {-12.5f, -65.0f, 0.0f, 0.0f, -18.0f},
        {12.5f, 65.0f, 500.0f, 5.0f, 18.0f},
        {0.3f, 10.0f, 250.0f, 2.5f, 7.77f},
    };
    for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++)
    {
        uint8_t d[8];
        zc_command_t out;
        zc_pack_command(&cases[k], d);
        zc_unpack_command(d, &out);
        TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_P_MIN, ZC_P_MAX, 16), cases[k].p_des, out.p_des);
        TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_V_MIN, ZC_V_MAX, 12), cases[k].v_des, out.v_des);
        TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_KP_MIN, ZC_KP_MAX, 12), cases[k].kp, out.kp);
        TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_KD_MIN, ZC_KD_MAX, 12), cases[k].kd, out.kd);
        TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_T_MIN, ZC_T_MAX, 12), cases[k].t_ff, out.t_ff);
    }
}

static void test_can_protocol_command_bit_layout(void)
{
    /* Extremes give all-zero / all-one codes in the Mini Cheetah bit positions. */
    const zc_command_t lo = {ZC_P_MIN, ZC_V_MIN, ZC_KP_MIN, ZC_KD_MIN, ZC_T_MIN};
    const zc_command_t hi = {ZC_P_MAX, ZC_V_MAX, ZC_KP_MAX, ZC_KD_MAX, ZC_T_MAX};
    uint8_t d[8];
    zc_pack_command(&lo, d);
    const uint8_t zeros[8] = {0};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zeros, d, 8);
    zc_pack_command(&hi, d);
    const uint8_t ones[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ones, d, 8);

    /* Only kp at full scale: bits sit in byte 3 low nibble and byte 4. */
    const zc_command_t kp_only = {ZC_P_MIN, ZC_V_MIN, ZC_KP_MAX, ZC_KD_MIN, ZC_T_MIN};
    zc_pack_command(&kp_only, d);
    const uint8_t expect[8] = {0x00, 0x00, 0x00, 0x0F, 0xFF, 0x00, 0x00, 0x00};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, d, 8);
}

static void test_can_protocol_command_saturates_and_nan_is_zero(void)
{
    const zc_command_t wild = {100.0f, -1000.0f, 1e9f, -3.0f, NAN};
    uint8_t d[8];
    zc_command_t out;
    zc_pack_command(&wild, d);
    zc_unpack_command(d, &out);
    TEST_ASSERT_EQUAL_FLOAT(ZC_P_MAX, out.p_des);
    TEST_ASSERT_EQUAL_FLOAT(ZC_V_MIN, out.v_des);
    TEST_ASSERT_EQUAL_FLOAT(ZC_KP_MAX, out.kp);
    TEST_ASSERT_EQUAL_FLOAT(ZC_KD_MIN, out.kd);
    /* NaN torque must come out as (about) zero torque, never a limit. */
    TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_T_MIN, ZC_T_MAX, 12), 0.0f, out.t_ff);
}

static void test_can_protocol_state_round_trip(void)
{
    const zc_state_reply_t in = {
        .position = -2.5f,
        .velocity = 12.25f,
        .current = -7.5f,
        .fault = 9,
        .temperature_c = 63.4f,
        .state = ZC_STATE_DAMPING,
        .flags = ZC_FLAG_CONFIGURED | ZC_FLAG_ZEROED,
    };
    uint8_t d[8];
    zc_state_reply_t out;
    zc_pack_state(&in, d);
    zc_unpack_state(d, &out);
    TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_P_MIN, ZC_P_MAX, 16), in.position, out.position);
    TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_V_MIN, ZC_V_MAX, 12), in.velocity, out.velocity);
    TEST_ASSERT_FLOAT_WITHIN(half_lsb(ZC_I_MIN, ZC_I_MAX, 12), in.current, out.current);
    TEST_ASSERT_EQUAL_UINT8(9, out.fault);
    TEST_ASSERT_EQUAL_FLOAT(63.0f, out.temperature_c);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_DAMPING, out.state);
    TEST_ASSERT_EQUAL_UINT8(ZC_FLAG_CONFIGURED | ZC_FLAG_ZEROED, out.flags);
}

static void test_can_protocol_temperature_byte(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, zc_pack_temp(-60.0f));
    TEST_ASSERT_EQUAL_UINT8(0, zc_pack_temp(NAN));
    TEST_ASSERT_EQUAL_UINT8(40, zc_pack_temp(0.0f));
    TEST_ASSERT_EQUAL_UINT8(140, zc_pack_temp(100.0f));
    TEST_ASSERT_EQUAL_UINT8(255, zc_pack_temp(500.0f));
}

static void test_can_protocol_config_round_trip_and_validation(void)
{
    const zc_config_t in = {.node_id = 7, .variant = ZC_VARIANT_240KV, .gear_x100 = 2000, .flags = ZC_CFG_FLAG_MOTOR_NTC};
    uint8_t d[8];
    zc_config_t out;
    zc_pack_config(&in, d);
    TEST_ASSERT_EQUAL_UINT8(ZC_CONFIG_KEY, d[7]);
    TEST_ASSERT_TRUE(zc_unpack_config(d, &out));
    TEST_ASSERT_EQUAL_UINT8(7, out.node_id);
    TEST_ASSERT_EQUAL_INT(ZC_VARIANT_240KV, out.variant);
    TEST_ASSERT_EQUAL_UINT16(2000, out.gear_x100);
    TEST_ASSERT_EQUAL_UINT8(ZC_CFG_FLAG_MOTOR_NTC, out.flags);

    uint8_t bad[8];
    memcpy(bad, d, 8);
    bad[7] = 0x00; /* key */
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
    memcpy(bad, d, 8);
    bad[0] = 0; /* broadcast is not a node ID */
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
    bad[0] = ZC_NODE_SETUP;
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
    memcpy(bad, d, 8);
    bad[1] = 2; /* no such variant */
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
    memcpy(bad, d, 8);
    zc_put_u16(&bad[2], 99); /* gear below 1:1 */
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
    memcpy(bad, d, 8);
    bad[4] = 0x80; /* unknown flag */
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
    memcpy(bad, d, 8);
    bad[5] = 1; /* reserved */
    TEST_ASSERT_FALSE(zc_unpack_config(bad, &out));
}

static void test_can_protocol_float32_little_endian(void)
{
    uint8_t d[4];
    zc_put_f32(d, 1.0f); /* 0x3F800000 */
    const uint8_t expect[4] = {0x00, 0x00, 0x80, 0x3F};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, d, 4);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, zc_get_f32(d));
    zc_put_f32(d, -0.785f);
    TEST_ASSERT_EQUAL_FLOAT(-0.785f, zc_get_f32(d));
}

static void test_can_protocol_info_pages_round_trip(void)
{
    uint8_t d[8];
    const zc_info_identity_t id = {3, ZC_VARIANT_170KV, 2000, 0, ZC_FLAG_CALIBRATED, 0x02};
    zc_info_identity_t id2;
    zc_pack_info_identity(&id, d);
    TEST_ASSERT_EQUAL_UINT8(ZC_PAGE_IDENTITY, d[0]);
    zc_unpack_info_identity(d, &id2);
    TEST_ASSERT_EQUAL_MEMORY(&id, &id2, sizeof id);

    const zc_info_calib_t cal = {14, -1, 1200, 450, 0};
    zc_info_calib_t cal2;
    zc_pack_info_calib(&cal, d);
    zc_unpack_info_calib(d, &cal2);
    TEST_ASSERT_EQUAL_MEMORY(&cal, &cal2, sizeof cal);

    const zc_info_telemetry_t tel = {4831, 85, 0xFF, 12, ZC_STATE_ARMED, 0};
    zc_info_telemetry_t tel2;
    zc_pack_info_telemetry(&tel, d);
    zc_unpack_info_telemetry(d, &tel2);
    TEST_ASSERT_EQUAL_MEMORY(&tel, &tel2, sizeof tel);

    const zc_info_fault_t f = {7, 0x84, ZC_RESET_IWDG | ZC_RESET_FAULT, 31, 2, 0x01};
    zc_info_fault_t f2;
    zc_pack_info_fault(&f, d);
    zc_unpack_info_fault(d, &f2);
    TEST_ASSERT_EQUAL_MEMORY(&f, &f2, sizeof f);
}

static void test_can_protocol_ack_layout(void)
{
    uint8_t d[8];
    zc_pack_ack(ZC_FN_ENABLE, ZC_ACK_NOT_ZEROED, ZC_STATE_IDLE, 0, d);
    const uint8_t expect[8] = {ZC_FN_ENABLE, ZC_ACK_NOT_ZEROED, ZC_STATE_IDLE, 0, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, d, 8);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_can_protocol_ids);
    RUN_TEST(test_can_protocol_command_round_trip);
    RUN_TEST(test_can_protocol_command_bit_layout);
    RUN_TEST(test_can_protocol_command_saturates_and_nan_is_zero);
    RUN_TEST(test_can_protocol_state_round_trip);
    RUN_TEST(test_can_protocol_temperature_byte);
    RUN_TEST(test_can_protocol_config_round_trip_and_validation);
    RUN_TEST(test_can_protocol_float32_little_endian);
    RUN_TEST(test_can_protocol_info_pages_round_trip);
    RUN_TEST(test_can_protocol_ack_layout);
    return UNITY_END();
}
