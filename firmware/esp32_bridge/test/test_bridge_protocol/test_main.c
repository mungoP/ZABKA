/**
 * @file test_main.c
 * @brief Pi <-> bridge serial protocol (firmware/common/include/zabka/bridge_protocol.h):
 *        CRC and COBS known answers, frame round trips, the streaming
 *        receiver, and the golden vectors shared with the Python client.
 */
#include <stdio.h>
#include <string.h>

#include "bridge_vectors.h"
#include "unity.h"
#include "zabka/bridge_protocol.h"
#include "zabka/can_protocol.h"

void setUp(void) {}

void tearDown(void) {}

/* Parse a lowercase hex string into out, return the byte count. */
static size_t from_hex(const char *hex, uint8_t *out, size_t cap)
{
    const size_t n = strlen(hex) / 2U;
    TEST_ASSERT_TRUE(n <= cap);
    for (size_t i = 0; i < n; i++)
    {
        unsigned v = 0;
        TEST_ASSERT_EQUAL_INT(1, sscanf(&hex[2U * i], "%2x", &v));
        out[i] = (uint8_t)v;
    }
    return n;
}

static void assert_frame(const char *hex, uint8_t type, uint8_t seq, const uint8_t *payload, size_t len)
{
    uint8_t want[ZB_MAX_FRAME];
    uint8_t got[ZB_MAX_FRAME];
    const size_t nw = from_hex(hex, want, sizeof want);
    const size_t ng = zb_frame_encode(type, seq, payload, len, got);
    TEST_ASSERT_EQUAL_size_t(nw, ng);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, got, nw);

    /* And it decodes back through the streaming receiver. */
    zb_rx_t rx;
    zb_packet_t p;
    zb_rx_init(&rx);
    unsigned packets = 0;
    for (size_t i = 0; i < nw; i++)
    {
        if (zb_rx_feed(&rx, want[i], &p))
        {
            packets++;
        }
    }
    TEST_ASSERT_EQUAL_UINT(1, packets);
    TEST_ASSERT_EQUAL_UINT8(type, p.type);
    TEST_ASSERT_EQUAL_UINT8(seq, p.seq);
    TEST_ASSERT_EQUAL_UINT8(len, p.len);
    if (len > 0U)
    {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, p.payload, len);
    }
    TEST_ASSERT_EQUAL_UINT32(0, rx.bad_frames);
}

/* ---- CRC and COBS known answers --------------------------------------------------------- */

static void test_crc16_check_value(void)
{
    const uint8_t s[] = "123456789";
    TEST_ASSERT_EQUAL_HEX16(0x29B1, zb_crc16(s, 9));
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, zb_crc16(s, 0));
}

static void test_cobs_known_answers(void)
{
    /* The examples from the COBS paper / Wikipedia. */
    static const struct
    {
        uint8_t in[6];
        size_t in_len;
        uint8_t out[7];
        size_t out_len;
    } cases[] = {
        {{0x00}, 1, {0x01, 0x01}, 2},
        {{0x00, 0x00}, 2, {0x01, 0x01, 0x01}, 3},
        {{0x00, 0x11, 0x00}, 3, {0x01, 0x02, 0x11, 0x01}, 4},
        {{0x11, 0x22, 0x00, 0x33}, 4, {0x03, 0x11, 0x22, 0x02, 0x33}, 5},
        {{0x11, 0x22, 0x33, 0x44}, 4, {0x05, 0x11, 0x22, 0x33, 0x44}, 5},
        {{0x11, 0x00, 0x00, 0x00}, 4, {0x02, 0x11, 0x01, 0x01, 0x01}, 5},
    };
    for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++)
    {
        uint8_t enc[16];
        uint8_t dec[16];
        const size_t n = zb_cobs_encode(cases[k].in, cases[k].in_len, enc);
        TEST_ASSERT_EQUAL_size_t(cases[k].out_len, n);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(cases[k].out, enc, n);
        TEST_ASSERT_EQUAL_size_t(cases[k].in_len, zb_cobs_decode(enc, n, dec, sizeof dec));
        TEST_ASSERT_EQUAL_HEX8_ARRAY(cases[k].in, dec, cases[k].in_len);
    }
}

static void test_cobs_long_run(void)
{
    uint8_t in[300];
    uint8_t want[310];
    uint8_t enc[310];
    uint8_t dec[310];
    for (size_t i = 0; i < sizeof in; i++)
    {
        in[i] = (uint8_t)(1U + i % 255U);
    }
    const size_t nw = from_hex(ZBV_COBS_300, want, sizeof want);
    const size_t n = zb_cobs_encode(in, sizeof in, enc);
    TEST_ASSERT_EQUAL_size_t(302, n); /* 300 + one code byte per 254-byte block */
    TEST_ASSERT_EQUAL_size_t(nw, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, enc, n);
    TEST_ASSERT_EQUAL_size_t(sizeof in, zb_cobs_decode(enc, n, dec, sizeof dec));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(in, dec, sizeof in);

    /* Exactly 254 non-zero bytes: a full block plus an empty trailing one. */
    const size_t n254 = zb_cobs_encode(in, 254, enc);
    TEST_ASSERT_EQUAL_size_t(256, n254);
    TEST_ASSERT_EQUAL_HEX8(0xFF, enc[0]);
    TEST_ASSERT_EQUAL_HEX8(0x01, enc[255]);
    TEST_ASSERT_EQUAL_size_t(254, zb_cobs_decode(enc, n254, dec, sizeof dec));
}

static void test_cobs_rejects_malformed(void)
{
    uint8_t dec[16];
    const uint8_t runs_past_end[] = {0x05, 0x11, 0x22};
    const uint8_t has_zero[] = {0x03, 0x11, 0x00};
    const uint8_t starts_zero[] = {0x00, 0x11};
    TEST_ASSERT_EQUAL_size_t(0, zb_cobs_decode(runs_past_end, sizeof runs_past_end, dec, sizeof dec));
    TEST_ASSERT_EQUAL_size_t(0, zb_cobs_decode(has_zero, sizeof has_zero, dec, sizeof dec));
    TEST_ASSERT_EQUAL_size_t(0, zb_cobs_decode(starts_zero, sizeof starts_zero, dec, sizeof dec));
    /* Too big for the output buffer. */
    const uint8_t ok[] = {0x05, 0x11, 0x22, 0x33, 0x44};
    TEST_ASSERT_EQUAL_size_t(0, zb_cobs_decode(ok, sizeof ok, dec, 3));
}

/* ---- Golden vectors (same bytes the Python tests check) -------------------------------- */

static void test_vectors_can_payloads(void)
{
    uint8_t want[8];
    uint8_t got[8];
    const zc_command_t c = {0.5f, -2.0f, 40.0f, 1.0f, 3.0f};
    zc_pack_command(&c, got);
    from_hex(ZBV_CAN_COMMAND, want, sizeof want);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, got, 8);

    const zc_state_reply_t s = {-1.0f, 4.0f, -5.0f, 0, 35.0f, ZC_STATE_ARMED,
                                ZC_FLAG_CONFIGURED | ZC_FLAG_CALIBRATED | ZC_FLAG_ZEROED};
    zc_pack_state(&s, got);
    from_hex(ZBV_CAN_STATE, want, sizeof want);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, got, 8);
}

static void test_vectors_small_frames(void)
{
    assert_frame(ZBV_PING, ZB_PKT_PING, 0, NULL, 0);

    const uint8_t arm[ZB_ARM_LEN] = {ZB_ARM_KEY};
    assert_frame(ZBV_ARM, ZB_PKT_ARM, 7, arm, sizeof arm);

    uint8_t admin[ZB_ADMIN_LEN] = {ZC_FN_ZERO, 3, 4};
    zc_put_f32(&admin[3], -0.25f);
    assert_frame(ZBV_ADMIN_ZERO, ZB_PKT_ADMIN, 1, admin, sizeof admin);

    const uint8_t ack[ZB_BRIDGE_ACK_LEN] = {ZB_PKT_ARM, 7, ZB_RESULT_ESTOP, ZB_STATE_STOPPED};
    assert_frame(ZBV_BRIDGE_ACK, ZB_PKT_BRIDGE_ACK, 9, ack, sizeof ack);
}

static void test_vectors_targets(void)
{
    uint8_t p[ZB_TARGETS_LEN] = {0};
    zb_put_u16(&p[ZB_TARGETS_OFF_MASK], 0x0203);
    for (unsigned k = 0; k < ZB_JOINTS; k++)
    {
        const zc_command_t c = {0.1f * (float)k, 0.0f, 20.0f, 0.5f, 0.0f};
        zc_pack_command(&c, &p[ZB_TARGETS_OFF_SLOTS + 8U * k]);
    }
    assert_frame(ZBV_TARGETS, ZB_PKT_TARGETS, 200, p, sizeof p);
}

static void test_vectors_state(void)
{
    uint8_t p[ZB_STATE_LEN] = {0};
    zb_put_u32(&p[ZB_STATE_OFF_TIME], 123456U);
    p[ZB_STATE_OFF_STATE] = ZB_STATE_RUNNING;
    zb_put_u16(&p[ZB_STATE_OFF_REASONS], ZB_STOP_BOOT | ZB_STOP_ESTOP);
    p[ZB_STATE_OFF_INPUTS] = ZB_IN_IMU_OK;
    p[ZB_STATE_OFF_TEC] = 1;
    p[ZB_STATE_OFF_REC] = 2;
    p[ZB_STATE_OFF_BUS_OFF] = 3;
    p[ZB_STATE_OFF_LOST] = 4;
    zb_put_u16(&p[ZB_STATE_OFF_FRESH], 0x0001);
    for (unsigned k = 1; k < ZB_JOINTS; k++)
    {
        p[ZB_STATE_OFF_AGE + k] = 255;
    }
    const zc_state_reply_t s = {-1.0f, 4.0f, -5.0f, 0, 35.0f, ZC_STATE_ARMED,
                                ZC_FLAG_CONFIGURED | ZC_FLAG_CALIBRATED | ZC_FLAG_ZEROED};
    zc_pack_state(&s, &p[ZB_STATE_OFF_JOINTS]);
    zb_put_f32(&p[ZB_STATE_OFF_GYRO + 0], 0.5f);
    zb_put_f32(&p[ZB_STATE_OFF_GYRO + 4], -0.25f);
    zb_put_f32(&p[ZB_STATE_OFF_GYRO + 8], 1.0f);
    zb_put_f32(&p[ZB_STATE_OFF_ACCEL + 8], 9.81f);
    zb_put_u16(&p[ZB_STATE_OFF_CELL_MIN], 3950);
    zb_put_u16(&p[ZB_STATE_OFF_PACK], 4740);
    assert_frame(ZBV_STATE, ZB_PKT_STATE, 42, p, sizeof p);
}

/* ---- Layout sanity ------------------------------------------------------------------- */

static void test_layout_sizes(void)
{
    TEST_ASSERT_EQUAL_UINT(82, ZB_TARGETS_LEN);
    TEST_ASSERT_EQUAL_UINT(ZB_STATE_OFF_PACK + 2U, ZB_STATE_LEN);
    TEST_ASSERT_EQUAL_UINT(ZB_STATE_OFF_JOINTS + ZB_JOINTS * 8U, ZB_STATE_OFF_GYRO);
    TEST_ASSERT_EQUAL_UINT(ZB_STATE_OFF_AGE + ZB_JOINTS, ZB_STATE_OFF_JOINTS);
    TEST_ASSERT_TRUE(ZB_STATE_LEN <= ZB_MAX_PAYLOAD);
    TEST_ASSERT_TRUE(ZB_TARGETS_LEN <= ZB_MAX_PAYLOAD);
    TEST_ASSERT_TRUE(ZB_JOINTS <= 16U); /* masks are 16 bits */
    TEST_ASSERT_TRUE(ZB_MAX_PAYLOAD <= 255U);  /* zb_packet_t.len is a byte */
}

/* ---- Frames and the streaming receiver ------------------------------------------------- */

static void test_frame_max_payload_round_trip(void)
{
    uint8_t payload[ZB_MAX_PAYLOAD];
    for (size_t i = 0; i < sizeof payload; i++)
    {
        payload[i] = (uint8_t)(i * 7U); /* includes zeros */
    }
    uint8_t frame[ZB_MAX_FRAME];
    const size_t n = zb_frame_encode(0x42, 0xFE, payload, sizeof payload, frame);
    TEST_ASSERT_TRUE(n > 0U && n <= ZB_MAX_FRAME);
    TEST_ASSERT_EQUAL_HEX8(0x00, frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, frame[n - 1U]);
    for (size_t i = 1; i + 1U < n; i++)
    {
        TEST_ASSERT_NOT_EQUAL(0, frame[i]);
    }
    zb_packet_t p;
    TEST_ASSERT_TRUE(zb_frame_decode(&frame[1], n - 2U, &p));
    TEST_ASSERT_EQUAL_UINT8(ZB_MAX_PAYLOAD, p.len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, p.payload, sizeof payload);

    /* One byte too many is refused. */
    uint8_t too_big[ZB_MAX_PAYLOAD + 1U] = {0};
    TEST_ASSERT_EQUAL_size_t(0, zb_frame_encode(0x42, 0, too_big, sizeof too_big, frame));
}

static void test_frame_rejects_bad_crc(void)
{
    uint8_t frame[ZB_MAX_FRAME];
    const uint8_t payload[] = {1, 2, 3};
    const size_t n = zb_frame_encode(0x10, 1, payload, sizeof payload, frame);
    zb_packet_t p;
    TEST_ASSERT_TRUE(zb_frame_decode(&frame[1], n - 2U, &p));
    /* Flip one bit in each byte in turn (keeping it non-zero): every flip must be caught. */
    for (size_t i = 1; i + 1U < n; i++)
    {
        uint8_t copy[ZB_MAX_FRAME];
        memcpy(copy, frame, n);
        copy[i] ^= (copy[i] == 0x01U) ? 0x02U : 0x01U;
        TEST_ASSERT_FALSE(zb_frame_decode(&copy[1], n - 2U, &p));
    }
    /* Too short to hold a header and CRC. */
    const uint8_t tiny[] = {0x03, 0x01, 0x02};
    TEST_ASSERT_FALSE(zb_frame_decode(tiny, sizeof tiny, &p));
}

static void test_rx_resyncs_after_garbage(void)
{
    zb_rx_t rx;
    zb_packet_t p;
    zb_rx_init(&rx);

    /* Junk without a delimiter (like a ROM boot banner), then a real frame. */
    const char *junk = "ESP-ROM:esp32c3-api1-20210207\r\n";
    for (const char *c = junk; *c; c++)
    {
        TEST_ASSERT_FALSE(zb_rx_feed(&rx, (uint8_t)*c, &p));
    }
    uint8_t frame[ZB_MAX_FRAME];
    const uint8_t arm[] = {ZB_ARM_KEY};
    const size_t n = zb_frame_encode(ZB_PKT_ARM, 5, arm, 1, frame);
    unsigned packets = 0;
    for (size_t i = 0; i < n; i++)
    {
        if (zb_rx_feed(&rx, frame[i], &p))
        {
            packets++;
        }
    }
    /* The junk became its own frame (the leading 0x00 closed it) and failed. */
    TEST_ASSERT_EQUAL_UINT(1, packets);
    TEST_ASSERT_EQUAL_UINT32(1, rx.bad_frames);
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_ARM, p.type);
    TEST_ASSERT_EQUAL_UINT8(5, p.seq);
}

static void test_rx_discards_oversized_block(void)
{
    zb_rx_t rx;
    zb_packet_t p;
    zb_rx_init(&rx);
    for (size_t i = 0; i < ZB_MAX_ENCODED + 50U; i++)
    {
        TEST_ASSERT_FALSE(zb_rx_feed(&rx, 0x55, &p));
    }
    TEST_ASSERT_FALSE(zb_rx_feed(&rx, 0x00, &p));
    TEST_ASSERT_EQUAL_UINT32(1, rx.bad_frames);

    /* Back to normal straight after. */
    uint8_t frame[ZB_MAX_FRAME];
    const size_t n = zb_frame_encode(ZB_PKT_PING, 0, NULL, 0, frame);
    bool got = false;
    for (size_t i = 0; i < n; i++)
    {
        got |= zb_rx_feed(&rx, frame[i], &p);
    }
    TEST_ASSERT_TRUE(got);
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_PING, p.type);
}

static void test_rx_back_to_back_frames(void)
{
    /* Two frames share nothing but sit next to each other: 00 A 00 00 B 00. */
    uint8_t stream[2U * ZB_MAX_FRAME];
    size_t n = zb_frame_encode(ZB_PKT_PING, 1, NULL, 0, stream);
    n += zb_frame_encode(ZB_PKT_STOP, 2, NULL, 0, &stream[n]);
    zb_rx_t rx;
    zb_packet_t p;
    zb_rx_init(&rx);
    uint8_t types[2];
    unsigned k = 0;
    for (size_t i = 0; i < n; i++)
    {
        if (zb_rx_feed(&rx, stream[i], &p))
        {
            TEST_ASSERT_TRUE(k < 2U);
            types[k++] = p.type;
        }
    }
    TEST_ASSERT_EQUAL_UINT(2, k);
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_PING, types[0]);
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_STOP, types[1]);
    TEST_ASSERT_EQUAL_UINT32(0, rx.bad_frames);
}

static void test_le_helpers(void)
{
    uint8_t b[4];
    zb_put_u32(b, 0x12345678U);
    TEST_ASSERT_EQUAL_HEX8(0x78, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x12, b[3]);
    TEST_ASSERT_EQUAL_HEX32(0x12345678U, zb_get_u32(b));
    zb_put_f32(b, -1.5f);
    TEST_ASSERT_EQUAL_FLOAT(-1.5f, zb_get_f32(b));
    zb_put_u16(b, 0xBEEF);
    TEST_ASSERT_EQUAL_HEX16(0xBEEF, zb_get_u16(b));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_crc16_check_value);
    RUN_TEST(test_cobs_known_answers);
    RUN_TEST(test_cobs_long_run);
    RUN_TEST(test_cobs_rejects_malformed);
    RUN_TEST(test_vectors_can_payloads);
    RUN_TEST(test_vectors_small_frames);
    RUN_TEST(test_vectors_targets);
    RUN_TEST(test_vectors_state);
    RUN_TEST(test_layout_sizes);
    RUN_TEST(test_frame_max_payload_round_trip);
    RUN_TEST(test_frame_rejects_bad_crc);
    RUN_TEST(test_rx_resyncs_after_garbage);
    RUN_TEST(test_rx_discards_oversized_block);
    RUN_TEST(test_rx_back_to_back_frames);
    RUN_TEST(test_le_helpers);
    return UNITY_END();
}
