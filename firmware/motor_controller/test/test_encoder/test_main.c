/**
 * @file test_main.c
 * @brief AS5047P frame encoding/decoding, pipelining, error handling and
 *        turn counting (control/as5047p.c), plus the velocity PLL.
 */
#include "control/as5047p.h"
#include "control/mc_board.h"
#include "control/mc_math.h"
#include "control/mc_pll.h"
#include "unity.h"

void setUp(void) {}

void tearDown(void) {}

/* A well-formed read data frame: EF = 0, PARD for even parity. */
static uint16_t data_frame(uint16_t data)
{
    uint16_t f = (uint16_t)(data & AS5047P_DATA_MASK);
    if (!as5047p_parity_even(f))
    {
        f |= AS5047P_PARITY;
    }
    return f;
}

/* A healthy answer: DIAAGC (LF set) if that is what was asked, else an angle. */
static uint16_t angle_or_diag(const mc_encoder_t *e, uint16_t angle)
{
    return data_frame(e->answer_reg == AS5047P_REG_DIAAGC ? (uint16_t)(AS5047P_DIAAGC_LF | 0x80U) : angle);
}

/* Run one transfer: take the command, answer with the given frame. */
static bool xfer(mc_encoder_t *e, uint16_t frame, uint16_t *cmd_out)
{
    const uint16_t cmd = mc_encoder_next_command(e);
    if (cmd_out)
    {
        *cmd_out = cmd;
    }
    return mc_encoder_on_frame(e, frame, true);
}

static void test_encoder_read_commands(void)
{
    /* Datasheet Figure 13: PARC | R/W | ADDR, even parity over all 16 bits. */
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, as5047p_read_command(AS5047P_REG_ANGLECOM));
    TEST_ASSERT_EQUAL_HEX16(0x4001, as5047p_read_command(AS5047P_REG_ERRFL));
    TEST_ASSERT_EQUAL_HEX16(0xFFFC, as5047p_read_command(AS5047P_REG_DIAAGC));
    TEST_ASSERT_EQUAL_HEX16(0xC000, as5047p_read_command(AS5047P_REG_NOP));
    TEST_ASSERT_TRUE(as5047p_parity_even(as5047p_read_command(0x1234)));
}

static void test_encoder_parity(void)
{
    TEST_ASSERT_TRUE(as5047p_parity_even(0x0000));
    TEST_ASSERT_FALSE(as5047p_parity_even(0x0001));
    TEST_ASSERT_TRUE(as5047p_parity_even(0x8001));
    TEST_ASSERT_FALSE(as5047p_parity_even(0x7FFF));
    TEST_ASSERT_TRUE(as5047p_parity_even(0xFFFF));
}

static void test_encoder_first_frame_discarded(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    /* The first frame answers a command we never sent. */
    TEST_ASSERT_FALSE(xfer(&e, data_frame(1234), NULL));
    TEST_ASSERT_FALSE(e.have_angle);
    TEST_ASSERT_EQUAL_UINT32(0, e.frames);
    TEST_ASSERT_TRUE(xfer(&e, data_frame(1234), NULL));
    TEST_ASSERT_EQUAL_UINT16(1234, e.raw);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1234.0f * MC_2PI / 16384.0f, mc_encoder_angle(&e));
}

static void test_encoder_bad_parity_and_timeout_rejected(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    (void)xfer(&e, 0, NULL);
    TEST_ASSERT_TRUE(xfer(&e, data_frame(100), NULL));
    TEST_ASSERT_FALSE(xfer(&e, (uint16_t)(data_frame(200) ^ AS5047P_PARITY), NULL));
    TEST_ASSERT_EQUAL_UINT16(100, e.raw);
    (void)mc_encoder_next_command(&e);
    TEST_ASSERT_FALSE(mc_encoder_on_frame(&e, data_frame(300), false));
    TEST_ASSERT_EQUAL_UINT16(100, e.raw);
    TEST_ASSERT_EQUAL_UINT32(2, e.bad_total);
    TEST_ASSERT_EQUAL_UINT32(2, e.consecutive_bad);
    TEST_ASSERT_TRUE(xfer(&e, data_frame(300), NULL));
    TEST_ASSERT_EQUAL_UINT32(0, e.consecutive_bad);
}

static void test_encoder_error_flag_triggers_errfl_read(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    uint16_t cmd;
    (void)xfer(&e, 0, NULL);
    /* EF set (keep parity even): next command must read ERRFL to clear it. */
    uint16_t ef = (uint16_t)(AS5047P_EF | 5U);
    if (!as5047p_parity_even(ef))
    {
        ef |= AS5047P_PARITY;
    }
    TEST_ASSERT_FALSE(xfer(&e, ef, &cmd));
    TEST_ASSERT_EQUAL_HEX16(as5047p_read_command(AS5047P_REG_ANGLECOM), cmd);
    /* This transfer sends READ ERRFL; the frame it receives still answers the
     * earlier ANGLECOM command, so it is a valid angle. */
    TEST_ASSERT_TRUE(xfer(&e, data_frame(500), &cmd));
    TEST_ASSERT_EQUAL_HEX16(as5047p_read_command(AS5047P_REG_ERRFL), cmd);
    TEST_ASSERT_EQUAL_UINT16(500, e.raw);
    /* The frame after the ERRFL command carries ERRFL, not an angle. */
    TEST_ASSERT_FALSE(xfer(&e, data_frame(AS5047P_ERRFL_PARERR), &cmd));
    TEST_ASSERT_EQUAL_HEX16(AS5047P_ERRFL_PARERR, e.last_errfl);
    TEST_ASSERT_EQUAL_UINT16(500, e.raw);
    TEST_ASSERT_EQUAL_HEX16(as5047p_read_command(AS5047P_REG_ANGLECOM), cmd);
    TEST_ASSERT_TRUE(xfer(&e, data_frame(600), NULL));
    TEST_ASSERT_EQUAL_UINT16(600, e.raw);
}

static void test_encoder_periodic_diagnostics(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    uint16_t cmd = 0;
    int diag_cmds = 0;
    (void)xfer(&e, 0, NULL);
    for (uint32_t k = 0; k < 3U * AS5047P_DIAG_PERIOD + 10U; k++)
    {
        /* Answer DIAAGC frames with "LF set, AGC 0x80"; angles otherwise. */
        const bool answering_diag = e.answer_reg == AS5047P_REG_DIAAGC;
        (void)xfer(&e, answering_diag ? data_frame(AS5047P_DIAAGC_LF | 0x80U) : data_frame(42), &cmd);
        if (cmd == as5047p_read_command(AS5047P_REG_DIAAGC))
        {
            diag_cmds++;
        }
    }
    TEST_ASSERT_EQUAL_INT(3, diag_cmds);
    TEST_ASSERT_EQUAL_HEX16(AS5047P_DIAAGC_LF | 0x80U, e.last_diag);
    TEST_ASSERT_FALSE(mc_encoder_failed(&e));
}

static void test_encoder_diag_cof_fails_after_three(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    (void)xfer(&e, 0, NULL);
    for (uint32_t k = 0; k < 3U * (AS5047P_DIAG_PERIOD + 1U) + 5U; k++)
    {
        const bool answering_diag = e.answer_reg == AS5047P_REG_DIAAGC;
        (void)xfer(&e, answering_diag ? data_frame(AS5047P_DIAAGC_COF) : data_frame(42), NULL);
    }
    TEST_ASSERT_TRUE(mc_encoder_failed(&e));
}

static void test_encoder_turn_counting_both_ways(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    (void)xfer(&e, 0, NULL);
    /* Forward through the wrap: 16000 -> 300 is +684 counts, +1 turn. */
    (void)xfer(&e, data_frame(16000), NULL);
    (void)xfer(&e, data_frame(300), NULL);
    TEST_ASSERT_EQUAL_INT32(1, e.turns);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MC_2PI + 300.0f * MC_2PI / 16384.0f, mc_encoder_position(&e));
    /* Backwards through it again and once more. */
    (void)xfer(&e, data_frame(16200), NULL);
    TEST_ASSERT_EQUAL_INT32(0, e.turns);
    (void)xfer(&e, data_frame(12000), NULL);
    (void)xfer(&e, data_frame(8000), NULL);
    (void)xfer(&e, data_frame(4000), NULL);
    (void)xfer(&e, data_frame(100), NULL);
    TEST_ASSERT_EQUAL_INT32(0, e.turns);
    (void)xfer(&e, data_frame(16300), NULL);
    TEST_ASSERT_EQUAL_INT32(-1, e.turns);
}

static void test_encoder_consecutive_bad_fails(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    (void)xfer(&e, 0, NULL);
    (void)xfer(&e, data_frame(10), NULL);
    for (uint32_t k = 0; k < AS5047P_MAX_CONSECUTIVE_BAD - 1U; k++)
    {
        (void)xfer(&e, 0x0001, NULL); /* odd parity */
    }
    TEST_ASSERT_FALSE(mc_encoder_failed(&e));
    (void)xfer(&e, 0x0001, NULL);
    TEST_ASSERT_TRUE(mc_encoder_failed(&e));
}

static void test_encoder_bad_rate_fails(void)
{
    mc_encoder_t e;
    mc_encoder_init(&e);
    (void)xfer(&e, 0, NULL);
    /* 1 bad frame in 10: 10 % > 5 %, never 10 in a row. */
    for (int k = 0; k < 5000; k++)
    {
        (void)xfer(&e, (k % 10 == 0) ? 0x0001 : angle_or_diag(&e, (uint16_t)k), NULL);
    }
    TEST_ASSERT_TRUE(e.bad_rate > AS5047P_MAX_BAD_RATE);
    TEST_ASSERT_TRUE(mc_encoder_failed(&e));
    /* 1 in 100 (1 %) is tolerated. */
    mc_encoder_init(&e);
    (void)xfer(&e, 0, NULL);
    for (int k = 0; k < 5000; k++)
    {
        (void)xfer(&e, (k % 100 == 0) ? 0x0001 : angle_or_diag(&e, (uint16_t)k), NULL);
    }
    TEST_ASSERT_FALSE(mc_encoder_failed(&e));
}

static void test_encoder_pll_tracks_constant_speed(void)
{
    mc_pll_t pll;
    mc_pll_init(&pll, 400.0f);
    const float w = 300.0f; /* rad/s, motor side */
    float theta = 0.0f;
    for (int k = 0; k < 4000; k++)
    {
        theta = mc_wrap_2pi(theta + w * MC_TS);
        /* Quantise like the encoder. */
        const float q = (float)(uint32_t)(theta * 16384.0f / MC_2PI) * MC_2PI / 16384.0f;
        mc_pll_update(&pll, q, (k % 50) != 0, MC_TS); /* drop 2 % of frames */
    }
    TEST_ASSERT_FLOAT_WITHIN(2.0f, w, pll.vel);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, mc_wrap_pm_pi(pll.pos - theta));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_encoder_read_commands);
    RUN_TEST(test_encoder_parity);
    RUN_TEST(test_encoder_first_frame_discarded);
    RUN_TEST(test_encoder_bad_parity_and_timeout_rejected);
    RUN_TEST(test_encoder_error_flag_triggers_errfl_read);
    RUN_TEST(test_encoder_periodic_diagnostics);
    RUN_TEST(test_encoder_diag_cof_fails_after_three);
    RUN_TEST(test_encoder_turn_counting_both_ways);
    RUN_TEST(test_encoder_consecutive_bad_fails);
    RUN_TEST(test_encoder_bad_rate_fails);
    RUN_TEST(test_encoder_pll_tracks_constant_speed);
    return UNITY_END();
}
