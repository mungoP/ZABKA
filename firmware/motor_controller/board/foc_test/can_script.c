/**
 * @file can_script.c
 * @brief FOC-test stand-in for board/src/can.c: no FDCAN. board_can_poll()
 *        (main loop) plays the frames the ESP32 bridge would send, straight
 *        into the app's receive callback, and board_can_send() reads the
 *        app's replies (ACK, STATE) to follow progress.
 *
 * Sequence: wait 5 s -> ZERO -> ENABLE -> COMMAND at 200 Hz through PROFILE
 * -> stop sending, so the app's own 50 ms timeout takes the board to DAMPING
 * (current-controlled, about 0 A here). Re-run with NRST or a power cycle.
 *
 * Each COMMAND: Kp = Kd = 0, t_ff = TEST_CURRENT_A * Kt (170KV, gear 1), so the
 * current loop holds about 2 A on the virtual angle and the rotor follows it.
 */
#include <stddef.h>
#include <string.h>

#include "board/can.h"
#include "foc_test.h"
#include "main.h"
#include "zabka/can_protocol.h"

#define START_DELAY_MS   5000U
#define RETRY_MS         250U
#define MAX_ATTEMPTS     40U   /* 10 s of retries per step */
#define COMMAND_PERIOD_MS 5U   /* 200 Hz, as the bridge; timeout is 50 ms */

#define TEST_CURRENT_A 2.0f
#define KT_170KV       0.049f /* N*m/A, control/src/mc_faults.c (8.27 / KV) */
#define GEAR_RATIO     1.0f   /* flash_config_preset.c */

#define RPM_TO_RAD_S 0.104719755f
#define SLOW (1.0f * RPM_TO_RAD_S)  /* 1 rpm */
#define FAST (10.0f * RPM_TO_RAD_S) /* 10 rpm */

typedef struct
{
    uint32_t ms;
    float speed; /* motor side, rad/s */
} segment_t;

/* About 92 s. Back-and-forth: 1.5 s at 10 rpm is a quarter turn. */
static const segment_t PROFILE[] = {
    {2000U, 0.0f},   /* hold: rotor locks onto the field */
    {30000U, SLOW},  /* half a turn forward at 1 rpm */
    {1000U, 0.0f},
    {6000U, FAST},   /* one turn forward at 10 rpm */
    {1000U, 0.0f},
    {6000U, -FAST},  /* one turn back */
    {1000U, 0.0f},
    {1500U, FAST},   {1500U, -FAST}, {1500U, FAST}, {1500U, -FAST},
    {1500U, FAST},   {1500U, -FAST}, {1500U, FAST}, {1500U, -FAST},
    {1000U, 0.0f},
    {30000U, -SLOW}, /* half a turn back at 1 rpm: ends where it started */
    {2000U, 0.0f},
};
#define PROFILE_LEN (sizeof PROFILE / sizeof PROFILE[0])

volatile foc_test_status_t g_foc_test;

static board_can_rx_fn s_rx;
static uint32_t s_t_phase;   /* tick when the current phase/segment began */
static uint32_t s_t_last;    /* tick of the last frame sent */
static volatile bool s_acked;

bool board_can_init(board_can_rx_fn rx)
{
    s_rx = rx;
    memset((void *)&g_foc_test, 0, sizeof g_foc_test);
    g_foc_test.phase = FOC_TEST_WAIT;
    foc_test_set_speed(0.0f);
    s_t_phase = HAL_GetTick();
    return true;
}

bool board_can_send(uint16_t id, const uint8_t *data, uint8_t dlc)
{
    const uint8_t fn = ZC_ID_FN(id);
    if (fn == ZC_FN_ACK && dlc >= 4U)
    {
        g_foc_test.last_ack_fn = data[0];
        g_foc_test.last_ack_result = data[1];
        g_foc_test.board_state = data[2];
        g_foc_test.board_fault = data[3];
        s_acked = true;
    }
    else if (fn == ZC_FN_STATE && dlc == ZC_STATE_DLC)
    {
        zc_state_reply_t r;
        zc_unpack_state(data, &r);
        g_foc_test.states_received++;
        g_foc_test.board_state = (uint32_t)r.state;
        g_foc_test.board_fault = r.fault;
    }
    return true;
}

static void enter(foc_test_phase_t p, uint32_t now)
{
    g_foc_test.phase = (uint32_t)p;
    g_foc_test.attempts = 0U;
    s_t_phase = now;
    s_t_last = now - RETRY_MS; /* first try at once */
}

static void stop(foc_test_phase_t p, uint32_t now)
{
    foc_test_set_speed(0.0f);
    enter(p, now); /* no more COMMANDs: the 50 ms timeout disarms the board */
}

/* Send fn (DLC 0) every RETRY_MS until ACK OK, then go to next. */
static void request_until_ok(uint8_t fn, foc_test_phase_t next, uint32_t now)
{
    if ((uint32_t)(now - s_t_last) < RETRY_MS)
    {
        return;
    }
    s_t_last = now;
    if (++g_foc_test.attempts > MAX_ATTEMPTS)
    {
        stop(FOC_TEST_FAILED, now);
        return;
    }
    s_acked = false;
    s_rx(ZC_ID(fn, FOC_TEST_NODE), NULL, 0U); /* replies synchronously */
    if (s_acked && g_foc_test.last_ack_fn == fn && g_foc_test.last_ack_result == (uint32_t)ZC_ACK_OK)
    {
        enter(next, now);
        if (next == FOC_TEST_RUN)
        {
            g_foc_test.segment = 0U;
            foc_test_set_speed(PROFILE[0].speed);
        }
    }
}

static void send_command(void)
{
    const zc_command_t c = {
        .p_des = 0.0f,
        .v_des = 0.0f,
        .kp = 0.0f,
        .kd = 0.0f,
        .t_ff = TEST_CURRENT_A * KT_170KV * GEAR_RATIO,
    };
    uint8_t d[8];
    zc_pack_command(&c, d);
    s_rx(ZC_ID(ZC_FN_COMMAND, FOC_TEST_NODE), d, ZC_COMMAND_DLC);
    g_foc_test.commands_sent++;
}

void board_can_poll(void)
{
    const uint32_t now = HAL_GetTick();
    const foc_test_phase_t phase = (foc_test_phase_t)g_foc_test.phase;

    if (phase != FOC_TEST_WAIT && phase != FOC_TEST_DONE && phase != FOC_TEST_FAILED &&
        g_foc_test.board_state == (uint32_t)ZC_STATE_FAULT)
    {
        stop(FOC_TEST_FAILED, now); /* gates are already off; LED shows the code */
        return;
    }

    switch (phase)
    {
    case FOC_TEST_WAIT:
        if ((uint32_t)(now - s_t_phase) >= START_DELAY_MS)
        {
            enter(FOC_TEST_ZERO, now);
        }
        break;
    case FOC_TEST_ZERO:
        request_until_ok(ZC_FN_ZERO, FOC_TEST_ENABLE, now);
        break;
    case FOC_TEST_ENABLE:
        request_until_ok(ZC_FN_ENABLE, FOC_TEST_RUN, now);
        break;
    case FOC_TEST_RUN:
        if ((uint32_t)(now - s_t_last) >= COMMAND_PERIOD_MS)
        {
            s_t_last = now;
            send_command();
        }
        if ((uint32_t)(now - s_t_phase) >= PROFILE[g_foc_test.segment].ms)
        {
            s_t_phase = now;
            if (++g_foc_test.segment >= PROFILE_LEN)
            {
                stop(FOC_TEST_DONE, now);
                return;
            }
            foc_test_set_speed(PROFILE[g_foc_test.segment].speed);
        }
        break;
    default: /* DONE, FAILED: send nothing */
        break;
    }
}
