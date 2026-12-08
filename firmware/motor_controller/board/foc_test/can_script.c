/**
 * @file can_script.c
 * @brief FOC-test stand-in for board/src/can.c: no FDCAN. board_can_poll()
 *        (main loop) plays the frames the ESP32 bridge would send, straight
 *        into the app's receive callback, and board_can_send() reads the
 *        app's replies (ACK, STATE) to follow progress.
 *
 * Sequence: wait 5 s -> ZERO -> ENABLE -> COMMAND at 200 Hz through PROFILE
 * (about 20 s) -> stop sending, so the app's own 50 ms timeout takes the board
 * to DAMPING -> 1 s later, gates off and a soft reboot into IDLE (PWM off, no
 * current). A .noinit marker keeps the script from running again after that
 * reboot; a power cycle, NRST or a new flash runs it again.
 *
 * Each COMMAND: Kp = Kd = 0, t_ff = segment amps * Kt (170KV, gear 1), so the
 * current loop holds that (peak phase) current on the virtual angle and the
 * rotor follows it. Speeds ramp, because an open-loop rotor loses sync on a
 * speed step. The motor sits in the 20:1 cycloid: 200 rpm at the motor =
 * 10 rpm output.
 *
 * Current sweep: at a constant 200 rpm the current steps down from 6 A to 1 A.
 * Speed does not change (the virtual field sets it); below some current the
 * rotor can no longer drag the gearbox, falls out of step and buzzes in place.
 * That threshold estimates the friction torque. Ramps run at 6 A.
 */
#include <stddef.h>
#include <string.h>

#include "board/can.h"
#include "board/pwm.h"
#include "board/system.h"
#include "foc_test.h"
#include "main.h"
#include "zabka/can_protocol.h"

#define START_DELAY_MS   5000U
#define RETRY_MS         250U
#define MAX_ATTEMPTS     40U   /* 10 s of retries per step */
#define COMMAND_PERIOD_MS 5U   /* 200 Hz, as the bridge; timeout is 50 ms */

#define RAMP_CURRENT_A 6.0f /* below I_CONT_A (8 A, 170KV): no I2t build-up */
#define DAMPING_HOLD_MS 1000U
#define KT_170KV       0.049f /* N*m/A, control/src/mc_faults.c (8.27 / KV) */
#define GEAR_RATIO     1.0f   /* flash_config_preset.c */

#define RPM_TO_RAD_S 0.104719755f
#define FAST (200.0f * RPM_TO_RAD_S) /* motor rpm; 10 rpm at the 20:1 output */

typedef struct
{
    uint32_t ms;
    float from; /* motor side, rad/s, at the start of the segment */
    float to;   /* ... and at its end: linear ramp in between */
    float amps; /* q-axis (peak phase) current held during the segment */
} segment_t;

/* 22.5 s of motion, forward only. */
static const segment_t PROFILE[] = {
    {1000U, 0.0f, 0.0f, RAMP_CURRENT_A}, /* hold: rotor locks onto the field */
    {2000U, 0.0f, FAST, RAMP_CURRENT_A}, /* ramp up */
    {2500U, FAST, FAST, 6.0f},           /* sweep at 10 rpm output */
    {2500U, FAST, FAST, 5.0f},
    {2500U, FAST, FAST, 4.0f},
    {2500U, FAST, FAST, 3.0f},
    {2500U, FAST, FAST, 2.0f},
    {2500U, FAST, FAST, 1.5f},
    {2500U, FAST, FAST, 1.0f},
    {2000U, FAST, 0.0f, RAMP_CURRENT_A}, /* ramp down */
};
#define PROFILE_LEN (sizeof PROFILE / sizeof PROFILE[0])

volatile foc_test_status_t g_foc_test;

static board_can_rx_fn s_rx;
static uint32_t s_t_phase;   /* tick when the current phase/segment began */
static uint32_t s_t_last;    /* tick of the last frame sent */
static volatile bool s_acked;

/* Survives the soft reboot at the end (startup code does not zero .noinit),
 * not a power cycle. Cleared at every boot, so only one run is skipped. */
#define RAN_MAGIC 0x464F4354UL /* "FOCT" */
static volatile uint32_t s_ran __attribute__((section(".noinit")));
static bool s_reboot_pending; /* set only when the profile finished this boot */

bool board_can_init(board_can_rx_fn rx)
{
    s_rx = rx;
    memset((void *)&g_foc_test, 0, sizeof g_foc_test);
    g_foc_test.phase = FOC_TEST_WAIT;
    if (s_ran == RAN_MAGIC)
    {
        g_foc_test.phase = FOC_TEST_DONE; /* rebooted after a run: stay in IDLE */
    }
    s_ran = 0U;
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
            foc_test_set_speed(PROFILE[0].from);
        }
    }
}

static void send_command(float amps)
{
    g_foc_test.current_ma = (uint32_t)(amps * 1000.0f);
    const zc_command_t c = {
        .p_des = 0.0f,
        .v_des = 0.0f,
        .kp = 0.0f,
        .kd = 0.0f,
        .t_ff = amps * KT_170KV * GEAR_RATIO,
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
            send_command(PROFILE[g_foc_test.segment].amps);
        }
        if ((uint32_t)(now - s_t_phase) >= PROFILE[g_foc_test.segment].ms)
        {
            s_t_phase = now;
            if (++g_foc_test.segment >= PROFILE_LEN)
            {
                stop(FOC_TEST_DONE, now);
                s_reboot_pending = true;
                return;
            }
        }
        {
            const segment_t *sg = &PROFILE[g_foc_test.segment];
            const float f = (float)(uint32_t)(now - s_t_phase) / (float)sg->ms;
            foc_test_set_speed(sg->from + (sg->to - sg->from) * (f > 1.0f ? 1.0f : f));
        }
        break;
    case FOC_TEST_DONE:
        /* DAMPING keeps PWM on at ~0 A and only a reboot leaves it: once the
         * timeout has been seen, gates off and reboot into IDLE. */
        if (s_reboot_pending && (uint32_t)(now - s_t_phase) >= DAMPING_HOLD_MS)
        {
            s_ran = RAN_MAGIC;
            board_pwm_kill();
            board_system_reboot();
        }
        break;
    default: /* FAILED: send nothing */
        break;
    }
}
