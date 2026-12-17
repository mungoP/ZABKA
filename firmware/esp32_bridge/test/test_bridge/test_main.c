/**
 * @file test_main.c
 * @brief Bridge logic (core/): stop latch, ARM rules, Pi watchdog, e-stop
 *        debounce, the CAN cycle, ADMIN queue, reply handling, sign flips,
 *        the IMU fields of STATE and the battery guard end to end (the guard
 *        itself is in test_battery).
 */
#include <math.h>
#include <string.h>

#include "bridge/bridge.h"
#include "bridge/joint_map.h"
#include "unity.h"
#include "zabka/can_protocol.h"

/* Slot i -> node i + 1; slots 1 and 4 inverted. */
static br_joint_map_t g_map;
static bridge_t g_b;
static br_can_frame_t g_tx[BR_MAX_TX];
static uint8_t g_state[ZB_STATE_LEN];
static uint32_t g_now;

void setUp(void)
{
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        g_map.joint[i].node = (uint8_t)(i + 1U);
        g_map.joint[i].inverted = (i == 1U || i == 4U);
    }
    br_init(&g_b, &g_map, false);
    g_now = 1000;
}

void tearDown(void) {}

/* ---- helpers --------------------------------------------------------------------------- */

static size_t tick(void)
{
    return br_tick(&g_b, g_now, g_tx, g_state);
}

static void advance(uint32_t ms)
{
    g_now += ms;
}

static void release_estop(void)
{
    br_estop_sample(&g_b, false, g_now);
    advance(BR_ESTOP_RELEASE_MS);
    br_estop_sample(&g_b, false, g_now);
    TEST_ASSERT_FALSE(g_b.estop);
}

static zb_packet_t pkt(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    zb_packet_t p;
    memset(&p, 0, sizeof p);
    p.type = type;
    p.seq = seq;
    p.len = len;
    if (len > 0U)
    {
        memcpy(p.payload, payload, len);
    }
    return p;
}

static void send_targets(uint16_t mask, const zc_command_t *c)
{
    uint8_t pl[ZB_TARGETS_LEN] = {0};
    zb_put_u16(pl, mask);
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        zc_pack_command(c, &pl[ZB_TARGETS_OFF_SLOTS + 8U * i]);
    }
    const zb_packet_t p = pkt(ZB_PKT_TARGETS, 0, pl, ZB_TARGETS_LEN);
    zb_packet_t reply;
    TEST_ASSERT_FALSE(br_on_packet(&g_b, &p, g_now, &reply));
}

static zb_result_t send_arm(uint8_t key)
{
    const zb_packet_t p = pkt(ZB_PKT_ARM, 3, &key, 1);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &p, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_BRIDGE_ACK, reply.type);
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_ARM, reply.payload[0]);
    TEST_ASSERT_EQUAL_UINT8(3, reply.payload[1]);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)g_b.state, reply.payload[3]);
    return (zb_result_t)reply.payload[2];
}

static zb_result_t send_admin(uint8_t fn, uint8_t node, uint8_t dlc, const uint8_t *data)
{
    uint8_t pl[ZB_ADMIN_LEN] = {fn, node, dlc};
    if (data != NULL)
    {
        memcpy(&pl[3], data, dlc);
    }
    const zb_packet_t p = pkt(ZB_PKT_ADMIN, 8, pl, ZB_ADMIN_LEN);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &p, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_BRIDGE_ACK, reply.type);
    return (zb_result_t)reply.payload[2];
}

static const zc_command_t k_hold = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

/* Get to RUNNING with every slot masked. */
static void go_running(void)
{
    release_estop();
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_arm(ZB_ARM_KEY));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
}

/** COMMAND frames in the last tick's output. */
static unsigned commands(size_t n)
{
    unsigned k = 0;
    for (size_t i = 0; i < n; i++)
    {
        k += (ZC_ID_FN(g_tx[i].id) == ZC_FN_COMMAND) ? 1U : 0U;
    }
    return k;
}

static unsigned count_id(size_t n, uint16_t id)
{
    unsigned k = 0;
    for (size_t i = 0; i < n; i++)
    {
        k += (g_tx[i].id == id) ? 1U : 0U;
    }
    return k;
}

static void state_reply_from(uint8_t node, const zc_state_reply_t *s)
{
    uint8_t d[8];
    zc_pack_state(s, d);
    zb_packet_t reply;
    TEST_ASSERT_FALSE(br_on_can_rx(&g_b, ZC_ID(ZC_FN_STATE, node), 8, d, g_now, &reply));
}

/* ---- boot and STOPPED ------------------------------------------------------------------ */

static void test_boot_is_stopped_with_estop_assumed(void)
{
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
    TEST_ASSERT_EQUAL_HEX16(ZB_STOP_BOOT, g_b.reasons);
    TEST_ASSERT_TRUE(g_b.estop);

    bridge_t crashed;
    br_init(&crashed, &g_map, true);
    TEST_ASSERT_EQUAL_HEX16(ZB_STOP_BOOT | ZB_STOP_CRASH, crashed.reasons);
}

static void test_stopped_broadcasts_disable_and_query_never_command(void)
{
    send_targets(0x03FF, &k_hold); /* targets alone don't arm */
    size_t n = tick();
    TEST_ASSERT_EQUAL_size_t(2, n);
    TEST_ASSERT_EQUAL_HEX16(0x010, g_tx[0].id); /* DISABLE, broadcast */
    TEST_ASSERT_EQUAL_UINT8(0, g_tx[0].dlc);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, 0), g_tx[1].id);
    TEST_ASSERT_EQUAL_UINT8(1, g_tx[1].dlc);
    TEST_ASSERT_EQUAL_UINT8(ZC_PAGE_TELEMETRY, g_tx[1].data[0]);

    /* Not again until BR_STOPPED_PERIOD_MS later, and never a COMMAND. */
    for (uint32_t t = ZB_CYCLE_MS; t < BR_STOPPED_PERIOD_MS; t += ZB_CYCLE_MS)
    {
        advance(ZB_CYCLE_MS);
        TEST_ASSERT_EQUAL_size_t(0, tick());
    }
    advance(ZB_CYCLE_MS);
    n = tick();
    TEST_ASSERT_EQUAL_size_t(2, n);
    TEST_ASSERT_EQUAL_HEX16(0x010, g_tx[0].id);
    TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_COMMAND, 1)));
}

/* ---- e-stop ---------------------------------------------------------------------------- */

static void test_estop_release_needs_continuous_run(void)
{
    br_estop_sample(&g_b, false, g_now);
    advance(BR_ESTOP_RELEASE_MS - 5U);
    br_estop_sample(&g_b, false, g_now);
    TEST_ASSERT_TRUE(g_b.estop);
    /* One "stop" sample restarts the wait. */
    br_estop_sample(&g_b, true, g_now);
    advance(5);
    br_estop_sample(&g_b, false, g_now);
    advance(BR_ESTOP_RELEASE_MS - 5U);
    br_estop_sample(&g_b, false, g_now);
    TEST_ASSERT_TRUE(g_b.estop);
    advance(5);
    br_estop_sample(&g_b, false, g_now);
    TEST_ASSERT_FALSE(g_b.estop);
}

static void test_estop_stops_running_at_once(void)
{
    go_running();
    advance(ZB_CYCLE_MS);
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(tick()));

    br_estop_sample(&g_b, true, g_now); /* a single sample */
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
    TEST_ASSERT_TRUE((g_b.reasons & ZB_STOP_ESTOP) != 0U);
    advance(ZB_CYCLE_MS);
    send_targets(0x03FF, &k_hold); /* the Pi keeps streaming: still no COMMANDs */
    const size_t n = tick();
    TEST_ASSERT_EQUAL_HEX16(0x010, g_tx[0].id);
    TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_COMMAND, 1)));

    /* Releasing the button doesn't restart anything: ARM is needed. */
    release_estop();
    advance(ZB_CYCLE_MS);
    send_targets(0x03FF, &k_hold);
    tick();
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
}

/* ---- ARM ------------------------------------------------------------------------------- */

static void test_arm_refusals(void)
{
    /* E-stop still assumed pressed. */
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_ESTOP, send_arm(ZB_ARM_KEY));
    release_estop();

    /* Bad key and bad length. */
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BAD_ARGS, send_arm(0x00));
    const zb_packet_t empty = pkt(ZB_PKT_ARM, 3, NULL, 0);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &empty, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_RESULT_BAD_LENGTH, reply.payload[2]);

    /* Stale targets. */
    advance(ZB_PI_TIMEOUT_MS + 1U);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_NO_TARGETS, send_arm(ZB_ARM_KEY));

    /* Bus-off. */
    send_targets(0x03FF, &k_hold);
    br_set_bus_off(&g_b, true);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BUS_OFF, send_arm(ZB_ARM_KEY));
    br_set_bus_off(&g_b, false);

    /* Battery cut-off. */
    br_set_battery(&g_b, true, true);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BATTERY, send_arm(ZB_ARM_KEY));
    br_set_battery(&g_b, false, false);

    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_arm(ZB_ARM_KEY));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    TEST_ASSERT_EQUAL_HEX16(0, g_b.reasons); /* every latched reason cleared */
}

static void test_never_armed_without_targets(void)
{
    release_estop();
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_NO_TARGETS, send_arm(ZB_ARM_KEY));
    /* A malformed TARGETS doesn't count either. */
    uint8_t short_targets[10] = {0xFF, 0x03};
    const zb_packet_t p = pkt(ZB_PKT_TARGETS, 0, short_targets, sizeof short_targets);
    zb_packet_t reply;
    TEST_ASSERT_FALSE(br_on_packet(&g_b, &p, g_now, &reply));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_NO_TARGETS, send_arm(ZB_ARM_KEY));
}

/* ---- RUNNING and the Pi watchdog ------------------------------------------------------- */

static void test_running_sends_masked_commands(void)
{
    release_estop();
    const zc_command_t c = {0.75f, 1.5f, 30.0f, 0.8f, -2.0f};
    send_targets((uint16_t)(0x0001 | 0x0002 | 0x0200 | 0xFC00), &c); /* bits above slot 9 ignored */
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_arm(ZB_ARM_KEY));
    const size_t n = tick();
    TEST_ASSERT_EQUAL_size_t(4, n);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_COMMAND, 1), g_tx[0].id);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_COMMAND, 2), g_tx[1].id);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_COMMAND, 10), g_tx[2].id);
    TEST_ASSERT_EQUAL_UINT8(8, g_tx[0].dlc);
    /* The first RUNNING cycle also asks the first board for VBUS, after the COMMANDs. */
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, 1), g_tx[3].id);

    /* Slot 0 goes out as packed; slot 1 is inverted. */
    zc_command_t got;
    zc_unpack_command(g_tx[0].data, &got);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.75f, got.p_des);
    zc_unpack_command(g_tx[1].data, &got);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.75f, got.p_des);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -1.5f, got.v_des);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, got.t_ff);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 30.0f, got.kp); /* gains untouched */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.8f, got.kd);
}

static void test_pi_timeout_latches_stop(void)
{
    go_running();
    /* Targets 50 ms old are still fine... */
    advance(ZB_PI_TIMEOUT_MS);
    TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(tick()));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    /* ...a cycle later they aren't. */
    advance(ZB_CYCLE_MS);
    const size_t n = tick();
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
    TEST_ASSERT_TRUE((g_b.reasons & ZB_STOP_PI_TIMEOUT) != 0U);
    TEST_ASSERT_EQUAL_HEX16(0x010, g_tx[0].id);
    TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_COMMAND, 1)));
    TEST_ASSERT_EQUAL_UINT8(ZB_STATE_STOPPED, g_state[ZB_STATE_OFF_STATE]);

    /* Targets resuming don't re-arm on their own. */
    send_targets(0x03FF, &k_hold);
    advance(ZB_CYCLE_MS);
    tick();
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
}

static void test_watchdog_survives_clock_wrap(void)
{
    g_now = 0xFFFFFFF0U;
    go_running();
    advance(30); /* wraps past zero */
    TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(tick()));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    advance(30);
    tick();
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
}

static void test_targets_stamped_after_tick_clock_are_fresh(void)
{
    go_running();
    /* The Pi task stamped TARGETS 2 ms "after" the tick's clock reading. */
    g_b.targets_ms = g_now + 2U;
    TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(tick()));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
}

static void test_stop_packet_and_bus_off(void)
{
    go_running();
    const zb_packet_t p = pkt(ZB_PKT_STOP, 4, NULL, 0);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &p, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_RESULT_OK, reply.payload[2]);
    TEST_ASSERT_EQUAL_UINT8(ZB_STATE_STOPPED, reply.payload[3]);
    TEST_ASSERT_TRUE((g_b.reasons & ZB_STOP_PI_REQUEST) != 0U);

    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_arm(ZB_ARM_KEY));
    br_set_bus_off(&g_b, true);
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
    TEST_ASSERT_TRUE((g_b.reasons & ZB_STOP_CAN_BUS_OFF) != 0U);
}

/* ---- ADMIN ----------------------------------------------------------------------------- */

static void test_admin_rules(void)
{
    const uint8_t key = ZC_CALIBRATE_KEY;
    /* Moving functions need RUNNING. */
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_STOPPED, send_admin(ZC_FN_ENABLE, 3, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_STOPPED, send_admin(ZC_FN_CALIBRATE, 3, 1, &key));
    /* COMMAND only through TARGETS; out-of-range fields refused. */
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BAD_ARGS, send_admin(ZC_FN_COMMAND, 3, 8, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BAD_ARGS, send_admin(0x42, 3, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BAD_ARGS, send_admin(ZC_FN_ZERO, 16, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BAD_ARGS, send_admin(ZC_FN_ZERO, 3, 9, NULL));
    /* Broadcast only where the boards accept it. */
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BAD_ARGS, send_admin(ZC_FN_ZERO, 0, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_QUERY, 0, 1, (const uint8_t[]){0}));
    /* The rest work while STOPPED. */
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_ZERO, 3, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_CLEAR, 0, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_DISABLE, 5, 0, NULL));
    /* Wrong length. */
    const zb_packet_t p = pkt(ZB_PKT_ADMIN, 1, (const uint8_t[]){ZC_FN_QUERY, 1}, 2);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &p, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_RESULT_BAD_LENGTH, reply.payload[2]);
}

static void test_admin_queue_limits_and_order(void)
{
    for (uint8_t i = 0; i < BR_ADMIN_QUEUE; i++)
    {
        const uint8_t page = i % 4U;
        TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_QUERY, (uint8_t)(i + 1U), 1, &page));
    }
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_QUEUE_FULL, send_admin(ZC_FN_QUERY, 1, 1, (const uint8_t[]){0}));

    /* STOPPED: the 2 broadcasts, then 2 queued frames per tick, in order. */
    size_t n = tick();
    TEST_ASSERT_EQUAL_size_t(2 + BR_ADMIN_PER_CYCLE, n);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, 1), g_tx[2].id);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, 2), g_tx[3].id);
    for (uint8_t k = 1; k < BR_ADMIN_QUEUE / BR_ADMIN_PER_CYCLE; k++)
    {
        advance(ZB_CYCLE_MS);
        n = tick();
        TEST_ASSERT_EQUAL_size_t(BR_ADMIN_PER_CYCLE, n);
        TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, 2U * k + 1U), g_tx[0].id);
    }
    advance(ZB_CYCLE_MS);
    TEST_ASSERT_EQUAL_size_t(0, tick());
}

static void test_queued_enable_is_dropped_by_a_stop(void)
{
    go_running();
    for (uint8_t node = 1; node <= 4; node++)
    {
        TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_ENABLE, node, 0, NULL));
    }
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_QUERY, 1, 1, (const uint8_t[]){2}));
    /* First tick (RUNNING) sends two ENABLEs... */
    size_t n = tick();
    TEST_ASSERT_EQUAL_UINT(1, count_id(n, ZC_ID(ZC_FN_ENABLE, 1)));
    TEST_ASSERT_EQUAL_UINT(1, count_id(n, ZC_ID(ZC_FN_ENABLE, 2)));
    /* ...then the e-stop: the other two never go out, the QUERY still does. */
    br_estop_sample(&g_b, true, g_now);
    advance(ZB_CYCLE_MS);
    n = tick();
    TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_ENABLE, 3)));
    TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_ENABLE, 4)));
    TEST_ASSERT_EQUAL_UINT(1, count_id(n, ZC_ID(ZC_FN_QUERY, 1)));
    TEST_ASSERT_EQUAL_HEX16(0x010, g_tx[0].id); /* DISABLE first */
    TEST_ASSERT_EQUAL_UINT8(0, g_b.admin_count);
}

static void test_admin_zero_angle_flipped_for_inverted_joint(void)
{
    uint8_t angle[4];
    zc_put_f32(angle, 0.3f);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_ZERO, 1, 4, angle)); /* slot 0, normal */
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_admin(ZC_FN_ZERO, 2, 4, angle)); /* slot 1, inverted */
    const size_t n = tick();
    TEST_ASSERT_EQUAL_size_t(4, n);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_ZERO, 1), g_tx[2].id);
    TEST_ASSERT_EQUAL_UINT8(4, g_tx[2].dlc);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, zc_get_f32(g_tx[2].data));
    TEST_ASSERT_EQUAL_FLOAT(-0.3f, zc_get_f32(g_tx[3].data));
}

/* ---- replies --------------------------------------------------------------------------- */

static void test_state_replies_fresh_age_and_flip(void)
{
    const zc_state_reply_t s = {1.25f, -3.0f, 6.0f, 0, 41.0f, ZC_STATE_ARMED, ZC_FLAG_CONFIGURED};
    tick(); /* close the boot cycle: nobody has replied yet */
    TEST_ASSERT_EQUAL_UINT8(255, g_state[ZB_STATE_OFF_AGE]);

    state_reply_from(1, &s); /* slot 0 */
    state_reply_from(2, &s); /* slot 1, inverted */
    state_reply_from(14, &s); /* not in the map: ignored */
    advance(ZB_CYCLE_MS);
    tick();
    TEST_ASSERT_EQUAL_HEX16(0x0003, zb_get_u16(&g_state[ZB_STATE_OFF_FRESH]));
    TEST_ASSERT_EQUAL_UINT8(0, g_state[ZB_STATE_OFF_AGE + 0]);
    TEST_ASSERT_EQUAL_UINT8(0, g_state[ZB_STATE_OFF_AGE + 1]);
    TEST_ASSERT_EQUAL_UINT8(255, g_state[ZB_STATE_OFF_AGE + 2]);

    zc_state_reply_t got;
    zc_unpack_state(&g_state[ZB_STATE_OFF_JOINTS], &got);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.25f, got.position);
    zc_unpack_state(&g_state[ZB_STATE_OFF_JOINTS + 8], &got);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.25f, got.position);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, got.velocity);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, -6.0f, got.current);
    TEST_ASSERT_EQUAL_INT(ZC_STATE_ARMED, got.state); /* non-signed fields intact */
    TEST_ASSERT_EQUAL_UINT8(ZC_FLAG_CONFIGURED, got.flags);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 41.0f, got.temperature_c);

    /* No reply next cycle: fresh clears, age counts up, data is kept. */
    advance(ZB_CYCLE_MS);
    tick();
    TEST_ASSERT_EQUAL_HEX16(0, zb_get_u16(&g_state[ZB_STATE_OFF_FRESH]));
    TEST_ASSERT_EQUAL_UINT8(1, g_state[ZB_STATE_OFF_AGE]);
    zc_unpack_state(&g_state[ZB_STATE_OFF_JOINTS], &got);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.25f, got.position);

    /* Age saturates. */
    for (unsigned i = 0; i < 300U; i++)
    {
        advance(ZB_CYCLE_MS);
        tick();
    }
    TEST_ASSERT_EQUAL_UINT8(255, g_state[ZB_STATE_OFF_AGE]);
}

static void test_wrong_dlc_state_ignored(void)
{
    const uint8_t d[8] = {0};
    zb_packet_t reply;
    TEST_ASSERT_FALSE(br_on_can_rx(&g_b, ZC_ID(ZC_FN_STATE, 1), 6, d, g_now, &reply));
    tick();
    TEST_ASSERT_EQUAL_HEX16(0, zb_get_u16(&g_state[ZB_STATE_OFF_FRESH]));
}

static void test_ack_and_info_forwarded(void)
{
    uint8_t d[8];
    zc_pack_ack(ZC_FN_ENABLE, ZC_ACK_NOT_ZEROED, ZC_STATE_IDLE, 0, d);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_can_rx(&g_b, ZC_ID(ZC_FN_ACK, 7), 8, d, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_REPLY, reply.type);
    TEST_ASSERT_EQUAL_UINT8(ZB_REPLY_LEN, reply.len);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_ACK, 7), zb_get_u16(reply.payload));
    TEST_ASSERT_EQUAL_UINT8(8, reply.payload[2]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(d, &reply.payload[3], 8);

    const uint8_t info[3] = {ZC_PAGE_IDENTITY, 15, 0};
    TEST_ASSERT_TRUE(br_on_can_rx(&g_b, ZC_ID(ZC_FN_INFO, 15), 3, info, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(3, reply.payload[2]);
    TEST_ASSERT_EQUAL_UINT8(0, reply.payload[6]); /* zero-padded past DLC */

    /* Commands seen on the bus (another master?) are not forwarded. */
    TEST_ASSERT_FALSE(br_on_can_rx(&g_b, ZC_ID(ZC_FN_COMMAND, 1), 8, d, g_now, &reply));
}

/* ---- STATE payload, PONG, LED ---------------------------------------------------------- */

static void test_state_payload_fields(void)
{
    const br_can_stats_t s = {.tec = 9, .rec = 8, .bus_off = 2, .lost = 7};
    br_set_can_stats(&g_b, &s);
    g_now = 0x01020304U;
    tick();
    TEST_ASSERT_EQUAL_HEX32(0x01020304U, zb_get_u32(&g_state[ZB_STATE_OFF_TIME]));
    TEST_ASSERT_EQUAL_UINT8(ZB_STATE_STOPPED, g_state[ZB_STATE_OFF_STATE]);
    TEST_ASSERT_EQUAL_HEX16(ZB_STOP_BOOT, zb_get_u16(&g_state[ZB_STATE_OFF_REASONS]));
    TEST_ASSERT_EQUAL_HEX8(ZB_IN_ESTOP, g_state[ZB_STATE_OFF_INPUTS]); /* no battery data yet */
    TEST_ASSERT_EQUAL_UINT8(9, g_state[ZB_STATE_OFF_TEC]);
    TEST_ASSERT_EQUAL_UINT8(8, g_state[ZB_STATE_OFF_REC]);
    TEST_ASSERT_EQUAL_UINT8(2, g_state[ZB_STATE_OFF_BUS_OFF]);
    TEST_ASSERT_EQUAL_UINT8(7, g_state[ZB_STATE_OFF_LOST]);
    TEST_ASSERT_EQUAL_UINT16(0, zb_get_u16(&g_state[ZB_STATE_OFF_CELL]));
    TEST_ASSERT_EQUAL_UINT16(0, zb_get_u16(&g_state[ZB_STATE_OFF_PACK]));
}

/* ---- IMU ------------------------------------------------------------------------------- */

static const float k_gyro[3] = {0.5f, -0.25f, 1.0f};
static const float k_accel[3] = {0.125f, -2.5f, 9.80665f};

static bool imu_ok(void)
{
    return (g_state[ZB_STATE_OFF_INPUTS] & ZB_IN_IMU_OK) != 0U;
}

/* Gyro and accel fields, bytes 104..127, all zero. */
static void assert_imu_zero(void)
{
    const uint8_t zero[24] = {0};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(zero, &g_state[ZB_STATE_OFF_GYRO], sizeof zero);
}

static void test_imu_sample_in_state(void)
{
    tick();
    TEST_ASSERT_FALSE(imu_ok()); /* no sample yet */
    assert_imu_zero();

    br_set_imu(&g_b, k_gyro, k_accel, g_now);
    advance(ZB_CYCLE_MS);
    tick();
    TEST_ASSERT_TRUE(imu_ok());
    TEST_ASSERT_EQUAL_HEX8(ZB_IN_ESTOP | ZB_IN_IMU_OK, g_state[ZB_STATE_OFF_INPUTS]); /* other bits intact */
    TEST_ASSERT_EQUAL_UINT(104, ZB_STATE_OFF_GYRO);
    TEST_ASSERT_EQUAL_UINT(116, ZB_STATE_OFF_ACCEL);
    for (unsigned i = 0; i < 3U; i++)
    {
        TEST_ASSERT_EQUAL_FLOAT(k_gyro[i], zb_get_f32(&g_state[ZB_STATE_OFF_GYRO + 4U * i]));
        TEST_ASSERT_EQUAL_FLOAT(k_accel[i], zb_get_f32(&g_state[ZB_STATE_OFF_ACCEL + 4U * i]));
    }
    /* Little endian float32: gyro z 1.0 = 3F800000h, accel y -2.5 = C0200000h. */
    const uint8_t one[4] = {0x00, 0x00, 0x80, 0x3F};
    const uint8_t minus_2_5[4] = {0x00, 0x00, 0x20, 0xC0};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(one, &g_state[112], 4);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(minus_2_5, &g_state[120], 4);
    /* The neighbours are untouched: last joint byte, battery fields. */
    TEST_ASSERT_EQUAL_UINT8(0, g_state[103]);
    TEST_ASSERT_EQUAL_UINT32(0, zb_get_u32(&g_state[ZB_STATE_OFF_CELL]));
}

static void test_imu_stale_sends_zeros(void)
{
    br_set_imu(&g_b, k_gyro, k_accel, g_now);
    advance(BR_IMU_FRESH_MS); /* exactly the limit: still fresh */
    tick();
    TEST_ASSERT_TRUE(imu_ok());
    advance(1);
    tick();
    TEST_ASSERT_FALSE(imu_ok());
    assert_imu_zero(); /* zeros, not the last values */

    /* The next sample brings it back. */
    br_set_imu(&g_b, k_gyro, k_accel, g_now);
    tick();
    TEST_ASSERT_TRUE(imu_ok());
    TEST_ASSERT_EQUAL_FLOAT(k_accel[2], zb_get_f32(&g_state[ZB_STATE_OFF_ACCEL + 8U]));
}

static void test_imu_absent_clears_at_once(void)
{
    br_set_imu(&g_b, k_gyro, k_accel, g_now);
    br_set_imu_absent(&g_b);
    tick();
    TEST_ASSERT_FALSE(imu_ok());
    assert_imu_zero();
}

static void test_imu_freshness_survives_clock_wrap(void)
{
    g_now = 0xFFFFFFF8U;
    br_set_imu(&g_b, k_gyro, k_accel, g_now);
    advance(15); /* wraps past zero */
    tick();
    TEST_ASSERT_TRUE(imu_ok());
    advance(10); /* 25 ms old */
    tick();
    TEST_ASSERT_FALSE(imu_ok());
}

static void test_imu_stamped_after_tick_clock_is_fresh(void)
{
    /* The IMU task stamped its sample 2 ms "after" the tick's clock reading. */
    br_set_imu(&g_b, k_gyro, k_accel, g_now + 2U);
    tick();
    TEST_ASSERT_TRUE(imu_ok());
}

static void test_imu_never_stops_the_bridge(void)
{
    go_running(); /* ARM needs no IMU */
    br_set_imu(&g_b, k_gyro, k_accel, g_now);
    br_set_imu_absent(&g_b);
    for (unsigned i = 0; i < 10U; i++)
    {
        advance(ZB_CYCLE_MS);
        send_targets(0x03FF, &k_hold);
        TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(tick()));
    }
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    TEST_ASSERT_EQUAL_HEX16(0, g_b.reasons);
    TEST_ASSERT_FALSE(imu_ok());
}

static void test_pong(void)
{
    const zb_packet_t p = pkt(ZB_PKT_PING, 0, NULL, 0);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &p, g_now, &reply));
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_PONG, reply.type);
    TEST_ASSERT_EQUAL_UINT8(ZB_PONG_LEN, reply.len);
    TEST_ASSERT_EQUAL_UINT8(ZB_PROTOCOL_VERSION, reply.payload[0]);
    TEST_ASSERT_EQUAL_UINT8(BR_FW_VERSION, reply.payload[1]);
    TEST_ASSERT_EQUAL_UINT8(ZB_JOINTS, reply.payload[2]);
    TEST_ASSERT_EQUAL_UINT8(1, reply.payload[3]);
    TEST_ASSERT_EQUAL_UINT8(10, reply.payload[12]);
    TEST_ASSERT_EQUAL_HEX16(0x0012, zb_get_u16(&reply.payload[13])); /* slots 1 and 4 */

    const zb_packet_t unknown = pkt(0x7E, 0, NULL, 0);
    TEST_ASSERT_FALSE(br_on_packet(&g_b, &unknown, g_now, &reply));
}

static void test_led_patterns(void)
{
    /* E-stop: 4 Hz. */
    TEST_ASSERT_TRUE(br_led(&g_b, 0));
    TEST_ASSERT_FALSE(br_led(&g_b, 130));
    TEST_ASSERT_TRUE(br_led(&g_b, 250));
    /* Stopped, e-stop released: short flash each second. */
    release_estop();
    TEST_ASSERT_TRUE(br_led(&g_b, 2050));
    TEST_ASSERT_FALSE(br_led(&g_b, 2300));
    /* Running: solid. */
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_arm(ZB_ARM_KEY));
    TEST_ASSERT_TRUE(br_led(&g_b, 2300));
}

/* ---- battery guard -------------------------------------------------------------------- */

#define V_FULL   4740U /* 47.40 V: 3950 mV/cell */
#define V_WARN   4150U /* 41.50 V: 3458 mV/cell, below the warning only */
#define V_CUTOFF 3900U /* 39.00 V: 3250 mV/cell, below the cut-off */

/** One board's INFO page 2 with this VBUS (10 mV). Returns br_on_can_rx's result. */
static bool telemetry_from(uint8_t node, uint8_t dlc, uint16_t vbus_x100, zb_packet_t *reply)
{
    const zc_info_telemetry_t t = {vbus_x100, 65, 0xFF, 12, ZC_STATE_ARMED, 0};
    uint8_t d[8];
    zc_pack_info_telemetry(&t, d);
    return br_on_can_rx(&g_b, ZC_ID(ZC_FN_INFO, node), dlc, d, g_now, reply);
}

/** Play the boards: answer every QUERY page 2 in the last tick's output (broadcast = every mapped board). */
static void answer_queries(size_t n, uint16_t vbus_x100)
{
    for (size_t i = 0; i < n; i++)
    {
        if (ZC_ID_FN(g_tx[i].id) != ZC_FN_QUERY || g_tx[i].data[0] != ZC_PAGE_TELEMETRY)
        {
            continue;
        }
        const uint8_t node = ZC_ID_NODE(g_tx[i].id);
        for (unsigned s = 0; s < ZB_JOINTS; s++)
        {
            if (node == ZC_NODE_BROADCAST || node == g_map.joint[s].node)
            {
                zb_packet_t reply;
                TEST_ASSERT_TRUE(telemetry_from(g_map.joint[s].node, 8, vbus_x100, &reply));
            }
        }
    }
}

/** One RUNNING cycle: the Pi streams, the bridge ticks, the boards answer. */
static size_t run_cycle(uint16_t vbus_x100)
{
    advance(ZB_CYCLE_MS);
    send_targets(0x03FF, &k_hold);
    const size_t n = tick();
    answer_queries(n, vbus_x100);
    return n;
}

static bool battery_ok(void)
{
    return (g_state[ZB_STATE_OFF_INPUTS] & ZB_IN_BATTERY_OK) != 0U;
}

static bool battery_low(void)
{
    return (g_state[ZB_STATE_OFF_INPUTS] & ZB_IN_BATTERY_LOW) != 0U;
}

static void test_telemetry_from_mapped_boards_feeds_the_guard(void)
{
    zb_packet_t reply;
    /* Unmapped node 14 and the setup ID 15: forwarded, not counted. */
    TEST_ASSERT_TRUE(telemetry_from(14, 8, V_CUTOFF, &reply));
    TEST_ASSERT_TRUE(telemetry_from(ZC_NODE_SETUP, 8, V_CUTOFF, &reply));
    /* Wrong DLC, or another page: not counted either. */
    TEST_ASSERT_TRUE(telemetry_from(3, 3, V_CUTOFF, &reply));
    uint8_t ident[8] = {ZC_PAGE_IDENTITY, 3, 0, 0xD0, 0x07, 0, 0, 0x11};
    TEST_ASSERT_TRUE(br_on_can_rx(&g_b, ZC_ID(ZC_FN_INFO, 3), 8, ident, g_now, &reply));
    tick();
    TEST_ASSERT_FALSE(battery_ok());
    TEST_ASSERT_EQUAL_UINT32(0, zb_get_u32(&g_state[ZB_STATE_OFF_CELL]));

    /* A mapped board, inverted slot or not: counted, and still forwarded unchanged. */
    TEST_ASSERT_TRUE(telemetry_from(2, 8, V_FULL, &reply)); /* slot 1, inverted */
    TEST_ASSERT_EQUAL_UINT8(ZB_PKT_REPLY, reply.type);
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_INFO, 2), zb_get_u16(reply.payload));
    TEST_ASSERT_EQUAL_UINT8(8, reply.payload[2]);
    TEST_ASSERT_EQUAL_UINT8(ZC_PAGE_TELEMETRY, reply.payload[3]);
    TEST_ASSERT_EQUAL_UINT16(V_FULL, zb_get_u16(&reply.payload[4]));
    advance(ZB_CYCLE_MS);
    tick();
    TEST_ASSERT_TRUE(battery_ok());
    TEST_ASSERT_EQUAL_UINT16(V_FULL, zb_get_u16(&g_state[ZB_STATE_OFF_PACK]));
}

static void test_state_battery_fields(void)
{
    zb_packet_t reply;
    for (uint8_t node = 1; node <= ZB_JOINTS; node++)
    {
        TEST_ASSERT_TRUE(telemetry_from(node, 8, V_FULL, &reply));
    }
    tick();
    TEST_ASSERT_EQUAL_UINT(128, ZB_STATE_OFF_CELL);
    TEST_ASSERT_EQUAL_UINT(130, ZB_STATE_OFF_PACK);
    /* 3950 mV = 0x0F6E, 4740 = 0x1284, little endian. */
    const uint8_t want[4] = {0x6E, 0x0F, 0x84, 0x12};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, &g_state[128], 4);
    TEST_ASSERT_EQUAL_HEX8(ZB_IN_ESTOP | ZB_IN_BATTERY_OK, g_state[ZB_STATE_OFF_INPUTS]);
    TEST_ASSERT_EQUAL_UINT8(0, g_state[127]); /* the IMU's last byte untouched */

    /* No answers for longer than BR_BATTERY_SAMPLE_MAX_AGE_MS: unknown, zeros. */
    advance(BR_BATTERY_SAMPLE_MAX_AGE_MS + 1U);
    tick();
    TEST_ASSERT_FALSE(battery_ok());
    TEST_ASSERT_EQUAL_UINT32(0, zb_get_u32(&g_state[ZB_STATE_OFF_CELL]));
}

static void test_running_polls_one_board_per_period(void)
{
    go_running();
    tick(); /* the first RUNNING cycle */
    TEST_ASSERT_EQUAL_UINT(1, count_id(BR_MAX_TX, ZC_ID(ZC_FN_QUERY, 1)));
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, 1), g_tx[ZB_JOINTS].id); /* after the 10 COMMANDs */
    TEST_ASSERT_EQUAL_UINT8(1, g_tx[ZB_JOINTS].dlc);
    TEST_ASSERT_EQUAL_UINT8(ZC_PAGE_TELEMETRY, g_tx[ZB_JOINTS].data[0]);

    /* Then exactly one QUERY per BR_BATTERY_QUERY_PERIOD_MS, to node 2, 3, ...,
     * 10 and round to 1 again; never a broadcast, never a DISABLE. */
    const unsigned per = BR_BATTERY_QUERY_PERIOD_MS / ZB_CYCLE_MS;
    unsigned queries = 0;
    for (unsigned c = 1; c <= per * ZB_JOINTS; c++)
    {
        const size_t n = run_cycle(V_FULL);
        TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(n));
        TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_QUERY, ZC_NODE_BROADCAST)));
        TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_DISABLE, ZC_NODE_BROADCAST)));
        if (c % per != 0U)
        {
            TEST_ASSERT_EQUAL_size_t(ZB_JOINTS, n);
            continue;
        }
        TEST_ASSERT_EQUAL_size_t(ZB_JOINTS + 1U, n);
        const uint8_t want_node = (uint8_t)((c / per) % ZB_JOINTS + 1U);
        TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_QUERY, want_node), g_tx[ZB_JOINTS].id);
        queries++;
    }
    TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, queries);
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    /* After one round every board has answered: the estimate is known. */
    TEST_ASSERT_TRUE(battery_ok());
    TEST_ASSERT_EQUAL_UINT16(V_FULL, zb_get_u16(&g_state[ZB_STATE_OFF_PACK]));
}

static void test_never_more_than_br_max_tx(void)
{
    TEST_ASSERT_EQUAL_UINT(ZB_JOINTS + 1U + BR_ADMIN_PER_CYCLE, BR_MAX_TX);
    go_running();
    br_can_frame_t tx[BR_MAX_TX + 1U];
    const uint8_t page = ZC_PAGE_TELEMETRY;
    for (unsigned c = 0; c < 2U * BR_BATTERY_QUERY_PERIOD_MS / ZB_CYCLE_MS; c++)
    {
        /* Keep the ADMIN queue full and all 10 slots masked. */
        while (send_admin(ZC_FN_QUERY, 3, 1, &page) == ZB_RESULT_OK)
        {
        }
        TEST_ASSERT_EQUAL_UINT8(BR_ADMIN_QUEUE, g_b.admin_count);
        memset(&tx[BR_MAX_TX], 0xA5, sizeof tx[BR_MAX_TX]);
        send_targets(0x03FF, &k_hold);
        const size_t n = br_tick(&g_b, g_now, tx, g_state);
        TEST_ASSERT_TRUE(n <= BR_MAX_TX);
        if (c % (BR_BATTERY_QUERY_PERIOD_MS / ZB_CYCLE_MS) == 0U)
        {
            TEST_ASSERT_EQUAL_size_t(BR_MAX_TX, n); /* the worst case really happens */
        }
        const uint8_t *canary = (const uint8_t *)&tx[BR_MAX_TX];
        for (size_t k = 0; k < sizeof tx[BR_MAX_TX]; k++)
        {
            TEST_ASSERT_EQUAL_HEX8(0xA5, canary[k]);
        }
        advance(ZB_CYCLE_MS);
    }
}

static void test_stopped_adds_no_addressed_query(void)
{
    /* RUNNING for a while, then stopped: only the broadcast QUERY remains. */
    go_running();
    for (unsigned c = 0; c < 20U; c++)
    {
        run_cycle(V_FULL);
    }
    const zb_packet_t p = pkt(ZB_PKT_STOP, 1, NULL, 0);
    zb_packet_t reply;
    TEST_ASSERT_TRUE(br_on_packet(&g_b, &p, g_now, &reply));
    unsigned broadcasts = 0;
    for (unsigned c = 0; c < 4U * BR_STOPPED_PERIOD_MS / ZB_CYCLE_MS; c++)
    {
        advance(ZB_CYCLE_MS);
        const size_t n = tick();
        for (uint8_t node = 1; node <= ZC_NODE_SETUP; node++)
        {
            TEST_ASSERT_EQUAL_UINT(0, count_id(n, ZC_ID(ZC_FN_QUERY, node)));
        }
        broadcasts += count_id(n, ZC_ID(ZC_FN_QUERY, ZC_NODE_BROADCAST));
        answer_queries(n, V_FULL);
    }
    TEST_ASSERT_EQUAL_UINT(4, broadcasts);
    TEST_ASSERT_TRUE(battery_ok()); /* the broadcast keeps it fed */
}

static void test_low_battery_flags_but_keeps_running(void)
{
    go_running();
    for (uint32_t t = 0; t < BR_BATTERY_WARN_HOLD_MS + 600U; t += ZB_CYCLE_MS)
    {
        TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(run_cycle(V_WARN)));
    }
    TEST_ASSERT_TRUE(battery_low());
    TEST_ASSERT_TRUE(battery_ok());
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    TEST_ASSERT_EQUAL_HEX16(0, g_b.reasons);
    TEST_ASSERT_EQUAL_UINT16(3458, zb_get_u16(&g_state[ZB_STATE_OFF_CELL]));

    /* The pack bounces back once the load comes off: still LOW (latched). */
    for (uint32_t t = 0; t < 5000U; t += ZB_CYCLE_MS)
    {
        run_cycle(V_FULL);
    }
    TEST_ASSERT_TRUE(battery_low());
    TEST_ASSERT_EQUAL_UINT16(3950, zb_get_u16(&g_state[ZB_STATE_OFF_CELL]));
}

static void test_cutoff_latches_stopped_and_refuses_arm(void)
{
    go_running();
    /* The pack sits at 3.25 V/cell. The first RUNNING cycle asks board 1,
     * which answers before the next one; that next cycle is the first to see
     * a reading, and the hold runs from there. */
    const uint32_t first_seen = g_now + 2U * ZB_CYCLE_MS;
    size_t n = 0;
    for (unsigned c = 0; g_b.state == ZB_STATE_RUNNING; c++)
    {
        TEST_ASSERT_TRUE(c < 2U * BR_BATTERY_CUTOFF_HOLD_MS / ZB_CYCLE_MS);
        n = run_cycle(V_CUTOFF);
    }
    /* Stopped right at the hold time, by the battery, and that cycle carried
     * no COMMANDs: the DISABLE broadcast went out instead. */
    TEST_ASSERT_EQUAL_UINT32(first_seen + BR_BATTERY_CUTOFF_HOLD_MS, g_now);
    TEST_ASSERT_EQUAL_HEX16(ZB_STOP_BATTERY, g_b.reasons);
    TEST_ASSERT_EQUAL_UINT(0, commands(n));
    TEST_ASSERT_EQUAL_HEX16(ZC_ID(ZC_FN_DISABLE, ZC_NODE_BROADCAST), g_tx[0].id);
    TEST_ASSERT_EQUAL_UINT8(ZB_STATE_STOPPED, g_state[ZB_STATE_OFF_STATE]);
    TEST_ASSERT_EQUAL_HEX16(ZB_STOP_BATTERY, zb_get_u16(&g_state[ZB_STATE_OFF_REASONS]));
    TEST_ASSERT_TRUE(battery_low());

    /* ARM refused, even after the pack recovers at rest. */
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BATTERY, send_arm(ZB_ARM_KEY));
    for (uint32_t t = 0; t < 10000U; t += ZB_CYCLE_MS)
    {
        run_cycle(V_FULL);
    }
    TEST_ASSERT_TRUE(battery_ok());
    TEST_ASSERT_EQUAL_UINT16(V_FULL, zb_get_u16(&g_state[ZB_STATE_OFF_PACK]));
    TEST_ASSERT_TRUE(battery_low());
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BATTERY, send_arm(ZB_ARM_KEY));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);
    TEST_ASSERT_TRUE((g_b.reasons & ZB_STOP_BATTERY) != 0U);

    /* Only a reboot clears it. */
    br_init(&g_b, &g_map, false);
    go_running();
}

static void test_one_bad_board_cannot_stop_the_robot(void)
{
    go_running();
    /* Board 4 reads 30 V; the rest read the real 47.4 V. */
    for (uint32_t t = 0; t < 10000U; t += ZB_CYCLE_MS)
    {
        advance(ZB_CYCLE_MS);
        send_targets(0x03FF, &k_hold);
        const size_t n = tick();
        for (size_t i = 0; i < n; i++)
        {
            if (ZC_ID_FN(g_tx[i].id) == ZC_FN_QUERY)
            {
                const uint8_t node = ZC_ID_NODE(g_tx[i].id);
                zb_packet_t reply;
                TEST_ASSERT_TRUE(telemetry_from(node, 8, node == 4U ? 3000U : V_FULL, &reply));
            }
        }
    }
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    TEST_ASSERT_FALSE(battery_low());
    TEST_ASSERT_EQUAL_UINT16(V_FULL, zb_get_u16(&g_state[ZB_STATE_OFF_PACK]));
}

static void test_arm_refused_on_a_flat_pack_before_the_hold(void)
{
    zb_packet_t reply;
    release_estop();
    TEST_ASSERT_TRUE(telemetry_from(1, 8, V_CUTOFF, &reply));
    tick(); /* one estimate, far from the 3 s hold */
    TEST_ASSERT_FALSE(g_b.battery_cutoff);
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_BATTERY, send_arm(ZB_ARM_KEY));
    TEST_ASSERT_EQUAL_INT(ZB_STATE_STOPPED, g_b.state);

    /* Above the cut-off (only below the warning): ARM goes through. */
    TEST_ASSERT_TRUE(telemetry_from(1, 8, V_WARN, &reply));
    advance(ZB_CYCLE_MS);
    tick();
    send_targets(0x03FF, &k_hold);
    TEST_ASSERT_EQUAL_INT(ZB_RESULT_OK, send_arm(ZB_ARM_KEY));
}

static void test_guard_flag_in_state(void)
{
    tick();
    TEST_ASSERT_EQUAL_HEX8(0, g_state[ZB_STATE_OFF_INPUTS] & ZB_IN_GUARD_OFF);
    br_set_battery_guard(&g_b, false);
    advance(ZB_CYCLE_MS);
    tick();
    TEST_ASSERT_EQUAL_HEX8(ZB_IN_GUARD_OFF, g_state[ZB_STATE_OFF_INPUTS] & ZB_IN_GUARD_OFF);
}

static void test_guard_off_reports_but_never_stops(void)
{
    zb_packet_t reply;
    br_set_battery_guard(&g_b, false);
    /* A known pack below the cut-off doesn't block ARM on a bench build. */
    TEST_ASSERT_TRUE(telemetry_from(1, 8, 3600U, &reply));
    tick();
    go_running();
    for (uint32_t t = 0; t < 10000U; t += ZB_CYCLE_MS)
    {
        TEST_ASSERT_EQUAL_UINT(ZB_JOINTS, commands(run_cycle(3600U))); /* 36 V bench supply */
    }
    TEST_ASSERT_EQUAL_INT(ZB_STATE_RUNNING, g_b.state);
    TEST_ASSERT_EQUAL_HEX16(0, g_b.reasons);
    TEST_ASSERT_FALSE(battery_low());
    TEST_ASSERT_TRUE(battery_ok());
    TEST_ASSERT_EQUAL_UINT16(3000, zb_get_u16(&g_state[ZB_STATE_OFF_CELL]));
    TEST_ASSERT_EQUAL_UINT16(3600, zb_get_u16(&g_state[ZB_STATE_OFF_PACK]));
}

/* ---- joint map ------------------------------------------------------------------------- */

static void test_default_map_valid(void)
{
    TEST_ASSERT_TRUE(br_joint_map_valid(&br_default_joint_map));
    br_joint_map_t m = br_default_joint_map;
    m.joint[3].node = m.joint[2].node;
    TEST_ASSERT_FALSE(br_joint_map_valid(&m));
    m = br_default_joint_map;
    m.joint[0].node = ZC_NODE_SETUP;
    TEST_ASSERT_FALSE(br_joint_map_valid(&m));
    m.joint[0].node = 0;
    TEST_ASSERT_FALSE(br_joint_map_valid(&m));
    TEST_ASSERT_EQUAL_INT(-1, br_joint_map_slot(&br_default_joint_map, 14));
    TEST_ASSERT_EQUAL_INT(4, br_joint_map_slot(&br_default_joint_map, 5));
}

static void test_flips_are_exact_and_involutive(void)
{
    const zc_command_t cases[] = {
        {0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {12.5f, 65.0f, 500.0f, 5.0f, 18.0f},
        {-3.3f, 7.1f, 123.0f, 2.2f, -9.9f},
    };
    for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++)
    {
        uint8_t d[8];
        uint8_t orig[8];
        zc_pack_command(&cases[k], d);
        memcpy(orig, d, 8);
        br_flip_command(d);
        zc_command_t got;
        zc_unpack_command(d, &got);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, -zc_uint_to_float((uint16_t)((orig[0] << 8) | orig[1]), ZC_P_MIN, ZC_P_MAX, 16),
                                 got.p_des);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, -cases[k].v_des, got.v_des);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, -cases[k].t_ff, got.t_ff);
        TEST_ASSERT_FLOAT_WITHIN(0.07f, cases[k].kp, got.kp);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, cases[k].kd, got.kd);
        br_flip_command(d);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(orig, d, 8);

        zc_state_reply_t s = {cases[k].p_des, cases[k].v_des, cases[k].t_ff * 2.0f, 3, 50.0f, ZC_STATE_DAMPING, 0x5};
        zc_pack_state(&s, d);
        memcpy(orig, d, 8);
        br_flip_state(d);
        zc_state_reply_t gs;
        zc_unpack_state(d, &gs);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, -s.velocity, gs.velocity);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, -s.current, gs.current);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(&orig[5], &d[5], 3); /* fault, temp, flags|state */
        br_flip_state(d);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(orig, d, 8);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_boot_is_stopped_with_estop_assumed);
    RUN_TEST(test_stopped_broadcasts_disable_and_query_never_command);
    RUN_TEST(test_estop_release_needs_continuous_run);
    RUN_TEST(test_estop_stops_running_at_once);
    RUN_TEST(test_arm_refusals);
    RUN_TEST(test_never_armed_without_targets);
    RUN_TEST(test_running_sends_masked_commands);
    RUN_TEST(test_pi_timeout_latches_stop);
    RUN_TEST(test_watchdog_survives_clock_wrap);
    RUN_TEST(test_targets_stamped_after_tick_clock_are_fresh);
    RUN_TEST(test_stop_packet_and_bus_off);
    RUN_TEST(test_admin_rules);
    RUN_TEST(test_admin_queue_limits_and_order);
    RUN_TEST(test_queued_enable_is_dropped_by_a_stop);
    RUN_TEST(test_admin_zero_angle_flipped_for_inverted_joint);
    RUN_TEST(test_state_replies_fresh_age_and_flip);
    RUN_TEST(test_wrong_dlc_state_ignored);
    RUN_TEST(test_ack_and_info_forwarded);
    RUN_TEST(test_state_payload_fields);
    RUN_TEST(test_imu_sample_in_state);
    RUN_TEST(test_imu_stale_sends_zeros);
    RUN_TEST(test_imu_absent_clears_at_once);
    RUN_TEST(test_imu_freshness_survives_clock_wrap);
    RUN_TEST(test_imu_stamped_after_tick_clock_is_fresh);
    RUN_TEST(test_imu_never_stops_the_bridge);
    RUN_TEST(test_telemetry_from_mapped_boards_feeds_the_guard);
    RUN_TEST(test_state_battery_fields);
    RUN_TEST(test_running_polls_one_board_per_period);
    RUN_TEST(test_never_more_than_br_max_tx);
    RUN_TEST(test_stopped_adds_no_addressed_query);
    RUN_TEST(test_low_battery_flags_but_keeps_running);
    RUN_TEST(test_cutoff_latches_stopped_and_refuses_arm);
    RUN_TEST(test_one_bad_board_cannot_stop_the_robot);
    RUN_TEST(test_arm_refused_on_a_flat_pack_before_the_hold);
    RUN_TEST(test_guard_flag_in_state);
    RUN_TEST(test_guard_off_reports_but_never_stops);
    RUN_TEST(test_pong);
    RUN_TEST(test_led_patterns);
    RUN_TEST(test_default_map_valid);
    RUN_TEST(test_flips_are_exact_and_involutive);
    return UNITY_END();
}
