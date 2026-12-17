/**
 * @file bridge.c
 * @brief Bridge logic: see bridge.h and docs/bridge_protocol.md.
 */
#include "bridge/bridge.h"

#include <string.h>

#include "zabka/can_protocol.h"

#define SLOT_BITS ((uint16_t)((1U << ZB_JOINTS) - 1U))

/* STOPPED sends DISABLE + QUERY + ADMIN; RUNNING sends the COMMANDs + one
 * battery QUERY + ADMIN. Both must fit the caller's tx array. */
_Static_assert(BR_MAX_TX >= 2U + BR_ADMIN_PER_CYCLE, "tx array too small for STOPPED");
_Static_assert(BR_MAX_TX >= ZB_JOINTS + 1U + BR_ADMIN_PER_CYCLE, "tx array too small for RUNNING");
/* Each board is asked every ZB_JOINTS x BR_BATTERY_QUERY_PERIOD_MS while
 * RUNNING; its reading must outlive at least two of those rounds. */
_Static_assert(BR_BATTERY_SAMPLE_MAX_AGE_MS >= 2U * ZB_JOINTS * BR_BATTERY_QUERY_PERIOD_MS,
               "battery readings would age out between polls");

/* ---- Stop latch ------------------------------------------------------------------------ */

static void stop(bridge_t *b, uint16_t reason)
{
    b->reasons = (uint16_t)(b->reasons | reason);
    if (b->state != ZB_STATE_STOPPED)
    {
        b->state = ZB_STATE_STOPPED;
        b->stopped_tx_due = true; /* DISABLE goes out on the very next tick */
    }
}

void br_init(bridge_t *b, const br_joint_map_t *map, bool crashed)
{
    memset(b, 0, sizeof *b);
    b->map = map;
    b->state = ZB_STATE_BOOT;
    b->estop = true; /* until the input has read "run" for BR_ESTOP_RELEASE_MS */
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        b->age[i] = 255U;
    }
    br_battery_config_t cfg;
    br_battery_default_config(&cfg);
    br_battery_init(&b->battery, &cfg);
    stop(b, (uint16_t)(ZB_STOP_BOOT | (crashed ? ZB_STOP_CRASH : 0U)));
}

void br_set_battery_guard(bridge_t *b, bool enabled)
{
    br_battery_set_enabled(&b->battery, enabled);
}

/* ---- Inputs ---------------------------------------------------------------------------- */

void br_estop_sample(bridge_t *b, bool raw_stop, uint32_t now_ms)
{
    if (raw_stop)
    {
        b->estop_releasing = false;
        b->estop = true;
        stop(b, ZB_STOP_ESTOP);
        return;
    }
    if (!b->estop)
    {
        return;
    }
    if (!b->estop_releasing)
    {
        b->estop_releasing = true;
        b->estop_run_since = now_ms;
    }
    else if ((uint32_t)(now_ms - b->estop_run_since) >= BR_ESTOP_RELEASE_MS)
    {
        b->estop = false;
        b->estop_releasing = false;
    }
}

void br_set_bus_off(bridge_t *b, bool bus_off)
{
    b->bus_off = bus_off;
    if (bus_off)
    {
        stop(b, ZB_STOP_CAN_BUS_OFF);
    }
}

void br_set_battery(bridge_t *b, bool low, bool cutoff)
{
    b->battery_low = low || cutoff;
    b->battery_cutoff = cutoff;
    if (cutoff)
    {
        stop(b, ZB_STOP_BATTERY);
    }
}

void br_set_can_stats(bridge_t *b, const br_can_stats_t *s)
{
    b->can = *s;
}

void br_set_imu(bridge_t *b, const float gyro[3], const float accel[3], uint32_t now_ms)
{
    memcpy(b->gyro, gyro, sizeof b->gyro);
    memcpy(b->accel, accel, sizeof b->accel);
    b->imu_ms = now_ms;
    b->imu_seen = true;
}

void br_set_imu_absent(bridge_t *b)
{
    b->imu_seen = false;
    memset(b->gyro, 0, sizeof b->gyro);
    memset(b->accel, 0, sizeof b->accel);
}

/*
 * Signed difference, as in targets_fresh(): a sample stamped a moment after
 * the cycle task read its clock is fresh, and the 49.7-day wrap is handled.
 * A sample over 24.8 days old would look fresh again, but the IMU task clears
 * imu_seen long before that when the chip stops answering.
 */
static bool imu_fresh(const bridge_t *b, uint32_t now_ms)
{
    return b->imu_seen && (int32_t)(now_ms - b->imu_ms) <= (int32_t)BR_IMU_FRESH_MS;
}

/* ---- Pi packets ------------------------------------------------------------------------ */

static void make_ack(const bridge_t *b, const zb_packet_t *p, zb_result_t r, zb_packet_t *reply)
{
    reply->type = ZB_PKT_BRIDGE_ACK;
    reply->len = ZB_BRIDGE_ACK_LEN;
    reply->payload[0] = p->type;
    reply->payload[1] = p->seq;
    reply->payload[2] = (uint8_t)r;
    reply->payload[3] = (uint8_t)b->state;
}

static void make_pong(const bridge_t *b, zb_packet_t *reply)
{
    reply->type = ZB_PKT_PONG;
    reply->len = ZB_PONG_LEN;
    memset(reply->payload, 0, ZB_PONG_LEN);
    reply->payload[0] = ZB_PROTOCOL_VERSION;
    reply->payload[1] = BR_FW_VERSION;
    reply->payload[2] = ZB_JOINTS;
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        reply->payload[3U + i] = b->map->joint[i].node;
    }
    zb_put_u16(&reply->payload[13], br_joint_map_inverted_mask(b->map));
}

static void on_targets(bridge_t *b, const zb_packet_t *p, uint32_t now_ms)
{
    if (p->len != ZB_TARGETS_LEN)
    {
        return; /* malformed: dropped, and it does NOT feed the watchdog */
    }
    b->target_mask = (uint16_t)(zb_get_u16(&p->payload[ZB_TARGETS_OFF_MASK]) & SLOT_BITS);
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        memcpy(b->targets[i], &p->payload[ZB_TARGETS_OFF_SLOTS + 8U * i], 8);
        if (b->map->joint[i].inverted)
        {
            br_flip_command(b->targets[i]);
        }
    }
    b->targets_seen = true;
    b->targets_ms = now_ms;
}

/*
 * Signed difference: the Pi task may stamp a TARGETS a moment after the cycle
 * task read its clock, which makes now - targets_ms slightly negative. That
 * counts as fresh, not as 49 days old. (Wraps every 49.7 days, which the
 * signed difference also handles.)
 */
static bool targets_fresh(const bridge_t *b, uint32_t now_ms)
{
    return b->targets_seen && (int32_t)(now_ms - b->targets_ms) <= (int32_t)ZB_PI_TIMEOUT_MS;
}

/** Functions the Pi may send through ADMIN. COMMAND comes only from TARGETS. */
static bool admin_fn_allowed(uint8_t fn)
{
    return fn == ZC_FN_DISABLE || fn == ZC_FN_ENABLE || fn == ZC_FN_ZERO || fn == ZC_FN_CLEAR ||
           fn == ZC_FN_CALIBRATE || fn == ZC_FN_CONFIG || fn == ZC_FN_QUERY;
}

/** ENABLE and CALIBRATE make a motor move, so they never go out while STOPPED. */
static bool admin_fn_moves(uint8_t fn)
{
    return fn == ZC_FN_ENABLE || fn == ZC_FN_CALIBRATE;
}

static zb_result_t on_admin(bridge_t *b, const zb_packet_t *p)
{
    if (p->len != ZB_ADMIN_LEN)
    {
        return ZB_RESULT_BAD_LENGTH;
    }
    const uint8_t fn = p->payload[0];
    const uint8_t node = p->payload[1];
    const uint8_t dlc = p->payload[2];
    if (!admin_fn_allowed(fn) || node > ZC_NODE_MASK || dlc > 8U)
    {
        return ZB_RESULT_BAD_ARGS;
    }
    if (node == ZC_NODE_BROADCAST && !(fn == ZC_FN_DISABLE || fn == ZC_FN_CLEAR || fn == ZC_FN_QUERY))
    {
        return ZB_RESULT_BAD_ARGS; /* the boards would ignore it (can_protocol.h) */
    }
    if (admin_fn_moves(fn) && b->state != ZB_STATE_RUNNING)
    {
        return ZB_RESULT_STOPPED;
    }
    if (b->admin_count >= BR_ADMIN_QUEUE)
    {
        return ZB_RESULT_QUEUE_FULL;
    }
    br_can_frame_t *f = &b->admin[(b->admin_head + b->admin_count) % BR_ADMIN_QUEUE];
    f->id = ZC_ID(fn, node);
    f->dlc = dlc;
    memset(f->data, 0, sizeof f->data);
    memcpy(f->data, &p->payload[3], dlc);
    /* A ZERO angle is in the model's frame: negate it for an inverted joint. */
    if (fn == ZC_FN_ZERO && dlc == 4U)
    {
        const int slot = br_joint_map_slot(b->map, node);
        if (slot >= 0 && b->map->joint[slot].inverted)
        {
            zc_put_f32(f->data, -zc_get_f32(f->data));
        }
    }
    b->admin_count++;
    return ZB_RESULT_OK;
}

static zb_result_t on_arm(bridge_t *b, const zb_packet_t *p, uint32_t now_ms)
{
    if (p->len != ZB_ARM_LEN)
    {
        return ZB_RESULT_BAD_LENGTH;
    }
    if (p->payload[0] != ZB_ARM_KEY)
    {
        return ZB_RESULT_BAD_ARGS;
    }
    if (b->estop)
    {
        return ZB_RESULT_ESTOP;
    }
    if (b->bus_off)
    {
        return ZB_RESULT_BUS_OFF;
    }
    /* Latched cut-off, or a pack already below it whose hold hasn't run out
     * yet (say, just after a reboot on a flat battery). */
    if (b->battery_cutoff || br_battery_below_cutoff_now(&b->battery))
    {
        return ZB_RESULT_BATTERY;
    }
    if (!targets_fresh(b, now_ms))
    {
        return ZB_RESULT_NO_TARGETS;
    }
    b->state = ZB_STATE_RUNNING;
    b->reasons = 0;
    return ZB_RESULT_OK;
}

bool br_on_packet(bridge_t *b, const zb_packet_t *p, uint32_t now_ms, zb_packet_t *reply)
{
    switch (p->type)
    {
    case ZB_PKT_PING:
        make_pong(b, reply);
        return true;
    case ZB_PKT_TARGETS:
        on_targets(b, p, now_ms);
        return false;
    case ZB_PKT_ADMIN:
        make_ack(b, p, on_admin(b, p), reply);
        return true;
    case ZB_PKT_ARM: {
        const zb_result_t r = on_arm(b, p, now_ms);
        make_ack(b, p, r, reply);
        return true;
    }
    case ZB_PKT_STOP:
        stop(b, ZB_STOP_PI_REQUEST);
        make_ack(b, p, ZB_RESULT_OK, reply);
        return true;
    default:
        return false; /* unknown types are ignored, for forward compatibility */
    }
}

/* ---- CAN receive ----------------------------------------------------------------------- */

bool br_on_can_rx(bridge_t *b, uint16_t id, uint8_t dlc, const uint8_t *data, uint32_t now_ms, zb_packet_t *reply)
{
    const uint8_t fn = ZC_ID_FN(id);
    if (dlc > 8U || id > 0x7FFU)
    {
        return false;
    }
    if (fn == ZC_FN_STATE)
    {
        const int slot = br_joint_map_slot(b->map, ZC_ID_NODE(id));
        if (slot < 0 || dlc != ZC_STATE_DLC)
        {
            return false;
        }
        memcpy(b->replies[slot], data, 8);
        if (b->map->joint[slot].inverted)
        {
            br_flip_state(b->replies[slot]);
        }
        b->received = (uint16_t)(b->received | (1U << (unsigned)slot));
        return false;
    }
    if (fn == ZC_FN_INFO && dlc == ZC_INFO_DLC && data[0] == ZC_PAGE_TELEMETRY)
    {
        /* Only boards in the map: a stray board (node 15, a spare on the
         * bench) isn't on this pack's rail as far as the bridge knows. */
        const int slot = br_joint_map_slot(b->map, ZC_ID_NODE(id));
        if (slot >= 0)
        {
            zc_info_telemetry_t t;
            zc_unpack_info_telemetry(data, &t);
            br_battery_sample(&b->battery, (unsigned)slot, t.vbus_x100, now_ms);
        }
    }
    if (fn == ZC_FN_ACK || fn == ZC_FN_INFO)
    {
        reply->type = ZB_PKT_REPLY;
        reply->len = ZB_REPLY_LEN;
        memset(reply->payload, 0, ZB_REPLY_LEN);
        zb_put_u16(&reply->payload[0], id);
        reply->payload[2] = dlc;
        memcpy(&reply->payload[3], data, dlc);
        return true;
    }
    return false; /* commands from another master, or unknown */
}

/* ---- Cycle ----------------------------------------------------------------------------- */

static void close_cycle(bridge_t *b)
{
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        if ((b->received & (1U << i)) != 0U)
        {
            b->age[i] = 0;
        }
        else if (b->age[i] < 255U)
        {
            b->age[i]++;
        }
    }
    b->fresh = b->received;
    b->received = 0;
}

static void build_state(const bridge_t *b, uint32_t now_ms, uint8_t *s)
{
    const bool imu_ok = imu_fresh(b, now_ms);
    memset(s, 0, ZB_STATE_LEN);
    zb_put_u32(&s[ZB_STATE_OFF_TIME], now_ms);
    s[ZB_STATE_OFF_STATE] = (uint8_t)b->state;
    zb_put_u16(&s[ZB_STATE_OFF_REASONS], b->reasons);
    s[ZB_STATE_OFF_INPUTS] = (uint8_t)((b->estop ? ZB_IN_ESTOP : 0U) | (b->battery_low ? ZB_IN_BATTERY_LOW : 0U) |
                                       (imu_ok ? ZB_IN_IMU_OK : 0U) |
                                       (b->battery.known ? ZB_IN_BATTERY_OK : 0U) |
                                       (b->battery.cfg.enabled ? 0U : ZB_IN_GUARD_OFF));
    s[ZB_STATE_OFF_TEC] = b->can.tec;
    s[ZB_STATE_OFF_REC] = b->can.rec;
    s[ZB_STATE_OFF_BUS_OFF] = b->can.bus_off;
    s[ZB_STATE_OFF_LOST] = b->can.lost;
    zb_put_u16(&s[ZB_STATE_OFF_FRESH], b->fresh);
    memcpy(&s[ZB_STATE_OFF_AGE], b->age, ZB_JOINTS);
    memcpy(&s[ZB_STATE_OFF_JOINTS], b->replies, sizeof b->replies);
    /* A stale IMU sample goes out as zeros, not its last values, so nothing on
     * the Pi can mistake it for live data even if it ignores IMU_OK. */
    if (imu_ok)
    {
        for (unsigned i = 0; i < 3U; i++)
        {
            zb_put_f32(&s[ZB_STATE_OFF_GYRO + 4U * i], b->gyro[i]);
            zb_put_f32(&s[ZB_STATE_OFF_ACCEL + 4U * i], b->accel[i]);
        }
    }
    /* Both read 0 while the estimate is unknown (battery.h). */
    zb_put_u16(&s[ZB_STATE_OFF_CELL], b->battery.cell_mv);
    zb_put_u16(&s[ZB_STATE_OFF_PACK], b->battery.pack_x100);
}

static void put_frame(br_can_frame_t *f, uint16_t id, uint8_t dlc, const uint8_t *data)
{
    f->id = id;
    f->dlc = dlc;
    memset(f->data, 0, sizeof f->data);
    if (dlc > 0U)
    {
        memcpy(f->data, data, dlc);
    }
}

size_t br_tick(bridge_t *b, uint32_t now_ms, br_can_frame_t tx[BR_MAX_TX], uint8_t state_payload[ZB_STATE_LEN])
{
    size_t n = 0;

    /* 1. Pi watchdog. */
    if (b->state == ZB_STATE_RUNNING && !targets_fresh(b, now_ms))
    {
        stop(b, ZB_STOP_PI_TIMEOUT);
    }

    /* 1b. Battery guard. Its flags latch inside battery.c; applying them here,
     *     before this cycle's frames, means a cut-off sends no COMMANDs. */
    br_battery_update(&b->battery, now_ms);
    br_set_battery(b, b->battery.low, b->battery.cutoff);

    /* 2. Close the cycle that just ended and report it. */
    close_cycle(b);
    build_state(b, now_ms, state_payload);

    /* 3. This cycle's frames. */
    if (b->state == ZB_STATE_RUNNING)
    {
        for (unsigned i = 0; i < ZB_JOINTS; i++)
        {
            if ((b->target_mask & (1U << i)) != 0U)
            {
                put_frame(&tx[n++], ZC_ID(ZC_FN_COMMAND, b->map->joint[i].node), ZC_COMMAND_DLC, b->targets[i]);
            }
        }
        /* The battery guard's VBUS, one board per BR_BATTERY_QUERY_PERIOD_MS.
         * After the COMMANDs, which matter more this cycle. */
        if ((uint32_t)(now_ms - b->battery_query_ms) >= BR_BATTERY_QUERY_PERIOD_MS)
        {
            const uint8_t page = ZC_PAGE_TELEMETRY;
            const uint8_t node = b->map->joint[b->battery_query_slot].node;
            put_frame(&tx[n++], ZC_ID(ZC_FN_QUERY, node), 1, &page);
            b->battery_query_slot = (uint8_t)((b->battery_query_slot + 1U) % ZB_JOINTS);
            b->battery_query_ms = now_ms;
        }
    }
    else if (b->stopped_tx_due || (uint32_t)(now_ms - b->stopped_tx_ms) >= BR_STOPPED_PERIOD_MS)
    {
        const uint8_t page = ZC_PAGE_TELEMETRY;
        put_frame(&tx[n++], ZC_ID(ZC_FN_DISABLE, ZC_NODE_BROADCAST), 0, NULL);
        put_frame(&tx[n++], ZC_ID(ZC_FN_QUERY, ZC_NODE_BROADCAST), 1, &page);
        b->stopped_tx_due = false;
        b->stopped_tx_ms = now_ms;
    }

    /* 4. Queued ADMIN frames, a few per cycle. While STOPPED, ENABLE and
     *    CALIBRATE are thrown away, so a frame queued just before a stop can
     *    never re-arm a board. */
    unsigned sent = 0;
    while (b->admin_count > 0U && sent < BR_ADMIN_PER_CYCLE)
    {
        const br_can_frame_t *f = &b->admin[b->admin_head];
        b->admin_head = (uint8_t)((b->admin_head + 1U) % BR_ADMIN_QUEUE);
        b->admin_count--;
        if (b->state != ZB_STATE_RUNNING && admin_fn_moves(ZC_ID_FN(f->id)))
        {
            continue;
        }
        tx[n++] = *f;
        sent++;
    }
    return n;
}

/* ---- LED ------------------------------------------------------------------------------- */

bool br_led(const bridge_t *b, uint32_t now_ms)
{
    if (b->state == ZB_STATE_RUNNING)
    {
        return true; /* solid */
    }
    if (b->estop)
    {
        return (now_ms % 250U) < 125U; /* 4 Hz: e-stop holding it down */
    }
    return (now_ms % 1000U) < 100U; /* short flash each second: stopped, ready to ARM */
}
