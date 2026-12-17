/**
 * @file bridge_protocol.h
 * @brief ŻABKA Pi <-> ESP32-C3 bridge serial protocol: framing, packet types
 *        and payload layouts.
 *
 * Shared, header-only, by the ESP32-C3 bridge firmware and its host tests.
 * The Pi side is software/bridge/zabka_bridge/protocol.py, a straight port of
 * this file. docs/bridge_protocol.md describes the same protocol in prose; if
 * the two disagree, this file wins and the doc gets fixed.
 * Depends only on <stdint.h>, <stdbool.h>, <stddef.h> and <string.h>.
 *
 * Link: the C3's built-in USB-Serial-JTAG (full-speed USB CDC). There is no
 * baud rate; the host's setting is ignored.
 *
 * Framing, both directions:
 *
 *   raw packet  = type (1) | seq (1) | payload (0..ZB_MAX_PAYLOAD) | crc16 (2, LE)
 *   on the wire = 0x00 | COBS(raw packet) | 0x00
 *
 * The CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection,
 * no final XOR) over type, seq and payload. COBS removes every 0x00 from the
 * packet, so 0x00 only ever marks a frame boundary. The leading 0x00 makes any
 * stray bytes before a frame (a ROM boot message, line noise) end up in their
 * own frame, which then fails its CRC and is dropped, instead of corrupting
 * the real one. Receivers ignore empty frames.
 *
 * seq is a per-direction counter that wraps at 255. The receiver uses it only
 * to count drops; nothing is retransmitted.
 *
 * Joints are addressed by SLOT (0..ZB_JOINTS-1, the policy's joint order) in
 * TARGETS and STATE, and by CAN NODE ID in ADMIN and REPLY. The bridge maps
 * slots to nodes and applies each joint's sign (docs/bridge_protocol.md),
 * so everything the Pi sends and receives is in the robot model's frame.
 *
 * CAN payloads cross the link as the raw 8 bytes defined in
 * zabka/can_protocol.h (COMMAND in TARGETS, STATE in the STATE packet, ACK and
 * INFO in REPLY), so the Mini Cheetah packing exists in one place per language.
 */
#ifndef ZABKA_BRIDGE_PROTOCOL_H
#define ZABKA_BRIDGE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* Versions and sizes                                                        */
/* ------------------------------------------------------------------------- */

#define ZB_PROTOCOL_VERSION 1U /**< Bumped on any incompatible change. Sent in PONG. */

#define ZB_JOINTS 10U /**< Joint slots: 5 per leg. */

#define ZB_HEADER_LEN   2U   /**< type + seq */
#define ZB_CRC_LEN      2U
#define ZB_MAX_PAYLOAD  160U /**< Largest payload either side may send. */
#define ZB_MAX_RAW      (ZB_HEADER_LEN + ZB_MAX_PAYLOAD + ZB_CRC_LEN)
/** COBS adds one byte per 254, plus one; the frame adds two 0x00 delimiters. */
#define ZB_MAX_ENCODED  (ZB_MAX_RAW + ZB_MAX_RAW / 254U + 1U)
#define ZB_MAX_FRAME    (ZB_MAX_ENCODED + 2U)

/** Pi watchdog: in RUNNING, a TARGETS packet must arrive at least this often. */
#define ZB_PI_TIMEOUT_MS 50U
/** Bridge cycle: one COMMAND per joint every 5 ms (200 Hz). */
#define ZB_CYCLE_MS 5U

/* ------------------------------------------------------------------------- */
/* Packet types                                                              */
/* ------------------------------------------------------------------------- */

/* Pi -> bridge. */
#define ZB_PKT_PING    0x01U /**< No payload. Answered with PONG. */
#define ZB_PKT_TARGETS 0x02U /**< Joint targets, 50 Hz or faster. Feeds the Pi watchdog. */
#define ZB_PKT_ADMIN   0x03U /**< One CAN frame for a board (ENABLE, ZERO, CONFIG, ...). */
#define ZB_PKT_ARM     0x04U /**< Clear the stop latch: STOPPED -> RUNNING. */
#define ZB_PKT_STOP    0x05U /**< Latch STOPPED (software e-stop). */

/* Bridge -> Pi. */
#define ZB_PKT_STATE      0x81U /**< Every cycle (200 Hz): bridge status + all joints. */
#define ZB_PKT_REPLY      0x82U /**< A board's ACK or INFO frame, forwarded. */
#define ZB_PKT_BRIDGE_ACK 0x83U /**< Result of ADMIN, ARM or STOP. */
#define ZB_PKT_LOG        0x84U /**< UTF-8 text, no terminator. */
#define ZB_PKT_PONG       0x85U /**< Reply to PING: versions and the joint map. */

/* ------------------------------------------------------------------------- */
/* Enumerations                                                              */
/* ------------------------------------------------------------------------- */

/** Bridge state (STATE byte 4). */
typedef enum
{
    ZB_STATE_BOOT = 0,
    ZB_STATE_STOPPED = 1, /**< Latched. DISABLE broadcast at 20 Hz, no COMMANDs sent. */
    ZB_STATE_RUNNING = 2, /**< COMMANDs from TARGETS every cycle. */
} zb_bridge_state_t;

/** Stop reasons (STATE bytes 5..6). Latched until a successful ARM. */
#define ZB_STOP_BOOT        0x0001U /**< Power-up or reset. */
#define ZB_STOP_ESTOP       0x0002U /**< E-stop pressed or its wire broken. */
#define ZB_STOP_PI_TIMEOUT  0x0004U /**< No TARGETS for ZB_PI_TIMEOUT_MS while RUNNING. */
#define ZB_STOP_PI_REQUEST  0x0008U /**< STOP packet. */
#define ZB_STOP_CAN_BUS_OFF 0x0010U /**< The TWAI controller went bus-off. */
#define ZB_STOP_BATTERY     0x0020U /**< Average cell below the cut-off (from motor-board VBUS). */
#define ZB_STOP_CRASH       0x0040U /**< The last reset was a panic or watchdog. */

/** Input flags (STATE byte 7). */
#define ZB_IN_ESTOP       0x01U /**< E-stop input reads "stop" right now. */
#define ZB_IN_BATTERY_LOW 0x02U /**< Average cell below the warning level: sit down. Latched until reboot. */
#define ZB_IN_IMU_OK      0x04U /**< The IMU fields hold a fresh sample. */
#define ZB_IN_BATTERY_OK  0x08U /**< Battery fields are fresh: pack voltage from the motor boards' VBUS. */
#define ZB_IN_GUARD_OFF   0x10U /**< Bench firmware: the battery guard is off. Never walk on the battery with this set. */

/** BRIDGE_ACK byte 2. */
typedef enum
{
    ZB_RESULT_OK = 0,
    ZB_RESULT_BAD_LENGTH = 1, /**< Payload length wrong for the packet type. */
    ZB_RESULT_BAD_ARGS = 2,   /**< Function not allowed, bad node, DLC > 8 or bad key. */
    ZB_RESULT_STOPPED = 3,    /**< Needs RUNNING (ENABLE, CALIBRATE). */
    ZB_RESULT_ESTOP = 4,      /**< ARM refused: the e-stop reads "stop". */
    ZB_RESULT_NO_TARGETS = 5, /**< ARM refused: no TARGETS in the last ZB_PI_TIMEOUT_MS. */
    ZB_RESULT_QUEUE_FULL = 6, /**< Too many ADMIN frames waiting; try again. */
    ZB_RESULT_BUS_OFF = 7,    /**< ARM refused: CAN is bus-off. */
    ZB_RESULT_BATTERY = 8,    /**< ARM refused: average cell below the cut-off (from motor-board VBUS). */
} zb_result_t;

#define ZB_ARM_KEY 0xA5U /**< ARM payload byte 0. */

/* ------------------------------------------------------------------------- */
/* Payload layouts (all multi-byte fields little endian)                     */
/* ------------------------------------------------------------------------- */

/*
 * TARGETS (Pi -> bridge), 82 bytes
 *   [0..1]    slot mask: bit i set = send slot i's COMMAND this cycle.
 *             A cleared bit sends nothing, so that board times out into
 *             DAMPING after 50 ms.
 *   [2..81]   10 x 8-byte COMMAND payloads (can_protocol.h), slot order,
 *             in the robot model's frame. Unmasked slots are ignored.
 */
#define ZB_TARGETS_LEN       (2U + ZB_JOINTS * 8U)
#define ZB_TARGETS_OFF_MASK  0U
#define ZB_TARGETS_OFF_SLOTS 2U

/*
 * ADMIN (Pi -> bridge), 11 bytes
 *   [0]       CAN function (ZC_FN_DISABLE/ENABLE/ZERO/CLEAR/CALIBRATE/CONFIG/QUERY)
 *   [1]       CAN node, 0..15 (0 = broadcast where can_protocol.h allows it)
 *   [2]       DLC, 0..8
 *   [3..10]   CAN data (bytes past DLC are ignored)
 * ENABLE and CALIBRATE need RUNNING, because they make a motor move.
 * A ZERO with DLC 4 carries the joint angle in the model frame; the bridge
 * negates it for an inverted joint.
 */
#define ZB_ADMIN_LEN 11U

/*
 * ARM (Pi -> bridge), 1 byte: [0] = ZB_ARM_KEY.
 * Accepted only if the e-stop reads "run", CAN is not bus-off, no battery
 * cut-off is active, and a TARGETS packet arrived in the last ZB_PI_TIMEOUT_MS
 * (so the Pi is already streaming and the watchdog can't trip straight away).
 * Clears every stop reason.
 *
 * STOP (Pi -> bridge), 0 bytes. PING, 0 bytes.
 */
#define ZB_ARM_LEN  1U
#define ZB_STOP_LEN 0U
#define ZB_PING_LEN 0U

/*
 * STATE (bridge -> Pi), 132 bytes, every cycle
 *   [0..3]     bridge uptime, ms (u32)
 *   [4]        bridge state (zb_bridge_state_t)
 *   [5..6]     latched stop reasons (ZB_STOP_*)
 *   [7]        inputs (ZB_IN_*)
 *   [8]        CAN transmit error counter
 *   [9]        CAN receive error counter
 *   [10]       CAN bus-off count since boot (saturates)
 *   [11]       CAN frames lost since boot: RX queue overruns + TX queue full (saturates)
 *   [12..13]   fresh mask: bit i = slot i replied during the last cycle
 *   [14..23]   age per slot: cycles since slot i's last STATE reply (255 = never/old)
 *   [24..103]  10 x 8-byte STATE payloads (can_protocol.h), the latest from
 *              each slot, in the robot model's frame. All zero until the
 *              first reply.
 *   [104..115] gyro x, y, z, rad/s (float32)
 *   [116..127] accel x, y, z, m/s^2 (float32)
 *   [128..129] average cell, mV (pack / cell count; 0 = unknown). Nothing
 *              on the robot sees single cells while it walks.
 *   [130..131] pack voltage, 10 mV: the median of the motor boards' VBUS
 *              readings (0 = unknown)
 */
#define ZB_STATE_LEN          132U
#define ZB_STATE_OFF_TIME     0U
#define ZB_STATE_OFF_STATE    4U
#define ZB_STATE_OFF_REASONS  5U
#define ZB_STATE_OFF_INPUTS   7U
#define ZB_STATE_OFF_TEC      8U
#define ZB_STATE_OFF_REC      9U
#define ZB_STATE_OFF_BUS_OFF  10U
#define ZB_STATE_OFF_LOST     11U
#define ZB_STATE_OFF_FRESH    12U
#define ZB_STATE_OFF_AGE      14U
#define ZB_STATE_OFF_JOINTS   24U
#define ZB_STATE_OFF_GYRO     104U
#define ZB_STATE_OFF_ACCEL    116U
#define ZB_STATE_OFF_CELL     128U
#define ZB_STATE_OFF_PACK     130U

/*
 * REPLY (bridge -> Pi), 11 bytes
 *   [0..1]    CAN ID (u16)
 *   [2]       DLC
 *   [3..10]   CAN data, zero-padded past DLC
 */
#define ZB_REPLY_LEN 11U

/*
 * BRIDGE_ACK (bridge -> Pi), 4 bytes
 *   [0]       packet type being answered (ZB_PKT_ADMIN/ARM/STOP)
 *   [1]       that packet's seq
 *   [2]       zb_result_t
 *   [3]       bridge state afterwards
 */
#define ZB_BRIDGE_ACK_LEN 4U

/*
 * PONG (bridge -> Pi), 16 bytes
 *   [0]       ZB_PROTOCOL_VERSION
 *   [1]       firmware version, major << 4 | minor
 *   [2]       ZB_JOINTS
 *   [3..12]   CAN node ID of each slot
 *   [13..14]  inverted mask: bit i set = slot i's sign is flipped
 *   [15]      0
 */
#define ZB_PONG_LEN 16U

#define ZB_LOG_MAX ZB_MAX_PAYLOAD

/* ------------------------------------------------------------------------- */
/* Little-endian helpers                                                     */
/* ------------------------------------------------------------------------- */

static inline void zb_put_u16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)v;
    dst[1] = (uint8_t)(v >> 8);
}

static inline uint16_t zb_get_u16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static inline void zb_put_u32(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)v;
    dst[1] = (uint8_t)(v >> 8);
    dst[2] = (uint8_t)(v >> 16);
    dst[3] = (uint8_t)(v >> 24);
}

static inline uint32_t zb_get_u32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

static inline void zb_put_f32(uint8_t *dst, float v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    zb_put_u32(dst, u);
}

static inline float zb_get_f32(const uint8_t *src)
{
    const uint32_t u = zb_get_u32(src);
    float v;
    memcpy(&v, &u, sizeof v);
    return v;
}

/* ------------------------------------------------------------------------- */
/* CRC-16/CCITT-FALSE                                                        */
/* ------------------------------------------------------------------------- */

/** Check value: zb_crc16("123456789", 9) == 0x29B1. */
static inline uint16_t zb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned b = 0; b < 8U; b++)
        {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ------------------------------------------------------------------------- */
/* COBS                                                                      */
/* ------------------------------------------------------------------------- */

/**
 * COBS-encode len bytes of src into dst (no delimiters added).
 * dst must hold len + len / 254 + 1 bytes. src and dst must not overlap.
 * @return encoded length.
 */
static inline size_t zb_cobs_encode(const uint8_t *src, size_t len, uint8_t *dst)
{
    size_t code_at = 0;
    size_t out = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++)
    {
        if (src[i] == 0U)
        {
            dst[code_at] = code;
            code_at = out++;
            code = 1;
        }
        else
        {
            dst[out++] = src[i];
            code++;
            if (code == 0xFFU)
            {
                dst[code_at] = code;
                code_at = out++;
                code = 1;
            }
        }
    }
    dst[code_at] = code;
    return out;
}

/**
 * Decode one COBS block (the bytes between two 0x00 delimiters).
 * @return decoded length, or 0 if the input is malformed (contains 0x00, a
 *         code runs past the end) or the result would not fit in cap bytes.
 *         An empty input also returns 0.
 */
static inline size_t zb_cobs_decode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap)
{
    size_t in = 0;
    size_t out = 0;
    while (in < len)
    {
        const uint8_t code = src[in++];
        if (code == 0U)
        {
            return 0;
        }
        for (uint8_t k = 1; k < code; k++)
        {
            if (in >= len || src[in] == 0U || out >= cap)
            {
                return 0;
            }
            dst[out++] = src[in++];
        }
        /* A code below 0xFF implies a zero, except after the last block. */
        if (code != 0xFFU && in < len)
        {
            if (out >= cap)
            {
                return 0;
            }
            dst[out++] = 0U;
        }
    }
    return out;
}

/* ------------------------------------------------------------------------- */
/* Whole frames                                                              */
/* ------------------------------------------------------------------------- */

typedef struct
{
    uint8_t type;
    uint8_t seq;
    uint8_t len; /**< payload length */
    uint8_t payload[ZB_MAX_PAYLOAD];
} zb_packet_t;

/**
 * Build a wire frame: 0x00, COBS(type, seq, payload, crc), 0x00.
 * out must hold ZB_MAX_FRAME bytes.
 * @return frame length, or 0 if len > ZB_MAX_PAYLOAD.
 */
static inline size_t zb_frame_encode(uint8_t type, uint8_t seq, const uint8_t *payload, size_t len, uint8_t *out)
{
    uint8_t raw[ZB_MAX_RAW];
    if (len > ZB_MAX_PAYLOAD)
    {
        return 0;
    }
    raw[0] = type;
    raw[1] = seq;
    if (len > 0U)
    {
        memcpy(&raw[ZB_HEADER_LEN], payload, len);
    }
    const uint16_t crc = zb_crc16(raw, ZB_HEADER_LEN + len);
    zb_put_u16(&raw[ZB_HEADER_LEN + len], crc);
    out[0] = 0U;
    const size_t n = zb_cobs_encode(raw, ZB_HEADER_LEN + len + ZB_CRC_LEN, &out[1]);
    out[1 + n] = 0U;
    return n + 2U;
}

/**
 * Decode one block (without its delimiters) into a packet.
 * @return true if the COBS, length and CRC are all valid.
 */
static inline bool zb_frame_decode(const uint8_t *block, size_t len, zb_packet_t *p)
{
    uint8_t raw[ZB_MAX_RAW];
    const size_t n = zb_cobs_decode(block, len, raw, sizeof raw);
    if (n < ZB_HEADER_LEN + ZB_CRC_LEN)
    {
        return false;
    }
    const size_t plen = n - ZB_HEADER_LEN - ZB_CRC_LEN;
    if (zb_crc16(raw, n - ZB_CRC_LEN) != zb_get_u16(&raw[n - ZB_CRC_LEN]))
    {
        return false;
    }
    p->type = raw[0];
    p->seq = raw[1];
    p->len = (uint8_t)plen;
    if (plen > 0U)
    {
        memcpy(p->payload, &raw[ZB_HEADER_LEN], plen);
    }
    return true;
}

/**
 * Streaming receiver: feed bytes as they arrive; it collects one block at a
 * time and decodes it on each 0x00. Oversized blocks are discarded up to the
 * next 0x00.
 */
typedef struct
{
    uint8_t buf[ZB_MAX_ENCODED];
    size_t len;
    bool overflow;
    uint32_t bad_frames; /**< COBS or CRC failures and oversized blocks. */
} zb_rx_t;

static inline void zb_rx_init(zb_rx_t *rx)
{
    memset(rx, 0, sizeof *rx);
}

/**
 * Feed one byte.
 * @return true when a valid packet has just been completed into *p.
 */
static inline bool zb_rx_feed(zb_rx_t *rx, uint8_t byte, zb_packet_t *p)
{
    if (byte != 0U)
    {
        if (rx->len < sizeof rx->buf)
        {
            rx->buf[rx->len++] = byte;
        }
        else
        {
            rx->overflow = true;
        }
        return false;
    }
    /* Delimiter: an empty block is just the gap between two frames. */
    bool ok = false;
    if (rx->overflow)
    {
        rx->bad_frames++;
    }
    else if (rx->len > 0U)
    {
        ok = zb_frame_decode(rx->buf, rx->len, p);
        if (!ok)
        {
            rx->bad_frames++;
        }
    }
    rx->len = 0;
    rx->overflow = false;
    return ok;
}

#ifdef __cplusplus
}
#endif

#endif /* ZABKA_BRIDGE_PROTOCOL_H */
