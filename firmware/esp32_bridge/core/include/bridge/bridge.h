/**
 * @file bridge.h
 * @brief The bridge's logic with no ESP-IDF in it: stop latch, Pi watchdog,
 *        e-stop debounce, the 200 Hz CAN cycle and packet handling.
 *
 * The IDF glue in src/ owns the hardware and the tasks. It calls these
 * functions with one mutex held (they are not reentrant), passes the time in
 * milliseconds, and transmits whatever they hand back. Everything here builds
 * and runs on the host (test/).
 *
 * Safety rules this module enforces (docs/bridge_protocol.md, "Bridge states"):
 *   - Power-up is STOPPED. Only an ARM packet leaves STOPPED, and only with the
 *     e-stop released, CAN on the bus, no battery cut-off and the Pi already
 *     streaming TARGETS.
 *   - Any stop reason latches STOPPED at once.
 *   - STOPPED sends no COMMANDs (so every board also times out by itself),
 *     broadcasts DISABLE immediately and then every BR_STOPPED_PERIOD_MS, and
 *     never transmits a queued ENABLE or CALIBRATE.
 *   - The e-stop input is "stop" until it has read "run" continuously for
 *     BR_ESTOP_RELEASE_MS. A single "stop" sample stops.
 *
 * The IMU is reported, never acted on: a missing or stale IMU clears
 * ZB_IN_IMU_OK and zeroes the IMU fields, and the Pi decides what to do.
 */
#ifndef BRIDGE_BRIDGE_H
#define BRIDGE_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bridge/joint_map.h"
#include "zabka/bridge_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BR_FW_VERSION 0x01U /**< 0.1, major << 4 | minor (PONG byte 1) */

#define BR_ADMIN_QUEUE       8U  /**< ADMIN frames waiting. */
#define BR_ADMIN_PER_CYCLE   2U  /**< ADMIN frames sent per 5 ms cycle. */
#define BR_STOPPED_PERIOD_MS 50U /**< DISABLE + QUERY broadcast period while STOPPED. */
#define BR_ESTOP_RELEASE_MS  20U /**< "run" must hold this long to count as released. */
/** IMU sample age limit for IMU_OK. A sample is normally one cycle (5 ms) old; this rides out 3 missed reads. */
#define BR_IMU_FRESH_MS 20U
/** Most CAN frames one cycle can produce: a COMMAND per joint + ADMIN. */
#define BR_MAX_TX (ZB_JOINTS + BR_ADMIN_PER_CYCLE)

typedef struct
{
    uint16_t id; /**< 11-bit standard identifier */
    uint8_t dlc;
    uint8_t data[8];
} br_can_frame_t;

/** CAN controller health, refreshed by the glue before each tick. */
typedef struct
{
    uint8_t tec;     /**< transmit error counter (saturated to 255) */
    uint8_t rec;     /**< receive error counter */
    uint8_t bus_off; /**< bus-off events since boot (saturates) */
    uint8_t lost;    /**< frames lost since boot (saturates) */
} br_can_stats_t;

typedef struct
{
    const br_joint_map_t *map;

    zb_bridge_state_t state;
    uint16_t reasons; /**< latched ZB_STOP_* */

    /* Inputs */
    bool estop;               /**< debounced: true = stop */
    bool estop_releasing;     /**< raw input reads "run", waiting out BR_ESTOP_RELEASE_MS */
    uint32_t estop_run_since; /**< ms */
    bool bus_off;
    bool battery_low;
    bool battery_cutoff;
    br_can_stats_t can;

    /* Latest IMU sample, body frame. */
    bool imu_seen; /**< false until the first sample, and again once the IMU is lost */
    uint32_t imu_ms;
    float gyro[3];  /**< rad/s */
    float accel[3]; /**< m/s^2 */

    /* Targets from the Pi, already in the boards' frame. */
    bool targets_seen;
    uint32_t targets_ms;
    uint16_t target_mask;
    uint8_t targets[ZB_JOINTS][8];

    /* Latest STATE reply per slot, in the model's frame. */
    uint8_t replies[ZB_JOINTS][8];
    uint16_t received; /**< slots that replied during the current cycle */
    uint16_t fresh;    /**< slots that replied during the last full cycle */
    uint8_t age[ZB_JOINTS];

    /* ADMIN queue (ring). */
    br_can_frame_t admin[BR_ADMIN_QUEUE];
    uint8_t admin_head;
    uint8_t admin_count;

    /* STOPPED broadcasts. */
    bool stopped_tx_due;
    uint32_t stopped_tx_ms;
} bridge_t;

/**
 * Start up STOPPED with reason BOOT (plus CRASH if the last reset was a panic
 * or watchdog). The e-stop reads "stop" until the first samples say otherwise.
 * map must be valid (br_joint_map_valid) and outlive the bridge.
 */
void br_init(bridge_t *b, const br_joint_map_t *map, bool crashed);

/** Feed one raw e-stop sample (true = the input reads "stop"). Call every cycle. */
void br_estop_sample(bridge_t *b, bool raw_stop, uint32_t now_ms);

/** The CAN controller went bus-off (true) or is back on the bus (false). */
void br_set_bus_off(bridge_t *b, bool bus_off);

/** BMS result: low = sit down (flag only), cutoff = latch STOPPED. */
void br_set_battery(bridge_t *b, bool low, bool cutoff);

void br_set_can_stats(bridge_t *b, const br_can_stats_t *s);

/**
 * Store an IMU sample (body frame: gyro rad/s, accel m/s^2) taken at now_ms.
 * STATE carries it, with ZB_IN_IMU_OK set, while it is at most BR_IMU_FRESH_MS
 * old.
 */
void br_set_imu(bridge_t *b, const float gyro[3], const float accel[3], uint32_t now_ms);

/** The IMU is missing or has failed: clear IMU_OK from the next STATE on. */
void br_set_imu_absent(bridge_t *b);

/**
 * Handle one packet from the Pi.
 * @param reply  filled with the packet to send back (type, len, payload; the
 *               glue sets seq) when the function returns true.
 */
bool br_on_packet(bridge_t *b, const zb_packet_t *p, uint32_t now_ms, zb_packet_t *reply);

/**
 * Handle one received CAN frame (standard ID, data frame).
 * STATE replies are stored for the next STATE packet. ACK and INFO frames are
 * forwarded: returns true with a REPLY packet in *reply.
 */
bool br_on_can_rx(bridge_t *b, uint16_t id, uint8_t dlc, const uint8_t *data, zb_packet_t *reply);

/**
 * One 5 ms cycle. Checks the Pi watchdog, closes the last cycle's replies,
 * writes the STATE packet payload (ZB_STATE_LEN bytes) and fills tx with the
 * CAN frames to send now, in order.
 * @return number of frames in tx (at most BR_MAX_TX).
 */
size_t br_tick(bridge_t *b, uint32_t now_ms, br_can_frame_t tx[BR_MAX_TX], uint8_t state_payload[ZB_STATE_LEN]);

/** Status LED level for this moment (true = lit). */
bool br_led(const bridge_t *b, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* BRIDGE_BRIDGE_H */
