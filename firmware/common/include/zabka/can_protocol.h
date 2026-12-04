/**
 * @file can_protocol.h
 * @brief ŻABKA motor CAN protocol: IDs, frame layouts and the pack/unpack codec.
 *
 * Shared, header-only, by every node on the bus: the motor controller boards
 * (STM32G431 inside the STSPIN32G4) and the ESP32-C3 CAN bridge. It depends on
 * nothing but <stdint.h>, <stdbool.h> and <string.h>, so it compiles with any
 * C99 compiler. docs/can_protocol.md describes the same protocol in prose and
 * must be kept in sync with this file.
 *
 * Bus: classic CAN 2.0A, 11-bit identifiers, 1 Mbit/s, 8-byte frames.
 *
 * Identifier = (function << 4) | node.
 *   node 0       broadcast (only where a function says so)
 *   node 1..14   a configured board
 *   node 15      an unconfigured board (fixed setup ID)
 * Lower identifiers win arbitration, so DISABLE (0x01x) beats everything and
 * every board->bridge reply (0x10x and up) loses to every command.
 *
 * Units on the bus are JOINT side (gearbox output shaft): position in rad,
 * velocity in rad/s, torque in N*m. Each board converts with the gear ratio
 * stored in its flash config. The reply's current field is the motor q-axis
 * current in A (amplitude-invariant, i.e. peak phase current).
 *
 * Packing follows the MIT Mini Cheetah actuator format (Ben Katz,
 * motorcontrol): 16-bit position, 12-bit velocity, 12-bit Kp, 12-bit Kd and
 * 12-bit torque, each a linear map of [min, max] onto [0, 2^bits - 1].
 * The ranges below are Mini Cheetah's. They fit a 20:1 joint: the fastest
 * variant (240KV at 50 V) tops out near 63 rad/s at the output, and the
 * current clamp gives about 18-20 N*m.
 */
#ifndef ZABKA_CAN_PROTOCOL_H
#define ZABKA_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* Identifiers                                                               */
/* ------------------------------------------------------------------------- */

#define ZC_BITRATE_BPS 1000000UL

#define ZC_NODE_BITS      4U
#define ZC_NODE_MASK      0x0FU
#define ZC_NODE_BROADCAST 0U  /**< Accepted only by DISABLE, CLEAR and QUERY. */
#define ZC_NODE_MIN       1U  /**< First node ID a board can be given. */
#define ZC_NODE_MAX       14U /**< Last node ID a board can be given. */
#define ZC_NODE_SETUP     15U /**< Fixed ID of an unconfigured board. */

/* Bridge -> board. */
#define ZC_FN_DISABLE   0x01U /**< -> DAMPING. Node 0 = every board (e-stop). Any DLC. */
#define ZC_FN_ENABLE    0x02U /**< IDLE/DAMPING -> ARMED. Any DLC. */
#define ZC_FN_ZERO      0x03U /**< Set joint position. DLC 0: here = 0 rad. DLC 4: float32 rad. */
#define ZC_FN_CLEAR     0x04U /**< Clear fault by rebooting. Not while ARMED. Node 0 allowed. */
#define ZC_FN_COMMAND   0x05U /**< MIT impedance command, DLC 8. Feeds the 50 ms timeout. */
#define ZC_FN_CALIBRATE 0x06U /**< Start motor calibration. DLC 1, data[0] = ZC_CALIBRATE_KEY. */
#define ZC_FN_CONFIG    0x07U /**< Set node ID / variant / gear / NTC flag. DLC 8. IDLE only. */
#define ZC_FN_QUERY     0x08U /**< Read an INFO page. DLC 1, data[0] = page. Node 0 allowed. */

/* Board -> bridge. */
#define ZC_FN_STATE 0x10U /**< Reply to COMMAND: position, velocity, current, fault, temp. */
#define ZC_FN_INFO  0x11U /**< Reply to QUERY, and unsolicited after CONFIG/calibration. */
#define ZC_FN_ACK   0x12U /**< Reply to DISABLE/ENABLE/ZERO/CLEAR/CALIBRATE/CONFIG. */

#define ZC_ID(fn, node) ((uint16_t)((((uint16_t)(fn)) << ZC_NODE_BITS) | ((uint16_t)(node) & ZC_NODE_MASK)))
#define ZC_ID_FN(id)    ((uint8_t)(((uint16_t)(id)) >> ZC_NODE_BITS))
#define ZC_ID_NODE(id)  ((uint8_t)(((uint16_t)(id)) & ZC_NODE_MASK))

/* ------------------------------------------------------------------------- */
/* Packing ranges (Mini Cheetah)                                             */
/* ------------------------------------------------------------------------- */

#define ZC_P_MIN  (-12.5f) /**< rad, joint side */
#define ZC_P_MAX  (12.5f)
#define ZC_V_MIN  (-65.0f) /**< rad/s, joint side */
#define ZC_V_MAX  (65.0f)
#define ZC_KP_MIN (0.0f)   /**< N*m/rad */
#define ZC_KP_MAX (500.0f)
#define ZC_KD_MIN (0.0f)   /**< N*m*s/rad */
#define ZC_KD_MAX (5.0f)
#define ZC_T_MIN  (-18.0f) /**< N*m, joint side */
#define ZC_T_MAX  (18.0f)
#define ZC_I_MIN  (-40.0f) /**< A, motor q-axis (reply only) */
#define ZC_I_MAX  (40.0f)

/* ------------------------------------------------------------------------- */
/* Enumerations carried in frames                                            */
/* ------------------------------------------------------------------------- */

/** Board state, low nibble of STATE byte 7 and INFO page 2. */
typedef enum
{
    ZC_STATE_BOOT = 0,
    ZC_STATE_IDLE = 1,        /**< PWM off, disarmed. Config and calibration allowed. */
    ZC_STATE_ARMED = 2,       /**< Impedance control from COMMAND frames. */
    ZC_STATE_DAMPING = 3,     /**< Current-controlled damping (Kp = 0, small Kd). */
    ZC_STATE_FAULT = 4,       /**< All gates off, latched. CLEAR (reboot) or power cycle. */
    ZC_STATE_CALIBRATING = 5, /**< Open-loop R, L, pole-pair and encoder-offset run. */
} zc_state_t;

/** Flag bits, high nibble of STATE byte 7. */
#define ZC_FLAG_CONFIGURED 0x1U
#define ZC_FLAG_CALIBRATED 0x2U
#define ZC_FLAG_ZEROED     0x4U
#define ZC_FLAG_DERATING   0x8U /**< Current limit reduced (I2t, temperature or regen). */

/** Motor variant (CONFIG byte 1). Selects the limits column in the README. */
typedef enum
{
    ZC_VARIANT_170KV = 0,
    ZC_VARIANT_240KV = 1,
    ZC_VARIANT_COUNT = 2,
} zc_variant_t;

/** CONFIG byte 4 flags. */
#define ZC_CFG_FLAG_MOTOR_NTC 0x01U /**< A motor NTC is fitted to J3. Default: not fitted. */

#define ZC_CONFIG_KEY    0xC5U /**< CONFIG byte 7 must hold this. */
#define ZC_CALIBRATE_KEY 0xCAU /**< CALIBRATE byte 0 must hold this. */

/** Gear ratio limits, CONFIG bytes 2..3 (ratio x 100, little endian). */
#define ZC_GEAR_X100_MIN 100U   /**< 1:1 */
#define ZC_GEAR_X100_MAX 10000U /**< 100:1 */

/** ACK byte 1: result of the command named in ACK byte 0. */
typedef enum
{
    ZC_ACK_OK = 0,
    ZC_ACK_BAD_STATE = 1,      /**< Not allowed in the current state. */
    ZC_ACK_BAD_ARGS = 2,       /**< Wrong DLC, key or out-of-range field. */
    ZC_ACK_NOT_CONFIGURED = 3, /**< Board has no node ID / variant yet. */
    ZC_ACK_NOT_CALIBRATED = 4, /**< Motor calibration missing or invalidated. */
    ZC_ACK_NOT_ZEROED = 5,     /**< No ZERO since power-up. */
    ZC_ACK_FAULT = 6,          /**< A fault is latched. */
    ZC_ACK_FLASH_ERROR = 7,    /**< Config write or verify failed. */
    ZC_ACK_DRIVER_NOT_READY = 8, /**< Gate driver init has not succeeded (VM missing?). */
    ZC_ACK_SENSOR_NOT_READY = 9, /**< Encoder or current-sense offsets not valid. */
    ZC_ACK_VBUS_RANGE = 10,      /**< VBUS outside [VBUS_UV_V, VBUS_OV_V]. */
} zc_ack_t;

/** QUERY pages (INFO byte 0). */
#define ZC_PAGE_IDENTITY  0U /**< node, variant, gear, flags, firmware version */
#define ZC_PAGE_CALIB     1U /**< pole pairs, direction, R, L, calibration result */
#define ZC_PAGE_TELEMETRY 2U /**< VBUS, temperatures, I2t, state, fault */
#define ZC_PAGE_FAULT     3U /**< fault code, driver STATUS, reset cause, ISR load */

/* ------------------------------------------------------------------------- */
/* Fixed-point helpers                                                       */
/* ------------------------------------------------------------------------- */

/**
 * Map x in [lo, hi] onto 0 .. 2^bits - 1, rounding to nearest.
 * Out-of-range values saturate. NaN maps to the code nearest 0.0 (clamped
 * into [lo, hi]), so a NaN torque or gain packs as zero, not as a limit.
 */
static inline uint16_t zc_float_to_uint(float x, float lo, float hi, unsigned bits)
{
    const float max_code = (float)((1UL << bits) - 1UL);
    if (x != x)
    {
        x = 0.0f;
    }
    if (x < lo)
    {
        x = lo;
    }
    if (x > hi)
    {
        x = hi;
    }
    return (uint16_t)((x - lo) * max_code / (hi - lo) + 0.5f);
}

/** Inverse of zc_float_to_uint(). */
static inline float zc_uint_to_float(uint16_t u, float lo, float hi, unsigned bits)
{
    const float max_code = (float)((1UL << bits) - 1UL);
    return (float)u * (hi - lo) / max_code + lo;
}

/** Little-endian IEEE-754 float32 (ZERO payload). */
static inline void zc_put_f32(uint8_t *dst, float v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    dst[0] = (uint8_t)u;
    dst[1] = (uint8_t)(u >> 8);
    dst[2] = (uint8_t)(u >> 16);
    dst[3] = (uint8_t)(u >> 24);
}

static inline float zc_get_f32(const uint8_t *src)
{
    const uint32_t u = (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) |
                       ((uint32_t)src[3] << 24);
    float v;
    memcpy(&v, &u, sizeof v);
    return v;
}

static inline void zc_put_u16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)v;
    dst[1] = (uint8_t)(v >> 8);
}

static inline uint16_t zc_get_u16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

/* ------------------------------------------------------------------------- */
/* COMMAND (bridge -> board), 8 bytes                                        */
/*                                                                           */
/*   byte 0      p_des[15:8]                                                 */
/*   byte 1      p_des[7:0]                                                  */
/*   byte 2      v_des[11:4]                                                 */
/*   byte 3      v_des[3:0] << 4 | kp[11:8]                                  */
/*   byte 4      kp[7:0]                                                     */
/*   byte 5      kd[11:4]                                                    */
/*   byte 6      kd[3:0] << 4 | t_ff[11:8]                                   */
/*   byte 7      t_ff[7:0]                                                   */
/*                                                                           */
/* torque = kp * (p_des - p) + kd * (v_des - v) + t_ff   (joint side)        */
/* ------------------------------------------------------------------------- */

typedef struct
{
    float p_des; /**< rad */
    float v_des; /**< rad/s */
    float kp;    /**< N*m/rad */
    float kd;    /**< N*m*s/rad */
    float t_ff;  /**< N*m */
} zc_command_t;

#define ZC_COMMAND_DLC 8U

static inline void zc_pack_command(const zc_command_t *c, uint8_t data[8])
{
    const uint16_t p = zc_float_to_uint(c->p_des, ZC_P_MIN, ZC_P_MAX, 16);
    const uint16_t v = zc_float_to_uint(c->v_des, ZC_V_MIN, ZC_V_MAX, 12);
    const uint16_t kp = zc_float_to_uint(c->kp, ZC_KP_MIN, ZC_KP_MAX, 12);
    const uint16_t kd = zc_float_to_uint(c->kd, ZC_KD_MIN, ZC_KD_MAX, 12);
    const uint16_t t = zc_float_to_uint(c->t_ff, ZC_T_MIN, ZC_T_MAX, 12);
    data[0] = (uint8_t)(p >> 8);
    data[1] = (uint8_t)(p & 0xFFU);
    data[2] = (uint8_t)(v >> 4);
    data[3] = (uint8_t)(((v & 0xFU) << 4) | (kp >> 8));
    data[4] = (uint8_t)(kp & 0xFFU);
    data[5] = (uint8_t)(kd >> 4);
    data[6] = (uint8_t)(((kd & 0xFU) << 4) | (t >> 8));
    data[7] = (uint8_t)(t & 0xFFU);
}

static inline void zc_unpack_command(const uint8_t data[8], zc_command_t *c)
{
    const uint16_t p = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    const uint16_t v = (uint16_t)(((uint16_t)data[2] << 4) | (data[3] >> 4));
    const uint16_t kp = (uint16_t)((((uint16_t)data[3] & 0xFU) << 8) | data[4]);
    const uint16_t kd = (uint16_t)(((uint16_t)data[5] << 4) | (data[6] >> 4));
    const uint16_t t = (uint16_t)((((uint16_t)data[6] & 0xFU) << 8) | data[7]);
    c->p_des = zc_uint_to_float(p, ZC_P_MIN, ZC_P_MAX, 16);
    c->v_des = zc_uint_to_float(v, ZC_V_MIN, ZC_V_MAX, 12);
    c->kp = zc_uint_to_float(kp, ZC_KP_MIN, ZC_KP_MAX, 12);
    c->kd = zc_uint_to_float(kd, ZC_KD_MIN, ZC_KD_MAX, 12);
    c->t_ff = zc_uint_to_float(t, ZC_T_MIN, ZC_T_MAX, 12);
}

/* ------------------------------------------------------------------------- */
/* STATE (board -> bridge), 8 bytes                                          */
/*                                                                           */
/*   byte 0      position[15:8]                                              */
/*   byte 1      position[7:0]                                               */
/*   byte 2      velocity[11:4]                                              */
/*   byte 3      velocity[3:0] << 4 | current[11:8]                          */
/*   byte 4      current[7:0]                                                */
/*   byte 5      fault code (0 = none; same numbers as the LED blink count)  */
/*   byte 6      temperature, deg C + 40 (hottest of FET and fitted motor    */
/*               NTC; 0 = -40 C or below, 255 = 215 C or above)              */
/*   byte 7      flags << 4 | state                                          */
/* ------------------------------------------------------------------------- */

typedef struct
{
    float position;      /**< rad, joint side */
    float velocity;      /**< rad/s, joint side */
    float current;       /**< A, motor q-axis */
    uint8_t fault;       /**< fault code, 0 = none */
    float temperature_c; /**< hottest measured temperature */
    zc_state_t state;
    uint8_t flags; /**< ZC_FLAG_* */
} zc_state_reply_t;

#define ZC_STATE_DLC 8U

/** deg C -> deg C + 40 in a byte, rounded and saturated. NaN packs as 0. */
static inline uint8_t zc_pack_temp(float t_c)
{
    float x = t_c + 40.5f;
    if (!(x >= 0.0f)) /* also catches NaN */
    {
        x = 0.0f;
    }
    if (x > 255.0f)
    {
        x = 255.0f;
    }
    return (uint8_t)x;
}

static inline void zc_pack_state(const zc_state_reply_t *s, uint8_t data[8])
{
    const uint16_t p = zc_float_to_uint(s->position, ZC_P_MIN, ZC_P_MAX, 16);
    const uint16_t v = zc_float_to_uint(s->velocity, ZC_V_MIN, ZC_V_MAX, 12);
    const uint16_t i = zc_float_to_uint(s->current, ZC_I_MIN, ZC_I_MAX, 12);
    data[0] = (uint8_t)(p >> 8);
    data[1] = (uint8_t)(p & 0xFFU);
    data[2] = (uint8_t)(v >> 4);
    data[3] = (uint8_t)(((v & 0xFU) << 4) | (i >> 8));
    data[4] = (uint8_t)(i & 0xFFU);
    data[5] = s->fault;
    data[6] = zc_pack_temp(s->temperature_c);
    data[7] = (uint8_t)(((s->flags & 0xFU) << 4) | ((uint8_t)s->state & 0xFU));
}

static inline void zc_unpack_state(const uint8_t data[8], zc_state_reply_t *s)
{
    const uint16_t p = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    const uint16_t v = (uint16_t)(((uint16_t)data[2] << 4) | (data[3] >> 4));
    const uint16_t i = (uint16_t)((((uint16_t)data[3] & 0xFU) << 8) | data[4]);
    s->position = zc_uint_to_float(p, ZC_P_MIN, ZC_P_MAX, 16);
    s->velocity = zc_uint_to_float(v, ZC_V_MIN, ZC_V_MAX, 12);
    s->current = zc_uint_to_float(i, ZC_I_MIN, ZC_I_MAX, 12);
    s->fault = data[5];
    s->temperature_c = (float)data[6] - 40.0f;
    s->state = (zc_state_t)(data[7] & 0xFU);
    s->flags = (uint8_t)(data[7] >> 4);
}

/* ------------------------------------------------------------------------- */
/* CONFIG (bridge -> board), 8 bytes. One board on the bus at a time.        */
/*                                                                           */
/*   byte 0      new node ID, ZC_NODE_MIN..ZC_NODE_MAX                       */
/*   byte 1      motor variant (zc_variant_t)                                */
/*   byte 2..3   gear ratio x 100, little endian (2000 = 20:1)               */
/*   byte 4      flags (ZC_CFG_FLAG_*)                                       */
/*   byte 5..6   0                                                           */
/*   byte 7      ZC_CONFIG_KEY                                               */
/* ------------------------------------------------------------------------- */

typedef struct
{
    uint8_t node_id;
    zc_variant_t variant;
    uint16_t gear_x100;
    uint8_t flags;
} zc_config_t;

#define ZC_CONFIG_DLC 8U

static inline void zc_pack_config(const zc_config_t *c, uint8_t data[8])
{
    data[0] = c->node_id;
    data[1] = (uint8_t)c->variant;
    zc_put_u16(&data[2], c->gear_x100);
    data[4] = c->flags;
    data[5] = 0U;
    data[6] = 0U;
    data[7] = ZC_CONFIG_KEY;
}

/** @return false if the key, a reserved byte or any field is out of range. */
static inline bool zc_unpack_config(const uint8_t data[8], zc_config_t *c)
{
    c->node_id = data[0];
    c->variant = (zc_variant_t)data[1];
    c->gear_x100 = zc_get_u16(&data[2]);
    c->flags = data[4];
    return data[7] == ZC_CONFIG_KEY && data[5] == 0U && data[6] == 0U && c->node_id >= ZC_NODE_MIN &&
           c->node_id <= ZC_NODE_MAX && data[1] < (uint8_t)ZC_VARIANT_COUNT &&
           c->gear_x100 >= ZC_GEAR_X100_MIN && c->gear_x100 <= ZC_GEAR_X100_MAX &&
           (c->flags & (uint8_t)~ZC_CFG_FLAG_MOTOR_NTC) == 0U;
}

/* ------------------------------------------------------------------------- */
/* ACK (board -> bridge), 8 bytes: [0] function acknowledged, [1] zc_ack_t,  */
/* [2] state after the command, [3] fault code, [4..7] 0.                    */
/* ------------------------------------------------------------------------- */

#define ZC_ACK_DLC 8U

static inline void zc_pack_ack(uint8_t fn, zc_ack_t result, zc_state_t state, uint8_t fault, uint8_t data[8])
{
    memset(data, 0, 8);
    data[0] = fn;
    data[1] = (uint8_t)result;
    data[2] = (uint8_t)state;
    data[3] = fault;
}

/* ------------------------------------------------------------------------- */
/* INFO (board -> bridge), 8 bytes, byte 0 = page.                           */
/*                                                                           */
/* Page 0 IDENTITY  [1] node ID  [2] variant  [3..4] gear x 100 (LE)         */
/*                  [5] config flags (ZC_CFG_FLAG_*)  [6] ZC_FLAG_* state     */
/*                  flags  [7] firmware version, major << 4 | minor          */
/* Page 1 CALIB     [1] pole pairs  [2] encoder direction (int8, +1/-1)      */
/*                  [3..4] phase R, 0.1 mOhm (LE)  [5..6] phase L, 0.1 uH    */
/*                  (LE)  [7] last calibration result (0 = OK)               */
/* Page 2 TELEMETRY [1..2] VBUS, 10 mV (LE)  [3] FET temp + 40               */
/*                  [4] motor temp + 40 (0xFF = no NTC fitted)               */
/*                  [5] I2t, % of limit (saturates at 255)  [6] state        */
/*                  [7] fault code                                           */
/* Page 3 FAULT     [1] fault code  [2] last gate-driver STATUS register     */
/*                  [3] reset cause (ZC_RESET_*)  [4] peak control-ISR load, */
/*                  % of the PWM period  [5] encoder bad-frame rate, 0.1 %   */
/*                  [6] last AS5047P DIAAGC[11:8]  [7] 0                     */
/* ------------------------------------------------------------------------- */

#define ZC_INFO_DLC 8U

/** Reset cause bits (INFO page 3 byte 3), from RCC_CSR and the .noinit record. */
#define ZC_RESET_POWER    0x01U /**< BOR / power-on */
#define ZC_RESET_PIN      0x02U /**< NRST pin */
#define ZC_RESET_SOFTWARE 0x04U /**< NVIC_SystemReset (CLEAR command, HardFault) */
#define ZC_RESET_IWDG     0x08U
#define ZC_RESET_WWDG     0x10U
#define ZC_RESET_LOWPOWER 0x20U
#define ZC_RESET_OPTION   0x40U
#define ZC_RESET_FAULT    0x80U /**< A fault code survived the reset in .noinit RAM */

typedef struct
{
    uint8_t node_id;
    zc_variant_t variant;
    uint16_t gear_x100;
    uint8_t config_flags;
    uint8_t state_flags;
    uint8_t fw_version;
} zc_info_identity_t;

typedef struct
{
    uint8_t pole_pairs;
    int8_t direction;
    uint16_t r_phase_x10_mohm;
    uint16_t l_phase_x10_uh;
    uint8_t result;
} zc_info_calib_t;

typedef struct
{
    uint16_t vbus_x100;
    uint8_t fet_temp;   /**< deg C + 40 */
    uint8_t motor_temp; /**< deg C + 40, 0xFF = not fitted */
    uint8_t i2t_percent;
    zc_state_t state;
    uint8_t fault;
} zc_info_telemetry_t;

typedef struct
{
    uint8_t fault;
    uint8_t driver_status;
    uint8_t reset_cause;
    uint8_t isr_load_percent;
    uint8_t enc_error_x10_percent;
    uint8_t enc_diag;
} zc_info_fault_t;

static inline void zc_pack_info_identity(const zc_info_identity_t *i, uint8_t data[8])
{
    data[0] = ZC_PAGE_IDENTITY;
    data[1] = i->node_id;
    data[2] = (uint8_t)i->variant;
    zc_put_u16(&data[3], i->gear_x100);
    data[5] = i->config_flags;
    data[6] = i->state_flags;
    data[7] = i->fw_version;
}

static inline void zc_unpack_info_identity(const uint8_t data[8], zc_info_identity_t *i)
{
    i->node_id = data[1];
    i->variant = (zc_variant_t)data[2];
    i->gear_x100 = zc_get_u16(&data[3]);
    i->config_flags = data[5];
    i->state_flags = data[6];
    i->fw_version = data[7];
}

static inline void zc_pack_info_calib(const zc_info_calib_t *c, uint8_t data[8])
{
    data[0] = ZC_PAGE_CALIB;
    data[1] = c->pole_pairs;
    data[2] = (uint8_t)c->direction;
    zc_put_u16(&data[3], c->r_phase_x10_mohm);
    zc_put_u16(&data[5], c->l_phase_x10_uh);
    data[7] = c->result;
}

static inline void zc_unpack_info_calib(const uint8_t data[8], zc_info_calib_t *c)
{
    c->pole_pairs = data[1];
    c->direction = (int8_t)data[2];
    c->r_phase_x10_mohm = zc_get_u16(&data[3]);
    c->l_phase_x10_uh = zc_get_u16(&data[5]);
    c->result = data[7];
}

static inline void zc_pack_info_telemetry(const zc_info_telemetry_t *t, uint8_t data[8])
{
    data[0] = ZC_PAGE_TELEMETRY;
    zc_put_u16(&data[1], t->vbus_x100);
    data[3] = t->fet_temp;
    data[4] = t->motor_temp;
    data[5] = t->i2t_percent;
    data[6] = (uint8_t)t->state;
    data[7] = t->fault;
}

static inline void zc_unpack_info_telemetry(const uint8_t data[8], zc_info_telemetry_t *t)
{
    t->vbus_x100 = zc_get_u16(&data[1]);
    t->fet_temp = data[3];
    t->motor_temp = data[4];
    t->i2t_percent = data[5];
    t->state = (zc_state_t)data[6];
    t->fault = data[7];
}

static inline void zc_pack_info_fault(const zc_info_fault_t *f, uint8_t data[8])
{
    data[0] = ZC_PAGE_FAULT;
    data[1] = f->fault;
    data[2] = f->driver_status;
    data[3] = f->reset_cause;
    data[4] = f->isr_load_percent;
    data[5] = f->enc_error_x10_percent;
    data[6] = f->enc_diag;
    data[7] = 0U;
}

static inline void zc_unpack_info_fault(const uint8_t data[8], zc_info_fault_t *f)
{
    f->fault = data[1];
    f->driver_status = data[2];
    f->reset_cause = data[3];
    f->isr_load_percent = data[4];
    f->enc_error_x10_percent = data[5];
    f->enc_diag = data[6];
}

#ifdef __cplusplus
}
#endif

#endif /* ZABKA_CAN_PROTOCOL_H */
