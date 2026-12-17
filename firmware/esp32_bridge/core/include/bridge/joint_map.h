/**
 * @file joint_map.h
 * @brief Policy joint slot <-> CAN node ID, and each joint's sign.
 *
 * The Pi addresses joints by slot (0..ZB_JOINTS-1, the policy's joint order).
 * The bridge turns a slot into a CAN node and, for an inverted joint, negates
 * position, velocity and torque/current so the Pi only ever sees the robot
 * model's frame (firmware/motor_controller/README.md: "If a joint's sign
 * doesn't match the robot model, fix it in the bridge, not here").
 */
#ifndef BRIDGE_JOINT_MAP_H
#define BRIDGE_JOINT_MAP_H

#include <stdbool.h>
#include <stdint.h>

#include "zabka/bridge_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t node;  /**< CAN node ID, ZC_NODE_MIN..ZC_NODE_MAX */
    bool inverted; /**< true: the board's positive direction is the model's negative */
} br_joint_t;

typedef struct
{
    br_joint_t joint[ZB_JOINTS];
} br_joint_map_t;

/** The robot's map, compiled in (joint_map.c). */
extern const br_joint_map_t br_default_joint_map;

/** @return true if every node is in 1..14 and no node appears twice. */
bool br_joint_map_valid(const br_joint_map_t *m);

/** @return the slot driven by this node, or -1 if none. */
int br_joint_map_slot(const br_joint_map_t *m, uint8_t node);

/** Bit i set = slot i is inverted (PONG bytes 13..14). */
uint16_t br_joint_map_inverted_mask(const br_joint_map_t *m);

/**
 * Negate p_des, v_des and t_ff in a packed COMMAND payload (Kp, Kd untouched).
 * Works on the integer codes (code -> max - code), which is exact because the
 * ranges are symmetric about zero. Applying it twice gives back the input.
 */
void br_flip_command(uint8_t data[8]);

/** Negate position, velocity and current in a packed STATE payload. */
void br_flip_state(uint8_t data[8]);

#ifdef __cplusplus
}
#endif

#endif /* BRIDGE_JOINT_MAP_H */
