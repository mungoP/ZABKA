/**
 * @file joint_map.c
 * @brief The robot's slot -> node map and the sign flips.
 */
#include "bridge/joint_map.h"

#include "zabka/can_protocol.h"

/*
 * Slot order is the policy's joint order (software/policies/: the 10-way
 * action vector). The node IDs are whatever each board was given with CONFIG
 * (firmware/motor_controller/README.md, "Setting up a new board").
 *
 * PLACEHOLDER until the boards are configured and fitted: slot i = node i + 1,
 * no joint inverted. At bring-up, give each board the node of its slot, then
 * check each joint's sign against the model (move the joint by hand, compare
 * STATE's position with the URDF's positive direction) and set `inverted`
 * where they disagree. PONG reports this table so the Pi can check it.
 */
const br_joint_map_t br_default_joint_map = {
    .joint =
        {
            {.node = 1, .inverted = false},
            {.node = 2, .inverted = false},
            {.node = 3, .inverted = false},
            {.node = 4, .inverted = false},
            {.node = 5, .inverted = false},
            {.node = 6, .inverted = false},
            {.node = 7, .inverted = false},
            {.node = 8, .inverted = false},
            {.node = 9, .inverted = false},
            {.node = 10, .inverted = false},
        },
};

bool br_joint_map_valid(const br_joint_map_t *m)
{
    uint16_t seen = 0;
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        const uint8_t n = m->joint[i].node;
        if (n < ZC_NODE_MIN || n > ZC_NODE_MAX || (seen & (1U << n)) != 0U)
        {
            return false;
        }
        seen = (uint16_t)(seen | (1U << n));
    }
    return true;
}

int br_joint_map_slot(const br_joint_map_t *m, uint8_t node)
{
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        if (m->joint[i].node == node)
        {
            return (int)i;
        }
    }
    return -1;
}

uint16_t br_joint_map_inverted_mask(const br_joint_map_t *m)
{
    uint16_t mask = 0;
    for (unsigned i = 0; i < ZB_JOINTS; i++)
    {
        if (m->joint[i].inverted)
        {
            mask = (uint16_t)(mask | (1U << i));
        }
    }
    return mask;
}

/*
 * Both payloads share the same first five bytes: a 16-bit field in bytes 0..1
 * and a 12-bit field in byte 2 + the high nibble of byte 3. They differ in what
 * sits in the low nibble of byte 3 and byte 4 (COMMAND: Kp, STATE: current) and
 * in bytes 6..7 (COMMAND: Kd low nibble + t_ff; STATE: temperature, flags).
 */
static void flip16_bytes01(uint8_t d[8])
{
    const uint16_t p = (uint16_t)(0xFFFFU - (((uint16_t)d[0] << 8) | d[1]));
    d[0] = (uint8_t)(p >> 8);
    d[1] = (uint8_t)p;
}

static void flip12_byte2_hi3(uint8_t d[8])
{
    const uint16_t v = (uint16_t)(0xFFFU - (((uint16_t)d[2] << 4) | (d[3] >> 4)));
    d[2] = (uint8_t)(v >> 4);
    d[3] = (uint8_t)(((v & 0xFU) << 4) | (d[3] & 0xFU));
}

void br_flip_command(uint8_t data[8])
{
    flip16_bytes01(data);  /* p_des */
    flip12_byte2_hi3(data); /* v_des */
    /* t_ff: low nibble of byte 6 + byte 7. */
    const uint16_t t = (uint16_t)(0xFFFU - ((((uint16_t)data[6] & 0xFU) << 8) | data[7]));
    data[6] = (uint8_t)((data[6] & 0xF0U) | (t >> 8));
    data[7] = (uint8_t)t;
}

void br_flip_state(uint8_t data[8])
{
    flip16_bytes01(data);  /* position */
    flip12_byte2_hi3(data); /* velocity */
    /* current: low nibble of byte 3 + byte 4. */
    const uint16_t i = (uint16_t)(0xFFFU - ((((uint16_t)data[3] & 0xFU) << 8) | data[4]));
    data[3] = (uint8_t)((data[3] & 0xF0U) | (i >> 8));
    data[4] = (uint8_t)i;
}
