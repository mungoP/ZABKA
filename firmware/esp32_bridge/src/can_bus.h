/**
 * @file can_bus.h
 * @brief TWAI (classic CAN 2.0, 1 Mbit/s) on GPIO 5/4: init, transmit,
 *        receive task, bus-off recovery, error counters.
 */
#ifndef CAN_BUS_H
#define CAN_BUS_H

#include <stdbool.h>
#include <stdint.h>

#include "bridge/bridge.h"

/** Install and start the driver and its two tasks. @return false on failure. */
bool can_bus_start(void);

/** Queue one frame without blocking. A full TX queue counts as a lost frame. */
void can_bus_send(const br_can_frame_t *f);

/** Error counters and loss counts for the STATE packet. */
void can_bus_stats(br_can_stats_t *s);

#endif /* CAN_BUS_H */
