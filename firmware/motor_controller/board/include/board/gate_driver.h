/**
 * @file gate_driver.h
 * @brief I2C3 access to the STSPIN32G4 gate driver (PC8/PC9, address 0x47),
 *        plus its READY (PE14) and WAKE (PE7) lines. The register logic itself
 *        is control/stspin32g4.c.
 */
#ifndef BOARD_GATE_DRIVER_H
#define BOARD_GATE_DRIVER_H

#include <stdbool.h>

#include "control/stspin32g4.h"

/** Blocking HAL I2C with a 2 ms timeout per transfer: thread context only. */
extern const stspin_bus_t board_gate_driver_bus;

/** READY (open-drain, internal pull-up): high when the driver can drive. */
bool board_gate_driver_ready_pin(void);

#endif /* BOARD_GATE_DRIVER_H */
