/**
 * @file can.h
 * @brief FDCAN1 in classic CAN 2.0A mode, 1 Mbit/s (timing in Core/Src/fdcan.c).
 */
#ifndef BOARD_CAN_H
#define BOARD_CAN_H

#include <stdbool.h>
#include <stdint.h>

/** Called from the FDCAN interrupt (priority 2) for every accepted frame. */
typedef void (*board_can_rx_fn)(uint16_t id, const uint8_t *data, uint8_t dlc);

/** Filter IDs 0x000-0x0FF (bridge commands) into FIFO 0, start, enable the IRQ. */
bool board_can_init(board_can_rx_fn rx);

/** Queue a classic data frame. Safe from the CAN ISR and thread context. */
bool board_can_send(uint16_t id, const uint8_t *data, uint8_t dlc);

/** Thread context: restart after bus-off (RM0440 Section 44.3.5 "Error management"). */
void board_can_poll(void);

#endif /* BOARD_CAN_H */
