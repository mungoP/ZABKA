/**
 * @file encoder.h
 * @brief AS5047P over SPI3 (PB3 SCK, PB4 MISO, PB5 MOSI), software CS on PA15.
 */
#ifndef BOARD_ENCODER_H
#define BOARD_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

void board_encoder_init(void);

/** One blocking 16-bit transfer (~3.5 us at 5.3 MHz). @param ok false on timeout. */
uint16_t board_encoder_xfer(uint16_t cmd, bool *ok);

#endif /* BOARD_ENCODER_H */
