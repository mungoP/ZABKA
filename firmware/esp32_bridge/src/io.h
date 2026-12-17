/**
 * @file io.h
 * @brief E-stop input and status LED.
 */
#ifndef IO_H
#define IO_H

#include <stdbool.h>

void io_init(void);

/** Raw e-stop sample: true = the input reads "stop" (high: pressed or wire broken). */
bool io_estop_raw(void);

void io_led(bool on);

#endif /* IO_H */
