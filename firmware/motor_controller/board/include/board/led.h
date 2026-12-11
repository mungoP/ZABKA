/**
 * @file led.h
 * @brief Status LED on PD2 (net STATUS_LED, active high: PD2 -> R1 1k -> D1 -> GND).
 *
 * Boot signature: every image built from this project shows three quick
 * flashes (100 ms on, 250 ms apart, then dark until 1.25 s) right after reset,
 * before its own pattern. main.c starts it and SysTick_Handler plays it,
 * independently of the application, so seeing it after `pio run -t upload`
 * means the new program was written, the MCU left reset and the clock and
 * SysTick run. board_led_set() and board_led_toggle() are ignored while it
 * plays.
 */
#ifndef BOARD_LED_H
#define BOARD_LED_H

#include <stdbool.h>

void board_led_set(bool on);
void board_led_toggle(void);

/** main.c, after MX_GPIO_Init() and before app_init(). */
void board_led_boot_signature_start(void);

/** SysTick_Handler, before app_tick_1khz(). Does nothing until started. */
void board_led_boot_signature_tick(void);

/** Error_Handler(), with interrupts disabled: flicker the LED at 20 Hz forever.
 *  Works before MX_GPIO_Init() too (e.g. the HSE crystal did not start). */
void board_led_panic(void) __attribute__((noreturn));

#endif /* BOARD_LED_H */
