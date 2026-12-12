/**
 * @file app.h
 * @brief What the IDF glue modules share: pins, task priorities, and the one
 *        bridge_t with the mutex that guards it.
 */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>

#include "bridge/bridge.h"
#include "freertos/FreeRTOS.h"

/*
 * Pins (docs/system_architecture.md, "ESP32-C3 bridge"). Stay off GPIO 2, 8
 * and 9 for inputs (strapping), 18/19 (USB) and 12-17 (flash). GPIO 8 is only
 * driven after boot, as the LED. GPIO 20/21 are UART0: the log console.
 */
#define PIN_CAN_TX GPIO_NUM_5 /* -> SN65HVD230 CTX */
#define PIN_CAN_RX GPIO_NUM_4 /* <- SN65HVD230 CRX */
#define PIN_ESTOP  GPIO_NUM_3 /* NC contact to GND, internal pull-up: high = stop */
#define PIN_LED    GPIO_NUM_8 /* SuperMini on-board LED */
/* The SuperMini's LED is wired from 3V3 to GPIO 8, so low = lit. Check on the
 * first board: if the LED pattern is inverted, set this to 0. */
#define LED_ACTIVE_LOW 1

/*
 * Task priorities (configMAX_PRIORITIES is 25 on IDF). The cycle task must
 * never wait behind the Pi link; CAN receive runs next so the TWAI RX queue
 * drains between cycles.
 */
#define PRIO_CYCLE   20
#define PRIO_CAN_RX  19
#define PRIO_CAN_ERR 18
#define PRIO_PI_RX   10

/** The bridge state. Only touch it between app_lock() and app_unlock(). */
extern bridge_t g_bridge;

void app_lock(void);
void app_unlock(void);

/** Milliseconds since boot, wrapping (the core handles the wrap). */
uint32_t app_now_ms(void);

#endif /* APP_H */
