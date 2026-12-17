/**
 * @file io.c
 * @brief E-stop (GPIO 3) and LED (GPIO 8).
 *
 * The e-stop's NC contact ties GPIO 3 to GND while the button is out. Pressing
 * it, or a broken or unplugged wire, lets the internal pull-up take the pin
 * high: high = stop. The internal pull-up is weak (~45 kOhm), so keep the
 * e-stop lead short or add an external 4.7k-10k pull-up to 3V3 if it picks up
 * noise; the debounce in bridge.c only delays a release, never a stop.
 */
#include "io.h"

#include "app.h"
#include "driver/gpio.h"

void io_init(void)
{
    const gpio_config_t estop = {
        .pin_bit_mask = 1ULL << PIN_ESTOP,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const gpio_config_t led = {
        .pin_bit_mask = 1ULL << PIN_LED,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&estop);
    (void)gpio_config(&led);
    io_led(false);
}

bool io_estop_raw(void)
{
    return gpio_get_level(PIN_ESTOP) != 0;
}

void io_led(bool on)
{
    (void)gpio_set_level(PIN_LED, (on != (LED_ACTIVE_LOW != 0)) ? 1U : 0U);
}
