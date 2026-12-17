/**
 * @file pi_link.c
 * @brief USB-Serial-JTAG glue for the Pi link (docs/bridge_protocol.md).
 *
 * Full-speed USB CDC, so no baud rate. The console is on UART0
 * (sdkconfig.defaults), which leaves this port to the binary protocol alone.
 */
#include "pi_link.h"

#include <string.h>

#include "app.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "zabka/bridge_protocol.h"

static const char *TAG = "pi";

static SemaphoreHandle_t s_tx_lock; /* frame buffer + seq, shared by every sender */
static uint8_t s_tx_frame[ZB_MAX_FRAME];
static uint8_t s_tx_seq;
static volatile uint32_t s_dropped;
static zb_rx_t s_rx; /* only the receive task touches it */

void pi_link_send(uint8_t type, const uint8_t *payload, size_t len)
{
    if (s_tx_lock == NULL)
    {
        return;
    }
    xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    const size_t n = zb_frame_encode(type, s_tx_seq++, payload, len, s_tx_frame);
    /* Timeout 0: if the host isn't reading, drop rather than stall the
     * caller (the cycle task). A partly written frame is harmless: the next
     * frame's leading 0x00 closes it and the Pi discards it on CRC. */
    if (n == 0U || usb_serial_jtag_write_bytes(s_tx_frame, n, 0) != (int)n)
    {
        s_dropped++;
    }
    xSemaphoreGive(s_tx_lock);
}

void pi_link_log(const char *text)
{
    size_t len = strlen(text);
    if (len > ZB_LOG_MAX)
    {
        len = ZB_LOG_MAX;
    }
    pi_link_send(ZB_PKT_LOG, (const uint8_t *)text, len);
}

uint32_t pi_link_dropped(void)
{
    return s_dropped;
}

uint32_t pi_link_bad_frames(void)
{
    return s_rx.bad_frames;
}

static void rx_task(void *arg)
{
    (void)arg;
    uint8_t buf[64];
    for (;;)
    {
        const int n = usb_serial_jtag_read_bytes(buf, sizeof buf, pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++)
        {
            zb_packet_t p;
            if (!zb_rx_feed(&s_rx, buf[i], &p))
            {
                continue;
            }
            zb_packet_t reply;
            app_lock();
            const bool has_reply = br_on_packet(&g_bridge, &p, app_now_ms(), &reply);
            app_unlock();
            if (has_reply)
            {
                pi_link_send(reply.type, reply.payload, reply.len);
            }
        }
    }
}

bool pi_link_start(void)
{
    s_tx_lock = xSemaphoreCreateMutex();
    zb_rx_init(&s_rx);
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.rx_buffer_size = 1024; /* a TARGETS frame is ~90 bytes */
    cfg.tx_buffer_size = 2048; /* ~14 STATE frames: 70 ms of slack for the host */
    if (s_tx_lock == NULL || usb_serial_jtag_driver_install(&cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "USB-Serial-JTAG install failed");
        return false;
    }
    if (xTaskCreate(rx_task, "pi_rx", 4096, NULL, PRIO_PI_RX, NULL) != pdPASS)
    {
        return false;
    }
    return true;
}
