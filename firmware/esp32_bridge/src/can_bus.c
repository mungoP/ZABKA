/**
 * @file can_bus.c
 * @brief TWAI driver glue (ESP-IDF legacy driver/twai.h API).
 *
 * Classic CAN 2.0A at 1 Mbit/s (docs/can_protocol.md). The TWAI controller
 * treats CAN FD frames as errors, which is why the bus is not FD.
 *
 * All IDs are accepted in hardware and sorted in bridge.c: at 200 Hz the bus
 * carries about 4000 frames/s, which is nothing for the receive task.
 * The RX queue holds 32 frames: the 10 STATE replies of one cycle arrive about
 * 120 us apart, plus ACK/INFO from up to 10 broadcast QUERY answers (STOPPED)
 * or the one battery QUERY answer (RUNNING).
 */
#include "can_bus.h"

#include <string.h>

#include "app.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "pi_link.h"

static const char *TAG = "can";

/* One whole cycle's frames must fit, so can_bus_send() never finds it full in
 * normal running: BR_MAX_TX = 10 COMMANDs + 1 battery QUERY + 2 ADMIN. They
 * take under 2 ms on the wire, so the queue is empty again before the next
 * cycle. */
#define TX_QUEUE_LEN 16
_Static_assert(BR_MAX_TX <= TX_QUEUE_LEN, "a cycle's frames must fit the TWAI TX queue");

static volatile uint32_t s_tx_full;  /* frames dropped because the TX queue was full */
static volatile uint32_t s_bus_offs; /* bus-off events */

static uint8_t sat8(uint32_t v)
{
    return v > 255U ? 255U : (uint8_t)v;
}

void can_bus_send(const br_can_frame_t *f)
{
    twai_message_t m;
    memset(&m, 0, sizeof m);
    m.identifier = f->id;
    m.data_length_code = f->dlc;
    memcpy(m.data, f->data, f->dlc);
    /* No wait: the cycle task must never block on the bus. While bus-off the
     * driver refuses with ESP_ERR_INVALID_STATE; that isn't a lost frame,
     * the bus-off itself is reported. */
    if (twai_transmit(&m, 0) == ESP_ERR_TIMEOUT)
    {
        s_tx_full++;
    }
}

void can_bus_stats(br_can_stats_t *s)
{
    twai_status_info_t st;
    memset(s, 0, sizeof *s);
    if (twai_get_status_info(&st) != ESP_OK)
    {
        return;
    }
    s->tec = sat8(st.tx_error_counter);
    s->rec = sat8(st.rx_error_counter);
    s->bus_off = sat8(s_bus_offs);
    s->lost = sat8(st.rx_missed_count + st.rx_overrun_count + s_tx_full);
}

static void rx_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        twai_message_t m;
        if (twai_receive(&m, portMAX_DELAY) != ESP_OK)
        {
            continue;
        }
        if (m.extd || m.rtr || m.data_length_code > 8U)
        {
            continue; /* the protocol is standard IDs and data frames only */
        }
        zb_packet_t reply;
        app_lock();
        /* Read the clock under the lock, as the cycle task does: no VBUS
         * reading is then stamped older than a tick that has already run. */
        const uint32_t now = app_now_ms();
        const bool forward =
            br_on_can_rx(&g_bridge, (uint16_t)m.identifier, (uint8_t)m.data_length_code, m.data, now, &reply);
        app_unlock();
        if (forward)
        {
            pi_link_send(reply.type, reply.payload, reply.len);
        }
    }
}

/*
 * Bus-off: the controller has stopped itself after too many errors (shorted
 * or unterminated bus, a wrong bit rate on the bus). Latch STOPPED, then try
 * to recover. Recovery waits for 128 x 11 recessive bits, then the driver goes
 * back to STOPPED and has to be started again.
 */
static void error_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        uint32_t alerts = 0;
        if (twai_read_alerts(&alerts, portMAX_DELAY) != ESP_OK)
        {
            continue;
        }
        if (alerts & TWAI_ALERT_BUS_OFF)
        {
            s_bus_offs++;
            app_lock();
            br_set_bus_off(&g_bridge, true);
            app_unlock();
            ESP_LOGE(TAG, "bus-off, recovering");
            pi_link_log("CAN bus-off: stopped, recovering");
            (void)twai_initiate_recovery();
        }
        if (alerts & TWAI_ALERT_BUS_RECOVERED)
        {
            if (twai_start() == ESP_OK)
            {
                app_lock();
                br_set_bus_off(&g_bridge, false);
                app_unlock();
                ESP_LOGW(TAG, "bus recovered (still STOPPED until ARM)");
                pi_link_log("CAN recovered: ARM to run again");
            }
        }
        if (alerts & TWAI_ALERT_ERR_PASS)
        {
            ESP_LOGW(TAG, "error passive");
        }
        if (alerts & TWAI_ALERT_RX_QUEUE_FULL)
        {
            ESP_LOGW(TAG, "RX queue full");
        }
    }
}

bool can_bus_start(void)
{
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
    g.tx_queue_len = TX_QUEUE_LEN;
    g.rx_queue_len = 32;
    g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_RX_QUEUE_FULL;
    const twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
    const twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g, &t, &f) != ESP_OK || twai_start() != ESP_OK)
    {
        ESP_LOGE(TAG, "TWAI start failed");
        return false;
    }
    if (xTaskCreate(rx_task, "can_rx", 3072, NULL, PRIO_CAN_RX, NULL) != pdPASS ||
        xTaskCreate(error_task, "can_err", 3072, NULL, PRIO_CAN_ERR, NULL) != pdPASS)
    {
        return false;
    }
    ESP_LOGI(TAG, "TWAI up: 1 Mbit/s, TX GPIO%d, RX GPIO%d", PIN_CAN_TX, PIN_CAN_RX);
    return true;
}
