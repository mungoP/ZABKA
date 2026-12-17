/**
 * @file main.c
 * @brief ŻABKA ESP32-C3 CAN bridge: startup and the 200 Hz cycle task.
 *
 * Every 5 ms (esp_timer -> task notification) the cycle task:
 *   1. samples the e-stop and the CAN error counters,
 *   2. runs br_tick(): Pi watchdog, last cycle's replies, the frames to send,
 *   3. transmits those frames and the STATE packet without blocking,
 *   4. notifies the IMU task, which reads one sample for the next STATE,
 *   5. updates the LED and feeds the task watchdog.
 * CAN receive, the Pi link and the IMU run in their own tasks (can_bus.c,
 * pi_link.c, imu.c). All of them touch g_bridge only under s_lock.
 *
 * If this task stalls for 1 s the task watchdog panics and reboots the chip
 * (sdkconfig.defaults). Long before that, the boards have stopped hearing
 * COMMANDs and dropped into DAMPING on their own, 50 ms after the last one.
 *
 * BR_BATTERY_GUARD (default 1) turns the battery guard on. The esp32c3_bench
 * PlatformIO env builds with -DBR_BATTERY_GUARD=0 for bench supplies below
 * the cut-off (36 V is 3.0 V/cell); that build says so at every boot.
 */
#include <stdbool.h>
#include <stdint.h>

#include "app.h"
#include "can_bus.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "imu.h"
#include "io.h"
#include "pi_link.h"

static const char *TAG = "bridge";

#ifndef BR_BATTERY_GUARD
#define BR_BATTERY_GUARD 1
#endif

bridge_t g_bridge;
static SemaphoreHandle_t s_lock;
static TaskHandle_t s_cycle_task;

void app_lock(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
}

void app_unlock(void)
{
    xSemaphoreGive(s_lock);
}

uint32_t app_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void cycle_timer_cb(void *arg)
{
    (void)arg;
    xTaskNotifyGive(s_cycle_task);
}

static void cycle_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    br_can_frame_t tx[BR_MAX_TX];
    uint8_t state[ZB_STATE_LEN];
    for (;;)
    {
        /* Wake on the timer. A missing tick just skips a cycle; a dead timer
         * stops the watchdog feed below and the chip reboots. */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0U)
        {
            continue;
        }
        const bool estop_raw = io_estop_raw();
        br_can_stats_t stats;
        can_bus_stats(&stats);

        app_lock();
        /* Read the clock under the lock, so no TARGETS stamped by the Pi task
         * can be newer than this tick's "now". */
        const uint32_t now = app_now_ms();
        br_estop_sample(&g_bridge, estop_raw, now);
        br_set_can_stats(&g_bridge, &stats);
        const size_t n = br_tick(&g_bridge, now, tx, state);
        const bool led = br_led(&g_bridge, now);
        app_unlock();

        for (size_t i = 0; i < n; i++)
        {
            can_bus_send(&tx[i]);
        }
        pi_link_send(ZB_PKT_STATE, state, ZB_STATE_LEN);
        imu_kick(); /* a notification only: the I2C read happens in the IMU task */
        io_led(led);
        (void)esp_task_wdt_reset();
    }
}

static bool last_reset_was_crash(void)
{
    switch (esp_reset_reason())
    {
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
        return true;
    default:
        return false;
    }
}

void app_main(void)
{
    const bool crashed = last_reset_was_crash();
    if (!br_joint_map_valid(&br_default_joint_map))
    {
        /* A build-time mistake in joint_map.c: refuse to run rather than
         * command the wrong boards. Without COMMANDs every board stays put. */
        ESP_LOGE(TAG, "joint map invalid: not starting");
        abort();
    }
    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock != NULL);
    br_init(&g_bridge, &br_default_joint_map, crashed);
    br_set_battery_guard(&g_bridge, BR_BATTERY_GUARD != 0);

    io_init();
    if (!pi_link_start())
    {
        abort();
    }
    if (!can_bus_start())
    {
        abort();
    }
    /* No abort here: without the IMU the bridge still runs, with IMU_OK clear. */
    imu_start();

    configASSERT(xTaskCreate(cycle_task, "cycle", 4096, NULL, PRIO_CYCLE, &s_cycle_task) == pdPASS);
    const esp_timer_create_args_t targs = {
        .callback = cycle_timer_cb,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "cycle",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&targs, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, ZB_CYCLE_MS * 1000U));

    ESP_LOGI(TAG, "bridge %u.%u up, protocol %u, %s", BR_FW_VERSION >> 4, BR_FW_VERSION & 0xFU,
             ZB_PROTOCOL_VERSION, crashed ? "after a crash" : "clean boot");
    pi_link_log(crashed ? "bridge booted after a crash: STOPPED" : "bridge booted: STOPPED");
#if BR_BATTERY_GUARD
    ESP_LOGI(TAG, "battery guard ON: %u cells, sit down below %u mV/cell, stop below %u mV/cell", BR_BATTERY_CELLS,
             BR_BATTERY_WARN_MV, BR_BATTERY_CUTOFF_MV);
    pi_link_log("battery guard ON");
#else
    ESP_LOGW(TAG, "BENCH BUILD: battery guard OFF, no low-battery sit-down or stop");
    pi_link_log("BENCH BUILD: battery guard OFF, no low-battery sit-down or stop");
#endif
}
