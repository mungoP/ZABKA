/**
 * @file imu.c
 * @brief LSM6DSV glue on the ESP-IDF I2C master driver (driver/i2c_master.h).
 *
 * What to write and how to decode it is in core/src/lsm6dsv.c (host-tested);
 * this file only moves the bytes.
 *
 * Pacing: the cycle task notifies this task every 5 ms (imu_kick). This task
 * runs below the cycle task, so it reads just after the cycle has sent its
 * STATE, and the sample goes out in the next STATE: a fixed one-cycle delay.
 * A free-running 5 ms timer here would beat against the cycle and now and then
 * land two reads in one cycle and none in the next.
 *
 * The cycle task never waits on I2C: it only gives a notification. Each
 * wakeup is one 12-byte burst (about 0.4 ms at 400 kHz), and app_lock() is
 * held only to copy the decoded floats into g_bridge.
 *
 * Failures never stop the bridge; they clear IMU_OK and the Pi decides. A
 * missing IMU (no ACK at 0x6A or 0x6B), a wrong WHO_AM_I or a failed read-back
 * is logged once, and the whole init is retried every second, forever.
 * IMU_MAX_ERRORS failed or frozen reads in a row, or control registers that no
 * longer hold their init values (the chip reset itself), mark the IMU absent
 * and go back to init. A sample only counts as fresh when STATUS_REG says it
 * is new, so a chip that ACKs but has stopped converting never re-stamps its
 * last sample as live; it ages out of IMU_OK within BR_IMU_FRESH_MS.
 *
 * The IDF driver's own error logs are silenced (imu_start): on a stuck bus it
 * prints on every failed transfer, and the console busy-waits on UART0 at
 * 115200, which would steal CPU from the Pi link. This module reports each
 * outage once instead.
 *
 * Allocation: the bus and one device handle per possible address are created
 * once and kept. Synchronous transfers don't allocate, so nothing is allocated
 * once the bus is up.
 */
#include "imu.h"

#include <stdbool.h>
#include <stdio.h>

#include "app.h"
#include "bridge/lsm6dsv.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pi_link.h"

static const char *TAG = "imu";

#define IMU_I2C_HZ         400000U /* fast mode (datasheet section 5.1.1) */
#define IMU_I2C_TIMEOUT_MS 5       /* per transfer; a 12-byte read takes ~0.4 ms */
#define IMU_RETRY_MS       1000U   /* init retry period while the IMU is missing */
#define IMU_MAX_ERRORS     10U     /* failed or frozen reads in a row (50 ms) before re-init */
#define IMU_RESET_POLLS    10U     /* SW_RESET must clear within ~10 ms, polled every 1 ms */
#define IMU_CHECK_CYCLES   20U     /* re-read the control registers every 100 ms */
#define IMU_SETTLE_READS   4U      /* samples dropped after init while the accel LPF2 settles */
#define IMU_STACK_BYTES    5120U   /* vprintf in ESP_LOGW + snprintf buffers + the driver's op array */

static const uint8_t k_addr[2] = {LSM6DSV_ADDR_SA0_LOW, LSM6DSV_ADDR_SA0_HIGH};

static TaskHandle_t s_task;
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev[2]; /* one per k_addr entry */
static i2c_master_dev_handle_t s_imu;    /* the one that answered */
static uint8_t s_imu_addr;

/* ---- I2C ------------------------------------------------------------------------------- */

/* Register read: ST, SAD+W, SUB, SR, SAD+R, data..., SP (datasheet Tables 14/15). */
static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_imu, &reg, 1, buf, n, IMU_I2C_TIMEOUT_MS);
}

/* Register write: ST, SAD+W, SUB, DATA, SP (Table 12). */
static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t b[2] = {reg, value};
    return i2c_master_transmit(s_imu, b, sizeof b, IMU_I2C_TIMEOUT_MS);
}

/* Create the bus and both device handles, once; retried until it works. */
static esp_err_t bus_up(void)
{
    if (s_bus == NULL)
    {
        /* The C3's internal pull-ups (~45 kOhm) are far too weak for 400 kHz;
         * the breakout's own resistors do that job. The internal ones keep an
         * unplugged bus high, so a missing IMU reads as a clean NACK. */
        const i2c_master_bus_config_t cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = PIN_IMU_SDA,
            .scl_io_num = PIN_IMU_SCL,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        const esp_err_t e = i2c_new_master_bus(&cfg, &s_bus);
        if (e != ESP_OK)
        {
            s_bus = NULL;
            return e;
        }
    }
    for (size_t i = 0; i < sizeof k_addr / sizeof k_addr[0]; i++)
    {
        if (s_dev[i] != NULL)
        {
            continue;
        }
        const i2c_device_config_t dc = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = k_addr[i],
            .scl_speed_hz = IMU_I2C_HZ,
        };
        const esp_err_t e = i2c_master_bus_add_device(s_bus, &dc, &s_dev[i]);
        if (e != ESP_OK)
        {
            s_dev[i] = NULL;
            return e;
        }
    }
    return ESP_OK;
}

/* ---- Init ------------------------------------------------------------------------------ */

/* The first address that ACKs and answers WHO_AM_I = 70h (Table 48) is ours. */
static bool find_chip(char *why, size_t len)
{
    (void)snprintf(why, len, "no ACK at 0x%02X or 0x%02X", (unsigned)k_addr[0], (unsigned)k_addr[1]);
    for (size_t i = 0; i < sizeof k_addr / sizeof k_addr[0]; i++)
    {
        /* A probe is quiet on NACK (the driver logs it at debug level only),
         * so a missing IMU doesn't fill the console once a second. */
        if (i2c_master_probe(s_bus, k_addr[i], IMU_I2C_TIMEOUT_MS) != ESP_OK)
        {
            continue;
        }
        s_imu = s_dev[i];
        uint8_t id = 0;
        const esp_err_t e = read_regs(LSM6DSV_REG_WHO_AM_I, &id, 1);
        if (e == ESP_OK && id == LSM6DSV_WHO_AM_I_VALUE)
        {
            s_imu_addr = k_addr[i];
            return true;
        }
        if (e != ESP_OK)
        {
            (void)snprintf(why, len, "WHO_AM_I read at 0x%02X: %s", (unsigned)k_addr[i], esp_err_to_name(e));
        }
        else
        {
            (void)snprintf(why, len, "0x%02X has WHO_AM_I 0x%02X, not 0x%02X (not an LSM6DSV)", (unsigned)k_addr[i],
                           (unsigned)id, (unsigned)LSM6DSV_WHO_AM_I_VALUE);
        }
    }
    s_imu = NULL;
    return false;
}

static bool configure(char *why, size_t len)
{
    /* Software reset (CTRL3 SW_RESET, Table 56): every control register back
     * to its default, whatever a previous run or a half-done init left. The
     * bit clears itself when the reset is over; BDU and IF_INC are written as
     * their defaults alongside it. */
    esp_err_t e = write_reg(LSM6DSV_REG_CTRL3, LSM6DSV_CTRL3_BDU | LSM6DSV_CTRL3_IF_INC | LSM6DSV_CTRL3_SW_RESET);
    if (e != ESP_OK)
    {
        (void)snprintf(why, len, "SW_RESET write: %s", esp_err_to_name(e));
        return false;
    }
    bool reset_done = false;
    for (unsigned i = 0; i < IMU_RESET_POLLS && !reset_done; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(1));
        uint8_t v = 0;
        /* A failed read here only means "not yet". */
        reset_done = read_regs(LSM6DSV_REG_CTRL3, &v, 1) == ESP_OK && (v & LSM6DSV_CTRL3_SW_RESET) == 0U;
    }
    if (!reset_done)
    {
        (void)snprintf(why, len, "SW_RESET did not complete");
        return false;
    }

    /* The init table, each register read back. */
    for (size_t i = 0; i < LSM6DSV_INIT_LEN; i++)
    {
        const lsm6dsv_reg_t *r = &lsm6dsv_init[i];
        uint8_t v = 0;
        e = write_reg(r->reg, r->value);
        if (e == ESP_OK)
        {
            e = read_regs(r->reg, &v, 1);
        }
        if (e != ESP_OK)
        {
            (void)snprintf(why, len, "register 0x%02X: %s", (unsigned)r->reg, esp_err_to_name(e));
            return false;
        }
        if (v != r->value)
        {
            (void)snprintf(why, len, "register 0x%02X reads 0x%02X after writing 0x%02X", (unsigned)r->reg, (unsigned)v,
                           (unsigned)r->value);
            return false;
        }
    }

    /* Gyro turn-on time (Table 4): don't report samples before it has passed. */
    vTaskDelay(pdMS_TO_TICKS(LSM6DSV_TURN_ON_MS));
    return true;
}

/* ---- Running --------------------------------------------------------------------------- */

/*
 * CTRL1..CTRL9 in one burst, compared with the init table (every entry lies in
 * that range). A chip that reset itself, say on a supply dip, comes back
 * powered down with its old output registers still readable; without this
 * check that frozen sample would keep going out as fresh.
 */
static esp_err_t config_intact(bool *intact)
{
    uint8_t ctrl[LSM6DSV_REG_CTRL9 - LSM6DSV_REG_CTRL1 + 1U];
    const esp_err_t e = read_regs(LSM6DSV_REG_CTRL1, ctrl, sizeof ctrl);
    *intact = true;
    for (size_t i = 0; e == ESP_OK && i < LSM6DSV_INIT_LEN; i++)
    {
        if (ctrl[lsm6dsv_init[i].reg - LSM6DSV_REG_CTRL1] != lsm6dsv_init[i].value)
        {
            *intact = false;
        }
    }
    return e;
}

/* One sample per kick, until the IMU stops answering properly. */
static void stream(char *why, size_t len)
{
    unsigned errors = 0;
    unsigned until_check = IMU_CHECK_CYCLES;
    unsigned settle = IMU_SETTLE_READS;
    while (errors < IMU_MAX_ERRORS)
    {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0U)
        {
            continue; /* no cycle running: nothing to read for */
        }
        if (--until_check == 0U)
        {
            until_check = IMU_CHECK_CYCLES;
            bool intact = true;
            if (config_intact(&intact) != ESP_OK)
            {
                errors++;
                continue;
            }
            if (!intact)
            {
                (void)snprintf(why, len, "control registers lost their values (chip reset?)");
                return;
            }
        }
        /* The last good sample stays in g_bridge on any failure and ages out. */
        uint8_t status = 0;
        uint8_t raw[LSM6DSV_OUT_LEN];
        if (read_regs(LSM6DSV_REG_STATUS, &status, 1) != ESP_OK || !lsm6dsv_new_sample(status))
        {
            errors++; /* no answer, or nothing new: frozen output */
            continue;
        }
        if (read_regs(LSM6DSV_REG_OUTX_L_G, raw, sizeof raw) != ESP_OK)
        {
            errors++;
            continue;
        }
        errors = 0;
        if (settle > 0U)
        {
            settle--; /* the accel's second filter stage is still settling */
            continue;
        }
        float gyro[3];
        float accel[3];
        lsm6dsv_decode(raw, &lsm6dsv_body_axes, gyro, accel);
        app_lock();
        br_set_imu(&g_bridge, gyro, accel, app_now_ms());
        app_unlock();
    }
    (void)snprintf(why, len, "%u reads failed or frozen in a row", IMU_MAX_ERRORS);
}

static void report(const char *what, const char *why)
{
    char msg[ZB_LOG_MAX + 1U];
    (void)snprintf(msg, sizeof msg, "IMU %s: %s", what, why);
    ESP_LOGW(TAG, "%s", msg);
    pi_link_log(msg);
}

static void imu_task(void *arg)
{
    (void)arg;
    char why[96];
    bool reported = false; /* this outage has been logged already */
    for (;;)
    {
        const esp_err_t e = bus_up();
        bool up = false;
        if (e != ESP_OK)
        {
            (void)snprintf(why, sizeof why, "I2C bus: %s", esp_err_to_name(e));
        }
        else
        {
            up = find_chip(why, sizeof why) && configure(why, sizeof why);
        }
        if (!up)
        {
            if (!reported)
            {
                report("not available, retrying every second", why);
                reported = true;
            }
            vTaskDelay(pdMS_TO_TICKS(IMU_RETRY_MS));
            continue;
        }

        char msg[48];
        (void)snprintf(msg, sizeof msg, "IMU up: LSM6DSV at 0x%02X", (unsigned)s_imu_addr);
        ESP_LOGI(TAG, "%s", msg);
        pi_link_log(msg);
        reported = false;

        stream(why, sizeof why);

        app_lock();
        br_set_imu_absent(&g_bridge);
        app_unlock();
        report("lost", why);
        /* Clock out a slave that may be holding SDA low mid-byte, then start
         * again from the probe. */
        (void)i2c_master_bus_reset(s_bus);
        vTaskDelay(pdMS_TO_TICKS(IMU_RETRY_MS));
    }
}

/* ---- API ------------------------------------------------------------------------------- */

void imu_start(void)
{
    if (!lsm6dsv_axes_valid(&lsm6dsv_body_axes))
    {
        /* A build-time mistake in lsm6dsv.c. Unlike a bad joint map it can't
         * move a motor, so run without the IMU rather than refuse to boot. */
        ESP_LOGE(TAG, "axis map in lsm6dsv.c is not a rotation: IMU off");
        pi_link_log("IMU off: the axis map in lsm6dsv.c is not a rotation");
        return;
    }
    esp_log_level_set("i2c.master", ESP_LOG_NONE); /* see the file comment */
    if (xTaskCreate(imu_task, "imu", IMU_STACK_BYTES, NULL, PRIO_IMU, &s_task) != pdPASS)
    {
        s_task = NULL;
        ESP_LOGE(TAG, "IMU task not created: running without the IMU");
        pi_link_log("IMU off: task not created");
    }
}

void imu_kick(void)
{
    if (s_task != NULL)
    {
        xTaskNotifyGive(s_task);
    }
}
