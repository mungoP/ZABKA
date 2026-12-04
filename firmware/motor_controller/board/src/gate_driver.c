#include "board/gate_driver.h"

#include "i2c.h"
#include "main.h"

#define I2C_TIMEOUT_MS 2U

/* HAL wants the 7-bit address shifted left (DS13630 Table 16: 1000111b). */
#define ADDR8 ((uint16_t)(STSPIN_I2C_ADDR << 1))

static bool rd(void *ctx, uint8_t reg, uint8_t *value)
{
    (void)ctx;
    return HAL_I2C_Mem_Read(&hi2c3, ADDR8, reg, I2C_MEMADD_SIZE_8BIT, value, 1U, I2C_TIMEOUT_MS) == HAL_OK;
}

static bool wr(void *ctx, uint8_t reg, uint8_t value)
{
    (void)ctx;
    return HAL_I2C_Mem_Write(&hi2c3, ADDR8, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, I2C_TIMEOUT_MS) == HAL_OK;
}

const stspin_bus_t board_gate_driver_bus = {.read = rd, .write = wr, .ctx = 0};

bool board_gate_driver_ready_pin(void)
{
    return (GPIOE->IDR & GPIO_IDR_ID14) != 0U;
}
