#include "control/stspin32g4.h"

#include <stddef.h>

static bool rd(const stspin_bus_t *bus, uint8_t reg, uint8_t *v)
{
    return bus->read(bus->ctx, reg, v);
}

static bool wr(const stspin_bus_t *bus, uint8_t reg, uint8_t v)
{
    return bus->write(bus->ctx, reg, v);
}

stspin_result_t stspin_read_status(const stspin_bus_t *bus, uint8_t *status)
{
    return rd(bus, STSPIN_REG_STATUS, status) ? STSPIN_OK : STSPIN_ERR_BUS;
}

stspin_result_t stspin_force_outputs_low(const stspin_bus_t *bus)
{
    uint8_t status = 0U;
    if (!wr(bus, STSPIN_REG_LOCK, STSPIN_LOCK_UNLOCK) || !rd(bus, STSPIN_REG_STATUS, &status))
    {
        return STSPIN_ERR_BUS;
    }
    return (status & STSPIN_STATUS_LOCK) == 0U ? STSPIN_OK : STSPIN_ERR_UNLOCK;
}

stspin_result_t stspin_lock(const stspin_bus_t *bus)
{
    uint8_t status = 0U;
    if (!wr(bus, STSPIN_REG_LOCK, STSPIN_LOCK_LOCK) || !rd(bus, STSPIN_REG_STATUS, &status))
    {
        return STSPIN_ERR_BUS;
    }
    return (status & STSPIN_STATUS_LOCK) != 0U ? STSPIN_OK : STSPIN_ERR_RELOCK;
}

stspin_result_t stspin_clear_faults(const stspin_bus_t *bus, uint8_t *status_out)
{
    uint8_t status = 0U;
    if (!wr(bus, STSPIN_REG_CLEAR, STSPIN_CMD_VALUE) || !rd(bus, STSPIN_REG_STATUS, &status))
    {
        return STSPIN_ERR_BUS;
    }
    if (status_out != NULL)
    {
        *status_out = status;
    }
    return (status & STSPIN_STATUS_FAULTS) == 0U ? STSPIN_OK : STSPIN_ERR_FAULT_ACTIVE;
}

static bool write_verify(const stspin_bus_t *bus, uint8_t reg, uint8_t value, stspin_result_t *err)
{
    uint8_t back = 0U;
    if (!wr(bus, reg, value) || !rd(bus, reg, &back))
    {
        *err = STSPIN_ERR_BUS;
        return false;
    }
    if (back != value)
    {
        *err = STSPIN_ERR_VERIFY;
        return false;
    }
    return true;
}

stspin_result_t stspin_init(const stspin_bus_t *bus, uint8_t *status_out)
{
    uint8_t status = 0U;
    stspin_result_t err = STSPIN_OK;

    /* 1. Is it there at all? (No ACK without VM: the driver logic runs from
     *    the internal regulators, DS13630 Section 5.1.) */
    if (!rd(bus, STSPIN_REG_STATUS, &status))
    {
        return STSPIN_ERR_BUS;
    }

    /* 2. Unlock. From here until step 4 the outputs are forced low
     *    (Table 23), so nothing below can switch a MOSFET. */
    if (!wr(bus, STSPIN_REG_LOCK, STSPIN_LOCK_UNLOCK) || !rd(bus, STSPIN_REG_STATUS, &status))
    {
        err = STSPIN_ERR_BUS;
        goto fail;
    }
    if ((status & STSPIN_STATUS_LOCK) != 0U)
    {
        err = STSPIN_ERR_UNLOCK;
        goto fail;
    }

    /* 3. Protected registers, explicit values, read back.
     *    ILOCK = DTMIN = 1, VCC_VAL = 00 (8 V) by construction. */
    if (!write_verify(bus, STSPIN_REG_POWMNG, STSPIN_POWMNG_VALUE, &err) ||
        !write_verify(bus, STSPIN_REG_LOGIC, STSPIN_LOGIC_VALUE, &err) ||
        !write_verify(bus, STSPIN_REG_NFAULT, STSPIN_NFAULT_VALUE, &err) ||
        !write_verify(bus, STSPIN_REG_STBY, STSPIN_STBY_VALUE, &err))
    {
        goto fail;
    }

    /* 4. Lock again. */
    err = stspin_lock(bus);
    if (err != STSPIN_OK)
    {
        goto fail;
    }

    /* 5. READY is not protected (Table 19). */
    if (!write_verify(bus, STSPIN_REG_READY, STSPIN_READY_VALUE, &err))
    {
        goto fail;
    }

    /* 6-7. Clear the latched power-up RESET (and any VDS) fault, then expect
     *      STATUS == LOCK only. */
    err = stspin_clear_faults(bus, &status);
    if (err == STSPIN_OK && !stspin_status_healthy(status))
    {
        err = STSPIN_ERR_RELOCK;
    }
    if (err == STSPIN_OK)
    {
        if (status_out != NULL)
        {
            *status_out = status;
        }
        return STSPIN_OK;
    }
    /* A fault is still active (THSD, UVLO) or the bus failed: fall through to
     * the unlock so the driver forces its outputs low, as documented. */

fail:
    /* Best effort: leave the driver unlocked so its outputs stay forced low. */
    (void)wr(bus, STSPIN_REG_LOCK, STSPIN_LOCK_UNLOCK);
    if (status_out != NULL)
    {
        *status_out = status;
    }
    return err;
}
