/**
 * @file stspin32g4.h
 * @brief STSPIN32G4 gate-driver register map and configuration sequence.
 *
 * The register logic only; board/ supplies the I2C3 transfers. Everything here
 * comes from DS13630 Rev 3 (docs/datasheets/STSPIN32G4_datasheet.pdf):
 *  - I2C 7-bit address 1000111b = 0x47, up to 1 Mbit/s (Section 5.5.4, Table 16).
 *  - Registers (Section 5.5.5, Tables 17-25). POWMNG, LOGIC, NFAULT, STBY and
 *    RESET are protected: writable only while LOCK[3:0] == ~NLOCK[7:4], and
 *    while unlocked "all gate driver outputs are forced low" (Table 23,
 *    Section 5.5.5.3).
 *  - CLEAR and RESET accept only 0xFF and read back 0xFF (Section 5.5.5.1).
 *  - RESET and VDS faults latch; "As a RESET is done on power-up, a clearing of
 *    the faults is required to have the device operative" (Section 5.5.1).
 *  - The registers are NOT reset by an MCU reset (only by power-up or the RESET
 *    command), so after a watchdog reset the driver may still hold whatever the
 *    previous firmware wrote. The init sequence therefore writes every
 *    protected register explicitly and reads it back.
 *
 * Safety rules enforced here (roadmap, never relaxed in firmware):
 *  - ILOCK stays 1 (interlocking on, Section 5.2.1) and DTMIN stays 1.
 *  - VCC_VAL stays 00 (8 V, Table 17). 12 V is a bring-up stage-3 decision.
 */
#ifndef CONTROL_STSPIN32G4_H
#define CONTROL_STSPIN32G4_H

#include <stdbool.h>
#include <stdint.h>

#define STSPIN_I2C_ADDR 0x47U /**< 7-bit, Table 16 */

/* Register addresses (Tables 17-25). */
#define STSPIN_REG_POWMNG 0x01U /**< protected */
#define STSPIN_REG_LOGIC  0x02U /**< protected */
#define STSPIN_REG_READY  0x07U
#define STSPIN_REG_NFAULT 0x08U /**< protected */
#define STSPIN_REG_CLEAR  0x09U /**< command: 0xFF only */
#define STSPIN_REG_STBY   0x0AU /**< protected */
#define STSPIN_REG_LOCK   0x0BU
#define STSPIN_REG_RESET  0x0CU /**< protected command: 0xFF only */
#define STSPIN_REG_STATUS 0x80U /**< read only */

/* POWMNG (Table 17). */
#define STSPIN_POWMNG_REG3V3_DIS  0x40U
#define STSPIN_POWMNG_VCC_DIS     0x20U
#define STSPIN_POWMNG_STBY_REG_EN 0x10U
#define STSPIN_POWMNG_VCC_VAL     0x03U /**< 00 = 8 V, 01 = 10 V, 10 = 12 V, 11 = 15 V */

/* LOGIC (Table 18). Bits 6:4 read 1 by default and are written back as 1. */
#define STSPIN_LOGIC_RESERVED_ONES 0x70U
#define STSPIN_LOGIC_VDS_P_DEG     0x0CU /**< 00 = 6 us (default), 01 = 4, 10 = 3, 11 = 2 us */
#define STSPIN_LOGIC_DTMIN         0x02U
#define STSPIN_LOGIC_ILOCK         0x01U

/* READY (Table 19). */
#define STSPIN_READY_STBY_RDY     0x08U
#define STSPIN_READY_THSD_RDY     0x02U
#define STSPIN_READY_VCC_UVLO_RDY 0x01U

/* NFAULT (Table 20). Bits 6:3 read 1 by default and are written back as 1. */
#define STSPIN_NFAULT_RESERVED_ONES 0x78U
#define STSPIN_NFAULT_VDS_P_FLT     0x04U
#define STSPIN_NFAULT_THSD_FLT      0x02U
#define STSPIN_NFAULT_VCC_UVLO_FLT  0x01U

/* LOCK (Table 23): unlocked iff LOCK[3:0] == ~NLOCK[7:4]. */
#define STSPIN_LOCK_UNLOCK 0xF0U /**< NLOCK = 0xF, LOCK = 0x0 = ~0xF */
#define STSPIN_LOCK_LOCK   0x00U /**< NLOCK = 0x0, LOCK = 0x0 != ~0x0 */

#define STSPIN_CMD_VALUE 0xFFU /**< the only value CLEAR / RESET accept (Tables 21, 24) */

/* STATUS (Table 25). */
#define STSPIN_STATUS_LOCK     0x80U /**< 1 = protected registers locked */
#define STSPIN_STATUS_RESET    0x08U /**< registers were reset (power-up), latched */
#define STSPIN_STATUS_VDS_P    0x04U /**< VDS protection triggered, latched */
#define STSPIN_STATUS_THSD     0x02U /**< thermal shutdown */
#define STSPIN_STATUS_VCC_UVLO 0x01U /**< VCC undervoltage */
#define STSPIN_STATUS_FAULTS   (STSPIN_STATUS_RESET | STSPIN_STATUS_VDS_P | STSPIN_STATUS_THSD | STSPIN_STATUS_VCC_UVLO)

/**
 * Configuration written by stspin_init(). Every value is the datasheet default,
 * written explicitly so the state is known even after an MCU-only reset.
 */
#define STSPIN_POWMNG_VALUE 0x00U /**< buck on, LDO on, standby regulator off, VCC 8 V */
#define STSPIN_LOGIC_VALUE  (STSPIN_LOGIC_RESERVED_ONES | STSPIN_LOGIC_DTMIN | STSPIN_LOGIC_ILOCK) /**< 0x73, deglitch 6 us */
#define STSPIN_NFAULT_VALUE (STSPIN_NFAULT_RESERVED_ONES | STSPIN_NFAULT_VDS_P_FLT | STSPIN_NFAULT_THSD_FLT | STSPIN_NFAULT_VCC_UVLO_FLT) /**< 0x7F */
#define STSPIN_STBY_VALUE   0x00U /**< never request standby */
#define STSPIN_READY_VALUE  (STSPIN_READY_STBY_RDY | STSPIN_READY_VCC_UVLO_RDY) /**< 0x09, the default */

/** I2C access supplied by board/. Return false on NACK or timeout. */
typedef struct
{
    bool (*read)(void *ctx, uint8_t reg, uint8_t *value);
    bool (*write)(void *ctx, uint8_t reg, uint8_t value);
    void *ctx;
} stspin_bus_t;

typedef enum
{
    STSPIN_OK = 0,
    STSPIN_ERR_BUS,          /**< NACK/timeout: usually VM is off (I2C needs VM) */
    STSPIN_ERR_UNLOCK,       /**< STATUS.LOCK still 1 after writing the unlock key */
    STSPIN_ERR_VERIFY,       /**< a protected register read back wrong */
    STSPIN_ERR_RELOCK,       /**< STATUS.LOCK still 0 after locking */
    STSPIN_ERR_FAULT_ACTIVE, /**< a fault bit is still set after CLEAR */
} stspin_result_t;

/**
 * Full configuration sequence, from any prior driver state:
 *  1. read STATUS;  2. unlock (gates forced low while unlocked);
 *  3. write and verify POWMNG, LOGIC, NFAULT, STBY;  4. lock and verify;
 *  5. write and verify READY;  6. CLEAR = 0xFF;  7. read STATUS, expect only LOCK.
 * On any error it tries to leave the driver unlocked (outputs forced low).
 * Blocking I2C: call from thread context only, never from an ISR.
 * @param status_out last STATUS value read (may be NULL).
 */
stspin_result_t stspin_init(const stspin_bus_t *bus, uint8_t *status_out);

/** CLEAR = 0xFF, then read STATUS. STSPIN_ERR_FAULT_ACTIVE if a fault remains. */
stspin_result_t stspin_clear_faults(const stspin_bus_t *bus, uint8_t *status_out);

/** Unlock the protected registers so all six gate outputs are forced low.
 *  Used on entering FAULT, as a second, independent "all gates off". */
stspin_result_t stspin_force_outputs_low(const stspin_bus_t *bus);

/** Lock again (STATUS.LOCK = 1), e.g. before a FAULT-state phase short. */
stspin_result_t stspin_lock(const stspin_bus_t *bus);

/** Read STATUS. */
stspin_result_t stspin_read_status(const stspin_bus_t *bus, uint8_t *status);

/**
 * Classify a STATUS value read while the power stage should be usable.
 * @return true if STATUS is healthy: locked and no fault bit set.
 */
static inline bool stspin_status_healthy(uint8_t status)
{
    return (status & STSPIN_STATUS_LOCK) != 0U && (status & STSPIN_STATUS_FAULTS) == 0U;
}

#endif /* CONTROL_STSPIN32G4_H */
