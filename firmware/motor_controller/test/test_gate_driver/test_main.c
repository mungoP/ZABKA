/**
 * @file test_main.c
 * @brief STSPIN32G4 register sequence against a fake register file that models
 *        DS13630 Rev 3 Section 5.5: LOCK/NLOCK protection, outputs forced low
 *        while unlocked, CLEAR/RESET command registers, latched faults.
 */
#include <string.h>

#include "control/stspin32g4.h"
#include "unity.h"

/* ---- Fake driver ----------------------------------------------------------- */

typedef struct
{
    uint8_t reg[256];
    bool latched_reset; /* power-up RESET fault (latched) */
    bool latched_vds;   /* VDS fault (latched) */
    bool thsd;          /* live */
    bool uvlo;          /* live */
    bool nack;          /* bus dead (no VM) */
    int fail_after;     /* NACK every transfer after this many (-1 = never) */
    int nack_at;        /* NACK this one transfer only (0 = never) */
    int transfers;

    /* Write log. */
    uint8_t log_reg[64];
    uint8_t log_val[64];
    int n_log;

    /* Safety observations. */
    bool protected_written_while_locked;
    bool ilock_ever_cleared;
    bool vcc_ever_changed;
    bool outputs_enabled; /* gate outputs follow the inputs (locked) */
} fake_t;

static fake_t fk;

static bool unlocked(void)
{
    const uint8_t v = fk.reg[STSPIN_REG_LOCK];
    return (v & 0x0FU) == ((uint8_t)~(v >> 4) & 0x0FU);
}

static bool is_protected(uint8_t reg)
{
    return reg == STSPIN_REG_POWMNG || reg == STSPIN_REG_LOGIC || reg == STSPIN_REG_NFAULT ||
           reg == STSPIN_REG_STBY || reg == STSPIN_REG_RESET;
}

static void fake_power_up(void)
{
    memset(&fk, 0, sizeof fk);
    fk.fail_after = -1;
    fk.reg[STSPIN_REG_POWMNG] = 0x00;
    fk.reg[STSPIN_REG_LOGIC] = 0x73;
    fk.reg[STSPIN_REG_READY] = 0x09;
    fk.reg[STSPIN_REG_NFAULT] = 0x7F;
    fk.reg[STSPIN_REG_STBY] = 0x00;
    fk.reg[STSPIN_REG_LOCK] = 0x00;
    fk.latched_reset = true; /* "a RESET is done on power-up" (Section 5.5.1) */
}

static bool bus_alive(void)
{
    fk.transfers++;
    if (fk.nack)
    {
        return false;
    }
    if (fk.transfers == fk.nack_at)
    {
        return false;
    }
    return fk.fail_after < 0 || fk.transfers <= fk.fail_after;
}

static bool fake_read(void *ctx, uint8_t reg, uint8_t *v)
{
    (void)ctx;
    if (!bus_alive())
    {
        return false;
    }
    if (reg == STSPIN_REG_STATUS)
    {
        *v = (uint8_t)((unlocked() ? 0U : STSPIN_STATUS_LOCK) | (fk.latched_reset ? STSPIN_STATUS_RESET : 0U) |
                       (fk.latched_vds ? STSPIN_STATUS_VDS_P : 0U) | (fk.thsd ? STSPIN_STATUS_THSD : 0U) |
                       (fk.uvlo ? STSPIN_STATUS_VCC_UVLO : 0U));
    }
    else if (reg == STSPIN_REG_CLEAR || reg == STSPIN_REG_RESET)
    {
        *v = 0xFF; /* command registers read 0xFF (Section 5.5.5.1) */
    }
    else
    {
        *v = fk.reg[reg];
    }
    return true;
}

static bool fake_write(void *ctx, uint8_t reg, uint8_t v)
{
    (void)ctx;
    if (!bus_alive())
    {
        return false;
    }
    if (fk.n_log < 64)
    {
        fk.log_reg[fk.n_log] = reg;
        fk.log_val[fk.n_log] = v;
        fk.n_log++;
    }
    if (is_protected(reg) && !unlocked())
    {
        fk.protected_written_while_locked = true;
        return true; /* write ignored, I2C still ACKs */
    }
    switch (reg)
    {
    case STSPIN_REG_CLEAR:
        if (v == 0xFF)
        {
            fk.latched_reset = false;
            fk.latched_vds = false;
        }
        break;
    case STSPIN_REG_RESET:
        if (v == 0xFF)
        {
            fake_power_up();
        }
        break;
    case STSPIN_REG_LOGIC:
        if ((v & STSPIN_LOGIC_ILOCK) == 0U)
        {
            fk.ilock_ever_cleared = true;
        }
        fk.reg[reg] = v;
        break;
    case STSPIN_REG_POWMNG:
        if ((v & STSPIN_POWMNG_VCC_VAL) != 0U)
        {
            fk.vcc_ever_changed = true;
        }
        fk.reg[reg] = v;
        break;
    default:
        fk.reg[reg] = v;
        break;
    }
    fk.outputs_enabled = !unlocked();
    return true;
}

static const stspin_bus_t bus = {.read = fake_read, .write = fake_write, .ctx = 0};

static int find_write(uint8_t reg, uint8_t val, int from)
{
    for (int k = from; k < fk.n_log; k++)
    {
        if (fk.log_reg[k] == reg && fk.log_val[k] == val)
        {
            return k;
        }
    }
    return -1;
}

void setUp(void)
{
    fake_power_up();
}

void tearDown(void) {}

/* ---- Tests ------------------------------------------------------------------- */

static void test_gate_driver_register_constants_match_datasheet(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x47, STSPIN_I2C_ADDR);
    TEST_ASSERT_EQUAL_HEX8(0x01, STSPIN_REG_POWMNG);
    TEST_ASSERT_EQUAL_HEX8(0x02, STSPIN_REG_LOGIC);
    TEST_ASSERT_EQUAL_HEX8(0x07, STSPIN_REG_READY);
    TEST_ASSERT_EQUAL_HEX8(0x08, STSPIN_REG_NFAULT);
    TEST_ASSERT_EQUAL_HEX8(0x09, STSPIN_REG_CLEAR);
    TEST_ASSERT_EQUAL_HEX8(0x0A, STSPIN_REG_STBY);
    TEST_ASSERT_EQUAL_HEX8(0x0B, STSPIN_REG_LOCK);
    TEST_ASSERT_EQUAL_HEX8(0x0C, STSPIN_REG_RESET);
    TEST_ASSERT_EQUAL_HEX8(0x80, STSPIN_REG_STATUS);
    /* Written values are the documented defaults: VCC 8 V, ILOCK = DTMIN = 1. */
    TEST_ASSERT_EQUAL_HEX8(0x00, STSPIN_POWMNG_VALUE);
    TEST_ASSERT_EQUAL_HEX8(0x73, STSPIN_LOGIC_VALUE);
    TEST_ASSERT_EQUAL_HEX8(0x7F, STSPIN_NFAULT_VALUE);
    TEST_ASSERT_EQUAL_HEX8(0x09, STSPIN_READY_VALUE);
    /* The unlock key satisfies LOCK[3:0] == ~NLOCK[7:4]; the lock key does not. */
    TEST_ASSERT_EQUAL_HEX8((uint8_t)~(STSPIN_LOCK_UNLOCK >> 4) & 0x0F, STSPIN_LOCK_UNLOCK & 0x0F);
    TEST_ASSERT_NOT_EQUAL((uint8_t)~(STSPIN_LOCK_LOCK >> 4) & 0x0F, STSPIN_LOCK_LOCK & 0x0F);
}

static void test_gate_driver_init_from_power_up(void)
{
    uint8_t status = 0;
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, &status));
    TEST_ASSERT_EQUAL_HEX8(STSPIN_STATUS_LOCK, status);
    TEST_ASSERT_FALSE(fk.latched_reset);
    TEST_ASSERT_TRUE(fk.outputs_enabled);
    TEST_ASSERT_FALSE(fk.protected_written_while_locked);
    TEST_ASSERT_FALSE(fk.ilock_ever_cleared);
    TEST_ASSERT_FALSE(fk.vcc_ever_changed);
    TEST_ASSERT_EQUAL_HEX8(0x73, fk.reg[STSPIN_REG_LOGIC]);
}

static void test_gate_driver_init_write_order(void)
{
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, NULL));
    const int unlock = find_write(STSPIN_REG_LOCK, STSPIN_LOCK_UNLOCK, 0);
    const int powmng = find_write(STSPIN_REG_POWMNG, STSPIN_POWMNG_VALUE, 0);
    const int logic = find_write(STSPIN_REG_LOGIC, STSPIN_LOGIC_VALUE, 0);
    const int nfault = find_write(STSPIN_REG_NFAULT, STSPIN_NFAULT_VALUE, 0);
    const int stby = find_write(STSPIN_REG_STBY, STSPIN_STBY_VALUE, 0);
    const int lock = find_write(STSPIN_REG_LOCK, STSPIN_LOCK_LOCK, unlock + 1);
    const int clear = find_write(STSPIN_REG_CLEAR, 0xFF, 0);
    TEST_ASSERT_TRUE(unlock >= 0);
    TEST_ASSERT_TRUE(unlock < powmng && unlock < logic && unlock < nfault && unlock < stby);
    TEST_ASSERT_TRUE(powmng < lock && logic < lock && nfault < lock && stby < lock);
    TEST_ASSERT_TRUE(lock < clear); /* clear last, with the registers locked */
    TEST_ASSERT_EQUAL_INT(-1, find_write(STSPIN_REG_RESET, 0xFF, 0));
}

static void test_gate_driver_init_restores_registers_after_mcu_only_reset(void)
{
    /* Previous firmware left the driver unlocked with odd settings and a VDS
     * latch; the MCU reset but the driver did not. */
    fk.latched_reset = false;
    fk.reg[STSPIN_REG_LOCK] = STSPIN_LOCK_UNLOCK;
    fk.reg[STSPIN_REG_LOGIC] = 0x7F; /* deglitch 2 us */
    fk.reg[STSPIN_REG_NFAULT] = 0x78;
    fk.reg[STSPIN_REG_POWMNG] = 0x00;
    fk.latched_vds = true;
    uint8_t status = 0;
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, &status));
    TEST_ASSERT_EQUAL_HEX8(STSPIN_LOGIC_VALUE, fk.reg[STSPIN_REG_LOGIC]);
    TEST_ASSERT_EQUAL_HEX8(STSPIN_NFAULT_VALUE, fk.reg[STSPIN_REG_NFAULT]);
    TEST_ASSERT_EQUAL_HEX8(STSPIN_STATUS_LOCK, status);
}

static void test_gate_driver_init_no_vm_reports_bus_error(void)
{
    fk.nack = true;
    TEST_ASSERT_EQUAL_INT(STSPIN_ERR_BUS, stspin_init(&bus, NULL));
}

static void test_gate_driver_init_bus_dies_midway_leaves_unlocked_attempt(void)
{
    fk.fail_after = 5; /* dies during the protected writes */
    TEST_ASSERT_EQUAL_INT(STSPIN_ERR_BUS, stspin_init(&bus, NULL));
    TEST_ASSERT_FALSE(fk.outputs_enabled); /* still unlocked: outputs forced low */
}

/* A single NACK on any transfer of the sequence, including those after the
 * relock, must end unlocked (outputs forced low) and report an error. */
static void test_gate_driver_init_single_nack_ends_unlocked(void)
{
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, NULL));
    const int total = fk.transfers;
    TEST_ASSERT_GREATER_THAN_INT(12, total);
    for (int n = 1; n <= total; n++)
    {
        fake_power_up();
        fk.nack_at = n;
        TEST_ASSERT_NOT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, NULL));
        TEST_ASSERT_FALSE_MESSAGE(fk.outputs_enabled, "outputs enabled after a failed init");
    }
}

static void test_gate_driver_init_reports_active_fault(void)
{
    fk.uvlo = true; /* VCC not up yet */
    uint8_t status = 0;
    TEST_ASSERT_EQUAL_INT(STSPIN_ERR_FAULT_ACTIVE, stspin_init(&bus, &status));
    TEST_ASSERT_BITS_HIGH(STSPIN_STATUS_VCC_UVLO, status);
    TEST_ASSERT_FALSE(fk.outputs_enabled); /* left unlocked */
    fk.uvlo = false;
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, &status));
}

static void test_gate_driver_force_low_then_relock(void)
{
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, NULL));
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_force_outputs_low(&bus));
    TEST_ASSERT_FALSE(fk.outputs_enabled);
    uint8_t status = 0;
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_read_status(&bus, &status));
    TEST_ASSERT_BITS_LOW(STSPIN_STATUS_LOCK, status);
    TEST_ASSERT_FALSE(stspin_status_healthy(status));
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_lock(&bus));
    TEST_ASSERT_TRUE(fk.outputs_enabled);
}

static void test_gate_driver_clear_latched_vds(void)
{
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_init(&bus, NULL));
    fk.latched_vds = true;
    uint8_t status = 0;
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_read_status(&bus, &status));
    TEST_ASSERT_FALSE(stspin_status_healthy(status));
    TEST_ASSERT_EQUAL_INT(STSPIN_OK, stspin_clear_faults(&bus, &status));
    TEST_ASSERT_TRUE(stspin_status_healthy(status));
    /* A live thermal shutdown cannot be cleared. */
    fk.thsd = true;
    TEST_ASSERT_EQUAL_INT(STSPIN_ERR_FAULT_ACTIVE, stspin_clear_faults(&bus, &status));
}

static void test_gate_driver_status_healthy(void)
{
    TEST_ASSERT_TRUE(stspin_status_healthy(0x80));
    TEST_ASSERT_FALSE(stspin_status_healthy(0x00)); /* unlocked */
    TEST_ASSERT_FALSE(stspin_status_healthy(0x88)); /* reset latched */
    TEST_ASSERT_FALSE(stspin_status_healthy(0x84)); /* VDS */
    TEST_ASSERT_FALSE(stspin_status_healthy(0x82)); /* THSD */
    TEST_ASSERT_FALSE(stspin_status_healthy(0x81)); /* UVLO */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_gate_driver_register_constants_match_datasheet);
    RUN_TEST(test_gate_driver_init_from_power_up);
    RUN_TEST(test_gate_driver_init_write_order);
    RUN_TEST(test_gate_driver_init_restores_registers_after_mcu_only_reset);
    RUN_TEST(test_gate_driver_init_no_vm_reports_bus_error);
    RUN_TEST(test_gate_driver_init_bus_dies_midway_leaves_unlocked_attempt);
    RUN_TEST(test_gate_driver_init_single_nack_ends_unlocked);
    RUN_TEST(test_gate_driver_init_reports_active_fault);
    RUN_TEST(test_gate_driver_force_low_then_relock);
    RUN_TEST(test_gate_driver_clear_latched_vds);
    RUN_TEST(test_gate_driver_status_healthy);
    return UNITY_END();
}
