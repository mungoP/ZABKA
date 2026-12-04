/**
 * @file test_main.c
 * @brief Config record: CRC, serialisation, validation, page alternation and
 *        power-cut / ECC behaviour, against a fake 2 x 2 KB flash that follows
 *        RM0440 Section 5.3.7 (64-bit programming into erased memory only).
 */
#include <string.h>

#include "control/mc_config.h"
#include "unity.h"

#define PAGE_SIZE 2048U

typedef struct
{
    uint8_t mem[MC_CFG_PAGES][PAGE_SIZE];
    bool ecc_bad[MC_CFG_PAGES]; /* reading the record area raises ECCD */
    int program_budget;         /* double words left before a "power cut" (-1 = unlimited) */
    bool erase_fails;
    int erases[MC_CFG_PAGES];
    int programs;
} flash_t;

static flash_t fl;

static bool f_read(void *ctx, uint32_t page, uint32_t off, void *buf, uint32_t len)
{
    (void)ctx;
    if (page >= MC_CFG_PAGES || off + len > PAGE_SIZE || fl.ecc_bad[page])
    {
        return false;
    }
    memcpy(buf, &fl.mem[page][off], len);
    return true;
}

static bool f_erase(void *ctx, uint32_t page)
{
    (void)ctx;
    if (page >= MC_CFG_PAGES || fl.erase_fails)
    {
        return false;
    }
    memset(fl.mem[page], 0xFF, PAGE_SIZE);
    fl.ecc_bad[page] = false;
    fl.erases[page]++;
    return true;
}

static bool f_program(void *ctx, uint32_t page, uint32_t off, const void *buf, uint32_t len)
{
    (void)ctx;
    if (page >= MC_CFG_PAGES || (off % 8U) != 0U || (len % 8U) != 0U || off + len > PAGE_SIZE)
    {
        return false; /* PGAERR / SIZERR */
    }
    const uint8_t *src = (const uint8_t *)buf;
    for (uint32_t dw = 0; dw < len; dw += 8U)
    {
        for (uint32_t b = 0; b < 8U; b++)
        {
            if (fl.mem[page][off + dw + b] != 0xFF)
            {
                return false; /* PROGERR: not erased */
            }
        }
        if (fl.program_budget == 0)
        {
            /* Power cut in the middle of this double word: half-written bits,
             * which the ECC then flags on read. */
            fl.mem[page][off + dw] = 0x00;
            fl.ecc_bad[page] = true;
            return false;
        }
        if (fl.program_budget > 0)
        {
            fl.program_budget--;
        }
        memcpy(&fl.mem[page][off + dw], &src[dw], 8U);
        fl.programs++;
    }
    return true;
}

static const mc_flash_ops_t ops = {.read = f_read, .erase = f_erase, .program = f_program, .ctx = 0};

static mc_config_t configured(uint8_t node)
{
    mc_config_t c;
    mc_config_defaults(&c);
    c.configured = true;
    c.node_id = node;
    c.variant = ZC_VARIANT_240KV;
    c.gear_ratio = 20.0f;
    c.calibrated = true;
    c.pole_pairs = 14;
    c.enc_dir = -1;
    c.enc_offset_rad = 1.25f;
    c.r_phase_ohm = 0.077f;
    c.l_phase_h = 35e-6f;
    return c;
}

void setUp(void)
{
    memset(&fl, 0xFF, sizeof fl.mem);
    memset(fl.ecc_bad, 0, sizeof fl.ecc_bad);
    memset(fl.erases, 0, sizeof fl.erases);
    fl.program_budget = -1;
    fl.erase_fails = false;
    fl.programs = 0;
}

void tearDown(void) {}

static void test_config_store_crc32_check_value(void)
{
    /* The standard CRC-32 check value. */
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926UL, mc_crc32("123456789", 9));
    TEST_ASSERT_EQUAL_HEX32(0x00000000UL, mc_crc32("", 0));
}

static void test_config_store_record_layout(void)
{
    TEST_ASSERT_EQUAL_UINT32(0U, MC_CFG_RECORD_SIZE % 8U);
    uint8_t rec[MC_CFG_RECORD_SIZE];
    const mc_config_t c = configured(3);
    mc_config_serialize(&c, 7, rec);
    TEST_ASSERT_EQUAL_HEX8('Z', rec[0]);
    TEST_ASSERT_EQUAL_HEX8('B', rec[1]);
    TEST_ASSERT_EQUAL_HEX8('K', rec[2]);
    TEST_ASSERT_EQUAL_HEX8('C', rec[3]);
    mc_config_t back;
    TEST_ASSERT_TRUE(mc_config_parse(rec, &back));
    TEST_ASSERT_EQUAL_UINT32(7, back.seq);
    TEST_ASSERT_EQUAL_UINT8(3, back.node_id);
    TEST_ASSERT_EQUAL_INT(ZC_VARIANT_240KV, back.variant);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, back.gear_ratio);
    TEST_ASSERT_TRUE(back.configured && back.calibrated);
    TEST_ASSERT_FALSE(back.motor_ntc_fitted);
    TEST_ASSERT_EQUAL_UINT8(14, back.pole_pairs);
    TEST_ASSERT_EQUAL_INT8(-1, back.enc_dir);
    TEST_ASSERT_EQUAL_FLOAT(1.25f, back.enc_offset_rad);
    TEST_ASSERT_EQUAL_FLOAT(0.077f, back.r_phase_ohm);
    TEST_ASSERT_EQUAL_FLOAT(35e-6f, back.l_phase_h);
}

static void test_config_store_parse_rejects_any_bit_flip(void)
{
    uint8_t rec[MC_CFG_RECORD_SIZE];
    const mc_config_t c = configured(3);
    mc_config_serialize(&c, 7, rec);
    mc_config_t back;
    for (uint32_t byte = 0; byte < MC_CFG_RECORD_SIZE; byte++)
    {
        for (int bit = 0; bit < 8; bit++)
        {
            rec[byte] ^= (uint8_t)(1U << bit);
            TEST_ASSERT_FALSE(mc_config_parse(rec, &back));
            rec[byte] ^= (uint8_t)(1U << bit);
        }
    }
    TEST_ASSERT_TRUE(mc_config_parse(rec, &back));
}

static void test_config_store_validation(void)
{
    mc_config_t c;
    mc_config_defaults(&c);
    TEST_ASSERT_TRUE(mc_config_valid(&c));
    TEST_ASSERT_FALSE(c.configured);
    TEST_ASSERT_EQUAL_UINT8(ZC_NODE_SETUP, c.node_id);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, c.gear_ratio);
    TEST_ASSERT_FALSE(c.motor_ntc_fitted);

    c = configured(3);
    TEST_ASSERT_TRUE(mc_config_valid(&c));
    c.node_id = 15; /* setup ID while configured */
    TEST_ASSERT_FALSE(mc_config_valid(&c));
    c = configured(3);
    c.enc_dir = 0;
    TEST_ASSERT_FALSE(mc_config_valid(&c));
    c = configured(3);
    c.r_phase_ohm = -1.0f;
    TEST_ASSERT_FALSE(mc_config_valid(&c));
    c = configured(3);
    c.gear_ratio = 0.5f;
    TEST_ASSERT_FALSE(mc_config_valid(&c));
    c = configured(3);
    c.variant = (zc_variant_t)5;
    TEST_ASSERT_FALSE(mc_config_valid(&c));
}

static void test_config_store_blank_flash_gives_defaults(void)
{
    mc_config_t c = configured(9);
    TEST_ASSERT_FALSE(mc_config_load(&ops, &c));
    TEST_ASSERT_FALSE(c.configured);
    TEST_ASSERT_FALSE(c.calibrated);
    TEST_ASSERT_EQUAL_UINT8(ZC_NODE_SETUP, c.node_id);
}

static void test_config_store_pages_alternate(void)
{
    mc_config_t c = configured(1);
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c));
    TEST_ASSERT_EQUAL_UINT32(1, c.seq);
    TEST_ASSERT_EQUAL_INT(1, fl.erases[0]);
    TEST_ASSERT_EQUAL_INT(0, fl.erases[1]);

    c.node_id = 2;
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c));
    TEST_ASSERT_EQUAL_UINT32(2, c.seq);
    TEST_ASSERT_EQUAL_INT(1, fl.erases[1]);

    c.node_id = 3;
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c));
    TEST_ASSERT_EQUAL_UINT32(3, c.seq);
    TEST_ASSERT_EQUAL_INT(2, fl.erases[0]);

    mc_config_t loaded;
    TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
    TEST_ASSERT_EQUAL_UINT8(3, loaded.node_id);
    TEST_ASSERT_EQUAL_UINT32(3, loaded.seq);
}

static void test_config_store_power_cut_keeps_previous_record(void)
{
    mc_config_t c = configured(4);
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c)); /* page 0, seq 1 */
    c.node_id = 5;
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c)); /* page 1, seq 2 */

    /* Every possible cut point while writing seq 3 to page 0. */
    for (int budget = 0; budget < (int)(MC_CFG_RECORD_SIZE / 8U); budget++)
    {
        mc_config_t attempt = c;
        attempt.node_id = 6;
        fl.program_budget = budget;
        TEST_ASSERT_FALSE(mc_config_save(&ops, &attempt));
        fl.program_budget = -1;
        mc_config_t loaded;
        TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
        TEST_ASSERT_EQUAL_UINT8(5, loaded.node_id);
        TEST_ASSERT_EQUAL_UINT32(2, loaded.seq);
    }
    /* After the cut, the next save succeeds and wins. */
    mc_config_t again = c;
    again.node_id = 7;
    TEST_ASSERT_TRUE(mc_config_save(&ops, &again));
    mc_config_t loaded;
    TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
    TEST_ASSERT_EQUAL_UINT8(7, loaded.node_id);
    TEST_ASSERT_EQUAL_UINT32(3, loaded.seq);
}

static void test_config_store_power_cut_during_erase(void)
{
    mc_config_t c = configured(4);
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c)); /* page 0 */
    /* A cut during erase leaves the target page partly erased: junk. */
    memset(fl.mem[1], 0xA5, 100);
    mc_config_t loaded;
    TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
    TEST_ASSERT_EQUAL_UINT8(4, loaded.node_id);
    fl.erase_fails = true;
    c.node_id = 8;
    TEST_ASSERT_FALSE(mc_config_save(&ops, &c));
    TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
    TEST_ASSERT_EQUAL_UINT8(4, loaded.node_id);
}

static void test_config_store_ecc_error_on_newest_falls_back(void)
{
    mc_config_t c = configured(4);
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c)); /* page 0, seq 1 */
    c.node_id = 5;
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c)); /* page 1, seq 2 */
    fl.ecc_bad[1] = true;
    mc_config_t loaded;
    TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
    TEST_ASSERT_EQUAL_UINT8(4, loaded.node_id);
    /* The next save goes to the unreadable page (it is not the newest valid). */
    c.node_id = 6;
    TEST_ASSERT_TRUE(mc_config_save(&ops, &c));
    TEST_ASSERT_EQUAL_UINT32(2, c.seq);
    TEST_ASSERT_TRUE(mc_config_load(&ops, &loaded));
    TEST_ASSERT_EQUAL_UINT8(6, loaded.node_id);
}

static void test_config_store_refuses_invalid_config(void)
{
    mc_config_t c = configured(4);
    c.pole_pairs = 0;
    TEST_ASSERT_FALSE(mc_config_save(&ops, &c));
    TEST_ASSERT_EQUAL_INT(0, fl.erases[0] + fl.erases[1]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_config_store_crc32_check_value);
    RUN_TEST(test_config_store_record_layout);
    RUN_TEST(test_config_store_parse_rejects_any_bit_flip);
    RUN_TEST(test_config_store_validation);
    RUN_TEST(test_config_store_blank_flash_gives_defaults);
    RUN_TEST(test_config_store_pages_alternate);
    RUN_TEST(test_config_store_power_cut_keeps_previous_record);
    RUN_TEST(test_config_store_power_cut_during_erase);
    RUN_TEST(test_config_store_ecc_error_on_newest_falls_back);
    RUN_TEST(test_config_store_refuses_invalid_config);
    return UNITY_END();
}
