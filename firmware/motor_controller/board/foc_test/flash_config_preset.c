/**
 * @file flash_config_preset.c
 * @brief FOC-test stand-in for board/src/flash_config.c: the two config "pages"
 *        live in RAM and start with a configured, calibrated record. The real
 *        config pages in flash are never read, erased or written.
 *
 * Preset: node 1, MAD 5008 170KV, no gearbox (ratio 1), 14 pole pairs (MAD
 * product page, README "Motor data"), encoder direction +1 and offset 0 (the
 * virtual encoder defines the frame, so these are arbitrary). R = 0.12 ohm per
 * phase from the 240 mOhm line-to-line figure. L is not published: 40 uH is a
 * deliberately low estimate, so if the real L is higher the current loop runs
 * below its 1 kHz design bandwidth rather than above it (Kp = L * 2*pi*BW).
 */
#include <string.h>

#include "board/flash_config.h"
#include "foc_test.h"
#include "zabka/can_protocol.h"

static uint8_t s_pages[MC_CFG_PAGES][MC_CFG_RECORD_SIZE];
static bool s_ready;

static void ensure_preset(void)
{
    if (s_ready)
    {
        return;
    }
    mc_config_t cfg;
    mc_config_defaults(&cfg);
    cfg.configured = true;
    cfg.node_id = FOC_TEST_NODE;
    cfg.variant = ZC_VARIANT_170KV;
    cfg.gear_ratio = 1.0f;
    cfg.motor_ntc_fitted = false;
    cfg.calibrated = true;
    cfg.pole_pairs = 14U;
    cfg.enc_dir = 1;
    cfg.enc_offset_rad = 0.0f;
    cfg.r_phase_ohm = 0.12f;
    cfg.l_phase_h = 40.0e-6f;
    mc_config_serialize(&cfg, 1U, s_pages[0]);
    memset(s_pages[1], 0xFF, MC_CFG_RECORD_SIZE);
    s_ready = true;
}

static bool args_ok(uint32_t page, uint32_t off, uint32_t len)
{
    return page < MC_CFG_PAGES && off <= MC_CFG_RECORD_SIZE && len <= MC_CFG_RECORD_SIZE - off;
}

static bool r_read(void *ctx, uint32_t page, uint32_t off, void *buf, uint32_t len)
{
    (void)ctx;
    ensure_preset();
    if (!args_ok(page, off, len))
    {
        return false;
    }
    memcpy(buf, &s_pages[page][off], len);
    return true;
}

static bool r_erase(void *ctx, uint32_t page)
{
    (void)ctx;
    ensure_preset();
    if (page >= MC_CFG_PAGES)
    {
        return false;
    }
    memset(s_pages[page], 0xFF, MC_CFG_RECORD_SIZE);
    return true;
}

static bool r_program(void *ctx, uint32_t page, uint32_t off, const void *buf, uint32_t len)
{
    (void)ctx;
    ensure_preset();
    if (!args_ok(page, off, len) || (off % 8U) != 0U || (len % 8U) != 0U)
    {
        return false;
    }
    memcpy(&s_pages[page][off], buf, len);
    return true;
}

const mc_flash_ops_t board_flash_config_ops = {.read = r_read, .erase = r_erase, .program = r_program, .ctx = 0};

bool board_flash_config_nmi(void)
{
    return false; /* no flash config pages in this image */
}
