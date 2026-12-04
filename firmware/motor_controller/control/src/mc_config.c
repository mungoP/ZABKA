#include "control/mc_config.h"

#include <stddef.h>
#include <string.h>

#include "control/mc_board.h"
#include "control/mc_math.h"

/*
 * On-flash record, little endian, 48 bytes:
 *   0  u32 magic        4  u16 version     6  u16 size        8  u32 seq
 *  12  u8  node_id     13  u8  variant    14  u8  flags      15  u8  pole_pairs
 *  16  i8  enc_dir     17  u8[3] reserved (0)
 *  20  f32 gear_ratio  24  f32 enc_offset 28  f32 r_phase    32  f32 l_phase
 *  36  u32[2] reserved (0)
 *  44  u32 crc32 over bytes 0..43
 */
#define OFF_MAGIC   0U
#define OFF_VERSION 4U
#define OFF_SIZE    6U
#define OFF_SEQ     8U
#define OFF_NODE    12U
#define OFF_VARIANT 13U
#define OFF_FLAGS   14U
#define OFF_PP      15U
#define OFF_DIR     16U
#define OFF_GEAR    20U
#define OFF_OFFSET  24U
#define OFF_R       28U
#define OFF_L       32U
#define OFF_CRC     44U

#define FLAG_CONFIGURED 0x01U
#define FLAG_CALIBRATED 0x02U
#define FLAG_MOTOR_NTC  0x04U

#define DEFAULT_GEAR_RATIO 20.0f

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint32_t mc_crc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= p[i];
        for (int b = 0; b < 8; b++)
        {
            crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

void mc_config_defaults(mc_config_t *cfg)
{
    memset(cfg, 0, sizeof *cfg);
    cfg->seq = 0U;
    cfg->configured = false;
    cfg->node_id = ZC_NODE_SETUP;
    cfg->variant = ZC_VARIANT_170KV; /* lower current limits until told otherwise */
    cfg->gear_ratio = DEFAULT_GEAR_RATIO;
    cfg->motor_ntc_fitted = false;
    cfg->calibrated = false;
    cfg->pole_pairs = MC_EXPECTED_POLE_PAIRS;
    cfg->enc_dir = 1;
    cfg->enc_offset_rad = 0.0f;
    cfg->r_phase_ohm = 0.0f;
    cfg->l_phase_h = 0.0f;
}

bool mc_config_valid(const mc_config_t *cfg)
{
    if ((unsigned)cfg->variant >= (unsigned)ZC_VARIANT_COUNT)
    {
        return false;
    }
    if (!(cfg->gear_ratio >= 1.0f && cfg->gear_ratio <= 100.0f))
    {
        return false;
    }
    if (cfg->configured ? (cfg->node_id < ZC_NODE_MIN || cfg->node_id > ZC_NODE_MAX)
                        : (cfg->node_id != ZC_NODE_SETUP))
    {
        return false;
    }
    if (cfg->calibrated)
    {
        if (cfg->pole_pairs < 1U || cfg->pole_pairs > 50U || (cfg->enc_dir != 1 && cfg->enc_dir != -1) ||
            !(cfg->enc_offset_rad >= -MC_PI && cfg->enc_offset_rad <= MC_PI) ||
            !(cfg->r_phase_ohm > 0.001f && cfg->r_phase_ohm < 10.0f) ||
            !(cfg->l_phase_h > 1.0e-6f && cfg->l_phase_h < 0.01f))
        {
            return false;
        }
    }
    return true;
}

void mc_config_serialize(const mc_config_t *cfg, uint32_t seq, uint8_t out[MC_CFG_RECORD_SIZE])
{
    memset(out, 0, MC_CFG_RECORD_SIZE);
    put_u32(&out[OFF_MAGIC], MC_CFG_MAGIC);
    out[OFF_VERSION] = (uint8_t)MC_CFG_VERSION;
    out[OFF_VERSION + 1U] = (uint8_t)(MC_CFG_VERSION >> 8);
    out[OFF_SIZE] = (uint8_t)MC_CFG_RECORD_SIZE;
    out[OFF_SIZE + 1U] = 0U;
    put_u32(&out[OFF_SEQ], seq);
    out[OFF_NODE] = cfg->node_id;
    out[OFF_VARIANT] = (uint8_t)cfg->variant;
    out[OFF_FLAGS] = (uint8_t)((cfg->configured ? FLAG_CONFIGURED : 0U) | (cfg->calibrated ? FLAG_CALIBRATED : 0U) |
                               (cfg->motor_ntc_fitted ? FLAG_MOTOR_NTC : 0U));
    out[OFF_PP] = cfg->pole_pairs;
    out[OFF_DIR] = (uint8_t)cfg->enc_dir;
    zc_put_f32(&out[OFF_GEAR], cfg->gear_ratio);
    zc_put_f32(&out[OFF_OFFSET], cfg->enc_offset_rad);
    zc_put_f32(&out[OFF_R], cfg->r_phase_ohm);
    zc_put_f32(&out[OFF_L], cfg->l_phase_h);
    put_u32(&out[OFF_CRC], mc_crc32(out, OFF_CRC));
}

bool mc_config_parse(const uint8_t in[MC_CFG_RECORD_SIZE], mc_config_t *cfg)
{
    if (get_u32(&in[OFF_MAGIC]) != MC_CFG_MAGIC || zc_get_u16(&in[OFF_VERSION]) != MC_CFG_VERSION ||
        zc_get_u16(&in[OFF_SIZE]) != MC_CFG_RECORD_SIZE || get_u32(&in[OFF_CRC]) != mc_crc32(in, OFF_CRC))
    {
        return false;
    }
    const uint8_t flags = in[OFF_FLAGS];
    if ((flags & (uint8_t)~(FLAG_CONFIGURED | FLAG_CALIBRATED | FLAG_MOTOR_NTC)) != 0U)
    {
        return false;
    }
    mc_config_t c;
    mc_config_defaults(&c);
    c.seq = get_u32(&in[OFF_SEQ]);
    c.node_id = in[OFF_NODE];
    c.variant = (zc_variant_t)in[OFF_VARIANT];
    c.configured = (flags & FLAG_CONFIGURED) != 0U;
    c.calibrated = (flags & FLAG_CALIBRATED) != 0U;
    c.motor_ntc_fitted = (flags & FLAG_MOTOR_NTC) != 0U;
    c.pole_pairs = in[OFF_PP];
    c.enc_dir = (int8_t)in[OFF_DIR];
    c.gear_ratio = zc_get_f32(&in[OFF_GEAR]);
    c.enc_offset_rad = zc_get_f32(&in[OFF_OFFSET]);
    c.r_phase_ohm = zc_get_f32(&in[OFF_R]);
    c.l_phase_h = zc_get_f32(&in[OFF_L]);
    if (c.seq == 0U || !mc_config_valid(&c))
    {
        return false;
    }
    *cfg = c;
    return true;
}

/* Read and parse one page; false if unreadable (ECC) or invalid. */
static bool load_page(const mc_flash_ops_t *ops, uint32_t page, mc_config_t *out)
{
    uint8_t buf[MC_CFG_RECORD_SIZE];
    if (!ops->read(ops->ctx, page, 0U, buf, MC_CFG_RECORD_SIZE))
    {
        return false;
    }
    return mc_config_parse(buf, out);
}

/* Index of the page holding the newest valid record, or -1. */
static int newest_page(const mc_flash_ops_t *ops, mc_config_t *newest)
{
    mc_config_t c[MC_CFG_PAGES];
    bool ok[MC_CFG_PAGES];
    memset(c, 0, sizeof c);
    for (uint32_t p = 0; p < MC_CFG_PAGES; p++)
    {
        ok[p] = load_page(ops, p, &c[p]);
    }
    int best = -1;
    for (uint32_t p = 0; p < MC_CFG_PAGES; p++)
    {
        if (ok[p] && (best < 0 || c[p].seq > c[best].seq))
        {
            best = (int)p;
        }
    }
    if (best >= 0 && newest != NULL)
    {
        *newest = c[best];
    }
    return best;
}

bool mc_config_load(const mc_flash_ops_t *ops, mc_config_t *cfg)
{
    mc_config_t newest;
    if (newest_page(ops, &newest) < 0)
    {
        mc_config_defaults(cfg);
        return false;
    }
    *cfg = newest;
    return true;
}

bool mc_config_save(const mc_flash_ops_t *ops, mc_config_t *cfg)
{
    if (!mc_config_valid(cfg))
    {
        return false;
    }
    mc_config_t newest;
    const int cur = newest_page(ops, &newest);
    const uint32_t target = (cur == 0) ? 1U : 0U;
    const uint32_t base_seq = (cur >= 0) ? newest.seq : 0U;
    if (base_seq == 0xFFFFFFFFUL)
    {
        return false; /* 4 billion writes: will not happen, but never wrap */
    }
    const uint32_t seq = base_seq + 1U;

    uint8_t rec[MC_CFG_RECORD_SIZE];
    mc_config_serialize(cfg, seq, rec);
    if (!ops->erase(ops->ctx, target) || !ops->program(ops->ctx, target, 0U, rec, MC_CFG_RECORD_SIZE))
    {
        return false;
    }

    uint8_t back[MC_CFG_RECORD_SIZE];
    if (!ops->read(ops->ctx, target, 0U, back, MC_CFG_RECORD_SIZE) || memcmp(back, rec, MC_CFG_RECORD_SIZE) != 0)
    {
        return false;
    }
    cfg->seq = seq;
    return true;
}
