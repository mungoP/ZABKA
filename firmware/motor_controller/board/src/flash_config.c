#include "board/flash_config.h"

#include <string.h>

#include "board/system.h"
#include "main.h"

/* Linker symbols (STM32G431xx_FLASH.ld): config region start, 2 KB pages. */
extern const uint8_t _config_start[];

#define PAGE_SIZE   2048U
#define FIRST_PAGE  62U /* RM0440 Rev 9 Section 5.3.1, Table 28 */
#define FLASH_BASE_ADDR 0x08000000UL

static volatile bool s_ecc_hit;

bool board_flash_config_nmi(void)
{
    /* RM0440 Section 5.3.2: a double ECC error sets FLASH_ECCR.ECCD and raises
     * an NMI; ADDR_ECC holds the failing double word's offset. */
    const uint32_t eccr = FLASH->ECCR;
    if ((eccr & FLASH_ECCR_ECCD) == 0U)
    {
        return false;
    }
    const uint32_t addr = FLASH_BASE_ADDR + (eccr & FLASH_ECCR_ADDR_ECC);
    const uint32_t lo = (uint32_t)(uintptr_t)_config_start;
    if (addr < lo || addr >= lo + 2U * PAGE_SIZE)
    {
        return false;
    }
    FLASH->ECCR = eccr | FLASH_ECCR_ECCD; /* rc_w1 (Section 5.7.7) */
    s_ecc_hit = true;
    return true;
}

static bool f_read(void *ctx, uint32_t page, uint32_t off, void *buf, uint32_t len)
{
    (void)ctx;
    if (page >= MC_CFG_PAGES || off + len > PAGE_SIZE)
    {
        return false;
    }
    s_ecc_hit = false;
    memcpy(buf, &_config_start[page * PAGE_SIZE + off], len);
    __DSB();
    return !s_ecc_hit && (FLASH->ECCR & FLASH_ECCR_ECCD) == 0U;
}

static void flush_data_cache(void)
{
    /* The DCode cache may still hold the pre-erase contents (Section 5.3.4). */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __HAL_FLASH_DATA_CACHE_ENABLE();
}

static bool f_erase(void *ctx, uint32_t page)
{
    (void)ctx;
    if (page >= MC_CFG_PAGES)
    {
        return false;
    }
    FLASH_EraseInitTypeDef e = {
        .TypeErase = FLASH_TYPEERASE_PAGES,
        .Banks = FLASH_BANK_1,
        .Page = FIRST_PAGE + page,
        .NbPages = 1U,
    };
    uint32_t bad = 0U;
    /* The erase stalls every flash fetch, interrupts included, for ~22 ms
     * (Section 5.3.5): stretch the watchdog first. Only called in IDLE. */
    board_iwdg_long();
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    const bool ok = HAL_FLASHEx_Erase(&e, &bad) == HAL_OK && bad == 0xFFFFFFFFUL;
    HAL_FLASH_Lock();
    flush_data_cache();
    board_iwdg_normal();
    return ok;
}

static bool f_program(void *ctx, uint32_t page, uint32_t off, const void *buf, uint32_t len)
{
    (void)ctx;
    if (page >= MC_CFG_PAGES || (off % 8U) != 0U || (len % 8U) != 0U || off + len > PAGE_SIZE)
    {
        return false;
    }
    const uint32_t base = (uint32_t)(uintptr_t)_config_start + page * PAGE_SIZE + off;
    const uint8_t *src = (const uint8_t *)buf;
    bool ok = true;
    board_iwdg_long();
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    for (uint32_t k = 0; k < len && ok; k += 8U)
    {
        uint64_t dw;
        memcpy(&dw, &src[k], 8U);
        /* 64-bit programming only (Section 5.3.7). */
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, base + k, dw) == HAL_OK;
    }
    HAL_FLASH_Lock();
    flush_data_cache();
    board_iwdg_normal();
    return ok;
}

const mc_flash_ops_t board_flash_config_ops = {.read = f_read, .erase = f_erase, .program = f_program, .ctx = 0};
