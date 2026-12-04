#include "board/encoder.h"

#include "board/system.h"
#include "main.h"

/*
 * AS5047P datasheet v2-00, Figure 12: CSn falling to first CLK rising tL >= 350 ns,
 * last CLK falling to CSn rising tH >= tclk/2, CSn high between frames >= 350 ns.
 * SPI3 runs at 170 MHz / 32 = 5.3 MHz (mode 1, 16-bit, Core/Src/spi.c), within
 * the 10 MHz maximum. The next frame starts 50 us later, so tCSn is met.
 */
#define CS_SETUP_CYCLES 70U   /* 412 ns at 170 MHz */
#define CS_HOLD_CYCLES  20U   /* SCK is idle once BSY clears; a margin for tH */
#define XFER_TIMEOUT    4000U /* loop iterations, far beyond a 3 us frame */

void board_encoder_init(void)
{
    GPIOA->BSRR = GPIO_BSRR_BS15; /* CS idle high */
    LL_SPI_Enable(SPI3);          /* MX_SPI3_Init configures but does not enable */
}

uint16_t board_encoder_xfer(uint16_t cmd, bool *ok)
{
    *ok = false;
    GPIOA->BSRR = GPIO_BSRR_BR15;
    board_delay_cycles(CS_SETUP_CYCLES);
    *(volatile uint16_t *)&SPI3->DR = cmd; /* 16-bit access: one frame (FRXTH = 0) */
    uint32_t n = 0U;
    while ((SPI3->SR & SPI_SR_RXNE) == 0U && ++n < XFER_TIMEOUT)
    {
    }
    const uint16_t frame = *(volatile uint16_t *)&SPI3->DR;
    const bool got = n < XFER_TIMEOUT;
    n = 0U;
    while ((SPI3->SR & SPI_SR_BSY) != 0U && ++n < XFER_TIMEOUT)
    {
    }
    board_delay_cycles(CS_HOLD_CYCLES);
    GPIOA->BSRR = GPIO_BSRR_BS15;
    *ok = got;
    return frame;
}
