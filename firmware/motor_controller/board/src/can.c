#include "board/can.h"

#include "fdcan.h"
#include "main.h"

#define CAN_IRQ_PRIORITY 2U

static board_can_rx_fn s_rx;

bool board_can_init(board_can_rx_fn rx)
{
    s_rx = rx;
    /* One range filter: function codes 0x00-0x0F (bridge -> board). Replies
     * from the other boards (0x100 and up) never reach the CPU. */
    FDCAN_FilterTypeDef f = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0U,
        .FilterType = FDCAN_FILTER_RANGE,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = 0x000U,
        .FilterID2 = 0x0FFU,
    };
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        return false;
    }
    NVIC_SetPriority(FDCAN1_IT0_IRQn, CAN_IRQ_PRIORITY);
    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    return true;
}

bool board_can_send(uint16_t id, const uint8_t *data, uint8_t dlc)
{
    FDCAN_TxHeaderTypeDef h = {
        .Identifier = id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = (uint32_t)dlc, /* FDCAN_DLC_BYTES_n == n for n <= 8 */
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0U,
    };
    /* The TX FIFO put index is shared state: keep the CAN ISR (and the 1 kHz
     * tick) out while queueing, but never the control ISR or the break. */
    const uint32_t old = __get_BASEPRI();
    __set_BASEPRI(CAN_IRQ_PRIORITY << (8U - __NVIC_PRIO_BITS));
    bool ok = false;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)
    {
        ok = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, (uint8_t *)(uintptr_t)data) == HAL_OK;
    }
    __set_BASEPRI(old);
    return ok;
}

void board_can_poll(void)
{
    /* Bus-off sets CCCR.INIT; clearing it starts the recovery sequence
     * (129 x 11 recessive bits), RM0440 Sections 44.3.4-44.3.5. */
    if ((FDCAN1->PSR & FDCAN_PSR_BO) != 0U && (FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

void FDCAN1_IT0_IRQHandler(void)
{
    FDCAN1->IR = FDCAN_IR_RF0N;
    FDCAN_RxHeaderTypeDef h;
    uint8_t data[8];
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, data) != HAL_OK)
        {
            break;
        }
        if (h.IdType == FDCAN_STANDARD_ID && h.RxFrameType == FDCAN_DATA_FRAME && s_rx != 0)
        {
            const uint8_t dlc = (uint8_t)(h.DataLength > 8U ? 8U : h.DataLength);
            s_rx((uint16_t)h.Identifier, data, dlc);
        }
    }
}
