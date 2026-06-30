#include "can_drv.h"
#include "main.h"

/* 鈹€鈹€ 寮曠敤 CubeMX 鐢熸垚鐨� CAN1 鍙ユ焺 (瀹氫箟鍦� can.c) 鈹€鈹€ */
extern CAN_HandleTypeDef hcan1;

/* 鈹€鈹€ 鐢ㄦ埛娉ㄥ唽鐨勬帴鏀跺洖璋冩寚閽� (鍒濆�嬩负绌�) 鈹€鈹€ */
static CAN_RxCallback userRxCallback = NULL;

/* 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺�
 * CAN 纭�浠跺垵濮嬪寲: 婊ゆ尝鍣� + 鍚�鍔� + 涓�鏂�浣胯兘
 * 蹇呴』鍦� MX_CAN1_Init() 涔嬪悗璋冪敤 (纭�淇� CAN 鏃堕挓鍜� GPIO 宸查厤缃�)
 * 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺� */
void CAN_Init(void)
{
    /* 鈹€鈹€ 1. 閰嶇疆鎺ユ敹婊ゆ尝鍣� 鈹€鈹€
     * Mask 鍏� 0 鈫� 鎺ユ敹鎵€鏈夋爣鍑嗗抚
     * 濡傞渶鍙�鎺ユ敹鐢垫満鍙嶉�堝抚 (0x205~0x20C)锛屽彲灏� Mask 鏀逛负 0x7F0,
     * FilterId 鏀逛负 0x204 << 5 (32 浣嶅垪琛ㄦā寮忎笅)
     */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank           = 0;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000;
    filter.FilterIdLow          = 0x0000;
    filter.FilterMaskIdHigh     = 0x0000;
    filter.FilterMaskIdLow      = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan1, &filter);

    /* 鈹€鈹€ 2. 鍚�鍔� CAN 澶栬�� (杩涘叆 NORMAL 妯″紡) 鈹€鈹€ */
    HAL_CAN_Start(&hcan1);

    /* 鈹€鈹€ 3. 婵€娲� FIFO0 娑堟伅鎸傝捣涓�鏂� 鈹€鈹€
     * 鍙�鏈夎皟鐢ㄤ簡姝ゅ嚱鏁帮紝鏀跺埌甯ф墠浼氳Е鍙�
     * HAL_CAN_RxFifo0MsgPendingCallback
     */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* 鈹€鈹€ 4. 閰嶇疆涓�鏂�浼樺厛绾у苟浣胯兘 鈹€鈹€
     * 浼樺厛绾� 5: 鍙�鏍规嵁闇€瑕佽皟鏁� (0 鏈€楂�, 15 鏈€浣�)
     */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
}

/* 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺�
 * 娉ㄥ唽/鍒囨崲鐢ㄦ埛鍥炶皟鍑芥暟
 * 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺� */
void CAN_RegisterRxCallback(CAN_RxCallback rxCallback)
{
    userRxCallback = rxCallback;
}

/* 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺�
 * 鍙戦€佷竴甯ф爣鍑嗘暟鎹�甯�
 * 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺� */
HAL_StatusTypeDef CAN_SendData(uint32_t stdId, uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef txHeader = {0};
    uint32_t mailbox = 0;

    txHeader.StdId = stdId;
    txHeader.IDE   = CAN_ID_STD;
    txHeader.RTR   = CAN_RTR_DATA;
    txHeader.DLC   = dlc;

    return HAL_CAN_AddTxMessage(&hcan1, &txHeader, data, &mailbox);
}

/* 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺�
 * HAL 搴� CAN FIFO0 鎺ユ敹涓�鏂�鍥炶皟 (__weak 閲嶅啓)
 *
 * 璋冪敤閾�:
 *   CAN1_RX0_IRQHandler (stm32f4xx_it.c)
 *     鈫� HAL_CAN_IRQHandler
 *       鈫� HAL_CAN_RxFifo0MsgPendingCallback  鈫� 鏈�鍑芥暟
 *         鈫� userRxCallback (鈫� Motor_RxCallback)
 *
 * 娉ㄦ剰: 鏈�鍑芥暟鍦ㄤ腑鏂�涓婁笅鏂囦腑鎵ц�岋紒
 * 鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺愨晲鈺� */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* 鍙�澶勭悊 CAN1 */
    if (hcan->Instance != CAN1) return;

    CAN_RxHeaderTypeDef rxHeader = {0};
    uint8_t data[8] = {0};

    /* 浠� FIFO0 璇诲彇涓€甯� */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, data) != HAL_OK)
        return;

    /* 鍙�澶勭悊鏍囧噯鏁版嵁甯� (杩囨护杩滅▼甯у拰鎵╁睍甯�) */
    if (rxHeader.IDE != CAN_ID_STD) return;
    if (rxHeader.RTR != CAN_RTR_DATA) return;

    /* 璋冪敤鐢ㄦ埛娉ㄥ唽鐨勫洖璋冿紝灏嗗抚鍐呭�逛紶閫掑埌涓婂眰 */
    if (userRxCallback)
        userRxCallback(rxHeader.StdId, data, rxHeader.DLC);
}
