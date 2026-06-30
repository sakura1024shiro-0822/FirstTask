#include "can_drv.h"
#include "main.h"

/* ── 引用 CubeMX 生成的 CAN1 句柄 (定义在 can.c) ── */
extern CAN_HandleTypeDef hcan1;

/* ── 用户注册的接收回调指针 (初始为空) ── */
static CAN_RxCallback userRxCallback = NULL;

/* ═══════════════════════════════════════════════════════════
 * CAN 硬件初始化: 滤波器 + 启动 + 中断使能
 * 必须在 MX_CAN1_Init() 之后调用 (确保 CAN 时钟和 GPIO 已配置)
 * ═══════════════════════════════════════════════════════════ */
void CAN_Init(void)
{
    /* ── 1. 配置接收滤波器 ──
     * Mask 全 0 → 接收所有标准帧
     * 如需只接收电机反馈帧 (0x205~0x20C)，可将 Mask 改为 0x7F0,
     * FilterId 改为 0x204 << 5 (32 位列表模式下)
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

    /* ── 2. 启动 CAN 外设 (进入 NORMAL 模式) ── */
    HAL_CAN_Start(&hcan1);

    /* ── 3. 激活 FIFO0 消息挂起中断 ──
     * 只有调用了此函数，收到帧才会触发
     * HAL_CAN_RxFifo0MsgPendingCallback
     */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* ── 4. 配置中断优先级并使能 ──
     * 优先级 5: 可根据需要调整 (0 最高, 15 最低)
     */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
}

/* ═══════════════════════════════════════════════════════════
 * 注册/切换用户回调函数
 * ═══════════════════════════════════════════════════════════ */
void CAN_RegisterRxCallback(CAN_RxCallback rxCallback)
{
    userRxCallback = rxCallback;
}

/* ═══════════════════════════════════════════════════════════
 * 发送一帧标准数据帧
 * ═══════════════════════════════════════════════════════════ */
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

/* ═══════════════════════════════════════════════════════════
 * HAL 库 CAN FIFO0 接收中断回调 (__weak 重写)
 *
 * 调用链:
 *   CAN1_RX0_IRQHandler (stm32f4xx_it.c)
 *     → HAL_CAN_IRQHandler
 *       → HAL_CAN_RxFifo0MsgPendingCallback  ← 本函数
 *         → userRxCallback (→ Motor_RxCallback)
 *
 * 注意: 本函数在中断上下文中执行！
 * ═══════════════════════════════════════════════════════════ */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* 只处理 CAN1 */
    if (hcan->Instance != CAN1) return;

    CAN_RxHeaderTypeDef rxHeader = {0};
    uint8_t data[8] = {0};

    /* 从 FIFO0 读取一帧 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, data) != HAL_OK)
        return;

    /* 只处理标准数据帧 (过滤远程帧和扩展帧) */
    if (rxHeader.IDE != CAN_ID_STD) return;
    if (rxHeader.RTR != CAN_RTR_DATA) return;

    /* 调用用户注册的回调，将帧内容传递到上层 */
    if (userRxCallback)
        userRxCallback(rxHeader.StdId, data, rxHeader.DLC);
}
