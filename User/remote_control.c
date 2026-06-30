#include "main.h"
#include "remote_control.h"
#include "motor_drv.h"      /* 提供 Motor_Setvoltage */
#include <string.h>          /* 提供 memset */

extern UART_HandleTypeDef huart3;  /* 外部声明的串口 3 句柄（USART3 用于 DBUS 接收） */

/* ---------- 拨杆消抖相关变量 ---------- */
uint8_t sw_raw_s1 = 0xFF;         /* S1 当前原始值 */
uint8_t sw_raw_s2 = 0xFF;         /* S2 当前原始值 */
uint8_t sw_stable_s1 = 0;         /* S1 消抖后的稳定值 */
uint8_t sw_stable_s2 = 0;         /* S2 消抖后的稳定值 */
uint8_t sw_s1_cnt = 0;            /* S1 连续相同计数 */
uint8_t sw_s2_cnt = 0;            /* S2 连续相同计数 */

/* ---------- 全局数据 ---------- */
RC_Ctl_t RC_CtrlData;                    /* 遥控器解析后的数据实例 */
uint8_t sbus_rx_buffer[RC_FRAME_LENGTH]; /* DMA 接收缓冲区 */
uint32_t last_rx_tick = 0;               /* 上次成功接收数据的系统 tick */
uint8_t remote_connected = 0;            /* 遥控器连接状态标志（1=已连接，0=断开） */

void (*user_callback)(RC_Ctl_t*) = NULL; /* 用户回调函数指针 */

/******************************************************************************
 * @fn      RemoteDataProcess
 *
 * @brief   解析遥控器 DBUS 协议数据
 * @param   pData  指向接收缓冲区的指针（必须为 18 字节的 DBUS 帧）
 * @return  None.
 * @note    解析结果存入全局变量 RC_CtrlData，可在其他地方读取使用。
 */
void RemoteDataProcess(uint8_t *pData)
{
    if(pData == NULL)
    {
        return;
    }

    /* 解析 4 个摇杆通道（每个通道 11 位，范围 0~2047） */
    RC_CtrlData.rc.ch0 = ((int16_t)pData[0] | ((int16_t)pData[1] << 8)) & 0x07FF;
    RC_CtrlData.rc.ch1 = (((int16_t)pData[1] >> 3) | ((int16_t)pData[2] << 5)) & 0x07FF;
    RC_CtrlData.rc.ch2 = (((int16_t)pData[2] >> 6) | ((int16_t)pData[3] << 2) |
                         ((int16_t)pData[4] << 10)) & 0x07FF;
    RC_CtrlData.rc.ch3 = (((int16_t)pData[4] >> 1) | ((int16_t)pData[5]<<7)) & 0x07FF;

    /* 解析拨杆 S1/S2（各 2 位） */
    RC_CtrlData.rc.s1 = ((pData[5] >> 4) & 0x000C) >> 2;
    RC_CtrlData.rc.s2 = ((pData[5] >> 4) & 0x0003);

    /* 解析鼠标数据 */
    RC_CtrlData.mouse.x = ((int16_t)pData[6]) | ((int16_t)pData[7] << 8);
    RC_CtrlData.mouse.y = ((int16_t)pData[8]) | ((int16_t)pData[9] << 8);
    RC_CtrlData.mouse.z = ((int16_t)pData[10]) | ((int16_t)pData[11] << 8);

    RC_CtrlData.mouse.press_l = pData[12];
    RC_CtrlData.mouse.press_r = pData[13];

    /* 解析键盘按键数据 */
    RC_CtrlData.key.v = ((int16_t)pData[14]);// | ((int16_t)pData[15] << 8);

    /* 在此处添加自定义处理代码 */
}

/**
  * @brief  对摇杆通道施加死区处理
  * @note   在中立值 ±RC_DEADBAND 范围内的值强制归中，避免摇杆漂移导致误动作
  */
void ApplyDeadband(void)
{
    uint16_t center = RC_CH_VALUE_OFFSET;   /* 1024 — 中立值 */
    uint16_t dead   = RC_DEADBAND;          /* 50   — 死区范围 */

    if (RC_CtrlData.rc.ch0 > center - dead && RC_CtrlData.rc.ch0 < center + dead)
        RC_CtrlData.rc.ch0 = center;
    if (RC_CtrlData.rc.ch1 > center - dead && RC_CtrlData.rc.ch1 < center + dead)
        RC_CtrlData.rc.ch1 = center;
    if (RC_CtrlData.rc.ch2 > center - dead && RC_CtrlData.rc.ch2 < center + dead)
        RC_CtrlData.rc.ch2 = center;
    if (RC_CtrlData.rc.ch3 > center - dead && RC_CtrlData.rc.ch3 < center + dead)
        RC_CtrlData.rc.ch3 = center;
}

/**
  * @brief  S1/S2 拨杆消抖处理
  * @note   连续 RC_SWITCH_DEBOUNCE_COUNT 次采样到相同值才确认状态切换，
  *         防止拨杆切换瞬间的抖动造成误判。
  *         消抖后的稳定值写回 RC_CtrlData.rc.s1 / s2。
  */
void DebounceSwitches(void)
{
    uint8_t new_s1, new_s2;

    /* --- S1 消抖 --- */
    new_s1 = RC_CtrlData.rc.s1;
    if (new_s1 == sw_raw_s1)
    {
        if (sw_s1_cnt < RC_SWITCH_DEBOUNCE_COUNT)
            sw_s1_cnt++;
        if (sw_s1_cnt >= RC_SWITCH_DEBOUNCE_COUNT)
            sw_stable_s1 = new_s1;
    }
    else
    {
        sw_raw_s1 = new_s1;
        sw_s1_cnt = 1;        /* 首次检测到变化，计数从 1 开始 */
    }
    RC_CtrlData.rc.s1 = sw_stable_s1;

    /* --- S2 消抖 --- */
    new_s2 = RC_CtrlData.rc.s2;
    if (new_s2 == sw_raw_s2)
    {
        if (sw_s2_cnt < RC_SWITCH_DEBOUNCE_COUNT)
            sw_s2_cnt++;
        if (sw_s2_cnt >= RC_SWITCH_DEBOUNCE_COUNT)
            sw_stable_s2 = new_s2;
    }
    else
    {
        sw_raw_s2 = new_s2;
        sw_s2_cnt = 1;        /* 首次检测到变化，计数从 1 开始 */
    }
    RC_CtrlData.rc.s2 = sw_stable_s2;
}

/**
  * @brief  初始化遥控器接收模块，启动 DMA 接收
  * @note   使用 huart3 的 DMA 接收模式，以 NORMAL 模式循环接收 18 字节 DBUS 帧
  */
void Remote_Init(void)
{
    /* 清零数据结构 */
    memset(&RC_CtrlData, 0, sizeof(RC_CtrlData));
    memset(sbus_rx_buffer, 0, RC_FRAME_LENGTH);

    /* 初始化消抖状态变量 */
    sw_raw_s1 = 0xFF; sw_raw_s2 = 0xFF;
    sw_stable_s1 = 0;  sw_stable_s2 = 0;
    sw_s1_cnt = 0;     sw_s2_cnt = 0;

    /* 记录初始时间戳 */
    last_rx_tick = HAL_GetTick();

    /* 启动 DMA 接收，持续接收 18 字节 DBUS 帧 */
    HAL_UART_Receive_DMA(&huart3, sbus_rx_buffer, RC_FRAME_LENGTH);
}

/**
  * @brief  DMA 接收完成回调（HAL 库中断服务函数）
  * @note   每收到 18 字节完整 DBUS 帧后由 HAL 自动调用，
  *         完成数据解析、死区处理、消抖处理，然后重新启动 DMA 接收。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        /* 更新最近一次接收成功的时间戳 */
        last_rx_tick = HAL_GetTick();

        /* 解析 DBUS 协议数据 */
        RemoteDataProcess(sbus_rx_buffer);

        /* 摇杆死区处理 */
        ApplyDeadband();

        /* 拨杆消抖处理 */
        DebounceSwitches();

        /* 标记遥控器已连接 */
        remote_connected = 1;

        /* 如果用户注册了回调函数，则调用回调 */
        if (user_callback != NULL)
        {
            user_callback(&RC_CtrlData);
        }

        /* 重新启动 DMA 接收（DMA NORMAL 模式需手动重启） */
        HAL_UART_Receive_DMA(huart, sbus_rx_buffer, RC_FRAME_LENGTH);
    }
}

/**
  * @brief  检测遥控器连接状态
  * @retval 1 — 遥控器已连接且在超时时间内收到数据
  *         0 — 遥控器未连接或已超时断开
  * @note   超过 RC_TIMEOUT_MS 未收到新数据则判定为断开连接，
  *         断开时会自动清零遥控器数据。
  */
uint8_t Remote_IsConnected(void)
{
    if (remote_connected == 0) return 0;

    if (HAL_GetTick() - last_rx_tick > RC_TIMEOUT_MS)
    {
        /* 超时断开，标记为未连接 */
        remote_connected = 0;

        /* 将遥控器数据清零，避免残留数据影响控制逻辑 */
        memset(&RC_CtrlData, 0, sizeof(RC_CtrlData));
        return 0;
    }
    return 1;
}

/**
  * @brief  获取遥控器解析数据的指针
  * @return 指向全局 RC_CtrlData 结构体的指针
  */
RC_Ctl_t* Remote_GetCtrlData(void)
{
    return &RC_CtrlData;
}

/**
  * @brief  注册遥控器数据接收回调函数
  * @param  cb  回调函数指针，参数为 RC_Ctl_t* 类型
  * @note   回调在每次成功解析一帧数据后、DMA 重启前被调用
  */
void Remote_SetCallback(void (*cb)(RC_Ctl_t*))
{
    user_callback = cb;
}

/* ═══════════════════════════════════════════════════════════
 * S1/S2 拨杆位置 → 电机电压映射，并调用 Motor_Setvoltage 发送
 *
 * 映射规则:
 *   S1 上 (1) → 高速 5000     S1 中 (3) → 中速 3500     S1 下 (2) → 低速 2000
 *   S2 上 (1) → 高速 5000     S2 中 (3) → 中速 3500     S2 下 (2) → 低速 2000
 *
 * 遥控器断连时电压输出为 0，电机停转。
 * 调用频率: 在 main 循环中配合 HAL_Delay(1) 以 1kHz 调用。
 * ═══════════════════════════════════════════════════════════ */
void Remote_MapToMotor(void)
{
    int16_t v1 = 0;  /* 电机 1 控制值 */
    int16_t v2 = 0;  /* 电机 2 控制值 */

    if (!Remote_IsConnected())
    {
        /* 遥控器断连 → 所有电机停转 */
        Motor_Setvoltage(0x1FF, 0, 0, 0, 0);
        return;
    }

    RC_Ctl_t *rc = Remote_GetCtrlData();

    /* ── S1 拨杆 → 电机 1 ── */
    switch (rc->rc.s1)
    {
        case RC_SW_UP:   v1 = 5000; break;
        case RC_SW_MID:  v1 = 3500; break;
        case RC_SW_DOWN: v1 = 2000; break;
        default:         v1 = 0;    break;
    }

    /* ── S2 拨杆 → 电机 2 ── */
    switch (rc->rc.s2)
    {
        case RC_SW_UP:   v2 = 5000; break;
        case RC_SW_MID:  v2 = 3500; break;
        case RC_SW_DOWN: v2 = 2000; break;
        default:         v2 = 0;    break;
    }

    /* 一帧控制电机 1~4 (电机 3,4 暂时不用，填 0) */
    Motor_Setvoltage(0x1FF, v1, v2, 0, 0);
}
