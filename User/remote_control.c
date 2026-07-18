#include "main.h"
#include "remote_control.h"
#include "motor_drv.h"      /* 提供 Motor_Setvoltage */
#include <string.h>          /* 提供 memset */

extern UART_HandleTypeDef huart3;  /* 外部声明的串口 3 句柄（USART3 用于 DBUS 接收） */

/* ---------- 全局数据 ---------- */
RC_Ctl_t RC_CtrlData;                    /* 遥控器解析后的数据实例 */
RC_debounce_t RC_debounce = {0xFF, 0xFF, 0, 0, 0, 0};  /* S1/S2 消抖状态变量 */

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
    if (new_s1 == RC_debounce.RC_raw_s1)
    {
        if (RC_debounce.RC_s1_cnt < RC_SWITCH_DEBOUNCE_COUNT)
            RC_debounce.RC_s1_cnt++;
        if (RC_debounce.RC_s1_cnt >= RC_SWITCH_DEBOUNCE_COUNT)
            RC_debounce.RC_stable_s1 = new_s1;
    }
    else
    {
        RC_debounce.RC_raw_s1 = new_s1;
        RC_debounce.RC_s1_cnt = 1;        /* 首次检测到变化，计数从 1 开始 */
    }
    RC_CtrlData.rc.s1 = RC_debounce.RC_stable_s1;

    /* --- S2 消抖 --- */
    new_s2 = RC_CtrlData.rc.s2;
    if (new_s2 == RC_debounce.RC_raw_s2)
    {
        if (RC_debounce.RC_s2_cnt < RC_SWITCH_DEBOUNCE_COUNT)
            RC_debounce.RC_s2_cnt++;
        if (RC_debounce.RC_s2_cnt >= RC_SWITCH_DEBOUNCE_COUNT)
            RC_debounce.RC_stable_s2 = new_s2;
    }
    else
    {
        RC_debounce.RC_raw_s2 = new_s2;
        RC_debounce.RC_s2_cnt = 1;        /* 首次检测到变化，计数从 1 开始 */
    }
    RC_CtrlData.rc.s2 = RC_debounce.RC_stable_s2;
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
    RC_debounce.RC_raw_s1 = 0xFF; RC_debounce.RC_raw_s2 = 0xFF;
    RC_debounce.RC_stable_s1 = 0;  RC_debounce.RC_stable_s2 = 0;
    RC_debounce.RC_s1_cnt = 0;     RC_debounce.RC_s2_cnt = 0;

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

/* ── 遥控器映射目标值 (供 main.c 的 PID 控制使用) ── */
float RC_target_speed1 = 0.0f;
float RC_target_speed2 = 0.0f;
float RC_target_angle1 = 0.0f;
float RC_target_angle2 = 0.0f;

/* ═══════════════════════════════════════════════════════════
 * 遥控器 → PID 目标值映射
 *
 * 摇杆映射 (等比):
 *   ch2 (左手左右): 364~1684 → 0° ~ 360° → 电机 1 角度目标
 *   ch0 (右手左右): 364~1684 → 0° ~ 360° → 电机 2 角度目标
 *
 * 遥控器断连时所有目标值清零。
 * 调用频率: 在 main 循环中每 1ms 调用一次。
 * ═══════════════════════════════════════════════════════════ */
void Remote_MapToMotor(void)
{
    if (!Remote_IsConnected())
    {
        RC_target_speed1 = 0.0f;
        RC_target_speed2 = 0.0f;
        RC_target_angle1 = 0.0f;
        RC_target_angle2 = 0.0f;
        return;
    }

    RC_Ctl_t *rc = Remote_GetCtrlData();

    /* ── S1 拨杆 → 电机 1 速度目标 ── */
    switch (rc->rc.s1)
    {
        case RC_SW_UP:   RC_target_speed1 = 120.0f; break;
        case RC_SW_MID:  RC_target_speed1 =  60.0f; break;
        case RC_SW_DOWN: RC_target_speed1 =   0.0f; break;
        default:         RC_target_speed1 =   0.0f; break;
    }

    /* ── S2 拨杆 → 电机 2 速度目标 ── */
    switch (rc->rc.s2)
    {
        case RC_SW_UP:   RC_target_speed2 = 120.0f; break;
        case RC_SW_MID:  RC_target_speed2 =  60.0f; break;
        case RC_SW_DOWN: RC_target_speed2 =   0.0f; break;
        default:         RC_target_speed2 =   0.0f; break;
    }

    /* ── ch2 (左手左右) → 电机 1 角度目标 ──
     * 1024(中位) → 0°,  1024~1684 → 0~+180°,  364~1024 → -180°~0 */
    {
        float ch2 = (float)rc->rc.ch2;
        if (ch2 < RC_CH_VALUE_MIN) ch2 = RC_CH_VALUE_MIN;
        if (ch2 > RC_CH_VALUE_MAX) ch2 = RC_CH_VALUE_MAX;
        RC_target_angle1 = (ch2 - RC_CH_VALUE_OFFSET)
                         / (float)(RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET)
                         * 180.0f;
    }

    /* ── ch0 (右手左右) → 电机 2 角度目标 ──
     * 1024(中位) → 0°,  1024~1684 → 0~+180°,  364~1024 → -180°~0 */
    {
        float ch0 = (float)rc->rc.ch0;
        if (ch0 < RC_CH_VALUE_MIN) ch0 = RC_CH_VALUE_MIN;
        if (ch0 > RC_CH_VALUE_MAX) ch0 = RC_CH_VALUE_MAX;
        RC_target_angle2 = (ch0 - RC_CH_VALUE_OFFSET)
                         / (float)(RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET)
                         * 180.0f;
    }
}
