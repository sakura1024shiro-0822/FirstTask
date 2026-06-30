#ifndef __REMOTE_CONTROL_H__
#define __REMOTE_CONTROL_H__
#include "main.h"
#include "stdint.h"

/* ----------------------- 遥控器通道值定义 ---------------------------- */
#define RC_CH_VALUE_MIN             ((uint16_t)364)     /* 通道最小值 */
#define RC_CH_VALUE_OFFSET          ((uint16_t)1024)    /* 通道中立值（摇杆中点） */
#define RC_CH_VALUE_MAX             ((uint16_t)1684)    /* 通道最大值 */

/* ----------------------- 遥控器拨杆位置定义 --------------------------- */
#define RC_SW_UP                    ((uint16_t)1)       /* 拨杆上 */
#define RC_SW_MID                   ((uint16_t)3)       /* 拨杆中 */
#define RC_SW_DOWN                  ((uint16_t)2)       /* 拨杆下 */

/* ----------------------- 键盘按键定义 --------------------------------- */
#define KEY_PRESSED_OFFSET_W        ((uint16_t)0x01<<0) /* W 键 */
#define KEY_PRESSED_OFFSET_S        ((uint16_t)0x01<<1) /* S 键 */
#define KEY_PRESSED_OFFSET_A        ((uint16_t)0x01<<2) /* A 键 */
#define KEY_PRESSED_OFFSET_D        ((uint16_t)0x01<<3) /* D 键 */
#define KEY_PRESSED_OFFSET_Q        ((uint16_t)0x01<<4) /* Q 键 */
#define KEY_PRESSED_OFFSET_E        ((uint16_t)0x01<<5) /* E 键 */
#define KEY_PRESSED_OFFSET_SHIFT    ((uint16_t)0x01<<6) /* Shift 键 */
#define KEY_PRESSED_OFFSET_CTRL     ((uint16_t)0x01<<7) /* Ctrl 键 */

#define RC_FRAME_LENGTH             18u                 /* 遥控器数据帧长度（DBUS 协议 18 字节） */

#define RC_TIMEOUT_MS               500                 /* 遥控器超时时间（ms） */

#define RC_DEADBAND                 50                  /* 摇杆死区：中立值 ±50 范围内视为无效偏移，防止漂移 */
#define RC_SWITCH_DEBOUNCE_COUNT    4                   /* S1/S2 拨杆消抖计数：连续 N 次采样一致才确认状态切换 */

/* ----------------------- 遥控器数据结构体 ----------------------------- */
typedef __packed struct
{
    __packed struct
    {
        uint16_t ch0;   /* 摇杆通道 0（右手左右） */
        uint16_t ch1;   /* 摇杆通道 1（右手上下） */
        uint16_t ch2;   /* 摇杆通道 2（左手左右） */
        uint16_t ch3;   /* 摇杆通道 3（左手上下） */
        uint8_t  s1;    /* 拨杆 S1（左拨杆） */
        uint8_t  s2;    /* 拨杆 S2（右拨杆） */
    } rc;

    __packed struct
    {
        int16_t x;      /* 鼠标 X 轴位移 */
        int16_t y;      /* 鼠标 Y 轴位移 */
        int16_t z;      /* 鼠标滚轮位移 */
        uint8_t press_l; /* 鼠标左键按下 */
        uint8_t press_r; /* 鼠标右键按下 */
    } mouse;

    __packed struct
    {
        uint16_t v;     /* 键盘按键码（位掩码） */
    } key;
} RC_Ctl_t;

/* 开关消抖变量已移至 remote_control.c 中定义 */

void Remote_Init(void);
void RemoteDataProcess(uint8_t *pData);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

RC_Ctl_t* Remote_GetCtrlData(void);
uint16_t get_ch0(void);

uint8_t Remote_IsConnected(void);

/**
 * @brief  S1/S2 拨杆位置 → 电机电压映射，并发送 CAN 控制帧
 * @note   在 main 循环中每 1ms 调用一次。
 *         S1 控制电机 1, S2 控制电机 2。
 *         遥控器断连时自动输出 0 停转。
 */
void Remote_MapToMotor(void);

/**
 * @brief  设置遥控器数据接收回调函数
 * @param  cb  回调函数指针，参数为 RC_Ctl_t* 类型
 * @note   每当收到一帧完整的遥控器数据并解析完成后，会调用此回调
 */
void Remote_SetCallback(void (*cb)(RC_Ctl_t*));

#endif
