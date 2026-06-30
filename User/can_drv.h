#ifndef CAN_DRV_H
#define CAN_DRV_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* ── 接收回调函数类型 ──
 * 参数:
 *   stdId : 标准帧 ID (11 位)
 *   data  : 指向 8 字节数据缓冲区的指针
 *   dlc   : 数据长度 (0~8)
 * 注意: 此回调在中断上下文中执行，必须快速返回，不能有阻塞操作。
 */
typedef void (*CAN_RxCallback)(uint32_t stdId, uint8_t *data, uint8_t dlc);

/**
 * @brief  CAN1 初始化: 配置滤波器、启动外设、使能 FIFO0 接收中断
 * @note   必须在 MX_CAN1_Init() 之后调用，否则 CAN 时钟未使能。
 *         滤波器配置: 接收所有标准帧 (Mask=0)。
 */
void CAN_Init(void);

/**
 * @brief  注册 CAN 接收回调函数
 * @param  rxCallback : 用户回调函数指针，可传 NULL 取消注册
 * @note   支持运行时动态切换回调。一般在 Motor_Init() 中调用。
 */
void CAN_RegisterRxCallback(CAN_RxCallback rxCallback);

/**
 * @brief  发送一帧标准数据帧
 * @param  stdId : 标准帧 ID (0x000 ~ 0x7FF)
 * @param  data  : 数据缓冲区指针
 * @param  dlc   : 数据长度 (0~8)
 * @retval HAL_OK 成功，HAL_ERROR/HAL_BUSY 失败
 */
HAL_StatusTypeDef CAN_SendData(uint32_t stdId, uint8_t *data, uint8_t dlc);

#endif
