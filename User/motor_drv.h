#ifndef MOTOR_DRV_H
#define MOTOR_DRV_H

#include <stdint.h>

/* 每路 CAN 总线最多挂载 8 个 GM6020 电机 */
#define GM6020_MAX_MOTORS  8

/**
 * @brief  GM6020 电机反馈数据结构
 * @note   反馈帧 ID = 0x204 + motor_id (范围 0x205 ~ 0x20C)
 *         数据布局: data[0:1]=角度, data[2:3]=转速,
 *                   data[4:5]=转矩电流, data[6]=温度
 */
typedef struct {
    uint16_t angle;          /* 转子机械角度 0~8191 (对应 0~360 度)     */
    int16_t  speed_rpm;      /* 转速 (rpm)                             */
    int16_t  torque_current; /* 转矩电流 raw 值 (-16384 ~ +16384)      */
    uint8_t  temperature;    /* 电机温度 (摄氏度)                        */
    uint8_t  error_code;     /* 故障码 (参考 GM6020 手册，部分版本保留)    */
    uint8_t  updated;        /* 1 = 有新数据待读取，读取后需手动清零       */
} MotorFeedback_t;

/**
 * @brief  初始化电机驱动模块: 注册 CAN 接收回调
 * @note   必须在 CAN_Init() 之后调用
 */
void Motor_Init(void);

/**
 * @brief  一帧控制 4 个电机的转矩电流
 * @param  identifier : CAN ID (0x1FE 电流 / 0x1FF 电压)
 * @param  voltage1~voltage4 : 电压值 (-25000 ~ +25000, 对应 ±3A)
 * @note   GM6020 电流控制帧协议:
 *          ID 1~4 → CAN ID = 0x1FE, 每 2 字节一个电机 (大端)
 *          ID 5~8 → CAN ID = 0x2FE, 每 2 字节一个电机 (大端)
 */
void Motor_SetVoltage(uint32_t identifier, int16_t voltage1, int16_t voltage2, int16_t voltage3, int16_t voltage4);

/**
 * @brief  一帧控制 4 个电机的转矩电流
 * @param  identifier : CAN ID (0x1FE 电流 / 0x1FF 电压)
 * @param  current1~current4 : 电流值 (-16384 ~ +16384, 对应 ±3A)
 * @note   GM6020 电流控制帧协议:
 *          ID 1~4 → CAN ID = 0x1FE, 每 2 字节一个电机 (大端)
 *          ID 5~8 → CAN ID = 0x2FE, 每 2 字节一个电机 (大端)
 */
void Motor_SetCurrent(uint32_t identifier, int16_t current1, int16_t current2, int16_t current3, int16_t current4);

/**
 * @brief  读取指定电机的反馈数据
 * @param  motor_id : 电机 ID (1~8)
 * @retval 指向反馈数据的指针，ID 无效时返回 NULL
 * @note   返回值指向内部静态缓冲区，主循环读取后应将 updated 清零
 */
MotorFeedback_t* Motor_GetFeedback(uint8_t motor_id);

#endif
