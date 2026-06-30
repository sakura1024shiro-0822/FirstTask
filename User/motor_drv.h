#ifndef MOTOR_DRV_H
#define MOTOR_DRV_H

#include <stdint.h>

/* 每路 CAN 总线最多挂�? 8 �? GM6020 电机 */
#define GM6020_MAX_MOTORS  8

/**
 * @brief  GM6020 电机反�?�数�?结构
 * @note   反�?�帧 ID = 0x204 + motor_id (范围 0x205 ~ 0x20C)
 *         数据布局: data[0:1]=角度, data[2:3]=�?�?,
 *                   data[4:5]=�?矩电�?, data[6]=温度
 */
typedef struct {
    uint16_t angle;          /* �?子机械�?�度 0~8191 (对应 0~360 �?)     */
    int16_t  speed_rpm;      /* �?�? (rpm)                             */
    int16_t  torque_current; /* �?矩电�? raw �? (-16384 ~ +16384)      */
    uint8_t  temperature;    /* 电机温度 (摄氏�?)                        */
    uint8_t  error_code;     /* 故障�? (参�? GM6020 手册，部分版�?保留)    */
    uint8_t  updated;        /* 1 = 有新数据待�?�取，�?�取后需手动清零       */
} MotorFeedback_t;

/**
 * @brief  初�?�化电机驱动模块: 注册 CAN 接收回调
 * @note   必须�? CAN_Init() 之后调用
 */
void Motor_Init(void);

/**
 * @brief  一帧控�? 4 �?电机的电�?/电压�?
 * @param  identifier : CAN ID (0x1FF �� 0x200)
 * @param  voltage1~voltage4 : 控制� (-10000 ~ +10000)
 * @note   GM6020 控制帧协�:
 *          ID 1~4 � CAN ID = 0x1FF, � 2 字节一�电机
 *          ID 5~8 � CAN ID = 0x200, � 2 字节一�电机
 *          � 4 � ID 分属两组则自动发送两�
 */
void Motor_Setvoltage(uint32_t identifier, int16_t voltage1, int16_t voltage2, int16_t voltage3, int16_t voltage4);

/**
 * @brief  读取指定电机的反馈数�?
 * @param  motor_id : 电机 ID (1~8)
 * @retval 指向反�?�数�?的指针，ID 无效时返�? NULL
 * @note   返回值指向内部静态缓冲区，主�?�?读取后应�? updated 清零
 */
MotorFeedback_t* Motor_GetFeedback(uint8_t motor_id);

#endif
