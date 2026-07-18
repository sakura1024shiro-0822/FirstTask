#ifndef ALG_PID_H
#define ALG_PID_H

#include <stdint.h>

/**
 * @brief  PID 控制器结构体
 * @note   位置式 PID，带积分限幅和输出限幅
 */
typedef struct {
    float kp;             /* 比例系数                              */
    float ki;             /* 积分系数                              */
    float kd;             /* 微分系数                              */
    float integral;       /* 积分累加值 (内部状态，勿手动修改)        */
    float prev_error;     /* 上次误差 (内部状态，用于微分计算)        */
    float integral_limit; /* 积分累加上限 (±此值，防饱和)             */
    float output_limit;   /* 输出限幅 (±此值)                       */
    uint8_t first_run;    /* 首次运行标志 (内部状态)                 */

    /* ── 调试字段 (SerialPlot 可视化用，PID_SpeedControl 自动填充) ── */
    float dbg_actual;     /* 本次控制的实际测量值                      */
    float dbg_target;     /* 本次控制的目标值                          */
} PID_Controller_t;

/**
 * @brief  初始化 PID 控制器
 * @param  pid    : PID 控制器指针
 * @param  kp, ki, kd : PID 三个系数
 * @param  integral_limit : 积分限幅 (防止积分饱和)
 * @param  output_limit   : 输出限幅 (电机控制值范围 ±10000)
 */
void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit);

/**
 * @param pid : PID 控制器指针
 * @param target : 目标值
 * @param actual : 实际值
 * @brief  PID 计算 (位置式，带积分分离)
 * @retval PID 输出值
 */
float PID_Formula(PID_Controller_t *pid, float target, float actual);

/**
 * @brief  重置 PID 控制器内部状态
 * @param  pid : PID 控制器指针
 * @note   切换目标或重新启动时调用，清除积分和微分历史
 */
void PID_Reset(PID_Controller_t *pid);

/**
 * @brief  速度 PID 控制: 读反馈 → 算 PID → 存入发送缓冲区
 * @param  motor_id     : 电机 ID (1~8)
 * @param  pid_speed    : PID 控制器指针
 * @param  target_speed : 目标转速 (rpm)
 * @note   在 main 循环中每 1ms 调用一次。
 *         该函数从 g_feedback[] 读取当前 rpm，计算 PID 输出，
 *         将结果存入内部电压缓冲区 (不直接发送)。
 *         调用 PID_Flush() 统一发送 CAN 控制帧。
 */
void PID_SpeedControl(uint8_t motor_id, PID_Controller_t *pid_speed, float target_speed);

/**
 * @brief  位置 PID 控制: 读反馈 → 双环 PID → 发送 CAN 控制帧
 * @param  motor_id     : 电机 ID (1~8)
 * @param  pid_angle    : 外环角度 PID 控制器指针
 * @param  pid_speed    : 内环速度 PID 控制器指针
 * @param  target_angle : 目标角度 (度)
 * @note   在 main 循环中每 1ms 调用一次。
 *         该函数从 g_feedback[] 读取当前角度和 rpm，计算双环 PID 输出，
 *         并直接调用 Motor_SetVoltage() 发送电压控制帧。
 */
void PID_AngleControl(uint8_t motor_id, PID_Controller_t *pid_angle, PID_Controller_t *pid_speed,
                      float target_angle);


#endif
