#include "alg_pid.h"
#include "motor_drv.h"
#include <math.h>
#include <string.h>

/* ── 电流命令缓冲区: 缓存各电机 PID 输出 ── */
static int16_t vol_1FF[4] = {0};   /* CAN ID 0x1FF → 电机 1~4 */
static int16_t vol_2FF[4] = {0};   /* CAN ID 0x2FF → 电机 5~7 */

/* ═══════════════════════════════════════════════════════════
 * PID 初始化
 * ═══════════════════════════════════════════════════════════ */

void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit)
{
    memset(pid, 0, sizeof(PID_Controller_t));
    pid->kp             = kp;
    pid->ki             = ki;
    pid->kd             = kd;
    pid->integral_limit = integral_limit;
    pid->output_limit   = output_limit;
    pid->first_run      = 1;
}

/* ═══════════════════════════════════════════════════════════
 * PID 计算 (位置式，带积分分离)
 * ═══════════════════════════════════════════════════════════ */

float PID_Formula(PID_Controller_t *pid, float target, float actual)
{
    float Error = target - actual;

    /* 首次调用时初始化 prev_error，避免微分项跳变 */
    if (pid->first_run)
    {
        pid->prev_error = Error;
        pid->integral   = 0.0f;
        pid->first_run  = 0;
    }

    /* ── 比例项 ── */
    float p_out = pid->kp * Error;

    /* ── 积分项 ── */
    float i_out = 0.0f;
    if (pid->ki > 0.0f)
    {
        pid->integral += Error;     /* dt = 1 */

        /* 积分限幅 */
        if (pid->integral >  pid->integral_limit)
            pid->integral =  pid->integral_limit;
        else if (pid->integral < -pid->integral_limit)
            pid->integral = -pid->integral_limit;

        i_out = pid->ki * pid->integral;
    }

    /* ── 微分项 ── */
    float d_out = pid->kd * (Error - pid->prev_error);  /* dt = 1 */
    pid->prev_error = Error;

    /* ── 合成输出并限幅 ── */
    float PID_Total_Out = p_out + i_out + d_out;
    if (PID_Total_Out >  pid->output_limit) PID_Total_Out =  pid->output_limit;
    if (PID_Total_Out < -pid->output_limit) PID_Total_Out = -pid->output_limit;

    return PID_Total_Out;
}

/* ═══════════════════════════════════════════════════════════
 * PID 状态重置
 * ═══════════════════════════════════════════════════════════ */
void PID_Reset(PID_Controller_t *pid)
{
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
    pid->first_run  = 1;
}

/* ═══════════════════════════════════════════════════════════
 * 速度 PID 控制: 读反馈 → 算 PID → 存入发送缓冲区
 *
 * 用法 (main 循环中每 1ms 调用):
 *   PID_SpeedControl(1, &pid_motor1, 500);  // 电机 1 目标 500 rpm
 *   PID_SpeedControl(2, &pid_motor2, 300);  // 电机 2 目标 300 rpm
 *   PID_Flush();                            // 统一发送 CAN 控制帧
 * ═══════════════════════════════════════════════════════════ */
void PID_SpeedControl(uint8_t motor_id, PID_Controller_t *pid_speed, float target_speed)
{
    /* 确定 CAN ID 和数组槽位 */
    uint32_t id;
    uint8_t  slot;
    if (motor_id >= 1 && motor_id <= 4)
    {
        id   = 0x1FF;
        slot = motor_id - 1;
    }
    else if (motor_id >= 5 && motor_id <= 8)
    {
        id   = 0x2FF;
        slot = motor_id - 5;
    }
    else
    {
        return;  /* 无效的 motor_id */
    }

    /* ── 读取反馈 (无新数据时 actual=0, 靠 P 项产生初始电流启动电机) ── */
    float actual_speed = 0.0f;
    MotorFeedback_t *fb = Motor_GetFeedback(motor_id);
    if (fb && fb->updated)
    {
        fb->updated = 0;
        actual_speed = (float)fb->speed_rpm;
    }

    float output = PID_Formula(pid_speed, target_speed, actual_speed);

    pid_speed->dbg_actual = actual_speed;
    pid_speed->dbg_target = target_speed;

    /* 缓存输出 */
    if (id == 0x1FF)
        vol_1FF[slot] = (int16_t)output;
    else
        vol_2FF[slot] = (int16_t)output;

    /* ── 始终发送 (GM6020 需持续收到电流命令, 断流会停转) ── */
    if (id == 0x1FF)
        Motor_SetVoltage(0x1FF, vol_1FF[0], vol_1FF[1], vol_1FF[2], vol_1FF[3]);
    else
        Motor_SetVoltage(0x2FF, vol_2FF[0], vol_2FF[1], vol_2FF[2], vol_2FF[3]);
}



/* ═══════════════════════════════════════════════════════════
 * 位置 PID 控制: 读反馈 → 双环 PID → 发送 CAN 控制帧
 * ═══════════════════════════════════════════════════════════ */
void PID_AngleControl(uint8_t motor_id, PID_Controller_t *pid_angle, PID_Controller_t *pid_speed, float target_angle)
{
    /* 确定 CAN ID 和数组槽位 */
    uint32_t id;
    uint8_t  slot;
    if (motor_id >= 1 && motor_id <= 4)
    {
        id   = 0x1FF;
        slot = motor_id - 1;
    }
    else if (motor_id >= 5 && motor_id <= 8)
    {
        id   = 0x2FF;
        slot = motor_id - 5;
    }
    else
    {
        return;  /* 无效的 motor_id */
    }

    /*
        双环 PID 计算
    */

    /* ── 读取反馈 ── */
    float actual_angle = 0.0f;  /* 实际角度 (度) */
    float actual_speed = 0.0f;  /* 实际转速 (rpm) */
    MotorFeedback_t *fb = Motor_GetFeedback(motor_id);
    if (fb && fb->updated)
    {
        fb->updated = 0;
        actual_angle = (float)fb->angle / 8192.0f * 360.0f;  /* raw → 度 */
        actual_speed = (float)fb->speed_rpm;
    }

    /* ── 外环: 角度 PID ── */
    float angle_error = target_angle - actual_angle;

    /* 归一化到最短路径 [-180, 180] */
    while (angle_error >  180.0f) angle_error -= 360.0f;
    while (angle_error < -180.0f) angle_error += 360.0f;

    /* PID_Formula(pid, target, actual): error = target - actual
     * 要让 error = angle_error: target=angle_error, actual=0 */
    float target_speed = PID_Formula(pid_angle, angle_error, 0.0f);

    /* ── 内环: 速度 PID ── */
    float total_output = PID_Formula(pid_speed, target_speed, actual_speed);

    /* ── 调试字段 ── */
    pid_angle->dbg_actual = actual_angle;
    pid_angle->dbg_target = target_angle;

    /* 缓存输出 */
    if (id == 0x1FF)
        vol_1FF[slot] = (int16_t)total_output;
    else
        vol_2FF[slot] = (int16_t)total_output;

    /* ── 始终发送 (GM6020 需持续收到电流命令, 断流会停转) ── */
    if (id == 0x1FF)
        Motor_SetVoltage(0x1FF, vol_1FF[0], vol_1FF[1], vol_1FF[2], vol_1FF[3]);
    else
        Motor_SetVoltage(0x2FF, vol_2FF[0], vol_2FF[1], vol_2FF[2], vol_2FF[3]);
}
