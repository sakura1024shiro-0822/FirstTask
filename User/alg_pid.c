#include "alg_pid.h"
#include "motor_drv.h"
#include <math.h>
#include <string.h>

/* ── 静态电压缓冲区: 累积各电机 PID 输出，统一发送 ── */
int16_t vol_1FF[4] = {0};   /* CAN ID 0x1FF → 电机 1~4 */
int16_t vol_200[4] = {0};   /* CAN ID 0x200 → 电机 5~8 */
uint8_t  need_send_1FF = 0;
uint8_t  need_send_200 = 0;

/* ═══════════════════════════════════════════════════════════
 * PID 初始化
 * ═══════════════════════════════════════════════════════════ */

void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit, float dead_zone,
              float i_speed_a, float i_speed_b)
{
    memset(pid, 0, sizeof(PID_Controller_t));
    pid->kp             = kp;
    pid->ki             = ki;
    pid->kd             = kd;
    pid->integral_limit = integral_limit;
    pid->output_limit   = output_limit;
    pid->dead_zone      = dead_zone;
    pid->i_speed_a      = i_speed_a;
    pid->i_speed_b      = i_speed_b;
    pid->first_run      = 1;
}

/* ═══════════════════════════════════════════════════════════
 * PID 计算 (位置式，带死区、变速积分和输出限幅)
 *
 * 公式: output = Kp*e + Ki*∫e*dt + Kd*de/dt
 *
 * 变速积分: 根据 |误差| 大小线性调整积分速度
 *   |e| ≤ A        → speed_ratio = 1.0 (全速积分)
 *   A < |e| < A+B  → speed_ratio = 1 - (|e|-A)/B (线性递减)
 *   |e| ≥ A+B      → speed_ratio = 0.0 (停止积分)
 * ═══════════════════════════════════════════════════════════ */
float PID_Compute(PID_Controller_t *pid, float target, float now)
{
    float error = target - now;

    /* ── 死区: 误差在死区内则认为已到达目标，输出 0 ── */
    if (fabsf(error) < pid->dead_zone)
    {
        pid->integral   = 0.0f;   /* 到达目标，清空积分防止残留 */
        pid->prev_error = error;  /* 更新历史误差，避免下次微分跳变 */
        return 0.0f;
    }

    /* 首次调用时初始化 prev_error，避免微分项跳变 */
    if (pid->first_run)
    {
        pid->prev_error = error;
        pid->integral   = 0.0f;
        pid->first_run  = 0;
    }

    /* ── 比例项 p ── */
    float p_out = pid->kp * error;

    /* ── 积分项 i (变速积分) ── */
    float i_out = 0.0f;
    if (pid->ki > 0.0f)
    {
        float abs_error = fabsf(error);
        float speed_ratio;

        if (pid->i_speed_b == 0.0f)
        {
            /* 退化为普通积分 (B=0 时无变速) */
            speed_ratio = 1.0f;
        }
        else if (abs_error <= pid->i_speed_a)
        {
            /* |误差| ≤ A: 全速积分 */
            speed_ratio = 1.0f;
        }
        else if (abs_error < pid->i_speed_a + pid->i_speed_b)
        {
            /* A < |误差| < A+B: 线性递减 */
            speed_ratio = 1.0f - (abs_error - pid->i_speed_a) / pid->i_speed_b;
        }
        else
        {
            /* |误差| ≥ A+B: 停止积分 */
            speed_ratio = 0.0f;
        }

        pid->integral += error * speed_ratio;   /* dt = 1 */

        /* 积分限幅 */
        if (pid->integral >  pid->integral_limit)
            pid->integral =  pid->integral_limit;
        else if (pid->integral < -pid->integral_limit)
            pid->integral = -pid->integral_limit;

        i_out = pid->ki * pid->integral;
    }

    /* ── 微分项 (误差变化率) ── */
    float d_out = pid->kd * (error - pid->prev_error);  /* dt = 1 */
    pid->prev_error = error;

    /* ── 合成输出并限幅 ── */
    float output = p_out + i_out + d_out;
    if (output >  pid->output_limit) output =  pid->output_limit;
    if (output < -pid->output_limit) output = -pid->output_limit;

    return output;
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
void PID_SpeedControl(uint8_t motor_id, PID_Controller_t *pid, float target_speed)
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
        id   = 0x200;
        slot = motor_id - 5;
    }
    else
    {
        return;  /* 无效的 motor_id */
    }

    /* 读取电机反馈 */
    MotorFeedback_t *fb = Motor_GetFeedback(motor_id);
    if (!fb || !fb->updated)
        return;  /* 无新数据，保持上一次的输出值 */

    fb->updated = 0;  /* 消费数据，清除标志 */

    float actual = (float)fb->speed_rpm;
    float output = PID_Compute(pid, target_speed, actual);

    /* 存入对应槽位 */
    if (id == 0x1FF)
    {
        vol_1FF[slot] = (int16_t)output;
        need_send_1FF = 1;
        Motor_Setvoltage(0x1FF, vol_1FF[0], vol_1FF[1], vol_1FF[2], vol_1FF[3]);
        need_send_1FF = 0;
    }
    else
    {
        vol_200[slot] = (int16_t)output;
        need_send_200 = 1;
        Motor_Setvoltage(0x200, vol_200[0], vol_200[1], vol_200[2], vol_200[3]);
        need_send_200 = 0;
    }
}
