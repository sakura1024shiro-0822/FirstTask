#include "motor_drv.h"
#include "can_drv.h"

/* ── 8 个电机的反馈数据缓冲区 (中断写入，主循环读取) ── */
MotorFeedback_t g_feedback[GM6020_MAX_MOTORS] = {0};

/* ═══════════════════════════════════════════════════════════
 * CAN 接收回调: 解析 GM6020 电机反馈帧
 *
 * 协议说明 (GM6020):
 *   反馈帧 ID = 0x204 + motor_id  (范围 0x205 ~ 0x20C)
 *   Byte [0:1] = 转子机械角度 uint16  (0 ~ 8191, 对应 0° ~ 360°)
 *   Byte [2:3] = 转速 int16           (单位: rpm)
 *   Byte [4:5] = 实际转矩电流 int16    (raw 值, -16384 ~ +16384)
 *   Byte [6]   = 电机温度 uint8       (单位: ℃)
 *   Byte [7]   = 保留 / 故障码
 *
 * 注意: 本函数在 CAN 中断上下文中执行，必须快速返回！
 *       只做数据拷贝，不在中断中做复杂计算。
 * ═══════════════════════════════════════════════════════════ */
static void Motor_RxCallback(uint32_t stdId, uint8_t *data, uint8_t dlc)
{
    /* 过滤非 GM6020 反馈帧 */
    if (stdId < 0x205 || stdId > 0x20C)
        return;

    uint8_t idx = stdId - 0x205;          /* motor_id 1 → idx 0, ..., 8 → idx 7 */

    g_feedback[idx].angle          = ((uint16_t)data[0] << 8) | data[1];
    g_feedback[idx].speed_rpm      = ((int16_t)data[2] << 8)  | data[3];
    g_feedback[idx].torque_current = ((int16_t)data[4] << 8)  | data[5];
    g_feedback[idx].temperature    = data[6];
    g_feedback[idx].error_code     = data[7];
    g_feedback[idx].updated        = 1;    /* 通知主循环有新数据 */
}

/* ═══════════════════════════════════════════════════════════
 * 电机模块初始化: 向 CAN 驱动层注册反馈解析回调
 * ═══════════════════════════════════════════════════════════ */
void Motor_Init(void)
{
    CAN_RegisterRxCallback(Motor_RxCallback);
}

/* ═══════════════════════════════════════════════════════════
 * 一帧控制 4 个电机的转矩电流
 *
 * GM6020 电流控制帧协议:
 *   ID 1~4 → CAN ID = 0x1FF (电机按 ID 顺序占 Byte 0~1, 2~3, 4~5, 6~7)
 *   ID 5~7 → CAN ID = 0x2FF (同上)
 *   电流范围: -16384 ~ +16384 (对应 -20A ~ +20A)
 *
 * 用法: 传入目标 CAN ID 和 4 个电流值
 *   Motor_SetCurrent(0x1FF, i1, i2, i3, i4);  // 控制电机 1~4
 *   Motor_SetCurrent(0x2FF, i5, i6, i7, i8);  // 控制电机 5~7
 *   未使用的电机传 0 即可。
 * ═══════════════════════════════════════════════════════════ */
void Motor_SetVoltage(uint32_t identifier, int16_t voltage1, int16_t voltage2, int16_t voltage3, int16_t voltage4)
{
    uint8_t data[8] = {0};
    int16_t voltages[] = {voltage1, voltage2, voltage3, voltage4};

    if (identifier == 0x1FF || identifier == 0x2FF)
    {
        /* 将 4 个 int16 电流值按大端序写入 data[0:7] */
        for (int i = 0; i < 4; i++)
        {
            data[i * 2]     = (voltages[i] >> 8) & 0xFF;
            data[i * 2 + 1] =  voltages[i]       & 0xFF;
        }
        CAN_SendData(identifier, data, 8);
    }
}

void Motor_SetCurrent(uint32_t identifier, int16_t current1, int16_t current2, int16_t current3, int16_t current4)
{
    uint8_t data[8] = {0};
    int16_t currents[] = {current1, current2, current3, current4};

    if (identifier == 0x1FE || identifier == 0x2FE)
    {
        /* 将 4 个 int16 电流值按大端序写入 data[0:7] */
        for (int i = 0; i < 4; i++)
        {
            data[i * 2]     = (currents[i] >> 8) & 0xFF;
            data[i * 2 + 1] =  currents[i]       & 0xFF;
        }
        CAN_SendData(identifier, data, 8);
    }
}

/* ═══════════════════════════════════════════════════════════
 * 读取电机反馈 (主循环调用)
 *
 * 用法:
 *   MotorFeedback_t *fb = Motor_GetFeedback(1);
 *   if (fb && fb->updated) {
 *       float angle = fb->angle / 8191.0f * 360.0f;
 *       fb->updated = 0;   // 读取后清除标志
 *   }
 * ═══════════════════════════════════════════════════════════ */
MotorFeedback_t* Motor_GetFeedback(uint8_t motor_id)
{
    if (motor_id < 1 || motor_id > 8) return NULL;
    return &g_feedback[motor_id - 1];   // 写入电机ID, 返回对应的反馈数据指针
}
