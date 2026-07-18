#include "SerialPlot.h"
#include "usart.h"        /* 提供 UART_HandleTypeDef 和 huart1 */

/* ── 内部: 发送单通道 JustFloat 帧 ── */
static void SerialPlot_SendRPM(float actual, float target)
{
    struct Frame frame;
    frame.fdata[0] = actual;
    frame.fdata[1] = target;

    frame.tail[0] = 0x00;
    frame.tail[1] = 0x00;
    frame.tail[2] = 0x80;
    frame.tail[3] = 0x7f;

    HAL_UART_Transmit(&huart1, (uint8_t *)&frame, sizeof(frame), 100);
}

/* ── 对外: 每 10ms 自动发送一次 (main 每 1ms 调用) ── */
void SerialPlot_Update(float actual, float target)
{
    static uint8_t tick = 0;
    static float  last_actual = 0.0f;

    last_actual = actual;                  /* 缓存最新值 */

    if (++tick >= 10)
    {
        tick = 0;
        SerialPlot_SendRPM(last_actual, target);
    }
}
