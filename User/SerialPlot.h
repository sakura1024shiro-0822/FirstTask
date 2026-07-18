#ifndef __SerialPlot_h__
#define __SerialPlot_h__

#define CH_COUNT 2

struct Frame {
    float fdata[CH_COUNT];
    unsigned char tail[4];
};

/**
 * @brief  串口绘图更新 (main 循环中每 1ms 调用)
 * @param  rpm : 电机实际转速
 * @note   内部自动降频至 100Hz，无需调用者关心发送时机
 *         VOFA+ 配置: JustFloat / 115200 / 通道数 1
 */
void SerialPlot_Update(float rpm, float target);

#endif /* __SerialPlot_h__ */
