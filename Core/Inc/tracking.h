#ifndef TRACKING_H
#define TRACKING_H

#include <stdbool.h>
#include <stdint.h>

#define TRACKING_CHANNEL_COUNT 8U

typedef enum {
    TRACKING_OUTPUT_DIGITAL = 1U << 0,
    TRACKING_OUTPUT_ANALOG = 1U << 1,
    TRACKING_OUTPUT_BOTH = TRACKING_OUTPUT_DIGITAL | TRACKING_OUTPUT_ANALOG
} TrackingOutput;

typedef struct {
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint8_t high_mask;   /* 位 0~7 对应 X1~X8，1 为模块上报的高电平。 */
    uint8_t black_mask;  /* 位 0~7 对应 X1~X8，1 表示探头检测到黑线。 */
} TrackingDigitalSample;

typedef struct {
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint16_t channel[TRACKING_CHANNEL_COUNT]; /* X1~X8，原始值 0~4096。 */
} TrackingAnalogSample;

/* 在 UART7 初始化后调用。预热由主循环计时，默认启动数字输出。 */
bool Tracking_Init(void);
/* 主循环调用，非阻塞收发。 */
void Tracking_Process(void);
/* 主循环切换输出模式，等待下一个完整的新帧后才提供样本。
 * 返回 true 表示命令已排队。传输未结束时返回 false，可在下次主循环重试。 */
bool Tracking_SetOutput(TrackingOutput output);
/* 返回最近的有效完整样本。未收到数据或超过 500 ms 时返回 false。 */
bool Tracking_GetDigital(TrackingDigitalSample *sample);
bool Tracking_GetAnalog(TrackingAnalogSample *sample);

#endif
