#ifndef TRACKING_H
#define TRACKING_H

#include <stdbool.h>
#include <stdint.h>

#define TRACKING_CHANNEL_COUNT 8U

typedef struct {
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint8_t high_mask;   /* 位 0~7 对应 X1~X8，1 为模块上报的高电平。 */
    uint8_t black_mask;  /* 位 0~7 对应 X1~X8，1 表示探头检测到黑线。 */
} TrackingDigitalSample;

/* 在 UART7 初始化后调用。预热由主循环计时，默认启动数字输出。 */
bool Tracking_Init(void);
/* 主循环调用，非阻塞收发。 */
void Tracking_Process(void);
/* 返回最近的有效完整样本。未收到数据或超过 500 ms 时返回 false。 */
bool Tracking_GetDigital(TrackingDigitalSample *sample);

#endif
