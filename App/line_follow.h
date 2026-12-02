#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include "imu.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float offset;        /* 单位为探头间距，黑线在车体左侧为正。 */
    unsigned count;
    bool normal, cross, cross_entry;
} LineReading;

LineReading LineFollow_Decode(uint8_t black_mask);
void LineFollow_Reset(void);
/* 四轮编码器持续静止后才能开始模拟抓取。再起步仅清轮速控制器，保留里程和航向。 */
bool LineFollow_WheelsStill(uint32_t duration_ms);
void LineFollow_PrepareRestart(void);
/* 每个控制周期更新编码器速度、短程里程和经零偏校正的相对航向。 */
void LineFollow_Update(const ImuGyroSample *gyro, float bias_dps, uint32_t elapsed_ms);
float LineFollow_DistanceMm(void);
float LineFollow_ForwardMm(void);
float LineFollow_YawDeg(void);
/* 窄线偏差只调横移，IMU 全程锁定起步航向。看见横线时关闭横移。 */
bool LineFollow_Drive(float forward_mm_s, float offset, bool track_narrow_line, uint32_t elapsed_ms);

#endif
