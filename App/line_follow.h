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
void LineFollow_Update(const ImuGyroSample *gyro, float *bias_dps, uint32_t elapsed_ms);
float LineFollow_DistanceMm(void);
float LineFollow_ForwardMm(void);
float LineFollow_ForwardSpeedMmS(void);
float LineFollow_YawDeg(void);
/* 第五站两次原地转向共用的到位误差。相对当前车头设置目标，向左为正。 */
#define LINE_FOLLOW_TURN_TOLERANCE_DEG 2.0f
void LineFollow_BeginRelativeTurn(float degrees);
bool LineFollow_TurnInPlace(uint32_t elapsed_ms);
float LineFollow_HeadingErrorDeg(void);
/* 当前参考航向为基准，前、左为正；含离线期间的横移及视觉微调。 */
typedef struct { float forward, left; } RoutePosition;
RoutePosition LineFollow_Position(void);
/* 每周期前后、横向位移向量长度的累加；纯原地转动不计入底盘平移行程。 */
float LineFollow_PlanarMm(void);
/* 前四站找三灯和视觉抓取对准。 */
bool LineFollow_DriveMap(float forward_mm_s, float left_mm_s, uint32_t elapsed_ms);
/* 出横线前探和重复测试返程沿用原航向参数。 */
bool LineFollow_DriveRecovery(float forward_mm_s, float left_mm_s, uint32_t elapsed_ms);
/* 第五站取块对中使用独立的单轮堵转门槛，坐标系与 DriveMap 一致。 */
bool LineFollow_DriveFifthPick(float forward_mm_s, float left_mm_s, uint32_t elapsed_ms);
/* 存放区对准专用，按进入对准时的航向约束前后、左右平移。 */
bool LineFollow_DriveFrame(float forward_mm_s, float left_mm_s, uint32_t elapsed_ms);
/* 四轮沿车体横轴收中，正值向左。 */
bool LineFollow_CenterOnLine(float left_mm_s, uint32_t elapsed_ms);
/* 左向分量为正选左前，负选右前。仅驱动相应的对角轮组。 */
bool LineFollow_DiagonalToLine(float left_mm_s, uint32_t elapsed_ms);
#ifdef H7_FIFTH_PICK_DEBUG
int LineFollow_FormatWheelFault(char *out, unsigned size);
#endif
/* 窄线偏差只调横移，IMU 全程锁定起步航向。看见横线时关闭横移。 */
bool LineFollow_Drive(float forward_mm_s, float offset, bool track_narrow_line, uint32_t elapsed_ms);
bool LineFollow_DriveLimited(float forward_mm_s, float offset, bool track_narrow_line,
                             uint32_t elapsed_ms, float forward_limit_mm_s);

#endif
