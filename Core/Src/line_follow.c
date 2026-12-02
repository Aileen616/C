#include "line_follow.h"
#include "motor.h"
#include <string.h>

/* 260 系列套件初值：75 mm 麦轮、30:1 减速、11 线 AB 编码器四倍频。 */
static const float mm_per_tick = 3.141593f * 75.0f / (30.0f * 11.0f * 4.0f);
/* 正常循迹提速 20%，纵向和横向同步缩放以保持过弯方向。进站慢行仍使用原速度。 */
static const float tracking_speed_scale = 1.20f;
enum { STALL_MS = 750, DUTY_LIMIT = 240 };
static struct {
    uint16_t count[MOTOR_WHEEL_COUNT];
    uint32_t still_ms[MOTOR_WHEEL_COUNT];
    float speed[MOTOR_WHEEL_COUNT], integral[MOTOR_WHEEL_COUNT];
    int direction[MOTOR_WHEEL_COUNT];
    float distance, forward_mm, yaw, yaw_rate, side_trim;
    uint32_t gyro_ms;
    bool have_gyro;
} motion;

static float limit(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

LineReading LineFollow_Decode(uint8_t mask)
{
    LineReading line = {0};
    int sum = 0;
    unsigned groups = 0;
    for (unsigned i = 0; i < 8; ++i) {
        if ((mask & (1U << i)) == 0) continue;
        if (i == 0 || !(mask & (1U << (i - 1)))) ++groups;
        ++line.count;
        sum += 7 - 2 * (int)i; /* L1 在左，L8 在右。 */
    }
    if (line.count) line.offset = (float)sum / (2.0f * (float)line.count);
    line.normal = groups == 1 && line.count <= 4;
    /* 实车右侧先压到第一横线时出现 0x98 → 0xF8。孤立端点仅作进线提示。 */
    bool both_wings = line.count >= 6 && (mask & 0x03U) && (mask & 0xC0U);
    line.cross = both_wings || mask == 0xF8U || mask == 0x1FU;
    line.cross_entry = groups > 1 && (mask & 0x18U) == 0x18U && (mask & 0x81U);
    return line;
}

void LineFollow_Reset(void)
{
    memset(&motion, 0, sizeof(motion));
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i)
        motion.count[i] = Motor_ReadEncoder((MotorWheel)i);
}

void LineFollow_Update(const ImuGyroSample *gyro, float bias, uint32_t elapsed)
{
    /* 与固化版本一致，选 Z 轴、符号 +1；用采样时间戳积分。 */
    float rate = gyro->dps[2] - bias;
    if (motion.have_gyro) {
        uint32_t dt = gyro->timestamp_ms - motion.gyro_ms;
        motion.yaw += (motion.yaw_rate + rate) * 0.0005f * (float)dt;
    }
    motion.have_gyro = true;
    motion.gyro_ms = gyro->timestamp_ms;
    motion.yaw_rate = rate;
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        uint16_t count = Motor_ReadEncoder((MotorWheel)i);
        uint16_t wrapped = (uint16_t)(count - motion.count[i]);
        int ticks = wrapped <= 32767U ? (int)wrapped : (int)wrapped - 65536;
        motion.count[i] = count;
        /* 实车前进记录：左轮原始计数递减，右轮递增。横移时允许对角轮反转。 */
        if (i == MOTOR_FRONT_LEFT || i == MOTOR_REAR_LEFT) ticks = -ticks;
        float mm = (float)ticks * mm_per_tick;
        motion.distance += (mm < 0 ? -mm : mm) * 0.25f;
        motion.forward_mm += mm * 0.25f; /* 四轮有符号平均值抵消横移和转动。 */
        motion.speed[i] += 0.35f * (mm * 1000.0f / (float)elapsed - motion.speed[i]);
        motion.still_ms[i] = ticks == 0 ? motion.still_ms[i] + elapsed : 0;
    }
}

float LineFollow_DistanceMm(void) { return motion.distance; }
float LineFollow_ForwardMm(void) { return motion.forward_mm; }
float LineFollow_YawDeg(void) { return motion.yaw; }

bool LineFollow_WheelsStill(uint32_t duration_ms)
{
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i)
        if (motion.still_ms[i] < duration_ms) return false;
    return true;
}

void LineFollow_PrepareRestart(void)
{
    /* 停顿不应计入下次起步的堵转时间，也不应沿用刹车前的积分。 */
    memset(motion.still_ms, 0, sizeof(motion.still_ms));
    memset(motion.integral, 0, sizeof(motion.integral));
    memset(motion.direction, 0, sizeof(motion.direction));
    motion.side_trim = 0;
}

static int16_t wheel_duty(unsigned i, float target, uint32_t elapsed)
{
    int direction = target < 0 ? -1 : 1;
    float magnitude = direction * target;
    /* 零速附近留滞回区，避免斜行时反复触发电机驱动的换向制动。 */
    if (magnitude < 6.0f || (direction != motion.direction[i] && magnitude < 13.0f)) {
        motion.direction[i] = 0;
        motion.integral[i] = 0;
        return 0;
    }
    if (direction != motion.direction[i]) motion.integral[i] = 0;
    motion.direction[i] = direction;
    float error = magnitude - direction * motion.speed[i];
    motion.integral[i] = limit(motion.integral[i] + 0.003f * elapsed * error, -55, 75);
    float demand = 35.0f + 0.9f * magnitude + 0.65f * error + motion.integral[i];
    return direction * (int16_t)limit(demand, 0, DUTY_LIMIT);
}

bool LineFollow_Drive(float forward, float offset, bool track_narrow_line, uint32_t elapsed)
{
    float side = 0;
    if (track_narrow_line) {
        float dt = elapsed * 0.001f;
        /* 持续偏线时补足横移速度；偏差变大时减小纵向步速，给横移留出时间。 */
        motion.side_trim = limit(motion.side_trim + dt * (22.0f * offset - 1.2f * motion.side_trim), -32, 32);
        side = limit(30.0f * offset + motion.side_trim, -95, 95);
        float deviation = offset < 0 ? -offset : offset;
        forward = forward * tracking_speed_scale / (1.0f + 0.27f * deviation);
        side *= tracking_speed_scale;
    } else {
        motion.side_trim = 0;
    }
    /* 唯一旋转指令来自相对初始航向的负反馈，入弯和进站都保持零度参考。 */
    float turn = limit(-4.0f * motion.yaw - 1.6f * motion.yaw_rate, -60, 60);
    /* 轮速接近上限时，先等比缩小纵向和横向速度，保留回正所需的轮速差。 */
    float translation = forward + (side < 0 ? -side : side);
    float available = 150.0f - (turn < 0 ? -turn : turn);
    if (translation > available) {
        float scale = available / translation;
        forward *= scale;
        side *= scale;
    }
    const float target[MOTOR_WHEEL_COUNT] = {
        [MOTOR_FRONT_LEFT]  = forward - side - turn,
        [MOTOR_REAR_LEFT]   = forward + side - turn,
        [MOTOR_FRONT_RIGHT] = forward + side + turn,
        [MOTOR_REAR_RIGHT]  = forward - side + turn
    };
    int16_t duty[MOTOR_WHEEL_COUNT];
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        if (target[i] > -25.0f && target[i] < 25.0f) motion.still_ms[i] = 0;
        if (motion.still_ms[i] >= STALL_MS) return false;
        duty[i] = wheel_duty(i, target[i], elapsed);
    }
    return Motor_SetWheelDuty(duty);
}
