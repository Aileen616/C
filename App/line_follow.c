#include "line_follow.h"
#include "motor.h"
#include <math.h>
#include <string.h>

/* 载重循迹：从原倍率 1.20 提到 1.45，前进、横向纠偏一起缩放。 */
static const float tracking_speed_scale = 1.45f;
/* 横向纠偏每 10 ms 最多改变 6 mm/s，单位 mm/s²。 */
static const float tracking_side_accel = 600.0f;
enum { PRECISION_DUTY_LIMIT = 240 };
typedef struct { float min_mm_s; uint32_t timeout_ms; } StallLimit;
static const StallLimit normal_stall = {25.0f, 2000};
/* 第五站取块沿用独立的轮速门槛和超时。 */
static const StallLimit fifth_pick_stall = {35.0f, 1500};
enum { ASSIST_DELAY_MS = 150, ASSIST_RAMP_MS = 150, ASSIST_MAX_PERMILLE = 60 };
typedef struct {
    uint16_t slow_ms;
    bool rolling;
} WheelAssist;
static struct {
    uint16_t count[MOTOR_WHEEL_COUNT];
    uint32_t still_ms[MOTOR_WHEEL_COUNT];
    float speed[MOTOR_WHEEL_COUNT], integral[MOTOR_WHEEL_COUNT];
    int direction[MOTOR_WHEEL_COUNT];
    float distance, forward_mm, planar_mm, yaw, yaw_rate, reference_yaw, side_trim;
    float tracking_side_speed;
    float previous_forward;
    WheelAssist assist[MOTOR_WHEEL_COUNT];
    RoutePosition position;
    uint32_t gyro_ms;
    bool have_gyro;
} motion;

#ifdef H7_FIFTH_PICK_DEBUG
#include <stdio.h>
/* 每 100 ms 采一帧。停车前冻结，事后通过 Pico 也能读到故障前的四轮响应。 */
typedef struct {
    uint32_t ms;
    int16_t speed_target[4], pwm[4];
    uint16_t encoder[4];
} WheelSample;
static struct {
    WheelSample samples[12];
    unsigned next, count, replay;
    bool frozen;
    int fault_wheel;
    uint32_t last_ms;
} wheel_log;

static void record_wheels(const float target[4], bool fault, int wheel)
{
    if (wheel_log.frozen || (!fault && wheel_log.count && motion.gyro_ms - wheel_log.last_ms < 100U)) return;
    WheelSample *s = &wheel_log.samples[wheel_log.next];
    s->ms = wheel_log.last_ms = motion.gyro_ms;
    Motor_GetAppliedDuty(s->pwm);
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        s->speed_target[i] = (int16_t)lroundf(target[i]);
        s->encoder[i] = motion.count[i];
    }
    wheel_log.next = (wheel_log.next + 1) % 12;
    if (wheel_log.count < 12) ++wheel_log.count;
    if (fault) {
        wheel_log.frozen = true;
        wheel_log.fault_wheel = wheel;
        wheel_log.replay = (wheel_log.next + 12 - wheel_log.count) % 12;
    }
}

int LineFollow_FormatWheelFault(char *out, unsigned size)
{
    if (!wheel_log.frozen) return 0;
    const WheelSample *s = &wheel_log.samples[wheel_log.replay];
    wheel_log.replay = (wheel_log.replay + 1) % 12;
    if (wheel_log.replay == wheel_log.next)
        wheel_log.replay = (wheel_log.next + 12 - wheel_log.count) % 12;
    static const char *const names[] = {"RL","FR","FL","RR"};
    int n = snprintf(out, size, "H7W1,%lu,%s", (unsigned long)s->ms,
                     wheel_log.fault_wheel < 0 ? "OUTPUT" : names[wheel_log.fault_wheel]);
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT && n > 0 && (unsigned)n < size; ++i)
        n += snprintf(out+n, size-(unsigned)n, ",%d,%d,%u", s->speed_target[i], s->pwm[i], (unsigned)s->encoder[i]);
    if (n < 0 || (unsigned)n + 2 > size) return 0;
    out[n++] = '\n';
    out[n] = '\0';
    return n;
}
#endif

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
#ifdef H7_FIFTH_PICK_DEBUG
    memset(&wheel_log, 0, sizeof(wheel_log));
#endif
    memset(&motion, 0, sizeof(motion));
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i)
        motion.count[i] = Motor_ReadEncoder((MotorWheel)i);
}

void LineFollow_Update(const ImuGyroSample *gyro, float *bias, uint32_t elapsed)
{
    float forward = 0, left = 0;
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        uint16_t count = Motor_ReadEncoder((MotorWheel)i);
        bool still = count == motion.count[i];
        float mm = Motor_EncoderWheelMm((MotorWheel)i, motion.count[i], count);
        motion.count[i] = count;
        motion.distance += (mm < 0 ? -mm : mm) * 0.25f;
        motion.forward_mm += mm * 0.25f; /* 四轮有符号平均值抵消横移和转动。 */
        forward += mm * 0.25f;
        left += (i == MOTOR_REAR_LEFT || i == MOTOR_FRONT_RIGHT ? mm : -mm) * 0.25f;
        motion.speed[i] += 0.35f * (mm * 1000.0f / (float)elapsed - motion.speed[i]);
        motion.still_ms[i] = still ? motion.still_ms[i] + elapsed : 0;
    }
    float previous_yaw = motion.yaw;
    float rate = gyro->dps[2] - *bias;
    uint32_t dt = motion.have_gyro ? gyro->timestamp_ms - motion.gyro_ms : 0;
    /* 长时间等下一轮时，只有四轮已停、无驱动且陀螺仪接近静止才更新零偏。
     * 保留已经测得的朝向，推动车轮或快速转动车身时继续正常积分。 */
    if (!Motor_IsActive() && LineFollow_WheelsStill(500) && fabsf(rate) < 0.6f) {
        *bias += rate * ((float)dt / (4000.0f + dt));
        rate = 0;
    }
    motion.yaw += (motion.yaw_rate + rate) * 0.0005f * (float)dt;
    motion.have_gyro = true;
    motion.gyro_ms = gyro->timestamp_ms;
    motion.yaw_rate = rate;
    float heading = ((previous_yaw + motion.yaw) * 0.5f - motion.reference_yaw) * 0.017453293f;
    motion.planar_mm += sqrtf(forward*forward + left*left);
    motion.position.forward += forward*cosf(heading) - left*sinf(heading);
    motion.position.left += forward*sinf(heading) + left*cosf(heading);
}

float LineFollow_DistanceMm(void) { return motion.distance; }
float LineFollow_ForwardMm(void) { return motion.forward_mm; }
float LineFollow_ForwardSpeedMmS(void)
{
    float sum = 0;
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) sum += motion.speed[i];
    return sum / MOTOR_WHEEL_COUNT;
}
float LineFollow_YawDeg(void) { return motion.yaw; }
float LineFollow_HeadingErrorDeg(void) { return motion.yaw - motion.reference_yaw; }

void LineFollow_BeginRelativeTurn(float degrees)
{
    /* 在停车点建立转后坐标系。累计航向、IMU 零偏、总里程及编码器采样连续。 */
    motion.reference_yaw = motion.yaw + degrees;
    motion.position = (RoutePosition){0};
    LineFollow_PrepareRestart();
}
RoutePosition LineFollow_Position(void) { return motion.position; }
float LineFollow_PlanarMm(void) { return motion.planar_mm; }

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
    memset(motion.assist, 0, sizeof(motion.assist));
    motion.previous_forward = 0;
    motion.side_trim = 0;
    motion.tracking_side_speed = 0;
}

/* 只给已正常滚动、随后持续掉速的轮子补力。补偿不进入积分，恢复即撤销。 */
static float assist_duty(unsigned i, float target, uint32_t elapsed, float forward)
{
    WheelAssist *a = &motion.assist[i];
    if (forward <= 0 || target < normal_stall.min_mm_s) {
        *a = (WheelAssist){0};
        return 0;
    }
    float speed = motion.speed[i];
    if (speed >= 0.70f * target) a->rolling = true;
    if (!a->rolling || forward < motion.previous_forward ||
        speed >= 0.45f * target || speed >= 55.0f) {
        a->slow_ms = 0;
        return 0;
    }
    uint32_t ms = a->slow_ms + elapsed;
    if (ms > ASSIST_DELAY_MS + ASSIST_RAMP_MS) ms = ASSIST_DELAY_MS + ASSIST_RAMP_MS;
    a->slow_ms = (uint16_t)ms;
    if (ms <= ASSIST_DELAY_MS) return 0;
    return (ms - ASSIST_DELAY_MS) * ((float)ASSIST_MAX_PERMILLE / ASSIST_RAMP_MS);
}

static int16_t wheel_duty(unsigned i, float target, uint32_t elapsed, int duty_limit, float assist)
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
    return direction * (int16_t)limit(demand + assist, 0, duty_limit);
}

static bool drive_targets(const float target[MOTOR_WHEEL_COUNT], uint32_t elapsed, int duty_limit,
                          bool (*apply)(const int16_t *), StallLimit stall, float assist_forward)
{
    int16_t duty[MOTOR_WHEEL_COUNT];
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        if (fabsf(target[i]) < stall.min_mm_s) motion.still_ms[i] = 0;
        if (motion.still_ms[i] >= stall.timeout_ms) {
#ifdef H7_FIFTH_PICK_DEBUG
            record_wheels(target, true, (int)i);
#endif
            return false;
        }
        float assist = assist_duty(i, target[i], elapsed, assist_forward);
        duty[i] = wheel_duty(i, target[i], elapsed, duty_limit, assist);
    }
    motion.previous_forward = assist_forward;
    bool ok = apply(duty);
#ifdef H7_FIFTH_PICK_DEBUG
    record_wheels(target, !ok, -1);
#endif
    return ok;
}

static bool drive_wheels(float forward, float side, float turn, uint32_t elapsed, int duty_limit,
                         bool (*apply)(const int16_t *), StallLimit stall, bool tracking)
{
    const float target[MOTOR_WHEEL_COUNT] = {
        [MOTOR_FRONT_LEFT]  = forward - side - turn,
        [MOTOR_REAR_LEFT]   = forward + side - turn,
        [MOTOR_FRONT_RIGHT] = forward + side + turn,
        [MOTOR_REAR_RIGHT]  = forward - side + turn
    };
    /* 窄线直行可带轻微纠偏。转弯、侧移及独立对准不补力。 */
    bool straight = tracking && fabsf(side) <= 35.0f && fabsf(turn) <= 20.0f;
    return drive_targets(target, elapsed, duty_limit, apply, stall, straight ? forward : 0);
}

/* 航向误差比例、角速度阻尼。红框单独标定，避免随抓取参数一起改变。 */
typedef struct { float kp, kd; } HeadingGains;
static const HeadingGains route_heading = {6.0f, 2.0f};   /* 直线、弯道、进站、斜移回线 */
static const HeadingGains pick_heading = {8.0f, 2.4f};    /* 找三灯、五站抓取对准、横移收中 */
static const HeadingGains frame_heading = {8.0f, 2.4f};   /* 存放区红框对准 */
static const HeadingGains recovery_heading = {4.0f, 1.6f}; /* 出横线前探、重复测试返程 */

static float heading_trim(HeadingGains gains, float error, float max_trim)
{
    return limit(-gains.kp * error - gains.kd * motion.yaw_rate, -max_trim, max_trim);
}

static bool drive_body(float forward, float side, uint32_t elapsed, bool tracking, bool line_braking,
                       HeadingGains gains, StallLimit stall)
{
    const float wheel_limit_mm_s = tracking ? 350.0f : 150.0f;
    const int duty_limit = tracking ? MOTOR_MAX_DUTY_PERMILLE : PRECISION_DUTY_LIMIT;
    float error = LineFollow_HeadingErrorDeg();
    float turn = heading_trim(gains, error, 60.0f);
    if (forward == 0 && side == 0 && fabsf(error) > 1.0f &&
        fabsf(motion.yaw_rate) < 1.0f && fabsf(turn) < 16.0f)
        turn = copysignf(16.0f, -error);
    /* 轮速接近上限时，先等比缩小纵向和横向速度，保留回正所需的轮速差。 */
    float translation = fabsf(forward) + fabsf(side);
    float available = wheel_limit_mm_s - fabsf(turn);
    if (translation > available) {
        float scale = available / translation;
        forward *= scale;
        side *= scale;
    }
    return drive_wheels(forward, side, turn, elapsed, duty_limit,
                        line_braking ? Motor_SetLineBrakeDuty : Motor_SetWheelDuty, stall, tracking);
}

bool LineFollow_TurnInPlace(uint32_t elapsed)
{
    float error = LineFollow_HeadingErrorDeg();
    /* 两次 90° 转向共用。先给末段足够的起转速度，再按实测角速度减速。 */
    float turn = -8.0f * error;
    if (fabsf(error) > LINE_FOLLOW_TURN_TOLERANCE_DEG && fabsf(turn) < 64.0f)
        turn = copysignf(64.0f, -error);
    turn = limit(turn - 2.4f * motion.yaw_rate, -280.0f, 280.0f);
    return drive_wheels(0, 0, turn, elapsed, 360, Motor_SetTurnDuty, normal_stall, false);
}

static bool drive_map(float forward, float left, uint32_t elapsed, HeadingGains gains, StallLimit stall)
{
    motion.tracking_side_speed = 0;
    float heading = LineFollow_HeadingErrorDeg() * 0.017453293f;
    return drive_body(forward*cosf(heading) + left*sinf(heading),
                      left*cosf(heading) - forward*sinf(heading), elapsed, false, false, gains, stall);
}

bool LineFollow_DriveMap(float forward, float left, uint32_t elapsed)
{
    return drive_map(forward, left, elapsed, pick_heading, normal_stall);
}

bool LineFollow_DriveRecovery(float forward, float left, uint32_t elapsed)
{
    return drive_map(forward, left, elapsed, recovery_heading, normal_stall);
}

bool LineFollow_DriveFifthPick(float forward, float left, uint32_t elapsed)
{
    return drive_map(forward, left, elapsed, pick_heading, fifth_pick_stall);
}

bool LineFollow_DriveFrame(float forward, float left, uint32_t elapsed)
{
    return drive_map(forward, left, elapsed, frame_heading, normal_stall);
}

bool LineFollow_CenterOnLine(float left, uint32_t elapsed)
{
    /* 直接沿探头排列的车体横轴收中；小角度航向修正不引入前向目标。 */
    float turn = heading_trim(pick_heading, LineFollow_HeadingErrorDeg(), 60.0f);
    motion.tracking_side_speed = 0;
    return drive_wheels(0, limit(left, -150, 150), turn, elapsed,
                        MOTOR_MAX_DUTY_PERMILLE, Motor_SetReturnDuty, normal_stall, false);
}

bool LineFollow_DiagonalToLine(float left, uint32_t elapsed)
{
    /* 与遥控的左前、右前轮组一致；航向修正仅作用于正在驱动的两轮。 */
    float wheel_speed = 2.0f * fabsf(left);
    float trim_limit = fminf(60.0f, 0.4f * wheel_speed);
    float trim = heading_trim(route_heading, LineFollow_HeadingErrorDeg(), trim_limit);
    wheel_speed = fminf(wheel_speed, 350.0f - fabsf(trim));
    float target[MOTOR_WHEEL_COUNT] = {0};
    target[left > 0 ? MOTOR_REAR_LEFT : MOTOR_FRONT_LEFT] = wheel_speed - trim;
    target[left > 0 ? MOTOR_FRONT_RIGHT : MOTOR_REAR_RIGHT] = wheel_speed + trim;
    motion.tracking_side_speed = 0;
    return drive_targets(target, elapsed, MOTOR_MAX_DUTY_PERMILLE, Motor_SetReturnDuty, normal_stall, 0);
}

bool LineFollow_Drive(float forward, float offset, bool track_narrow_line, uint32_t elapsed)
{
    return LineFollow_DriveLimited(forward, offset, track_narrow_line, elapsed, INFINITY);
}

bool LineFollow_DriveLimited(float forward, float offset, bool track_narrow_line, uint32_t elapsed,
                             float forward_limit_mm_s)
{
    float side = 0;
    float deviation = fabsf(offset);
    if (track_narrow_line) {
        float dt = elapsed * 0.001f;
        /* 持续偏线时补足横移速度；偏差变大时减小纵向步速，给横移留出时间。 */
        motion.side_trim = limit(motion.side_trim + dt * (22.0f * offset - 1.2f * motion.side_trim), -32, 32);
        side = limit(30.0f * offset + motion.side_trim, -95, 95);
        forward = forward * tracking_speed_scale / (1.0f + 0.27f * deviation);
        /* 偏到外侧后让出前进速度给横移，最外两路见线时专心横移。 */
        forward *= limit((3.0f - deviation) / 1.5f, 0.0f, 1.0f);
        float max_step = tracking_side_accel * dt;
        motion.tracking_side_speed += limit(side * tracking_speed_scale - motion.tracking_side_speed,
                                            -max_step, max_step);
        side = motion.tracking_side_speed;
    } else {
        motion.side_trim = 0;
        motion.tracking_side_speed = 0;
    }
    bool slowing = forward >= forward_limit_mm_s;
    return drive_body(fminf(forward, forward_limit_mm_s), side, elapsed, track_narrow_line,
                      slowing || !track_narrow_line || deviation > 1.5f || forward == 0.0f,
                      route_heading, normal_stall);
}
