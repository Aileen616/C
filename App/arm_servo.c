#include "arm_servo.h"
#include "tim.h"
#include <math.h>
#include <string.h>

enum {
    MIN_US = 500, MAX_US = 2500, TRIM_LIMIT_US = 12, PWM_FRAME_MS = 20,
    BASE_PEAK_DEG_PER_SEC = 270, BASE_MIN_MOVE_FRAMES = 3,
    FRAME_BASE_PEAK_DEG_PER_SEC = 180, FRAME_BASE_MIN_MOVE_FRAMES = 4,
    PEAK_DEG_PER_SEC = 150, MIN_MOVE_FRAMES = 5,
    CLEAR_SHOULDER = 130, CLEAR_ELBOW = 115,
    /* 无舵机角度反馈。以下为到达指令角之后的等待时间，需在实车带载时核对。 */
    CLEAR_SETTLE_MS = 1500, BASE_SETTLE_MS = 1500, FINAL_SETTLE_MS = 300
};

typedef enum {
    ARM_OFF, ARM_CLEARANCE, ARM_TURN_BASE, ARM_FINAL_POSE, ARM_MANUAL, ARM_HOME_PAUSED
} ArmState;

static const struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
} output[ARM_AXIS_COUNT] = {
    {&htim4, TIM_CHANNEL_3},  /* H2：云台 */
    {&htim4, TIM_CHANNEL_4},  /* H3：肩 */
    {&htim15, TIM_CHANNEL_1}, /* H4：肘 */
    {&htim15, TIM_CHANNEL_2}  /* H5：夹爪 */
};

static ArmState state;
/* 用小数角计算中间脉宽，仅在 PWM 和整数角接口处量化。 */
static float angle[ARM_AXIS_COUNT], start[ARM_AXIS_COUNT], target[ARM_AXIS_COUNT];
static uint8_t home_base;
static float trim, start_trim, target_trim;
static unsigned frame, move_frames;
static uint32_t frame_ms, settled_since;
static bool ready, settling, base_on, base_referenced, grip_on;

static float angle_pulse_us(float degrees)
{
    return MIN_US + degrees * (MAX_US - MIN_US) / 180.0f;
}

/* 旧版手机指令和升级交接角也要落在当前云台行程内。 */
static uint8_t base_command(uint8_t degrees)
{
    if (degrees < ARM_HOME2_BASE) return ARM_HOME2_BASE;
    return degrees > ARM_HOME_BASE ? ARM_HOME_BASE : degrees;
}

static void write_pose(void)
{
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        uint32_t pulse_us = 0;
        if ((i != ARM_BASE || base_on) && (i != ARM_GRIPPER || grip_on)) {
            float pulse = angle_pulse_us(angle[i]);
            float min_pulse = i == ARM_BASE ? angle_pulse_us(ARM_HOME2_BASE) : MIN_US;
            float max_pulse = i == ARM_BASE ? angle_pulse_us(ARM_HOME_BASE) : MAX_US;
            if (i == ARM_BASE) pulse += trim;
            if (pulse < min_pulse) pulse = min_pulse;
            if (pulse > max_pulse) pulse = max_pulse;
            pulse_us = (uint32_t)pulse;
        }
        __HAL_TIM_SET_COMPARE(output[i].timer, output[i].channel, pulse_us);
    }
}

bool ArmServo_Init(void)
{
    if (ready) return true;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        __HAL_TIM_SET_COMPARE(output[i].timer, output[i].channel, 0);
        if (HAL_TIM_PWM_Start(output[i].timer, output[i].channel) != HAL_OK) {
            while (i > 0) {
                --i;
                HAL_TIM_PWM_Stop(output[i].timer, output[i].channel);
            }
            return false;
        }
    }
    ready = true;
    return true;
}

static bool homing(void)
{
    return state == ARM_CLEARANCE || state == ARM_TURN_BASE || state == ARM_FINAL_POSE;
}

/* 五次曲线 s(u)=10u³−15u⁴+6u⁵，速度峰值为平均速度的 1.875 倍。 */
static void plan_move(bool carrying_frame)
{
    memcpy(start, angle, sizeof(start));
    start_trim = trim;
    /* 按各轴限速分别算帧数，多轴联动时共用最长时间，保持同步到位。 */
    move_frames = 0;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        float delta = target[i] - start[i];
        if (i == ARM_BASE) delta += (target_trim - start_trim) * 180.0f / (MAX_US - MIN_US);
        unsigned peak = PEAK_DEG_PER_SEC, minimum = MIN_MOVE_FRAMES;
        if (i == ARM_BASE) {
            peak = carrying_frame ? FRAME_BASE_PEAK_DEG_PER_SEC : BASE_PEAK_DEG_PER_SEC;
            minimum = carrying_frame ? FRAME_BASE_MIN_MOVE_FRAMES : BASE_MIN_MOVE_FRAMES;
        }
        unsigned frames = (unsigned)ceilf(1.875f * fabsf(delta) * 1000.0f / (peak * PWM_FRAME_MS));
        if (frames && frames < minimum) frames = minimum;
        if (frames > move_frames) move_frames = frames;
    }
    frame = 0;
    frame_ms = HAL_GetTick();
    if (!move_frames) {
        memcpy(angle, target, sizeof(angle));
        trim = target_trim;
    }
}

static void step_move(uint32_t now)
{
    uint32_t elapsed = now - frame_ms;
    if (elapsed < PWM_FRAME_MS) return;
    /* 普通调度抖动保留帧相位；长时间阻塞后也只前进一步。 */
    frame_ms = elapsed >= 2U * PWM_FRAME_MS ? now : frame_ms + PWM_FRAME_MS;
    if (frame == move_frames) {
        move_frames = 0; /* 最终指令已留出一帧供 PWM 装载。 */
        return;
    }
    ++frame;
    if (frame == move_frames) {
        memcpy(angle, target, sizeof(angle));
        trim = target_trim;
        frame_ms = now;
    } else {
        float u = (float)frame / move_frames;
        float s = u*u*u * (10.0f + u * (-15.0f + 6.0f*u));
        for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i)
            angle[i] = start[i] + (target[i] - start[i]) * s;
        trim = start_trim + (target_trim - start_trim) * s;
    }
    write_pose();
}

/* 升级交接的是最后发出的指令角，PWM 只在实际请求 HOME 时启用。 */
bool ArmServo_GetReference(uint8_t pose[ARM_AXIS_COUNT], int8_t *base_trim)
{
    if (!base_referenced || (state != ARM_OFF && !grip_on) || move_frames) return false;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) pose[i] = (uint8_t)lroundf(angle[i]);
    *base_trim = (int8_t)lroundf(trim);
    return true;
}

void ArmServo_RestoreReference(const uint8_t pose[ARM_AXIS_COUNT], int8_t base_trim)
{
    if (state != ARM_OFF || base_trim < -TRIM_LIMIT_US || base_trim > TRIM_LIMIT_US) return;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i)
        if (pose[i] > 180) return;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i)
        target[i] = angle[i] = i == ARM_BASE ? base_command(pose[i]) : pose[i];
    target_trim = trim = base_trim;
    base_referenced = true;
}

static void start_home(uint8_t base)
{
    if (!ready || homing()) return;
    home_base = base;
    if (state == ARM_OFF && !base_referenced) {
        /* 无交接记录时，首次回位默认机械臂已放在所选 HOME 附近。 */
        angle[ARM_BASE] = base;
        angle[ARM_SHOULDER] = ARM_HOME_SHOULDER;
        angle[ARM_ELBOW] = ARM_HOME_ELBOW;
        angle[ARM_GRIPPER] = ARM_HOME_GRIP;
        trim = 0;
    } else if (state == ARM_OFF) {
        base_on = grip_on = true;
    }
    /* 从手动运动中回位时，先冻结云台和夹爪正在输出的指令。 */
    memcpy(target, angle, sizeof(target));
    target_trim = trim;
    target[ARM_SHOULDER] = CLEAR_SHOULDER;
    target[ARM_ELBOW] = CLEAR_ELBOW;
    state = ARM_CLEARANCE;
    settling = false;
    plan_move(false);
    write_pose();
}

void ArmServo_Home(void) { start_home(ARM_HOME_BASE); }
void ArmServo_Home2(void) { start_home(ARM_HOME2_BASE); }

static bool set_pose(uint8_t a, uint8_t b, uint8_t c, uint8_t d, int8_t base_trim_us,
                     bool carrying_frame, uint16_t move_ms)
{
    uint8_t next[ARM_AXIS_COUNT] = {a, b, c, d};
    if (state != ARM_MANUAL || base_trim_us < -TRIM_LIMIT_US || base_trim_us > TRIM_LIMIT_US)
        return false;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        if (next[i] > 180) return false;
    }
    next[ARM_BASE] = base_command(a);
    bool changed = target_trim != base_trim_us;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        if (target[i] != next[i]) changed = true;
        target[i] = next[i];
    }
    target_trim = base_trim_us;
    if (changed) {
        plan_move(carrying_frame);
        /* 只延展本次曲线，不改变后续动作的限速和到位等待。 */
        unsigned frames = (move_ms + PWM_FRAME_MS - 1U) / PWM_FRAME_MS;
        if (move_frames && frames > move_frames) move_frames = frames;
    }
    return true;
}

bool ArmServo_SetPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d, int8_t base_trim_us)
{
    return set_pose(a, b, c, d, base_trim_us, false, 0);
}

bool ArmServo_SetBlockPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint16_t move_ms)
{
    return set_pose(a, b, c, d, 0, false, move_ms);
}

bool ArmServo_SetFrameCarryPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
    return set_pose(a, b, c, d, 0, true, 0);
}

bool ArmServo_AtTarget(void)
{
    return state == ARM_MANUAL && !move_frames;
}

bool ArmServo_AtPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
    return ArmServo_AtTarget() && base_on && grip_on && trim == 0 &&
           angle[ARM_BASE] == a && angle[ARM_SHOULDER] == b && angle[ARM_ELBOW] == c && angle[ARM_GRIPPER] == d;
}

bool ArmServo_AtGripPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
    /* AtPose 已等待最后一帧装载。用期望角换算脉宽，避免把错误目标当作到位。 */
    if (!ArmServo_AtPose(a, b, c, d) || target[ARM_GRIPPER] != d) return false;
    TIM_TypeDef *timer = htim15.Instance;
    return (timer->CR1 & TIM_CR1_CEN) && (timer->CCER & TIM_CCER_CC2E) &&
           (timer->BDTR & TIM_BDTR_MOE) &&
           __HAL_TIM_GET_COMPARE(&htim15, TIM_CHANNEL_2) == (uint32_t)angle_pulse_us(d);
}

bool ArmServo_AtHome(void)
{
    return ArmServo_AtPose(ARM_HOME_BASE, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP);
}

static bool advance_home(uint32_t now)
{
    if (!settling) {
        settled_since = now;
        settling = true;
    }
    uint32_t elapsed = now - settled_since;
    switch (state) {
    case ARM_CLEARANCE:
        if (elapsed < CLEAR_SETTLE_MS) return false;
        /* 肩、肘维持避让姿态，直到云台转动时间窗结束。 */
        target[ARM_BASE] = home_base;
        base_on = true;
        target_trim = 0;
        state = ARM_TURN_BASE;
        break;
    case ARM_TURN_BASE:
        if (elapsed < BASE_SETTLE_MS) return false;
        base_referenced = true;
        target[ARM_SHOULDER] = ARM_HOME_SHOULDER;
        target[ARM_ELBOW] = ARM_HOME_ELBOW;
        target[ARM_GRIPPER] = ARM_HOME_GRIP;
        grip_on = true;
        state = ARM_FINAL_POSE;
        break;
    case ARM_FINAL_POSE:
        if (elapsed < FINAL_SETTLE_MS) return false;
        state = ARM_MANUAL;
        break;
    default:
        return false;
    }
    settling = false;
    return true;
}

void ArmServo_Process(void)
{
    uint32_t now = HAL_GetTick();
    if (state == ARM_OFF || state == ARM_HOME_PAUSED) return;
    if (move_frames) step_move(now);
    if (!move_frames && homing() && advance_home(now)) {
        plan_move(false);
        write_pose(); /* 角度相同也可能需要首次启用云台或夹爪。 */
    }
}

bool ArmServo_GetTarget(uint8_t angles[ARM_AXIS_COUNT])
{
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) angles[i] = (uint8_t)lroundf(target[i]);
    return state == ARM_MANUAL || homing();
}

void ArmServo_Hold(void)
{
    move_frames = 0;
    memcpy(target, angle, sizeof(target));
    target_trim = trim;
    if (homing()) {
        /* 首次转云台时，开环舵机的中间角未知，撤去云台脉冲；肩肘继续支撑。
         * 再次点 HOME 后从避让阶段重走，暂停时不接受普通调角。 */
        if (!base_referenced) base_on = false;
        state = ARM_HOME_PAUSED;
        settling = false;
        write_pose();
    }
}

