#include "arm_servo.h"
#include "tim.h"
#include <string.h>

enum {
    MIN_US = 500, MAX_US = 2500, TRIM_LIMIT_US = 12, STEP_MS = 25,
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
static uint8_t angle[ARM_AXIS_COUNT], target[ARM_AXIS_COUNT];
static uint8_t home_base;
static int8_t trim, target_trim;
static uint32_t last_step, settled_since;
static bool ready, settling, base_on, base_referenced, grip_on;

static void write_pose(void)
{
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        uint32_t pulse_us = 0;
        if ((i != ARM_BASE || base_on) && (i != ARM_GRIPPER || grip_on)) {
            int pulse = MIN_US + angle[i] * (MAX_US - MIN_US) / 180;
            if (i == ARM_BASE) pulse += trim;
            if (pulse < MIN_US) pulse = MIN_US;
            if (pulse > MAX_US) pulse = MAX_US;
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

/* 升级交接的是最后发出的指令角，PWM 只在实际请求 HOME 时启用。 */
bool ArmServo_GetReference(uint8_t pose[ARM_AXIS_COUNT], int8_t *base_trim)
{
    if (!base_referenced || (state != ARM_OFF && !grip_on)) return false;
    memcpy(pose, angle, sizeof(angle));
    *base_trim = trim;
    return true;
}

void ArmServo_RestoreReference(const uint8_t pose[ARM_AXIS_COUNT], int8_t base_trim)
{
    if (state != ARM_OFF || base_trim < -TRIM_LIMIT_US || base_trim > TRIM_LIMIT_US) return;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i)
        if (pose[i] > 180) return;
    memcpy(angle, pose, sizeof(angle));
    memcpy(target, pose, sizeof(target));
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
    last_step = HAL_GetTick();
    write_pose();
}

void ArmServo_Home(void) { start_home(ARM_HOME_BASE); }
void ArmServo_Home2(void) { start_home(ARM_HOME2_BASE); }

bool ArmServo_SetPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d, int8_t base_trim_us)
{
    const uint8_t next[ARM_AXIS_COUNT] = {a, b, c, d};
    if (state != ARM_MANUAL || base_trim_us < -TRIM_LIMIT_US || base_trim_us > TRIM_LIMIT_US)
        return false;
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        if (next[i] > 180) return false;
    }
    memcpy(target, next, sizeof(target));
    target_trim = base_trim_us;
    return true;
}

static bool command_at_target(void)
{
    return trim == target_trim && memcmp(angle, target, sizeof(angle)) == 0;
}

bool ArmServo_AtTarget(void)
{
    return state == ARM_MANUAL && command_at_target();
}

bool ArmServo_AtPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
    const uint8_t pose[ARM_AXIS_COUNT] = {a, b, c, d};
    return ArmServo_AtTarget() && base_on && grip_on && trim == 0 &&
           memcmp(angle, pose, sizeof(pose)) == 0;
}

bool ArmServo_AtHome(void)
{
    return ArmServo_AtPose(ARM_HOME_BASE, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP);
}

static void advance_home(uint32_t now)
{
    if (!command_at_target()) return;
    if (!settling) {
        settled_since = now;
        settling = true;
    }
    uint32_t elapsed = now - settled_since;
    switch (state) {
    case ARM_CLEARANCE:
        if (elapsed < CLEAR_SETTLE_MS) return;
        /* 肩、肘继续维持 130°、115°。已有云台指令时从该角度逐度转至右方。 */
        target[ARM_BASE] = home_base;
        base_on = true;
        target_trim = 0;
        state = ARM_TURN_BASE;
        break;
    case ARM_TURN_BASE:
        if (elapsed < BASE_SETTLE_MS) return;
        base_referenced = true;
        target[ARM_SHOULDER] = ARM_HOME_SHOULDER;
        target[ARM_ELBOW] = ARM_HOME_ELBOW;
        target[ARM_GRIPPER] = ARM_HOME_GRIP;
        grip_on = true;
        state = ARM_FINAL_POSE;
        break;
    case ARM_FINAL_POSE:
        if (elapsed < FINAL_SETTLE_MS) return;
        state = ARM_MANUAL;
        break;
    default:
        return;
    }
    settling = false;
}

void ArmServo_Process(void)
{
    uint32_t now = HAL_GetTick();
    if (state == ARM_OFF || state == ARM_HOME_PAUSED || now - last_step < STEP_MS) return;
    last_step = now;
    /* 主循环偶尔延迟时也只走一步，避免跳角。 */
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        if (angle[i] < target[i]) ++angle[i];
        else if (angle[i] > target[i]) --angle[i];
    }
    if (trim < target_trim) ++trim;
    else if (trim > target_trim) --trim;
    if (homing()) advance_home(now);
    write_pose();
}

bool ArmServo_GetTarget(uint8_t angles[ARM_AXIS_COUNT])
{
    memcpy(angles, target, sizeof(target));
    return state == ARM_MANUAL || homing();
}

void ArmServo_Hold(void)
{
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

