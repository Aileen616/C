#include "motor.h"
#include "tim.h"

typedef struct {
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    uint32_t pwm_channel;
    TIM_HandleTypeDef *encoder;
} WheelPins;

/* 高云三_2 的 tb6612V2.0 电机座和 H7 转接板，以插座旁的轮位为准。
 *                        IN1 / IN2       PWM              编码器 A / B */
static const WheelPins wheels[MOTOR_WHEEL_COUNT] = {
    {BIN1_1_GPIO_Port, BIN1_1_Pin, BIN2_1_GPIO_Port, BIN2_1_Pin, TIM_CHANNEL_2, &htim5}, /* U6 左后 PE10/PC1，PA7，PA0/PA1 */
    {AIN1_2_GPIO_Port, AIN1_2_Pin, AIN2_2_GPIO_Port, AIN2_2_Pin, TIM_CHANNEL_3, &htim1}, /* U7 右前 PA5/PC4，PB0，PA8/PE11 */
    {AIN1_1_GPIO_Port, AIN1_1_Pin, AIN2_1_GPIO_Port, AIN2_1_Pin, TIM_CHANNEL_1, &htim2}, /* U5 左前 PE3/PE4，PA6，PA15/PB3 */
    {BIN1_2_GPIO_Port, BIN1_2_Pin, BIN2_2_GPIO_Port, BIN2_2_Pin, TIM_CHANNEL_4, &htim8}  /* U8 右后 PC5/PD10，PB1，PC6/PC7 */
};

enum { RAMP_INTERVAL_MS = 10, RAMP_STEP_PERMILLE = 8, TURN_STEP_PERMILLE = 16, RETURN_STEP_PERMILLE = 32,
       LINE_BRAKE_STEP_PERMILLE = 32, REVERSE_PAUSE_MS = 100 };
static int16_t target[MOTOR_WHEEL_COUNT];
static int16_t applied[MOTOR_WHEEL_COUNT];
static int8_t last_sign[MOTOR_WHEEL_COUNT];
static uint8_t ramp_ms;
static volatile bool line_braking;
static volatile uint8_t acceleration_step;
static uint8_t quiet_ms[MOTOR_WHEEL_COUNT];
static volatile uint16_t remaining_ms;
static volatile bool initialized;

static void write_wheel(unsigned i, int16_t duty)
{
    const WheelPins *w = &wheels[i];
    uint32_t magnitude = (uint32_t)(duty < 0 ? -duty : duty);
    uint32_t ticks = (htim3.Instance->ARR + 1U) * magnitude / 1000U;

    /* 驱动板已把 STBY 接至 VCC；零输出按参考板使用 IN1=IN2=1 短刹。 */
    HAL_GPIO_WritePin(w->in1_port, w->in1_pin, duty < 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(w->in2_port, w->in2_pin, duty > 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, w->pwm_channel, ticks);
    applied[i] = duty;
    if (duty != 0) {
        last_sign[i] = duty > 0 ? 1 : -1;
        quiet_ms[i] = 0;
    }
}

static void brake_all(void)
{
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        if (applied[i] != 0) {
            write_wheel(i, 0);
        }
    }
    ramp_ms = 0;
}

bool Motor_Init(void)
{
    if (initialized) {
        Motor_Stop();
        return true;
    }
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        write_wheel(i, 0);
        if (HAL_TIM_Encoder_Start(wheels[i].encoder, TIM_CHANNEL_ALL) != HAL_OK ||
            HAL_TIM_PWM_Start(&htim3, wheels[i].pwm_channel) != HAL_OK) {
            /* 启动某一路失败时，撤销本轮已启动的通道，允许重新初始化。 */
            for (unsigned j = 0; j <= i; ++j) {
                HAL_TIM_PWM_Stop(&htim3, wheels[j].pwm_channel);
                HAL_TIM_Encoder_Stop(wheels[j].encoder, TIM_CHANNEL_ALL);
            }
            return false;
        }
    }
    initialized = true;
    return true;
}

void Motor_Stop(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    remaining_ms = 0;
    brake_all();
    __set_PRIMASK(irq);
}

static bool set_duty(const int16_t duty[MOTOR_WHEEL_COUNT], bool wheel_coordinates, bool brake_faster,
                     uint8_t accel_step)
{
    if (!initialized || duty == NULL) {
        Motor_Stop();
        return false;
    }
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        if (duty[i] < -MOTOR_MAX_DUTY_PERMILLE || duty[i] > MOTOR_MAX_DUTY_PERMILLE) {
            Motor_Stop();
            return false;
        }
    }
    /* 四轮目标作为一组交给节拍中断，避免跨两帧混用。 */
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        /* 实车左侧两轮电气极性反向，遥控和自动循迹共用这一处换算。 */
        bool invert = wheel_coordinates && (i == MOTOR_FRONT_LEFT || i == MOTOR_REAR_LEFT);
        target[i] = invert ? -duty[i] : duty[i];
    }
    line_braking = brake_faster;
    acceleration_step = accel_step;
    remaining_ms = MOTOR_TIMEOUT_MS;
    __set_PRIMASK(irq);
    return true;
}

bool Motor_SetDuty(const int16_t duty[MOTOR_WHEEL_COUNT])
{
    return set_duty(duty, false, false, RAMP_STEP_PERMILLE);
}

bool Motor_SetWheelDuty(const int16_t duty[MOTOR_WHEEL_COUNT])
{
    return set_duty(duty, true, false, RAMP_STEP_PERMILLE);
}

bool Motor_SetLineBrakeDuty(const int16_t duty[MOTOR_WHEEL_COUNT])
{
    return set_duty(duty, true, true, RAMP_STEP_PERMILLE);
}

bool Motor_SetTurnDuty(const int16_t duty[MOTOR_WHEEL_COUNT])
{
    return set_duty(duty, true, true, TURN_STEP_PERMILLE);
}

bool Motor_SetReturnDuty(const int16_t duty[MOTOR_WHEEL_COUNT])
{
    return set_duty(duty, true, true, RETURN_STEP_PERMILLE);
}

bool Motor_Drive(MotorDirection direction, uint8_t level, uint8_t mask, uint8_t invert)
{
    /* 车体坐标下的十组麦克纳姆混控，列顺序为左后、右前、左前、右后。 */
    static const int8_t signs[][MOTOR_WHEEL_COUNT] = {
        { 1, 1, 1, 1}, {-1,-1,-1,-1}, { 1, 1,-1,-1}, {-1,-1, 1, 1},
        {-1, 1,-1, 1}, { 1,-1, 1,-1}, { 1, 1, 0, 0}, { 0, 0, 1, 1},
        { 0, 0,-1,-1}, {-1,-1, 0, 0}
    };
    static const int16_t levels[] = {125, 375, 500};
    int16_t duty[MOTOR_WHEEL_COUNT] = {0};
    if (direction < MOTOR_FORWARD || direction > MOTOR_REAR_RIGHT_DIAGONAL ||
        level < 1 || level > 3 || mask == 0 || mask > 15 || invert > 15) {
        Motor_Stop();
        return false;
    }
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        if ((mask & (1U << i)) != 0) {
            duty[i] = signs[direction - 1][i] * levels[level - 1];
            if ((invert & (1U << i)) != 0) {
                duty[i] = -duty[i];
            }
        }
    }
    return Motor_SetWheelDuty(duty);
}

bool Motor_IsActive(void)
{
    return remaining_ms != 0;
}

void Motor_GetAppliedDuty(int16_t duty[MOTOR_WHEEL_COUNT])
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        duty[i] = applied[i];
    }
    __set_PRIMASK(irq);
}

bool Motor_Refresh(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    bool active = Motor_IsActive();
    if (active) {
        remaining_ms = MOTOR_TIMEOUT_MS;
    }
    __set_PRIMASK(irq);
    return active;
}

uint16_t Motor_ReadEncoder(MotorWheel wheel)
{
    if (!initialized || (unsigned)wheel >= MOTOR_WHEEL_COUNT) {
        return 0;
    }
    return (uint16_t)__HAL_TIM_GET_COUNTER(wheels[wheel].encoder);
}

float Motor_EncoderWheelMm(MotorWheel wheel, uint16_t start, uint16_t end)
{
    uint16_t delta = (uint16_t)(end - start);
    int ticks = delta <= 32767U ? (int)delta : (int)delta - 65536;
    if (wheel == MOTOR_FRONT_LEFT || wheel == MOTOR_REAR_LEFT) ticks = -ticks;
    /* 75 mm 麦轮，减速比 30:1，11 线编码器 AB 四倍频。 */
    return ticks * (3.141593f * 75.0f / (30.0f * 11.0f * 4.0f));
}

void Motor_Tick1ms(void)
{
    if (!initialized) {
        return;
    }
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        if (applied[i] == 0 && quiet_ms[i] < REVERSE_PAUSE_MS) ++quiet_ms[i];
    }
    if (remaining_ms == 0) {
        return;
    }
    if (--remaining_ms == 0) {
        brake_all();
        return;
    }
    bool ramp_due = ++ramp_ms >= RAMP_INTERVAL_MS;
    if (ramp_due) ramp_ms = 0;
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i) {
        /* 单轮需要反转时立即短刹，独立累计零输出时间。 */
        if (target[i] * last_sign[i] < 0 && quiet_ms[i] < REVERSE_PAUSE_MS) {
            if (applied[i] != 0) write_wheel(i, 0);
            continue;
        }
        if (!ramp_due) continue;
        int step = target[i] - applied[i];
        if (step == 0) {
            continue;
        }
        int max_step = line_braking && step * applied[i] < 0 ? LINE_BRAKE_STEP_PERMILLE : acceleration_step;
        if (step > max_step) {
            step = max_step;
        } else if (step < -max_step) {
            step = -max_step;
        }
        write_wheel(i, target[i] == 0 ? 0 : applied[i] + step);
    }
}
