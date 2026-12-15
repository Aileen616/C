/* gcc -std=c11 -Wall -Wextra -Werror -IApp tools/tests/placement/test_line_follow.c App/line_follow.c -lm -o build/tests/line_follow.exe */
#include "line_follow.h"
#include "motor.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint16_t count[MOTOR_WHEEL_COUNT];
static int16_t output[MOTOR_WHEEL_COUNT];
static uint32_t now;

uint16_t Motor_ReadEncoder(MotorWheel w) { return count[w]; }
bool Motor_IsActive(void) { return true; }
float Motor_EncoderWheelMm(MotorWheel w, uint16_t start, uint16_t end)
{
    (void)w;
    return (int16_t)(end - start) * 0.01f;
}
bool Motor_SetWheelDuty(const int16_t duty[MOTOR_WHEEL_COUNT])
{
    memcpy(output, duty, sizeof(output));
    return true;
}
bool Motor_SetLineBrakeDuty(const int16_t duty[MOTOR_WHEEL_COUNT]) { return Motor_SetWheelDuty(duty); }
bool Motor_SetTurnDuty(const int16_t duty[MOTOR_WHEEL_COUNT]) { return Motor_SetWheelDuty(duty); }
bool Motor_SetReturnDuty(const int16_t duty[MOTOR_WHEEL_COUNT]) { return Motor_SetWheelDuty(duty); }

/* With 0.01 mm per count a 10 ms sample has one count per mm/s. */
static void sample(int first, int others)
{
    for (unsigned i = 0; i < MOTOR_WHEEL_COUNT; ++i)
        count[i] += i ? others : first;
    now += 10;
    ImuGyroSample gyro = {.timestamp_ms = now};
    float bias = 0;
    LineFollow_Update(&gyro, &bias, 10);
}

static bool straight(int first, int cap)
{
    sample(first, cap);
    return LineFollow_DriveLimited(210, 0, true, 10, cap);
}

static void cruise(int cap)
{
    LineFollow_Reset();
    for (int n = 0; n < 80; ++n) assert(straight(cap, cap));
}

int main(void)
{
    /* A stationary start must never receive extra torque. */
    LineFollow_Reset();
    for (int n = 0; n < 90; ++n) assert(straight(0, 42));
    assert(output[0] == 175);

    cruise(42);
    for (int n = 1; n < 200; ++n) {
        assert(straight(0, 42));
        if (n <= 15) assert(output[0] < 175);
        if (n >= 80) assert(output[0] == 235);
        assert(output[1] == output[2] && output[2] == output[3] && output[1] < 100);
    }
    assert(!straight(0, 42)); /* Only one encoder stalled, exactly 2000 ms. */
    LineFollow_PrepareRestart();
    for (int n = 0; n < 80; ++n) assert(straight(0, 42));
    assert(output[0] == 175);

    /* Slow but nonzero encoder updates also qualify. No extra integral after release. */
    cruise(100);
    for (int n = 0; n < 90; ++n) assert(straight(30, 100));
    assert(output[0] >= 305 && output[0] <= 306);
    assert(straight(100, 100));
    assert(output[0] < 235);
    for (int n = 0; n < 60; ++n) assert(straight(0, 100));
    assert(output[0] == 325);
    assert(straight(0, 90)); /* Requested deceleration removes the boost. */
    assert(output[0] < 250);
    assert(LineFollow_DriveMap(42, 0, 10) && output[0] == 175);

    cruise(300);
    for (int n = 0; n < 60; ++n) assert(straight(0, 300));
    assert(output[0] == MOTOR_MAX_DUTY_PERMILLE);

    LineFollow_Reset();
    for (int n = 1; n <= 150; ++n) {
        sample(0, 0);
        assert(LineFollow_DriveFifthPick(50, 0, 10) == (n < 150));
    }
    puts("PASS: startup, isolated load, release, deceleration, restart, PWM cap and stall limits");
    return 0;
}
