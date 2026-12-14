#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

/* 位号沿用 Gowin3V4.2 的 MOTOR=3 协议，和 TIM3 的通道号分别编号。 */
typedef enum {
    MOTOR_REAR_LEFT = 0,
    MOTOR_FRONT_RIGHT,
    MOTOR_FRONT_LEFT,
    MOTOR_REAR_RIGHT,
    MOTOR_WHEEL_COUNT
} MotorWheel;

typedef enum {
    MOTOR_FORWARD = 1, MOTOR_BACKWARD, MOTOR_LEFT, MOTOR_RIGHT,
    MOTOR_CCW, MOTOR_CW, MOTOR_FRONT_LEFT_DIAGONAL, MOTOR_FRONT_RIGHT_DIAGONAL,
    MOTOR_REAR_LEFT_DIAGONAL, MOTOR_REAR_RIGHT_DIAGONAL
} MotorDirection;

#define MOTOR_MAX_DUTY_PERMILLE 500
#define MOTOR_TIMEOUT_MS        300U

/* 在 CubeMX 完成 GPIO 和定时器初始化后调用，上电保持制动。 */
bool Motor_Init(void);
/* 四轮开环占空比，按 MotorWheel 索引，单位千分之一，允许 -500 到 +500。
 * 正值对应 IN1 高、IN2 低；轮胎实际前进方向由接线和安装方向确定。
 * 提交成功后须在 300 ms 内续期，非法输入会停车。 */
bool Motor_SetDuty(const int16_t duty[MOTOR_WHEEL_COUNT]);
/* 车轮坐标占空比：每个轮子的正值都指向车体前进方向。 */
bool Motor_SetWheelDuty(const int16_t duty[MOTOR_WHEEL_COUNT]);
/* 循迹临近边缘或横线时更快降低占空比，起步斜率和换向等待照常。 */
bool Motor_SetLineBrakeDuty(const int16_t duty[MOTOR_WHEEL_COUNT]);
/* 第五站两次原地转向专用的加速斜率。 */
bool Motor_SetTurnDuty(const int16_t duty[MOTOR_WHEEL_COUNT]);
/* 抓取后斜移及横向收中专用的起步斜率。 */
bool Motor_SetReturnDuty(const int16_t duty[MOTOR_WHEEL_COUNT]);
/* 麦克纳姆 X 布局。方向 1~10，档位 1~3。掩码及额外翻转位按 MotorWheel，
 * invert 为 0 时使用当前 H7 小车的默认轮向。 */
bool Motor_Drive(MotorDirection direction, uint8_t level, uint8_t mask, uint8_t invert);
bool Motor_Refresh(void);
bool Motor_IsActive(void);
/* 快照为电机驱动实际应用的带符号千分比，索引使用 MotorWheel。 */
void Motor_GetAppliedDuty(int16_t duty[MOTOR_WHEEL_COUNT]);
void Motor_Stop(void);
/* 原始 AB 四倍频计数，0~65535 循环，可在 VS Code 中观察或用蓝牙 enc 查询。 */
uint16_t Motor_ReadEncoder(MotorWheel wheel);
/* 短程编码器差值换算为轮缘毫米，车轮向前为正；允许 16 位计数器回绕。 */
float Motor_EncoderWheelMm(MotorWheel wheel, uint16_t start, uint16_t end);
/* 从 1 ms SysTick 中断调用，驱动斜坡、换向空窗及失联停车。 */
void Motor_Tick1ms(void);

#endif
