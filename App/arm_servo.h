#ifndef ARM_SERVO_H
#define ARM_SERVO_H

#include <stdbool.h>
#include <stdint.h>

/* 实物标定，以从车尾朝车头看为准，角度均为舵机指令度数：
 * A 云台：0° 朝车左，180° 朝车右。
 * 云台在 180° 时，两段杆竖直对应 B 肩=65°、C 肘=90°。
 * B 增大，上臂顺时针转；固定 B 时 C 增大，前臂相对上臂逆时针转。
 * H2、H3、H4、H5 依次对应 A、B、C、D。 */
typedef enum {
    ARM_BASE, ARM_SHOULDER, ARM_ELBOW, ARM_GRIPPER, ARM_AXIS_COUNT
} ArmAxis;

/* 左侧 HOME2 与右侧 HOME 共用肩、肘和张爪角。 */
enum { ARM_HOME_BASE = 180, ARM_HOME2_BASE = 0, ARM_HOME_SHOULDER = 155,
       ARM_HOME_ELBOW = 105, ARM_HOME_GRIP = 0 };

/* 在主循环上下文调用。初始化后四路脉宽均为零。 */
bool ArmServo_Init(void);
bool ArmServo_GetReference(uint8_t pose[ARM_AXIS_COUNT], int8_t *base_trim);
void ArmServo_RestoreReference(const uint8_t pose[ARM_AXIS_COUNT], int8_t base_trim);
void ArmServo_Process(void);
/* 肩肘避让 → 云台朝右 → 最终姿态。重复调用不会打断正在执行的回位。 */
void ArmServo_Home(void);
void ArmServo_Home2(void);
/* 完整回位后才接受手动指令。角度单位为度，底座微调单位为微秒。 */
bool ArmServo_SetPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d, int8_t base_trim_us);
/* 复制本阶段目标指令角。回位中或可手动时返回 true，关闭或回位中断时返回 false。 */
bool ArmServo_GetTarget(uint8_t angles[ARM_AXIS_COUNT]);
void ArmServo_Hold(void);
/* 表示指令追踪结束，实物位置需要独立确认。 */
bool ArmServo_AtTarget(void);
/* 四轴已输出指定的无微调姿态，仅反映 PWM 指令。 */
bool ArmServo_AtPose(uint8_t a, uint8_t b, uint8_t c, uint8_t d);
bool ArmServo_AtHome(void);

#endif
