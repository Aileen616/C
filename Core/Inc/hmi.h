#ifndef HMI_H
#define HMI_H

#include <stdbool.h>

typedef enum {
    HMI_BUTTON_NONE = 0,
    HMI_BUTTON_1,
    HMI_BUTTON_2,
    HMI_BUTTON_3
} HmiButton;

/* UART8，115200 8N1。自动识别 C_IMU.HMI (480x272, sys0=732048)
 * 和 C__.HMI (240x320, sys0=732024)，两者均使用字库 0 和按钮 ID 1~3。 */
bool Hmi_Init(void);
/* 从主循环周期调用，收包并刷新屏幕。 */
void Hmi_Process(void);
bool Hmi_IsOnline(void);
/* 取走待处理的按键弹起事件。同一按键的多个未消费事件合并为一次。 */
HmiButton Hmi_TakeButton(void);

#endif
