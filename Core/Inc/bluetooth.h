#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include <stdbool.h>

/* JDY-31 透传口 USART2，9600 8N1。PD5(TX) 接模块 RX，PD6(RX) 接模块 TX。
 * 文本命令以 LF 或 CRLF 结尾；单字节 ~ 立即停车，无需换行。
 * ping / status / keys 查询通信和状态，enc 查询四个带轮位标签的原始计数。
 * cfg <mask> <invert> 在停车时配置四轮，位 0~3 依次为左后、右前、左前、右后。
 * invert 为 0 时使用固件的默认轮向，每置一位额外翻转对应轮。
 * key <epoch> <seq> <方向> <档位> 使用 cfg/status 返回的 EPOCH；每次起步序号为 1，
 * 按住时递增序号、保持方向和档位，建议每 100 ms 发一帧。stop 或 ~ 结束本次按键。
 * 方向编号见 motor.h，三档 PWM 上限为 12.5%、37.5%、50%。 */
bool Bluetooth_Init(void);
/* 在主循环中频繁调用；收发均不阻塞。 */
void Bluetooth_Process(void);

#endif
