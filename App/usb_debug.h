#ifndef USB_DEBUG_H
#define USB_DEBUG_H

#include <stdint.h>

/* 在 main 的第一个用户区调用，此时尚未启动中断和电机。 */
void UsbDebug_CheckBootRequest(void);
/* 初始化舵机后取回本次软件烧录前的指令角；掉电时丢弃记录。 */
void UsbDebug_RestoreArmReference(void);
/* 保留原接口名称；当前由 PicoLink/USART3 收发，默认不启用旧 USB CDC。
 * 收包只解析指令，停车、复位和遥测在主循环中执行。 */
void UsbDebug_Receive(const uint8_t *data, uint32_t size);
void UsbDebug_ResetReceiver(void);
void UsbDebug_Process(void);

#endif
