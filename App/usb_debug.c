#include "usb_debug.h"
#include "main.h"
#include "imu.h"
#include "motor.h"
#include "tracking.h"
#include "station_route.h"
#include "auto_pick.h"
#include "arm_servo.h"
#include "line_follow.h"
#include "pico_link.h"
#if defined(H7_DEBUG_USB)
#include "usb_device.h"
#include "usbd_cdc_if.h"
#endif
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#if defined(H7_DEBUG_USB)
extern USBD_HandleTypeDef hUsbDeviceFS;
#endif

/* H743 系统 Bootloader 的向量表。RTC 备份寄存器 31 保留给本工程的升级请求。 */
#define H743_ROM_VECTORS 0x1FF09800UL
#define DFU_MAGIC 0x48374446UL
/* BKP29/30 保存一次软件升级的姿态；签名覆盖四轴角度，低字节编码底座微调。 */
#define ARM_REFERENCE_TAG 0x41524D00UL

enum { CMD_DFU = 1, CMD_FIRST = 2, CMD_STOP = 4, CMD_THIRD = 8, CMD_FULL = 16 };
static char command[24];
static unsigned command_pos;
static bool discard_line;
static volatile uint8_t requests;

void UsbDebug_ResetReceiver(void)
{
    command_pos = 0;
    discard_line = false;
}

void UsbDebug_Receive(const uint8_t *data, uint32_t size)
{
    /* CDC 是字节流，一条命令可能拆成多个 USB 包。 */
    for (uint32_t i = 0; i < size; ++i) {
        uint8_t c = data[i];
        if (c == '\n') {
            if (!discard_line) {
                command[command_pos] = '\0';
                if (!strcmp(command, "H7-ENTER-DFU")) requests |= CMD_DFU;
                else if (!strcmp(command, "H7-FIRST-START")) requests |= CMD_FIRST;
                else if (!strcmp(command, "H7-THIRD-START")) requests |= CMD_THIRD;
                else if (!strcmp(command, "H7-FULL-START")) requests |= CMD_FULL;
                else if (!strcmp(command, "H7-FIRST-STOP")) requests |= CMD_STOP;
            }
            UsbDebug_ResetReceiver();
        } else if (!discard_line && c >= 0x20 && c <= 0x7e && command_pos < sizeof(command) - 1) {
            command[command_pos++] = (char)c;
        } else {
            discard_line = true;
        }
    }
}

void UsbDebug_CheckBootRequest(void)
{
    /* 软件复位先将 USB、定时器和中断恢复到复位状态，再进入系统 ROM。 */
    if (!(RCC->RSR & RCC_RSR_SFTRSTF)) {
        return;
    }
    __HAL_RCC_RTC_CLK_ENABLE();
    if (RTC->BKP31R != DFU_MAGIC) {
        __HAL_RCC_RTC_CLK_DISABLE();
        return;
    }
    HAL_PWR_EnableBkUpAccess();
    while (!(PWR->CR1 & PWR_CR1_DBP)) {}
    RTC->BKP31R = 0;
    (void)RTC->BKP31R;
    HAL_PWR_DisableBkUpAccess();
    __HAL_RCC_RTC_CLK_DISABLE();
    const uint32_t *vectors = (const uint32_t *)H743_ROM_VECTORS;
    SCB->VTOR = H743_ROM_VECTORS;
    __DSB();
    __ISB();
    /* 新栈生效后立即跳转，避免编译器在两个栈之间取局部变量。 */
#if defined(__GNUC__) || defined(__clang__)
    __asm volatile ("msr msp, %0\n bx %1" :: "r"(vectors[0]), "r"(vectors[1]) : "memory");
    __builtin_unreachable();
#else
    void (*entry)(void) = (void (*)(void))vectors[1];
    __set_MSP(vectors[0]);
    entry();
#endif
}

void UsbDebug_RestoreArmReference(void)
{
    __HAL_RCC_RTC_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    while (!(PWR->CR1 & PWR_CR1_DBP)) {}
    uint32_t packed = RTC->BKP29R;
    uint32_t signature = RTC->BKP30R ^ packed;
    RTC->BKP30R = 0;
    RTC->BKP29R = 0;
    (void)RTC->BKP29R;
    HAL_PWR_DisableBkUpAccess();
    __HAL_RCC_RTC_CLK_DISABLE();
    if ((RCC->RSR & (RCC_RSR_PORRSTF | RCC_RSR_BORRSTF)) ||
        (signature & 0xFFFFFF00UL) != ARM_REFERENCE_TAG) return;
    uint8_t pose[ARM_AXIS_COUNT];
    memcpy(pose, &packed, sizeof(pose));
    ArmServo_RestoreReference(pose, (int)(signature & 0xFFU) - 128);
}

void UsbDebug_Process(void)
{
    PicoLink_Process();
    static uint32_t last_ms;
    uint32_t now = HAL_GetTick();
    /* USB 回调只置位；取走请求后，始终优先处理升级和停止。 */
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    uint8_t pending = requests;
    requests = 0;
    __set_PRIMASK(irq_mask);
    if (pending & CMD_DFU) {
        Motor_Stop();
#if defined(H7_DEBUG_USB)
        USBD_Stop(&hUsbDeviceFS);
#endif
        HAL_Delay(100); /* 让串口命令发送完成，随后复位进入 ROM。 */
        __HAL_RCC_RTC_CLK_ENABLE();
        HAL_PWR_EnableBkUpAccess();
        while (!(PWR->CR1 & PWR_CR1_DBP)) {}
        RTC->BKP30R = 0;
        RTC->BKP29R = 0;
        uint8_t pose[ARM_AXIS_COUNT];
        int8_t trim;
        if (ArmServo_GetReference(pose, &trim)) {
            uint32_t packed;
            memcpy(&packed, pose, sizeof(packed));
            RTC->BKP29R = packed;
            RTC->BKP30R = packed ^ (ARM_REFERENCE_TAG | (uint8_t)(trim + 128));
        }
        /* 以下只信任本次交接后的复位标志。途中掉电后不可沿用旧姿态。 */
        __HAL_RCC_CLEAR_RESET_FLAGS();
        RTC->BKP31R = DFU_MAGIC;
        (void)RTC->BKP31R;
        __DSB();
        NVIC_SystemReset();
    }
    if (pending & CMD_STOP) StationRoute_Cancel();
    else if (pending & CMD_FIRST) StationRoute_RequestUsbStart(STATION_FIRST);
    else if (pending & CMD_THIRD) StationRoute_RequestUsbStart(STATION_SECOND);
    else if (pending & CMD_FULL) StationRoute_RequestUsbStart(STATION_FIFTH);
    if (now - last_ms < 20U) {
        return;
    }
    last_ms = now;
    TrackingDigitalSample line = {0};
    ImuGyroSample gyro = {0};
    bool line_ok = Tracking_GetDigital(&line);
    bool gyro_ok = Imu_GetGyro(&gyro);
    int16_t pwm[MOTOR_WHEEL_COUNT];
    Motor_GetAppliedDuty(pwm);
    /* H7 毫秒、循迹帧和有效位、三轴角速度(mdps)、四轮计数和实际带符号 PWM(‰)。 */
    /* 路线帧和原遥测帧共用时间戳。旧接收程序仍可独立读取 H7T1。 */
    char row[256];
    int len = snprintf(row, sizeof(row),
        "H7S1,%lu,%u,%u\nH7S2,%lu,%u,%u,%u\nH7R1,%lu,%u,%ld,%ld\n"
        "H7T1,%lu,%u,%lu,%lu,%u,%u,%ld,%ld,%ld,%u,%u,%u,%u,%d,%d,%d,%d\n",
        (unsigned long)now, StationRoute_StationsSeen(), (unsigned)StationRoute_Target(),
        (unsigned long)now, StationRoute_StationsSeen(), (unsigned)StationRoute_Target(),
        (unsigned)StationRoute_Grabbing(),
        (unsigned long)now, StationRoute_StateId(), (long)LineFollow_DistanceMm(),
        (long)(LineFollow_YawDeg() * 100.0f),
        (unsigned long)now, (unsigned)line_ok, (unsigned long)line.sequence,
        (unsigned long)line.timestamp_ms, (unsigned)line.black_mask, (unsigned)gyro_ok,
        (long)(gyro.dps[0] * 1000.0f), (long)(gyro.dps[1] * 1000.0f),
        (long)(gyro.dps[2] * 1000.0f), (unsigned)Motor_ReadEncoder(MOTOR_FRONT_LEFT),
        (unsigned)Motor_ReadEncoder(MOTOR_REAR_LEFT), (unsigned)Motor_ReadEncoder(MOTOR_FRONT_RIGHT),
        (unsigned)Motor_ReadEncoder(MOTOR_REAR_RIGHT), pwm[MOTOR_FRONT_LEFT], pwm[MOTOR_REAR_LEFT],
        pwm[MOTOR_FRONT_RIGHT], pwm[MOTOR_REAR_RIGHT]);
    if (len > 0 && (size_t)len < sizeof(row)) {
        /* 同一批发送，在原有帧之后附加取货里程。原遥测列顺序保持兼容。 */
        int extra = StationRoute_FormatPickTravel(row + len, (unsigned)(sizeof(row) - len));
        if (extra > 0 && (size_t)extra < sizeof(row) - len) len += extra;
        extra = AutoPick_FormatTrace(row + len, (unsigned)(sizeof(row) - len), now);
        if (extra > 0 && (size_t)extra < sizeof(row) - len) len += extra;
        /* 在开始键之前即可核对启动参考；不占用行车遥测带宽。 */
        uint8_t pose[ARM_AXIS_COUNT];
        int8_t trim;
        if (!ArmServo_GetTarget(pose) && ArmServo_GetReference(pose, &trim)) {
            extra = snprintf(row + len, sizeof(row) - len, "H7A1,%lu,%u,%u,%u,%u,%d\n",
                             (unsigned long)now, (unsigned)pose[0], (unsigned)pose[1],
                             (unsigned)pose[2], (unsigned)pose[3], (int)trim);
            if (extra > 0 && (size_t)extra < sizeof(row) - len) len += extra;
        }
#ifdef H7_FIFTH_PICK_DEBUG
        static unsigned replay_tick;
        if (++replay_tick % 2 == 0) {
            int fault_len = LineFollow_FormatWheelFault(row, sizeof(row));
            if (fault_len > 0) len = fault_len;
        }
#endif
        PicoLink_Send((const uint8_t *)row, (uint16_t)len);
#if defined(H7_DEBUG_USB)
        /* CDC 忙时丢弃本次遥测，主循环继续处理电机和传感器。 */
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        (void)CDC_Transmit_FS((uint8_t *)row, (uint16_t)len);
        __set_PRIMASK(irq);
#endif
    }
}
