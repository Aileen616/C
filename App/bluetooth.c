#include "bluetooth.h"
#include "motor.h"
#include "arm_servo.h"
#include "station_route.h"
#include "usart.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

/* 串口收发及协议状态只由主循环访问。电机续期由独立的 1 ms 节拍检查。 */
static struct {
    uint32_t epoch, sequence, last_byte_ms;
    uint8_t mask, invert, direction, level;
    bool active, fault, dropping;
    bool manual_arm;
    uint32_t arm_seen_ms;
    char line[80];
    size_t length;
    char tx[256];
    size_t tx_head, tx_tail;
} bt;

static void stop_session(void)
{
    if (bt.manual_arm) ArmServo_Hold();
    bt.manual_arm = false;
    StationRoute_Cancel();
    Motor_Stop();
    bt.active = false;
    bt.direction = 0;
    bt.level = 0;
    if (++bt.epoch == 0) {
        bt.epoch = 1;
    }
}

static void link_fault(void)
{
    stop_session();
    bt.fault = true;
    bt.mask = 0;
    bt.invert = 0;
    bt.length = 0;
    bt.dropping = true;
    bt.tx_tail = bt.tx_head;
}

static void reply(const char *text)
{
    size_t length = strlen(text);
    size_t available = (bt.tx_tail + sizeof(bt.tx) - bt.tx_head - 1U) % sizeof(bt.tx);
    if (length > available) {
        link_fault();
        return;
    }
    for (size_t i = 0; i < length; ++i) {
        bt.tx[bt.tx_head] = text[i];
        bt.tx_head = (bt.tx_head + 1U) % sizeof(bt.tx);
    }
}

static void send_status(void)
{
    char line[144];
    snprintf(line, sizeof(line),
             "KEYS MOTOR=3 ACTIVE=%u FAULT=%u EPOCH=%" PRIu32 " SEQ=%" PRIu32
             " KEY=%u LEVEL=%u CFG=%u MASK=%u INV=%u\r\n",
             (unsigned)Motor_IsActive(), (unsigned)bt.fault, bt.epoch, bt.sequence,
             (unsigned)bt.direction, (unsigned)bt.level, (unsigned)(bt.mask != 0),
             (unsigned)bt.mask, (unsigned)bt.invert);
    reply(line);
}

/* 精确匹配指定个数的十进制无符号数，拒绝空字段、溢出和多余字符。 */
static bool read_fields(const char *p, uint32_t *fields, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        if (*p++ != ' ' || *p < '0' || *p > '9') {
            return false;
        }
        uint32_t value = 0;
        do {
            uint32_t digit = (uint32_t)(*p++ - '0');
            if (value > (UINT32_MAX - digit) / 10U) {
                return false;
            }
            value = value * 10U + digit;
        } while (*p >= '0' && *p <= '9');
        fields[i] = value;
    }
    return *p == '\0';
}

static void handle_key(const char *args)
{
    /* 自动任务独占轮速；蓝牙 stop 和单字节急停始终有效。 */
    if (StationRoute_Active() || (bt.manual_arm && !ArmServo_AtTarget())) return;
    uint32_t f[4];
    if (!read_fields(args, f, 4) || f[2] < 1 || f[2] > 10 || f[3] < 1 || f[3] > 3) {
        stop_session();
        return;
    }
    uint32_t seq = f[1];
    if (!bt.mask || f[0] != bt.epoch || seq == 0 ||
        (bt.active ? seq <= bt.sequence : seq != 1)) {
        return;
    }
    if (bt.active) {
        /* 迟到的续期帧不能重新启动已经超时的电机。 */
        if (f[2] != bt.direction || f[3] != bt.level) {
            stop_session();
            return;
        }
        if (!Motor_Refresh()) {
            bt.fault = true;
            stop_session();
            return;
        }
    } else if (!Motor_Drive((MotorDirection)f[2], (uint8_t)f[3], bt.mask, bt.invert)) {
        bt.fault = true;
        stop_session();
        return;
    }
    bt.active = true;
    bt.fault = false;
    bt.sequence = seq;
    bt.direction = (uint8_t)f[2];
    bt.level = (uint8_t)f[3];
}

/* 手机按次提交单轴目标，其余三轴沿用 H7 当前目标。
 * 角度回读是舵机指令值，OK 表示命令已接受，并不表示已夹到物块。 */
static void handle_arm(const char *line)
{
    uint8_t angles[ARM_AXIS_COUNT];
    uint32_t fields[3];
    bool enabled = ArmServo_GetTarget(angles);
    bool accepted = false;
    if (strcmp(line, "arm?") == 0) {
        accepted = true;
    } else if (!StationRoute_Active() && !Motor_IsActive() && !bt.active) {
        if (strncmp(line, "arm home ", 9) == 0 && read_fields(line + 8, fields, 1)
                && fields[0] == bt.epoch) {
            ArmServo_Home();
            accepted = ArmServo_GetTarget(angles);
        } else if (strncmp(line, "arm set ", 8) == 0 && read_fields(line + 7, fields, 3)
                && fields[0] == bt.epoch && fields[1] < ARM_AXIS_COUNT && fields[2] <= 180 && enabled) {
            angles[fields[1]] = (uint8_t)fields[2];
            accepted = ArmServo_SetPose(angles[0], angles[1], angles[2], angles[3], 0);
        }
        if (accepted) bt.manual_arm = true;
    }
    if (accepted) bt.arm_seen_ms = HAL_GetTick();
    enabled = ArmServo_GetTarget(angles);
    char response[64];
    snprintf(response, sizeof(response), "ARM %u %u %u %u %u %u %u\r\n",
            (unsigned)accepted, (unsigned)enabled, (unsigned)(enabled && !ArmServo_AtTarget()),
            (unsigned)angles[0], (unsigned)angles[1], (unsigned)angles[2], (unsigned)angles[3]);
    reply(response);
}

static void handle_line(const char *line)
{
    if (strcmp(line, "ping arm") == 0) {
        reply("ARM CAP=1\r\n");
    } else if (strcmp(line, "arm?") == 0 || strncmp(line, "arm ", 4) == 0) {
        handle_arm(line);
    } else if (strcmp(line, "ping") == 0) {
        reply("PONG JDY31 MOTOR=3\r\n");
    } else if (strcmp(line, "status") == 0 || strcmp(line, "keys") == 0) {
        send_status();
    } else if (strcmp(line, "enc") == 0) {
        char counts[64];
        snprintf(counts, sizeof(counts), "ENC LF=%u LB=%u RF=%u RB=%u\r\n",
                 (unsigned)Motor_ReadEncoder(MOTOR_FRONT_LEFT), (unsigned)Motor_ReadEncoder(MOTOR_REAR_LEFT),
                 (unsigned)Motor_ReadEncoder(MOTOR_FRONT_RIGHT), (unsigned)Motor_ReadEncoder(MOTOR_REAR_RIGHT));
        reply(counts);
    } else if (strcmp(line, "stop") == 0) {
        stop_session();
        reply("STOPPED MOTOR=3\r\n");
    } else if (strncmp(line, "cfg ", 4) == 0) {
        uint32_t f[2];
        bool valid = !bt.active && !Motor_IsActive() && read_fields(line + 3, f, 2) &&
                     f[0] >= 1 && f[0] <= 15 && f[1] <= 15;
        stop_session();
        if (valid) {
            bt.mask = (uint8_t)f[0];
            bt.invert = (uint8_t)f[1];
            bt.sequence = 0;
            send_status();
        } else {
            reply("REJECTED MOTOR=3\r\n");
        }
    } else if (strncmp(line, "key ", 4) == 0) {
        handle_key(line + 3);
    } else {
        stop_session();
        /* 模块自己的连接提示以加号开头，避免向模块回显。 */
        if (line[0] != '+') {
            reply("REJECTED MOTOR=3\r\n");
        }
    }
}

static void receive_byte(uint8_t byte, uint32_t now)
{
    bt.last_byte_ms = now;
    if (byte == '~') {
        stop_session();
        bt.length = 0;
        bt.dropping = false;
    } else if (byte == '\n') {
        if (bt.length && bt.line[bt.length - 1] == '\r') {
            --bt.length;
        }
        if (bt.length && !bt.dropping) {
            bt.line[bt.length] = '\0';
            handle_line(bt.line);
        }
        bt.length = 0;
        bt.dropping = false;
    } else if (!bt.dropping) {
        if ((byte < 32 && byte != '\r') || byte > 126 || bt.length >= sizeof(bt.line) - 1U) {
            stop_session();
            bt.length = 0;
            bt.dropping = true;
        } else {
            bt.line[bt.length++] = (char)byte;
        }
    }
}

bool Bluetooth_Init(void)
{
    memset(&bt, 0, sizeof(bt));
    stop_session();
    /* 打开 H743 的硬件 FIFO，吸收主循环短暂忙碌期间到达的字节。 */
    return HAL_UARTEx_EnableFifoMode(&huart2) == HAL_OK;
}

void Bluetooth_Process(void)
{
    uint32_t now = HAL_GetTick();
    /* 手机每 350 ms 回读一次。突然掉线或自动路线接管时停在当前指令角，并维持夹持。 */
    if (bt.manual_arm && (now - bt.arm_seen_ms >= 1500U || StationRoute_Active())) {
        if (!StationRoute_Active()) ArmServo_Hold(); /* 路线启动时机械臂由起步回位流程接管。 */
        bt.manual_arm = false;
    }
    if (bt.active && !Motor_IsActive()) {
        bt.fault = true;
        stop_session();
    }
    if (bt.length && now - bt.last_byte_ms >= 1000U) {
        stop_session();
        bt.length = 0;
        bt.dropping = true;
    }
    for (unsigned i = 0; i < 32; ++i) {
        uint32_t flags = huart2.Instance->ISR;
        if (flags & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
            link_fault();
            huart2.Instance->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            huart2.Instance->RQR = USART_RQR_RXFRQ | USART_RQR_TXFRQ;
            break;
        }
        if (!(flags & USART_ISR_RXNE_RXFNE)) {
            break;
        }
        receive_byte((uint8_t)huart2.Instance->RDR, now);
    }
    while (bt.tx_tail != bt.tx_head && (huart2.Instance->ISR & USART_ISR_TXE_TXFNF)) {
        huart2.Instance->TDR = (uint8_t)bt.tx[bt.tx_tail];
        bt.tx_tail = (bt.tx_tail + 1U) % sizeof(bt.tx);
    }
}
