#include "hmi.h"
#include "imu.h"
#include "station_route.h"
#include "usart.h"
#ifdef H7_PICK_DEBUG
#include "pick_debug.h"
#endif
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum { HMI_PROJECT_ID = 732048, HMI_SMALL_PROJECT_ID = 732024,
       HMI_PROBE_MS = 500, HMI_UPDATE_MS = 100,
       HMI_REPLY_TIMEOUT_MS = 250, HMI_RX_BUDGET = 32, HMI_TX_BUDGET = 32 };
typedef enum { REPLY_NONE, REPLY_PROJECT, REPLY_SEQUENCE } HmiReply;

typedef struct { unsigned x, y, width, height; } HmiRect;
#ifndef H7_PICK_DEBUG
typedef struct { HmiRect axis[3], sequence, status; } HmiLayout;

/* sys0 identifies the screen project, including its pixel layout and font 0. */
static const HmiLayout large_layout = {
    {{24, 103, 126, 48}, {176, 103, 126, 48}, {328, 103, 126, 48}},
    {85, 168, 170, 34}, {309, 168, 151, 34}
};
static const HmiLayout small_layout = {
    {{60, 56, 136, 38}, {60, 102, 136, 38}, {60, 148, 136, 38}},
    {78, 196, 150, 28}, {78, 230, 150, 28}
};
#endif

/* VS Code 可观察 hmi_diag：屏幕项目、更新回执、串口错误及按键计数。 */
static volatile struct {
    uint32_t project_id;
    uint32_t imu_ack_sequence;
    uint32_t update_acks;
    uint32_t uart_errors;
    uint32_t command_errors;
    uint32_t reply_timeouts;
    uint32_t button_count[3];
    bool online;
} hmi_diag;

static struct {
    uint8_t tx[1024];
    uint16_t tx_length, tx_index;
    uint8_t rx[8];
    uint8_t rx_length, payload_length;
    uint8_t pending_buttons;
    uint32_t last_request_ms, expected_sequence;
    HmiReply expected;
    bool initialized, label_pending;
} hmi;

static bool append_command(const char *text)
{
    const size_t length = strlen(text);
    if (length + 3U > sizeof(hmi.tx) - hmi.tx_length) {
        return false;
    }
    memcpy(hmi.tx + hmi.tx_length, text, length);
    memset(hmi.tx + hmi.tx_length + length, 0xFF, 3);
    hmi.tx_length += (uint16_t)(length + 3U);
    return true;
}

static bool append_text(const HmiRect *rect,
                        unsigned foreground, unsigned background, const char *value)
{
    char command[76];
    int n = snprintf(command, sizeof(command), "xstr %u,%u,%u,%u,0,%u,%u,1,1,1,\"%s\"",
                     rect->x, rect->y, rect->width, rect->height, foreground, background, value);
    return n > 0 && (size_t)n < sizeof(command) && append_command(command);
}

/* 屏幕字库 Telemetry24 只含西文。直接在原第三键热点内绘制“初始化”，
 * 冷启动或屏幕重连各绘制一次。坐标相对各自的 18 像素字格。 */
static bool queue_init_label(void)
{
    static const uint8_t strokes[][4] = {
        /* 初 */
        {3,1,5,3}, {1,5,7,5}, {7,5,1,12}, {4,9,4,17},
        {7,9,5,11}, {5,10,8,13}, {9,4,16,4}, {16,4,15,15},
        {15,15,14,17}, {14,17,11,15}, {12,4,11,11}, {11,11,7,17},
        /* 始 */
        {24,1,21,11}, {21,11,27,15}, {20,6,28,6}, {27,6,25,12},
        {25,12,20,17}, {32,1,28,8}, {28,8,36,7}, {34,4,37,9},
        {29,11,36,11}, {29,11,29,17}, {36,11,36,17}, {29,16,36,16},
        /* 化 */
        {46,1,40,10}, {43,7,43,17}, {48,1,48,15}, {55,4,45,12},
        {48,15,49,16}, {49,16,55,16}, {55,16,56,13}
    };
    bool small = hmi_diag.project_id == HMI_SMALL_PROJECT_ID;
    unsigned x = small ? 168U : 364U, y = small ? 282U : 230U;
    char command[64];
    snprintf(command, sizeof(command), "fill %u,%u,66,26,8617", x - 5, y - 4);
    if (!append_command(command)) return false;
    for (unsigned i = 0; i < sizeof(strokes)/sizeof(strokes[0]); ++i) {
        const uint8_t *s = strokes[i];
        snprintf(command, sizeof(command), "line %u,%u,%u,%u,55131",
                 x+s[0], y+s[1], x+s[2], y+s[3]);
        if (!append_command(command)) return false;
    }
    return true;
}

static bool queue_screen_update(void)
{
#ifdef H7_PICK_DEBUG
    /* 整行覆写旧页面的标题和单位；下方三个实体触摸区域保留。 */
    bool small = hmi_diag.project_id == HMI_SMALL_PROJECT_ID;
    unsigned width = small ? 240 : 480;
    unsigned height = small ? 52 : 42;
    PickDebugScreen screen;
    PickDebug_ReadScreen(&screen);
    const char *lines[] = {screen.clock, screen.camera, screen.offset, screen.centered, screen.stage};
    const unsigned colors[] = {44538, 65535, 26079, 44538, 24311};
    for (unsigned i = 0; i < 5; ++i) {
        HmiRect rect = {0, i * height, width, height};
        if (!append_text(&rect, colors[i], i % 2 ? 4390 : 2212, lines[i])) return false;
    }
    uint32_t sequence = HAL_GetTick() & UINT32_C(0x7FFFFFFF);
    char text[24];
#else
    const HmiLayout *layout = hmi_diag.project_id == HMI_SMALL_PROJECT_ID ?
                              &small_layout : &large_layout;
    const unsigned axis_color[] = {24311, 26079, 62894};
    ImuGyroSample sample;
    bool valid = Imu_GetGyro(&sample);
    char text[24];

    for (unsigned axis = 0; axis < 3; ++axis) {
        if (valid) {
            /* 按 ±500 度/秒量程换算成两位小数，避免在固件中启用浮点 printf。 */
            long rate = (long)sample.raw[axis] * 50000L;
            long absolute = rate < 0 ? -rate : rate;
            absolute = (absolute + 16384L) / 32768L;
            snprintf(text, sizeof(text), "%c%ld.%02ld", rate < 0 ? '-' : '+', absolute / 100L, absolute % 100L);
        } else {
            strcpy(text, "--");
        }
        if (!append_text(&layout->axis[axis], axis_color[axis], 4390, text)) {
            return false;
        }
    }
    uint32_t sequence = valid ? sample.sequence & UINT32_C(0x7FFFFFFF) : 0;
    if (valid) {
        snprintf(text, sizeof(text), "%" PRIu32, sequence);
    } else {
        strcpy(text, "--");
    }
    if (!append_text(&layout->sequence, 44538, 2212, text) ||
        !append_text(&layout->status, 24311, 2212, StationRoute_Status())) {
        return false;
    }
#endif
    /* 串口屏回读的序号出现在所有绘制指令执行之后，用来验证更新通路。 */
    snprintf(text, sizeof(text), "sys1=%" PRIu32, sequence);
    hmi.expected_sequence = sequence;
    return append_command(text) && append_command("get sys1");
}

static void handle_packet(const uint8_t *packet)
{
    if (packet[0] == 0x71) {
        uint32_t value = packet[1] | ((uint32_t)packet[2] << 8) |
                         ((uint32_t)packet[3] << 16) | ((uint32_t)packet[4] << 24);
        if (hmi.expected == REPLY_PROJECT &&
            (value == HMI_PROJECT_ID || value == HMI_SMALL_PROJECT_ID)) {
            hmi_diag.project_id = value;
            hmi_diag.online = true;
            hmi.label_pending = true;
            hmi.expected = REPLY_NONE;
            hmi.last_request_ms = HAL_GetTick() - HMI_UPDATE_MS;
        } else if (hmi.expected == REPLY_SEQUENCE && value == hmi.expected_sequence) {
            hmi_diag.imu_ack_sequence = value;
            ++hmi_diag.update_acks;
            hmi_diag.online = true;
            hmi.expected = REPLY_NONE;
        }
    } else if (packet[0] == 0x65 && packet[1] == 0 && packet[3] == 0 &&
               packet[2] >= HMI_BUTTON_1 && packet[2] <= HMI_BUTTON_3 && hmi_diag.online) {
        unsigned index = packet[2] - HMI_BUTTON_1;
        ++hmi_diag.button_count[index];
        hmi.pending_buttons |= (uint8_t)(1U << index);
    } else if (packet[0] == 0x88 || packet[0] == 0x89) {
        hmi.pending_buttons = 0;
        hmi_diag.online = false;
        hmi_diag.project_id = 0;
        hmi.expected = REPLY_NONE;
    } else if (packet[0] <= 0x24 && packet[0] != 0x01) {
        ++hmi_diag.command_errors;
    }
}

static void receive_byte(uint8_t byte)
{
    if (hmi.rx_length == 0) {
        if (byte == 0xFF) {
            return;
        }
        hmi.payload_length = byte == 0x71 ? 5U : byte == 0x65 ? 4U : 1U;
    } else if (hmi.rx_length >= hmi.payload_length && byte != 0xFF) {
        /* 帧尾错误，从当前字节重新识别下一帧。 */
        hmi.rx_length = 0;
        hmi.payload_length = byte == 0x71 ? 5U : byte == 0x65 ? 4U : 1U;
    }
    hmi.rx[hmi.rx_length++] = byte;
    if (hmi.rx_length == hmi.payload_length + 3U) {
        handle_packet(hmi.rx);
        hmi.rx_length = 0;
    }
}

bool Hmi_Init(void)
{
    hmi.initialized = HAL_UARTEx_EnableFifoMode(&huart8) == HAL_OK;
    hmi.last_request_ms = HAL_GetTick() - HMI_PROBE_MS;
    return hmi.initialized;
}

void Hmi_Process(void)
{
    if (!hmi.initialized) {
        return;
    }
    USART_TypeDef *uart = huart8.Instance;
    for (unsigned i = 0; i < HMI_RX_BUDGET; ++i) {
        uint32_t flags = uart->ISR;
        if (flags & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
            ++hmi_diag.uart_errors;
            uart->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            uart->RQR = USART_RQR_RXFRQ;
            hmi.rx_length = 0;
            break;
        }
        if (!(flags & USART_ISR_RXNE_RXFNE)) {
            break;
        }
        receive_byte((uint8_t)uart->RDR);
    }
    uint32_t now = HAL_GetTick();
    if (hmi.expected != REPLY_NONE && now - hmi.last_request_ms >= HMI_REPLY_TIMEOUT_MS) {
        ++hmi_diag.reply_timeouts;
        hmi.pending_buttons = 0;
        hmi_diag.online = false;
        hmi_diag.project_id = 0;
        hmi.expected = REPLY_NONE;
        hmi.tx_length = hmi.tx_index = 0;
        hmi.rx_length = 0;
    }
    uint32_t interval = hmi_diag.online ? HMI_UPDATE_MS : HMI_PROBE_MS;
    if (hmi.tx_index == hmi.tx_length && hmi.expected == REPLY_NONE && now - hmi.last_request_ms >= interval) {
        hmi.tx_length = hmi.tx_index = 0;
        bool queued;
        if (!hmi_diag.online) queued = append_command("") && append_command("get sys0");
        else if (hmi.label_pending) {
            hmi.expected_sequence = 0;
            queued = queue_init_label() && append_command("sys1=0") && append_command("get sys1");
            if (queued) hmi.label_pending = false;
        } else queued = queue_screen_update();
        if (queued) {
            hmi.expected = hmi_diag.online ? REPLY_SEQUENCE : REPLY_PROJECT;
        } else {
            hmi.tx_length = 0;
        }
        hmi.last_request_ms = now;
    }
    for (unsigned i = 0; i < HMI_TX_BUDGET && hmi.tx_index < hmi.tx_length; ++i) {
        if (!(uart->ISR & USART_ISR_TXE_TXFNF)) {
            break;
        }
        uart->TDR = hmi.tx[hmi.tx_index++];
    }
}

bool Hmi_IsOnline(void) { return hmi_diag.online; }

HmiButton Hmi_TakeButton(void)
{
    for (unsigned index = 0; index < 3; ++index) {
        uint8_t bit = (uint8_t)(1U << index);
        if (hmi.pending_buttons & bit) {
            hmi.pending_buttons &= (uint8_t)~bit;
            return (HmiButton)(HMI_BUTTON_1 + index);
        }
    }
    return HMI_BUTTON_NONE;
}
