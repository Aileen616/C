#include "k230.h"
#include "usart.h"
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

enum { LINE_SIZE = 64, FRESH_MS = 650 };
/* 中断只拼行并保留最近一条。CRC 和字段解析在主循环执行。 */
static char line[LINE_SIZE], pending_line[LINE_SIZE];
static unsigned length;
static bool discard;
static volatile bool pending;
static volatile uint32_t pending_ms;
static K230State state;
static K230Target latest;
static K230PickPixel pixel;
static K230DropPixel drop_pixel;
static K230DropGuide drop_guide;
static K230DropAlignment drop_alignment;
static K230PickMode pick_mode;
static char capture_tag[10];
static bool saw_report;
static uint32_t last_report_ms;
static uint32_t last_request_ms;

static bool pick_requested(void)
{
    return pick_mode == K230_PICK_STANDARD || pick_mode == K230_PICK_FIFTH;
}

static void send_pick_request(void)
{
    /* 周期续约，K230 中途复位也能恢复；关闭命令丢失时相机会自行到期。 */
    static const uint8_t code[] = {
        [K230_PICK_OFF] = '0', [K230_PICK_STANDARD] = '1', [K230_PICK_FIFTH] = '5',
        [K230_PICK_DROP] = '2', [K230_DROP_HOME1] = '3', [K230_DROP_SCAN] = '4',
        [K230_DROP_ALIGN] = '6'
    };
    uint8_t request[13] = {'V', code[pick_mode], '\n'};
    uint16_t size = 3;
    if (capture_tag[0]) {
        memcpy(request + size, capture_tag, 9);
        request[12] = '\n';
        size = sizeof(request);
    }
    HAL_UART_Transmit(&huart4, request, size, 4);
    last_request_ms = HAL_GetTick();
}

void K230_SetPickMode(K230PickMode mode)
{
    if (pick_mode == mode) return;
    pick_mode = mode;
    capture_tag[0] = '\0';
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    pending = false;
    __set_PRIMASK(mask);
    saw_report = false;
    state = K230_NO_TARGET;
    send_pick_request();
}

void K230_ShowDropStatus(const char *message)
{
    K230_SetPickMode(K230_PICK_OFF);
    /* V0 加一行只供相机显示的文本。旧相机会忽略第二行。 */
    uint8_t tx[28];
    int n = snprintf((char *)tx, sizeof(tx), "V0\nS%.20s\n", message);
    if (n > 0 && (unsigned)n < sizeof(tx)) HAL_UART_Transmit(&huart4, tx, (uint16_t)n, 4);
}

void K230_BeginPickFrames(void)
{
    if (!pick_requested() && pick_mode != K230_DROP_ALIGN) return;
    snprintf(capture_tag, sizeof(capture_tag), "T%08lX", (unsigned long)HAL_GetTick());
    state = K230_NO_TARGET;
    saw_report = false;
    send_pick_request();
}

static void publish_line(void)
{
    line[length] = '\0';
    memcpy(pending_line, line, length + 1U);
    pending_ms = HAL_GetTick();
    pending = true;
}

void K230_Init(void)
{
    /* USART2、UART4 等共用 D2PCLK1，波特率由 MX_UART4_Init 配置。 */
    SET_BIT(UART4->CR3, USART_CR3_EIE);
    SET_BIT(UART4->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(UART4_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);
    send_pick_request();
}

void K230_ReceiveIRQ(void)
{
    for (;;) {
        uint32_t flags = UART4->ISR;
        if (flags & (USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE | USART_ISR_PE)) {
            UART4->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF | USART_ICR_PECF;
            length = 0;
            discard = true;
            publish_line();
        }
        if (!(flags & USART_ISR_RXNE_RXFNE)) break;
        uint8_t byte = (uint8_t)UART4->RDR;
        if (byte == '\n') {
            if (discard) length = 0;
            publish_line();
            length = 0;
            discard = false;
        } else if (byte == '\r') {
            /* 兼容串口工具的 CRLF。 */
        } else if (byte < 0x20 || byte > 0x7e || length == LINE_SIZE - 1U) {
            discard = true;
        } else if (!discard) {
            line[length++] = (char)byte;
        }
    }
}

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool valid_crc(char *payload)
{
    char *star = strchr(payload, '*');
    if (!star || strlen(star + 1) != 2) return false;
    int hi = hex_digit(star[1]), lo = hex_digit(star[2]);
    if (hi < 0 || lo < 0) return false;
    uint8_t crc = 0;
    for (char *p = payload; p < star; ++p) {
        crc ^= (uint8_t)*p;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80U) ? 0x07U : 0U));
    }
    *star = '\0';
    return crc == (hi * 16 + lo);
}

static bool read_number(char **cursor, long min, long max, char delimiter, long *result)
{
    char *start = *cursor;
    const char *digits = start;
    if (*digits == '-') ++digits;
    if (*digits < '0' || *digits > '9') return false;
    char *end;
    long value = strtol(start, &end, 10);
    if (*end != delimiter || value < min || value > max) return false;
    *result = value;
    *cursor = end + (delimiter != '\0');
    return true;
}

static K230State decode(char *payload, uint32_t timestamp)
{
    if (!valid_crc(payload)) return K230_NO_TARGET; /* N 也在这里使旧目标失效 */
    if (capture_tag[0]) {
        if (strncmp(payload, capture_tag, 9) != 0 || payload[9] != ',') return K230_NO_TARGET;
        payload += 10;
    }
    if (pick_mode == K230_DROP_ALIGN) {
        long seq, u, percent;
        if (!capture_tag[0] || strncmp(payload, "D4,", 3) != 0) return K230_NO_TARGET;
        char *p = payload + 3;
        if (!read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            !*p || !strchr("FTBLRS", *p) || p[1] != ',') return K230_NO_TARGET;
        char edge = *p;
        p += 2;
        if (!read_number(&p, 0, 639, ',', &u) || !read_number(&p, 1, 100, '\0', &percent) ||
            (edge == 'F') != (percent == 100) || (edge == 'S' && percent >= 36)) return K230_NO_TARGET;
        drop_alignment = (K230DropAlignment){timestamp, (uint16_t)seq, (uint16_t)u, edge, (uint8_t)percent};
        return K230_DROP_GEOMETRY;
    }
    if (strcmp(payload, "E1") == 0) return K230_EMPTY;
    if (strncmp(payload, "D3,", 3) == 0) {
        long seq;
        char *p = payload + 3;
        if (pick_mode != K230_DROP_SCAN || !read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            strlen(p) != 1 || !strchr("TBLR", *p)) return K230_NO_TARGET;
        drop_guide = (K230DropGuide){.image_edge = *p};
        return K230_DROP_PARTIAL;
    }
    if (strncmp(payload, "D2,", 3) == 0) {
        long seq, percent;
        char *p = payload + 3;
        if (pick_mode != K230_DROP_HOME1 || !read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            strlen(p) < 5 || !strchr("FBLR", p[0]) || p[1] != ',' ||
            !strchr("CO", p[2]) || p[3] != ',') return K230_NO_TARGET;
        char direction = p[0];
        bool clipped = p[2] == 'C';
        p += 4;
        if (!read_number(&p, 1, 99, '\0', &percent)) return K230_NO_TARGET;
        drop_guide = (K230DropGuide){.direction = direction, .clipped = clipped, .visible_percent = (uint8_t)percent};
        return K230_DROP_PARTIAL;
    }
    if (strncmp(payload, "D1,", 3) == 0) {
        long seq, u, v;
        char *p = payload + 3;
        if (!K230_InDropMode() || !read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            !read_number(&p, 0, 639, ',', &u) || !read_number(&p, 0, 479, '\0', &v))
            return K230_NO_TARGET;
        drop_pixel = (K230DropPixel){(uint16_t)u, (uint16_t)v};
        return K230_DROP_PIXEL;
    }
    if (strncmp(payload, "O2,", 3) == 0) {
        long seq, color;
        char *p = payload + 3;
        if (!read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            !read_number(&p, 0, 5, ',', &color) || strlen(p) != 1 ||
            !strchr("FBLR", *p)) return K230_NO_TARGET;
        pixel = (K230PickPixel){.received_ms = timestamp, .sequence = (uint16_t)seq,
                                .color = (uint8_t)color, .uncover = *p};
        return K230_OCCLUDED;
    }
    if (strncmp(payload, "O1,", 3) == 0) {
        long seq, color;
        char *p = payload + 3;
        if (!read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            !read_number(&p, 0, 5, '\0', &color)) return K230_NO_TARGET;
        pixel = (K230PickPixel){timestamp, (uint16_t)seq, (uint8_t)color, 0, 0, 0, 'F'};
        return K230_OCCLUDED;
    }
    if (strncmp(payload, "P1,", 3) == 0) {
        long seq, color, du, dv, inside;
        char *p = payload + 3;
        if (!read_number(&p, 0, UINT16_MAX, ',', &seq) ||
            !read_number(&p, 0, 5, ',', &color) ||
            !read_number(&p, -639, 639, ',', &du) ||
            !read_number(&p, -479, 479, ',', &dv) ||
            !read_number(&p, 0, 1, '\0', &inside)) return K230_NO_TARGET;
        pixel = (K230PickPixel){timestamp, (uint16_t)seq, (uint8_t)color,
                               (uint8_t)inside, (int16_t)du, (int16_t)dv, 0};
        return K230_PICK_PIXEL;
    }
    if (strncmp(payload, "A1,", 3) != 0) return K230_NO_TARGET;

    long color, u, v, x, y;
    char *p = payload + 3;
    if (!read_number(&p, 1, 5, ',', &color) ||
        !read_number(&p, 0, 6399, ',', &u) || !read_number(&p, 0, 4799, ',', &v) ||
        !read_number(&p, INT16_MIN, INT16_MAX, ',', &x) ||
        !read_number(&p, INT16_MIN, INT16_MAX, '\0', &y)) return K230_NO_TARGET;
    /* 此处只解码。取货区和可达性由后续的机械臂规划器判断。 */
    latest = (K230Target){timestamp, (uint8_t)color, (uint16_t)u, (uint16_t)v,
                         (int16_t)x, (int16_t)y};
    return K230_TARGET;
}

void K230_Process(void)
{
    if (pick_mode != K230_PICK_OFF && HAL_GetTick() - last_request_ms >= 250U) send_pick_request();
    if (pending) {
        char frame[LINE_SIZE];
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        memcpy(frame, pending_line, sizeof(frame));
        uint32_t timestamp = pending_ms;
        pending = false;
        __set_PRIMASK(mask);
        latest.received_ms = timestamp;
        bool empty_scene = strcmp(frame, "N") == 0;
        state = decode(frame, timestamp);
        if (pick_requested()) {
            saw_report = empty_scene || state == K230_PICK_PIXEL || state == K230_OCCLUDED;
            last_report_ms = timestamp;
        }
    }
    if (HAL_GetTick() - latest.received_ms > FRESH_MS) state = K230_NO_TARGET;
}

bool K230_HasRecentPickReport(uint32_t max_age_ms)
{
    return pick_requested() && saw_report && HAL_GetTick() - last_report_ms <= max_age_ms;
}

bool K230_InDropMode(void)
{
    return pick_mode == K230_PICK_DROP || pick_mode == K230_DROP_SCAN ||
           pick_mode == K230_DROP_HOME1 || pick_mode == K230_DROP_ALIGN;
}

K230State K230_GetLatest(K230Target *out)
{
    K230_Process();
    if (state == K230_TARGET && out) *out = latest;
    return state;
}

K230State K230_GetPickObservation(K230PickPixel *out)
{
    K230_Process();
    if (!pick_requested()) return K230_NO_TARGET;
    if (state == K230_PICK_PIXEL || state == K230_OCCLUDED) *out = pixel;
    return state;
}

bool K230_GetDropObservation(K230DropPixel *out)
{
    K230_Process();
    if (!K230_InDropMode() || state != K230_DROP_PIXEL) return false;
    *out = drop_pixel;
    return true;
}

bool K230_GetDropGuide(K230DropGuide *out)
{
    K230_Process();
    if (!K230_InDropMode() || state != K230_DROP_PARTIAL) return false;
    *out = drop_guide;
    return true;
}

bool K230_GetDropAlignment(K230DropAlignment *out)
{
    K230_Process();
    if (pick_mode != K230_DROP_ALIGN || state != K230_DROP_GEOMETRY) return false;
    *out = drop_alignment;
    return true;
}
