#include "tracking.h"
#include "usart.h"
#include <stddef.h>

enum {
    TRACKING_WARMUP_MS = 20000,
    TRACKING_SAMPLE_TIMEOUT_MS = 500,
    TRACKING_PAYLOAD_BYTES = 1 + TRACKING_CHANNEL_COUNT * 5,
    TRACKING_RX_BUDGET = 96
};
static const char digital_command[] = "$0,0,1#";

/* VS Code 可观察 tracking_diag 中的数字位图和串口错误计数。 */
static volatile struct {
    TrackingDigitalSample digital;
    uint32_t bad_frames;
    uint32_t uart_errors;
    bool digital_valid;
} tracking_diag;

static struct {
    uint32_t init_ms;
    uint8_t tx_index;
    bool initialized, receiving;
    char payload[TRACKING_PAYLOAD_BYTES];
    size_t length;
} tracking;

static bool parse_frame(uint32_t now)
{
    if (tracking.length != TRACKING_PAYLOAD_BYTES || tracking.payload[0] != 'D')
        return false;
    const char *cursor = tracking.payload + 1;
    uint8_t high_mask = 0;

    /* 校验八路的标签、顺序和范围，完整的报文才更新样本。 */
    for (unsigned i = 0; i < TRACKING_CHANNEL_COUNT; ++i) {
        if (cursor[0] != ',' || cursor[1] != 'x' || cursor[2] != '1' + (int)i ||
            cursor[3] != ':' || (cursor[4] != '0' && cursor[4] != '1')) return false;
        high_mask |= (uint8_t)((cursor[4] - '0') << i);
        cursor += 5;
    }
    tracking_diag.digital.high_mask = high_mask;
    tracking_diag.digital.black_mask = (uint8_t)~high_mask;
    tracking_diag.digital.timestamp_ms = now;
    ++tracking_diag.digital.sequence;
    tracking_diag.digital_valid = true;
    return true;
}

static void receive_byte(uint8_t byte, uint32_t now)
{
    if (byte == '$') {
        tracking.length = 0;
        tracking.receiving = true;
    } else if (tracking.receiving) {
        if (tracking.length == 0 && byte == 'A') {
            /* 模块切换到数字输出前，忽略残留的模拟量报文。 */
            tracking.receiving = false;
        } else if (byte == '#') {
            if (!parse_frame(now)) {
                ++tracking_diag.bad_frames;
            }
            tracking.receiving = false;
        } else if (byte < 32 || byte > 126 || tracking.length == sizeof(tracking.payload)) {
            ++tracking_diag.bad_frames;
            tracking.receiving = false;
        } else {
            tracking.payload[tracking.length++] = (char)byte;
        }
    }
}

bool Tracking_Init(void)
{
    tracking.initialized = HAL_UARTEx_EnableFifoMode(&huart7) == HAL_OK;
    tracking.init_ms = HAL_GetTick();
    tracking.tx_index = 0;
    tracking.receiving = false;
    tracking_diag.digital_valid = false;
    return tracking.initialized;
}

void Tracking_Process(void)
{
    if (!tracking.initialized) {
        return;
    }
    uint32_t now = HAL_GetTick();
    USART_TypeDef *uart = huart7.Instance;
    if (now - tracking.init_ms >= TRACKING_WARMUP_MS) {
        while (tracking.tx_index < sizeof(digital_command) - 1 && (uart->ISR & USART_ISR_TXE_TXFNF)) {
            uart->TDR = (uint8_t)digital_command[tracking.tx_index++];
        }
    }
    for (unsigned i = 0; i < TRACKING_RX_BUDGET; ++i) {
        uint32_t flags = uart->ISR;
        if (flags & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
            ++tracking_diag.uart_errors;
            uart->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            uart->RQR = USART_RQR_RXFRQ;
            tracking.receiving = false;
            tracking_diag.digital_valid = false;
            break;
        }
        if (!(flags & USART_ISR_RXNE_RXFNE)) {
            break;
        }
        uint8_t byte = (uint8_t)uart->RDR;
        if (tracking.tx_index == sizeof(digital_command) - 1) {
            receive_byte(byte, now);
        }
    }
    if (now - tracking_diag.digital.timestamp_ms >= TRACKING_SAMPLE_TIMEOUT_MS) {
        tracking_diag.digital_valid = false;
    }
}

bool Tracking_GetDigital(TrackingDigitalSample *sample)
{
    if (sample == NULL || !tracking_diag.digital_valid ||
        HAL_GetTick() - tracking_diag.digital.timestamp_ms >= TRACKING_SAMPLE_TIMEOUT_MS) {
        return false;
    }
    *sample = tracking_diag.digital;
    return true;
}
