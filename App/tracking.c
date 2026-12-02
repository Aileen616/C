#include "tracking.h"
#include "usart.h"
#include <stddef.h>

enum {
    TRACKING_WARMUP_MS = 20000,
    TRACKING_SAMPLE_TIMEOUT_MS = 500,
    TRACKING_COMMAND_BYTES = 7,
    TRACKING_PAYLOAD_BYTES = 1 + TRACKING_CHANNEL_COUNT * 8,
    TRACKING_RX_BUDGET = 96
};

/* VS Code 可观察 tracking_diag 中的数字位图、模拟值和串口错误计数。 */
static volatile struct {
    TrackingDigitalSample digital;
    TrackingAnalogSample analog;
    uint32_t bad_frames;
    uint32_t uart_errors;
    bool digital_valid;
    bool analog_valid;
} tracking_diag;

static struct {
    TrackingOutput output;
    uint32_t init_ms;
    uint8_t tx_index;
    bool initialized, receiving;
    char payload[TRACKING_PAYLOAD_BYTES];
    size_t length;
} tracking;

static bool parse_frame(uint32_t now)
{
    if (tracking.length == 0 || (tracking.payload[0] != 'D' && tracking.payload[0] != 'A')) {
        return false;
    }
    bool analog = tracking.payload[0] == 'A';
    const char *cursor = tracking.payload + 1;
    const char *end = tracking.payload + tracking.length;
    uint16_t channels[TRACKING_CHANNEL_COUNT];
    uint8_t high_mask = 0;

    /* 校验八路的标签、顺序和范围，完整的报文才更新样本。 */
    for (unsigned i = 0; i < TRACKING_CHANNEL_COUNT; ++i) {
        if (end - cursor < 5 || cursor[0] != ',' || cursor[1] != 'x' ||
            cursor[2] != '1' + (int)i || cursor[3] != ':') {
            return false;
        }
        cursor += 4;
        unsigned value = 0, digits = 0;
        while (cursor < end && *cursor >= '0' && *cursor <= '9' && digits < 4) {
            value = value * 10U + (unsigned)(*cursor++ - '0');
            ++digits;
        }
        if (digits == 0 || (analog ? value > 4096U : digits != 1 || value > 1U)) {
            return false;
        }
        channels[i] = (uint16_t)value;
        if (!analog) {
            high_mask |= (uint8_t)(value << i);
        }
    }
    if (cursor != end) {
        return false;
    }

    if (analog && (tracking.output & TRACKING_OUTPUT_ANALOG)) {
        for (unsigned i = 0; i < TRACKING_CHANNEL_COUNT; ++i) {
            tracking_diag.analog.channel[i] = channels[i];
        }
        tracking_diag.analog.timestamp_ms = now;
        ++tracking_diag.analog.sequence;
        tracking_diag.analog_valid = true;
    } else if (!analog && (tracking.output & TRACKING_OUTPUT_DIGITAL)) {
        tracking_diag.digital.high_mask = high_mask;
        tracking_diag.digital.black_mask = (uint8_t)~high_mask;
        tracking_diag.digital.timestamp_ms = now;
        ++tracking_diag.digital.sequence;
        tracking_diag.digital_valid = true;
    }
    return true;
}

static void receive_byte(uint8_t byte, uint32_t now)
{
    if (byte == '$') {
        tracking.length = 0;
        tracking.receiving = true;
    } else if (tracking.receiving) {
        if (byte == '#') {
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
    tracking.output = TRACKING_OUTPUT_DIGITAL;
    tracking.receiving = false;
    tracking_diag.digital_valid = false;
    tracking_diag.analog_valid = false;
    return tracking.initialized;
}

bool Tracking_SetOutput(TrackingOutput output)
{
    if (!tracking.initialized || output < TRACKING_OUTPUT_DIGITAL || output > TRACKING_OUTPUT_BOTH ||
        (tracking.tx_index > 0 && tracking.tx_index < TRACKING_COMMAND_BYTES)) {
        return false;
    }
    tracking.output = output;
    tracking.tx_index = 0;
    tracking.receiving = false;
    tracking_diag.digital_valid = false;
    tracking_diag.analog_valid = false;
    huart7.Instance->RQR = USART_RQR_RXFRQ;
    return true;
}

void Tracking_Process(void)
{
    if (!tracking.initialized) {
        return;
    }
    uint32_t now = HAL_GetTick();
    USART_TypeDef *uart = huart7.Instance;
    if (now - tracking.init_ms >= TRACKING_WARMUP_MS && tracking.tx_index < TRACKING_COMMAND_BYTES) {
        /* 厂家串口命令依次为校准、模拟、数字三个开关。默认发送 $0,0,1#。 */
        const char command[] = {
            '$', '0', ',', (tracking.output & TRACKING_OUTPUT_ANALOG) ? '1' : '0',
            ',', (tracking.output & TRACKING_OUTPUT_DIGITAL) ? '1' : '0', '#'
        };
        while (tracking.tx_index < sizeof(command) && (uart->ISR & USART_ISR_TXE_TXFNF)) {
            uart->TDR = (uint8_t)command[tracking.tx_index++];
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
            tracking_diag.analog_valid = false;
            break;
        }
        if (!(flags & USART_ISR_RXNE_RXFNE)) {
            break;
        }
        uint8_t byte = (uint8_t)uart->RDR;
        if (tracking.tx_index == TRACKING_COMMAND_BYTES) {
            receive_byte(byte, now);
        }
    }
    if (now - tracking_diag.digital.timestamp_ms >= TRACKING_SAMPLE_TIMEOUT_MS) {
        tracking_diag.digital_valid = false;
    }
    if (now - tracking_diag.analog.timestamp_ms >= TRACKING_SAMPLE_TIMEOUT_MS) {
        tracking_diag.analog_valid = false;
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

bool Tracking_GetAnalog(TrackingAnalogSample *sample)
{
    if (sample == NULL || !tracking_diag.analog_valid ||
        HAL_GetTick() - tracking_diag.analog.timestamp_ms >= TRACKING_SAMPLE_TIMEOUT_MS) {
        return false;
    }
    *sample = tracking_diag.analog;
    return true;
}
