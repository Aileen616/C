#include "pico_link.h"
#include "main.h"
#include "usb_debug.h"
#include <string.h>

static UART_HandleTypeDef link_uart;
static uint8_t tx[256];
static volatile uint16_t tx_pos, tx_size;
static uint8_t rx[128];
static volatile uint16_t rx_head, rx_tail;
static volatile uint8_t rx_overflow;

void PicoLink_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &gpio);
    /* USART2 already selected D2PCLK1 for the shared USART234578 clock. */
    link_uart.Instance = USART3;
    link_uart.Init.BaudRate = 230400;
    link_uart.Init.WordLength = UART_WORDLENGTH_8B;
    link_uart.Init.StopBits = UART_STOPBITS_1;
    link_uart.Init.Parity = UART_PARITY_NONE;
    link_uart.Init.Mode = UART_MODE_TX_RX;
    link_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    link_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    link_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&link_uart) != HAL_OK ||
        HAL_UARTEx_EnableFifoMode(&link_uart) != HAL_OK) Error_Handler();
    SET_BIT(USART3->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
}

void USART3_IRQHandler(void)
{
    uint32_t errors = USART3->ISR & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE);
    if (errors) {
        USART3->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
        rx_overflow = 1;
    }
    while (USART3->ISR & USART_ISR_RXNE_RXFNE) {
        uint8_t value = (uint8_t)USART3->RDR;
        uint16_t next = (rx_head + 1U) % sizeof(rx);
        if (next == rx_tail) rx_overflow = 1;
        else { rx[rx_head] = value; rx_head = next; }
    }
    while (tx_pos < tx_size && (USART3->ISR & USART_ISR_TXE_TXFNF)) {
        USART3->TDR = tx[tx_pos++];
    }
    if (tx_pos == tx_size) CLEAR_BIT(USART3->CR1, USART_CR1_TXEIE_TXFNFIE);
}

void PicoLink_Process(void)
{
    /* Parse in the main loop; discard a corrupted command through its newline. */
    static uint8_t discard;
    uint8_t data[sizeof(rx)];
    unsigned n = 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (rx_overflow) {
        rx_tail = rx_head;
        rx_overflow = 0;
        discard = 1;
        UsbDebug_ResetReceiver();
    }
    while (rx_tail != rx_head) {
        data[n++] = rx[rx_tail];
        rx_tail = (rx_tail + 1U) % sizeof(rx);
    }
    __set_PRIMASK(mask);
    for (unsigned i = 0; i < n; ++i) {
        if (discard) { if (data[i] == '\n') discard = 0; }
        else UsbDebug_Receive(&data[i], 1);
    }
}

void PicoLink_Send(const uint8_t *data, uint16_t size)
{
    if (size > sizeof(tx)) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (tx_pos == tx_size) {
        memcpy(tx, data, size);
        tx_pos = 0;
        tx_size = size;
        SET_BIT(USART3->CR1, USART_CR1_TXEIE_TXFNFIE);
    }
    /* A busy link drops one whole frame without delaying motor control. */
    __set_PRIMASK(mask);
}
