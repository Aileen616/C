#pragma once
#include "main.h"
static struct { uint32_t ISR, CR1, CR3, ICR, RDR; } uart4;
#define UART4 (&uart4)
#define SET_BIT(reg,b) ((reg) |= (b))
#define __get_PRIMASK() 0
#define __disable_irq() ((void)0)
#define __set_PRIMASK(v) ((void)(v))
#define HAL_NVIC_SetPriority(n,p,s) ((void)0)
#define HAL_NVIC_EnableIRQ(n) ((void)0)
enum {
    USART_ISR_PE = 1, USART_ISR_FE = 2, USART_ISR_NE = 4, USART_ISR_ORE = 8,
    USART_ISR_RXNE_RXFNE = 32, USART_CR3_EIE = 1, USART_CR1_RXNEIE_RXFNEIE = 32,
    USART_ICR_PECF = 1, USART_ICR_FECF = 2, USART_ICR_NECF = 4, USART_ICR_ORECF = 8
};
static int huart4;
static void HAL_UART_Transmit(int *handle, uint8_t *data, uint16_t size, uint32_t timeout);
