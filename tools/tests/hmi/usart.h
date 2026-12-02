#ifndef MOCK_USART
#define MOCK_USART
#include <stdint.h>
typedef struct { uint32_t ISR,RDR,ICR,RQR,TDR; } USART_TypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
static USART_TypeDef uart;
static UART_HandleTypeDef huart8={&uart};
#define HAL_OK 0
#define HAL_UARTEx_EnableFifoMode(handle) ((void)(handle),HAL_OK)
#define USART_ISR_PE 1U
#define USART_ISR_FE 2U
#define USART_ISR_NE 4U
#define USART_ISR_ORE 8U
#define USART_ISR_RXNE_RXFNE 32U
#define USART_ISR_TXE_TXFNF 128U
#define USART_ICR_PECF 1U
#define USART_ICR_FECF 2U
#define USART_ICR_NECF 4U
#define USART_ICR_ORECF 8U
#define USART_RQR_RXFRQ 8U
static uint32_t tick;
#define HAL_GetTick() (tick)
#endif
