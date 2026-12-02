#ifndef PICO_LINK_H
#define PICO_LINK_H
#include <stdint.h>
/* USART3 PB10 TX / PB11 RX, 230400 8N1. Init and IRQ owned by pico_link.c. */
void PicoLink_Init(void);
void PicoLink_Process(void);
void PicoLink_Send(const uint8_t *data, uint16_t size);
#endif
