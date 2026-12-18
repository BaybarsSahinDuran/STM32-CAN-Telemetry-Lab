#ifndef UART_DMA_F407_H
#define UART_DMA_F407_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Initializes USART2 (PA2 TX / PA3 RX, AF7) with non-blocking circular
 * DMA1_Stream6 (Channel 4) transmit queue and interrupt-driven RX queue.
 */
void uart_dma_f407_init(uint32_t apb1_clock_hz, uint32_t baudrate);

/* Non-blocking write into 2048-byte DMA ring buffer. Returns bytes queued. */
size_t uart_dma_f407_write(const char *data, size_t length);
void uart_dma_f407_puts(const char *str);

/* Non-blocking pop of a single received character from USART2 RX ring buffer. */
bool uart_dma_f407_read_byte(uint8_t *out_byte);

uint32_t uart_dma_f407_tx_drops(void);

#endif
