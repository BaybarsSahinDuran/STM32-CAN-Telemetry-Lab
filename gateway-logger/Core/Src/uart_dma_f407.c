#include "uart_dma_f407.h"

#include <string.h>

#include "byte_ringbuf.h"
#include "stm32f4xx.h"

#define UART_RX_RING_SIZE 128U

static uint8_t g_tx_storage[UART_DMA_TX_RING_SIZE];
static uint8_t g_rx_storage[UART_RX_RING_SIZE];
static byte_ringbuf_t g_tx_ring;
static byte_ringbuf_t g_rx_ring;
static volatile uint32_t g_dma_active_len;

/* Must be called with interrupts masked or from DMA1_Stream6_IRQHandler */
static void start_next_dma_transfer_locked(void)
{
    const uint8_t *chunk_ptr = NULL;
    uint32_t chunk_len;

    if (g_dma_active_len != 0U) {
        return;
    }

    chunk_len = byte_ringbuf_peek_contiguous(&g_tx_ring, &chunk_ptr);
    if (chunk_len == 0U || chunk_ptr == NULL) {
        return;
    }

    g_dma_active_len = chunk_len;

    /* Ensure stream is disabled before reconfiguring */
    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while ((DMA1_Stream6->CR & DMA_SxCR_EN) != 0U) {
    }

    /* Clear all Stream 6 status flags in HIFCR before enabling EN */
    DMA1->HIFCR = (DMA_HIFCR_CTCIF6 |
                   DMA_HIFCR_CHTIF6 |
                   DMA_HIFCR_CTEIF6 |
                   DMA_HIFCR_CDMEIF6 |
                   DMA_HIFCR_CFEIF6);

    DMA1_Stream6->PAR = (uint32_t)(uintptr_t)&USART2->DR;
    DMA1_Stream6->M0AR = (uint32_t)(uintptr_t)chunk_ptr;
    DMA1_Stream6->NDTR = chunk_len;
    DMA1_Stream6->FCR = 0U;

    /* Channel 4 (USART2_TX), Memory-to-Peripheral, Memory Increment, TC+TE IRQs */
    DMA1_Stream6->CR = (4UL << DMA_SxCR_CHSEL_Pos) |
                       DMA_SxCR_DIR_0 |
                       DMA_SxCR_MINC |
                       DMA_SxCR_TCIE |
                       DMA_SxCR_TEIE;
    DMA1_Stream6->CR |= DMA_SxCR_EN;
}

void uart_dma_f407_init(uint32_t apb1_clock_hz, uint32_t baudrate)
{
    (void)byte_ringbuf_init(&g_tx_ring, g_tx_storage, UART_DMA_TX_RING_SIZE);
    (void)byte_ringbuf_init(&g_rx_ring, g_rx_storage, UART_RX_RING_SIZE);
    g_dma_active_len = 0U;

    RCC->AHB1ENR |= (RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN);
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    /* PA2 = USART2_TX (AF7), PA3 = USART2_RX (AF7) with internal pull-ups */
    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3);
    GPIOA->MODER |= (GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1);
    GPIOA->OTYPER &= ~(GPIO_OTYPER_OT2 | GPIO_OTYPER_OT3);
    GPIOA->OSPEEDR |= (GPIO_OSPEEDER_OSPEEDR2_1 | GPIO_OSPEEDER_OSPEEDR3_1);
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD2 | GPIO_PUPDR_PUPD3);
    GPIOA->PUPDR |= (GPIO_PUPDR_PUPD2_0 | GPIO_PUPDR_PUPD3_0);
    GPIOA->AFR[0] &= ~((0xFUL << 8U) | (0xFUL << 12U));
    GPIOA->AFR[0] |= ((7UL << 8U) | (7UL << 12U));

    /* Ensure DMA1_Stream6 is quiescent */
    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while ((DMA1_Stream6->CR & DMA_SxCR_EN) != 0U) {
    }

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->BRR = (apb1_clock_hz + (baudrate / 2U)) / baudrate;
    USART2->CR3 = USART_CR3_DMAT;
    USART2->CR1 = (USART_CR1_TE |
                   USART_CR1_RE |
                   USART_CR1_RXNEIE |
                   USART_CR1_UE);

    NVIC_SetPriority(DMA1_Stream6_IRQn, 4U);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);

    NVIC_SetPriority(USART2_IRQn, 4U);
    NVIC_EnableIRQ(USART2_IRQn);
}

size_t uart_dma_f407_write(const char *data, size_t length)
{
    bool queued;
    uint32_t primask;

    if (data == NULL || length == 0U) {
        return 0U;
    }

    queued = byte_ringbuf_write_all(&g_tx_ring,
                                    (const uint8_t *)data,
                                    (uint32_t)length);

    primask = __get_PRIMASK();
    __disable_irq();
    if (g_dma_active_len == 0U) {
        start_next_dma_transfer_locked();
    }
    if (primask == 0U) {
        __enable_irq();
    }

    return queued ? length : 0U;
}

void uart_dma_f407_puts(const char *str)
{
    if (str != NULL) {
        (void)uart_dma_f407_write(str, strlen(str));
    }
}

bool uart_dma_f407_read_byte(uint8_t *out_byte)
{
    return byte_ringbuf_pop(&g_rx_ring, out_byte);
}

uint32_t uart_dma_f407_tx_free(void)
{
    return byte_ringbuf_free_space(&g_tx_ring);
}

uint32_t uart_dma_f407_tx_drops(void)
{
    return byte_ringbuf_drops(&g_tx_ring);
}

void DMA1_Stream6_IRQHandler(void)
{
    uint32_t hisr = DMA1->HISR;

    if ((hisr & (DMA_HISR_TCIF6 | DMA_HISR_TEIF6)) != 0U) {
        DMA1->HIFCR = (DMA_HIFCR_CTCIF6 |
                       DMA_HIFCR_CHTIF6 |
                       DMA_HIFCR_CTEIF6 |
                       DMA_HIFCR_CDMEIF6 |
                       DMA_HIFCR_CFEIF6);

        if ((hisr & DMA_HISR_TCIF6) != 0U && g_dma_active_len > 0U) {
            byte_ringbuf_consume(&g_tx_ring, g_dma_active_len);
        }
        g_dma_active_len = 0U;
        start_next_dma_transfer_locked();
    }
}

void USART2_IRQHandler(void)
{
    /* Reading SR followed by DR services RXNE and clears ORE/FE/NE errors */
    uint32_t sr = USART2->SR;
    uint8_t dr = (uint8_t)(USART2->DR & 0xFFU);

    if ((sr & USART_SR_RXNE) != 0U) {
        (void)byte_ringbuf_push(&g_rx_ring, dr);
    }
}
