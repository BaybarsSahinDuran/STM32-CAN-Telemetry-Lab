#ifndef BYTE_RINGBUF_H
#define BYTE_RINGBUF_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t *storage;
    uint32_t capacity;
    uint32_t mask;
    volatile uint32_t write_idx;
    volatile uint32_t read_idx;
    volatile uint32_t drop_count;
} byte_ringbuf_t;

/* capacity must be a non-zero power of two (e.g. 128, 512, 2048). */
bool byte_ringbuf_init(byte_ringbuf_t *rb, uint8_t *storage, uint32_t capacity);

/* Writes all bytes or none, so a log line is never cut; adds a refused length to drop_count. */
bool byte_ringbuf_write_all(byte_ringbuf_t *rb,
                            const uint8_t *data,
                            uint32_t length);

/* Writes as many bytes as fit without blocking; adds any overflow to drop_count. */
uint32_t byte_ringbuf_write(byte_ringbuf_t *rb,
                            const uint8_t *data,
                            uint32_t length);

bool byte_ringbuf_push(byte_ringbuf_t *rb, uint8_t byte);
bool byte_ringbuf_pop(byte_ringbuf_t *rb, uint8_t *out_byte);

/*
 * Zero-copy DMA helper: returns length of the next contiguous readable block
 * and sets *out_ptr to its start address inside storage.
 */
uint32_t byte_ringbuf_peek_contiguous(const byte_ringbuf_t *rb,
                                      const uint8_t **out_ptr);

/* Advances read_idx after a DMA transfer completes. */
void byte_ringbuf_consume(byte_ringbuf_t *rb, uint32_t count);

uint32_t byte_ringbuf_count(const byte_ringbuf_t *rb);
uint32_t byte_ringbuf_free_space(const byte_ringbuf_t *rb);
uint32_t byte_ringbuf_drops(const byte_ringbuf_t *rb);

#endif
