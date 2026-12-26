#ifndef CAN_RINGBUF_H
#define CAN_RINGBUF_H

#include <stdbool.h>
#include <stdint.h>

#include "can_frame.h"

/* Must be a power of two for lock-free modular indexing */
#define CAN_RINGBUF_CAPACITY 32U

typedef struct {
    can_frame_t slots[CAN_RINGBUF_CAPACITY];
    volatile uint32_t write_idx;
    volatile uint32_t read_idx;
    volatile uint32_t drop_count;
} can_ringbuf_t;

void can_ringbuf_init(can_ringbuf_t *rb);

/* ISR-safe single-producer push. Returns false and increments drop_count if full. */
bool can_ringbuf_push(can_ringbuf_t *rb, const can_frame_t *frame);

/* Main-loop single-consumer pop. Returns false if empty. */
bool can_ringbuf_pop(can_ringbuf_t *rb, can_frame_t *out_frame);

/* Consumer-side discard of all queued frames; drop_count is kept. */
void can_ringbuf_flush(can_ringbuf_t *rb);

uint32_t can_ringbuf_count(const can_ringbuf_t *rb);
uint32_t can_ringbuf_drops(const can_ringbuf_t *rb);

#endif
