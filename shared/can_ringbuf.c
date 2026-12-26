#include "can_ringbuf.h"

#include <stddef.h>

#if defined(__ARM_ARCH) && (__ARM_ARCH >= 7)
#define CAN_RB_MEMORY_BARRIER() __asm__ __volatile__("dmb" ::: "memory")
#elif defined(__GNUC__) || defined(__clang__)
#define CAN_RB_MEMORY_BARRIER() __asm__ __volatile__("" ::: "memory")
#else
#define CAN_RB_MEMORY_BARRIER() ((void)0)
#endif

#define CAN_RINGBUF_MASK (CAN_RINGBUF_CAPACITY - 1U)

_Static_assert((CAN_RINGBUF_CAPACITY & CAN_RINGBUF_MASK) == 0U,
               "CAN_RINGBUF_CAPACITY must be a power of two");

void can_ringbuf_init(can_ringbuf_t *rb)
{
    if (rb == NULL) {
        return;
    }
    rb->write_idx = 0U;
    rb->read_idx = 0U;
    rb->drop_count = 0U;
}

bool can_ringbuf_push(can_ringbuf_t *rb, const can_frame_t *frame)
{
    uint32_t w;
    uint32_t r;

    if (rb == NULL || frame == NULL) {
        return false;
    }

    w = rb->write_idx;
    r = rb->read_idx;

    if ((uint32_t)(w - r) >= CAN_RINGBUF_CAPACITY) {
        rb->drop_count = rb->drop_count + 1U;
        return false;
    }

    rb->slots[w & CAN_RINGBUF_MASK] = *frame;
    CAN_RB_MEMORY_BARRIER();
    rb->write_idx = w + 1U;
    return true;
}

bool can_ringbuf_pop(can_ringbuf_t *rb, can_frame_t *out_frame)
{
    uint32_t w;
    uint32_t r;

    if (rb == NULL || out_frame == NULL) {
        return false;
    }

    r = rb->read_idx;
    w = rb->write_idx;

    if (r == w) {
        return false;
    }

    CAN_RB_MEMORY_BARRIER();
    *out_frame = rb->slots[r & CAN_RINGBUF_MASK];
    CAN_RB_MEMORY_BARRIER();
    rb->read_idx = r + 1U;
    return true;
}

void can_ringbuf_flush(can_ringbuf_t *rb)
{
    if (rb == NULL) {
        return;
    }
    rb->read_idx = rb->write_idx;
}

uint32_t can_ringbuf_count(const can_ringbuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }
    return (uint32_t)(rb->write_idx - rb->read_idx);
}

uint32_t can_ringbuf_drops(const can_ringbuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }
    return rb->drop_count;
}
