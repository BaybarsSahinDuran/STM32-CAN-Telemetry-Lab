#include "byte_ringbuf.h"

#include <stddef.h>

#if defined(__ARM_ARCH) && (__ARM_ARCH >= 7)
#define BYTE_RB_MEMORY_BARRIER() __asm__ __volatile__("dmb" ::: "memory")
#elif defined(__GNUC__) || defined(__clang__)
#define BYTE_RB_MEMORY_BARRIER() __asm__ __volatile__("" ::: "memory")
#else
#define BYTE_RB_MEMORY_BARRIER() ((void)0)
#endif

bool byte_ringbuf_init(byte_ringbuf_t *rb, uint8_t *storage, uint32_t capacity)
{
    if (rb == NULL || storage == NULL || capacity == 0U ||
        (capacity & (capacity - 1U)) != 0U) {
        return false;
    }

    rb->storage = storage;
    rb->capacity = capacity;
    rb->mask = capacity - 1U;
    rb->write_idx = 0U;
    rb->read_idx = 0U;
    rb->drop_count = 0U;
    return true;
}

uint32_t byte_ringbuf_write(byte_ringbuf_t *rb,
                            const uint8_t *data,
                            uint32_t length)
{
    uint32_t w;
    uint32_t r;
    uint32_t free_bytes;
    uint32_t to_write;
    uint32_t i;

    if (rb == NULL || data == NULL || length == 0U) {
        return 0U;
    }

    w = rb->write_idx;
    r = rb->read_idx;
    free_bytes = rb->capacity - (uint32_t)(w - r);
    to_write = (length <= free_bytes) ? length : free_bytes;

    for (i = 0U; i < to_write; ++i) {
        rb->storage[(w + i) & rb->mask] = data[i];
    }

    if (to_write > 0U) {
        BYTE_RB_MEMORY_BARRIER();
        rb->write_idx = w + to_write;
    }
    if (to_write < length) {
        rb->drop_count = rb->drop_count + (length - to_write);
    }
    return to_write;
}

bool byte_ringbuf_write_all(byte_ringbuf_t *rb,
                            const uint8_t *data,
                            uint32_t length)
{
    if (rb == NULL || data == NULL || length == 0U) {
        return false;
    }
    if (length > byte_ringbuf_free_space(rb)) {
        rb->drop_count = rb->drop_count + length;
        return false;
    }
    return byte_ringbuf_write(rb, data, length) == length;
}

bool byte_ringbuf_push(byte_ringbuf_t *rb, uint8_t byte)
{
    uint32_t w;
    uint32_t r;

    if (rb == NULL) {
        return false;
    }

    w = rb->write_idx;
    r = rb->read_idx;
    if ((uint32_t)(w - r) >= rb->capacity) {
        rb->drop_count = rb->drop_count + 1U;
        return false;
    }

    rb->storage[w & rb->mask] = byte;
    BYTE_RB_MEMORY_BARRIER();
    rb->write_idx = w + 1U;
    return true;
}

bool byte_ringbuf_pop(byte_ringbuf_t *rb, uint8_t *out_byte)
{
    uint32_t w;
    uint32_t r;

    if (rb == NULL || out_byte == NULL) {
        return false;
    }

    r = rb->read_idx;
    w = rb->write_idx;
    if (r == w) {
        return false;
    }

    BYTE_RB_MEMORY_BARRIER();
    *out_byte = rb->storage[r & rb->mask];
    BYTE_RB_MEMORY_BARRIER();
    rb->read_idx = r + 1U;
    return true;
}

uint32_t byte_ringbuf_peek_contiguous(const byte_ringbuf_t *rb,
                                      const uint8_t **out_ptr)
{
    uint32_t w;
    uint32_t r;
    uint32_t available;
    uint32_t offset;
    uint32_t until_wrap;

    if (rb == NULL || out_ptr == NULL) {
        return 0U;
    }

    r = rb->read_idx;
    w = rb->write_idx;
    available = (uint32_t)(w - r);
    if (available == 0U) {
        *out_ptr = NULL;
        return 0U;
    }

    BYTE_RB_MEMORY_BARRIER();
    offset = r & rb->mask;
    until_wrap = rb->capacity - offset;
    *out_ptr = &rb->storage[offset];
    return (available <= until_wrap) ? available : until_wrap;
}

void byte_ringbuf_consume(byte_ringbuf_t *rb, uint32_t count)
{
    uint32_t r;
    uint32_t available;

    if (rb == NULL || count == 0U) {
        return;
    }

    r = rb->read_idx;
    available = (uint32_t)(rb->write_idx - r);
    if (count > available) {
        count = available;
    }

    BYTE_RB_MEMORY_BARRIER();
    rb->read_idx = r + count;
}

uint32_t byte_ringbuf_count(const byte_ringbuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }
    return (uint32_t)(rb->write_idx - rb->read_idx);
}

uint32_t byte_ringbuf_free_space(const byte_ringbuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }
    return rb->capacity - (uint32_t)(rb->write_idx - rb->read_idx);
}

uint32_t byte_ringbuf_drops(const byte_ringbuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }
    return rb->drop_count;
}
