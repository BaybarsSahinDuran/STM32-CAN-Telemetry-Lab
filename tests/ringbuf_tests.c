#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "byte_ringbuf.h"
#include "can_ringbuf.h"

static void test_can_ringbuf_fifo_and_overflow(void)
{
    can_ringbuf_t rb;
    can_frame_t tx;
    can_frame_t rx;
    uint32_t i;

    can_ringbuf_init(&rb);
    assert(can_ringbuf_count(&rb) == 0U);
    assert(!can_ringbuf_pop(&rb, &rx));

    /* Fill all 32 slots */
    for (i = 0U; i < CAN_RINGBUF_CAPACITY; ++i) {
        memset(&tx, 0, sizeof(tx));
        tx.std_id = (uint16_t)(0x100U + i);
        tx.dlc = 8U;
        tx.timestamp_ms = i * 20U;
        tx.data[0] = (uint8_t)i;
        assert(can_ringbuf_push(&rb, &tx));
    }
    assert(can_ringbuf_count(&rb) == CAN_RINGBUF_CAPACITY);
    assert(can_ringbuf_drops(&rb) == 0U);

    /* 33rd push must drop without corrupting FIFO */
    tx.std_id = 0x7FFU;
    assert(!can_ringbuf_push(&rb, &tx));
    assert(can_ringbuf_drops(&rb) == 1U);

    /* Pop 16 frames, push 16 more to exercise wrap-around across ring boundary */
    for (i = 0U; i < 16U; ++i) {
        assert(can_ringbuf_pop(&rb, &rx));
        assert(rx.std_id == (uint16_t)(0x100U + i));
        assert(rx.data[0] == (uint8_t)i);
    }
    for (i = 32U; i < 48U; ++i) {
        tx.std_id = (uint16_t)(0x100U + i);
        tx.data[0] = (uint8_t)i;
        assert(can_ringbuf_push(&rb, &tx));
    }
    assert(can_ringbuf_count(&rb) == CAN_RINGBUF_CAPACITY);

    for (i = 16U; i < 48U; ++i) {
        assert(can_ringbuf_pop(&rb, &rx));
        assert(rx.std_id == (uint16_t)(0x100U + i));
        assert(rx.data[0] == (uint8_t)i);
    }
    assert(can_ringbuf_count(&rb) == 0U);
}

static void test_can_ringbuf_flush_keeps_drops(void)
{
    can_ringbuf_t rb;
    can_frame_t frame;
    uint32_t i;

    memset(&frame, 0, sizeof(frame));
    can_ringbuf_init(&rb);
    for (i = 0U; i < CAN_RINGBUF_CAPACITY + 3U; ++i) {
        (void)can_ringbuf_push(&rb, &frame);
    }

    can_ringbuf_flush(&rb);
    assert(can_ringbuf_count(&rb) == 0U);
    assert(can_ringbuf_drops(&rb) == 3U);
    assert(!can_ringbuf_pop(&rb, &frame));

    /* The ring stays usable from its non-zero indices */
    frame.std_id = 0x123U;
    assert(can_ringbuf_push(&rb, &frame));
    frame.std_id = 0U;
    assert(can_ringbuf_pop(&rb, &frame));
    assert(frame.std_id == 0x123U);

    can_ringbuf_flush(NULL);
}

static void test_byte_ringbuf_dma_contiguous_slices(void)
{
    uint8_t storage[16];
    byte_ringbuf_t rb;
    const uint8_t *dma_ptr = NULL;
    uint32_t chunk;
    uint8_t b;

    /* Reject non-power-of-two capacity */
    assert(!byte_ringbuf_init(&rb, storage, 15U));
    assert(byte_ringbuf_init(&rb, storage, sizeof(storage)));
    assert(byte_ringbuf_free_space(&rb) == 16U);

    /* Advance indices to offset 12 so next write wraps across end of buffer */
    assert(byte_ringbuf_write(&rb, (const uint8_t *)"0123456789AB", 12U) == 12U);
    byte_ringbuf_consume(&rb, 12U);
    assert(byte_ringbuf_count(&rb) == 0U);

    /* Write 10 bytes starting at offset 12 -> 4 bytes at [12..15], 6 bytes at [0..5] */
    assert(byte_ringbuf_write(&rb, (const uint8_t *)"ABCDEFGHIJ", 10U) == 10U);
    assert(byte_ringbuf_count(&rb) == 10U);

    /* First DMA slice must be the 4 bytes up to physical buffer end */
    chunk = byte_ringbuf_peek_contiguous(&rb, &dma_ptr);
    assert(chunk == 4U);
    assert(memcmp(dma_ptr, "ABCD", 4U) == 0);
    byte_ringbuf_consume(&rb, chunk);

    /* Second DMA slice must be the remaining 6 wrapped bytes at offset 0 */
    chunk = byte_ringbuf_peek_contiguous(&rb, &dma_ptr);
    assert(chunk == 6U);
    assert(memcmp(dma_ptr, "EFGHIJ", 6U) == 0);
    byte_ringbuf_consume(&rb, chunk);

    assert(byte_ringbuf_peek_contiguous(&rb, &dma_ptr) == 0U);
    assert(dma_ptr == NULL);

    /* Overflow accounting on partial write */
    assert(byte_ringbuf_write(&rb, (const uint8_t *)"0123456789ABCDEFXYZ", 19U) == 16U);
    assert(byte_ringbuf_drops(&rb) == 3U);
    assert(!byte_ringbuf_push(&rb, (uint8_t)'!'));
    assert(byte_ringbuf_drops(&rb) == 4U);

    assert(byte_ringbuf_pop(&rb, &b) && b == (uint8_t)'0');
}

static void test_byte_ringbuf_write_all_or_nothing(void)
{
    static uint8_t storage[16];
    const uint8_t *data;
    byte_ringbuf_t rb;

    byte_ringbuf_init(&rb, storage, 16U);
    assert(byte_ringbuf_write_all(&rb, (const uint8_t *)"0123456789", 10U));

    assert(!byte_ringbuf_write_all(&rb, (const uint8_t *)"ABCDEFG", 7U));
    assert(byte_ringbuf_count(&rb) == 10U);
    assert(byte_ringbuf_drops(&rb) == 7U);

    assert(byte_ringbuf_write_all(&rb, (const uint8_t *)"ABCDEF", 6U));
    assert(byte_ringbuf_count(&rb) == 16U);
    assert(byte_ringbuf_peek_contiguous(&rb, &data) == 16U);
    assert(memcmp(data, "0123456789ABCDEF", 16U) == 0);

    assert(!byte_ringbuf_write_all(&rb, NULL, 1U));
    assert(!byte_ringbuf_write_all(NULL, (const uint8_t *)"A", 1U));
}

int main(void)
{
    test_can_ringbuf_fifo_and_overflow();
    test_can_ringbuf_flush_keeps_drops();
    test_byte_ringbuf_dma_contiguous_slices();
    test_byte_ringbuf_write_all_or_nothing();

    puts("ringbuf tests passed");
    return 0;
}
