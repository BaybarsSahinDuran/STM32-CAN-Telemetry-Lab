#ifndef BXCAN_DRIVER_H
#define BXCAN_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

#include "can_frame.h"
#include "can_ringbuf.h"

typedef enum {
    BXCAN_OK = 0,
    BXCAN_ERR_INVALID_ARG,
    BXCAN_ERR_UNSUPPORTED_CLOCK,
    BXCAN_ERR_INIT_TIMEOUT,
    BXCAN_ERR_START_TIMEOUT,
    BXCAN_ERR_TX_FULL
} bxcan_status_t;

typedef uint32_t (*bxcan_tick_fn)(void);

/*
 * BXCAN_ERR_START_TIMEOUT from init/set_mode means the peripheral is fully
 * configured in the requested mode with interrupts enabled, but the bus has not
 * been idle yet. The hardware joins on its own once RX goes recessive, so callers
 * must adopt the new mode and report the condition (health.synchronized == false).
 * Any other error means the requested mode was not applied.
 */

/*
 * Initializes CAN1 with 500 kbit/s bit timing for apb1_clock_hz (42, 36, 32, 16
 * or 8 MHz; HSI-derived clocks are too inaccurate for anything but loopback),
 * enables ABOM (automatic Bus-Off recovery), AWUM, and TXFP (strict FIFO order),
 * and configures RX FIFO0 + Status-Change/Error interrupts.
 */
bxcan_status_t bxcan_init_500k(uint32_t apb1_clock_hz,
                               can_operating_mode_t mode,
                               bxcan_tick_fn tick_ms_fn);

/*
 * Switches operating mode via a master reset, so it works on a stuck bus too.
 * Pending TX mailboxes and queued RX frames of the old mode are discarded;
 * acceptance filters and drop counters are kept.
 */
bxcan_status_t bxcan_set_mode(uint32_t apb1_clock_hz,
                              can_operating_mode_t mode,
                              bxcan_tick_fn tick_ms_fn);

/*
 * Configures a 32-bit standard-ID mask filter bank routed to RX FIFO0.
 * Rejects 29-bit extended frames and RTR remote frames in hardware.
 */
bxcan_status_t bxcan_configure_filter_std_mask(uint8_t filter_bank,
                                               uint16_t std_id,
                                               uint16_t std_mask);

/* Queues a standard 11-bit data frame into the next free hardware TX mailbox. */
bxcan_status_t bxcan_transmit_std(uint16_t std_id,
                                  const uint8_t *data,
                                  uint8_t dlc);

/* Non-blocking pop from the ISR-fed software RX ring buffer. */
bool bxcan_receive(can_frame_t *out_frame);

/* Snapshots live CAN_ESR error counters (TEC, REC, BOFF, EPVF, EWGF, LEC) and drops. */
void bxcan_get_health(can_bus_health_t *out_health);

/* Resets software diagnostic drop/overrun counters. */
void bxcan_clear_counters(void);

/* Hardware ISR entry points invoked by platform vector handlers */
void bxcan_isr_rx0(uint32_t now_ms);
void bxcan_isr_sce(void);

#endif
