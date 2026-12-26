#ifndef GATEWAY_MONITOR_H
#define GATEWAY_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry_protocol.h"

#define GATEWAY_TIMEOUT_MS            250U
#define GATEWAY_ECU_STATUS_TIMEOUT_MS 500U

/*
 * CAN frames are timestamped in the RX ISR, so a frame may carry a tick that is
 * slightly newer than the now_ms sampled by the main loop. Ages that look like
 * "up to this many ms in the future" are treated as zero elapsed time.
 */
#define GATEWAY_TIMESTAMP_SKEW_MS     1000U

typedef enum {
    GATEWAY_FAULT_NONE           = 0U,
    GATEWAY_FAULT_TIMEOUT        = 1U << 0U,
    GATEWAY_FAULT_CRC            = 1U << 1U,
    GATEWAY_FAULT_RANGE          = 1U << 2U,
    GATEWAY_FAULT_COUNTER        = 1U << 3U,
    GATEWAY_FAULT_STATUS_TIMEOUT = 1U << 4U
} gateway_fault_t;

typedef enum {
    GATEWAY_RANGE_FIELD_NONE = 0,
    GATEWAY_RANGE_FIELD_RPM,
    GATEWAY_RANGE_FIELD_SPEED,
    GATEWAY_RANGE_FIELD_COOLANT,
    GATEWAY_RANGE_FIELD_THROTTLE,
    GATEWAY_RANGE_FIELD_ECU_STATE,
    GATEWAY_RANGE_FIELD_ECU_FLAGS,
    GATEWAY_RANGE_FIELD_BATTERY
} gateway_range_field_t;

/* Per-message reception state (one instance for 0x100, one for 0x101) */
typedef struct {
    uint32_t last_rx_ms;           /* Last CRC-valid frame, or monitor start time */
    uint32_t frame_faults;         /* CRC/RANGE/COUNTER result of the newest frame */
    uint8_t expected_counter;
    uint8_t unverified_frames;     /* CRC-bad frames since the last CRC-valid one */
    bool counter_synced;           /* expected_counter is meaningful */
    bool seen;                     /* At least one CRC-valid frame has arrived */
    uint8_t last_expected_counter; /* Values behind the newest COUNTER fault */
    uint8_t last_received_counter;
    gateway_range_field_t last_range_field;
} gateway_stream_t;

typedef struct {
    gateway_stream_t powertrain;
    gateway_stream_t status;

    telemetry_powertrain_t latest;       /* Valid once has_received_frame is set */
    bool has_received_frame;
    telemetry_ecu_status_t latest_status; /* Valid once has_received_status is set */
    bool has_received_status;

    uint32_t fault_flags;    /* Live faults: both streams' frame faults + timeouts */
    uint32_t latched_faults; /* Every fault raised since the last acknowledged 0x200 */

    uint8_t crc_error_count;
    uint8_t range_error_count;
    uint8_t counter_error_count;
    uint16_t rx_frame_count;
} gateway_monitor_t;

/* Timeouts are measured from start_ms, so an ECU that never appears is reported. */
void gateway_monitor_init(gateway_monitor_t *monitor, uint32_t start_ms);
void gateway_monitor_receive(gateway_monitor_t *monitor,
                             const uint8_t frame[TELEMETRY_CAN_DLC],
                             uint32_t now_ms);
void gateway_monitor_receive_ecu_status(gateway_monitor_t *monitor,
                                        const uint8_t frame[TELEMETRY_CAN_DLC],
                                        uint32_t now_ms);
void gateway_monitor_tick(gateway_monitor_t *monitor, uint32_t now_ms);

/* Elapsed time that tolerates timestamps up to GATEWAY_TIMESTAMP_SKEW_MS ahead. */
uint32_t gateway_monitor_elapsed_ms(uint32_t now_ms, uint32_t since_ms);

/* Encodes 0x200 with live | latched faults. Does not clear the latch. */
void gateway_monitor_build_diagnostics(const gateway_monitor_t *monitor,
                                       uint8_t rolling_counter,
                                       uint8_t frame[TELEMETRY_CAN_DLC]);

/* Call after the 0x200 frame was accepted for transmission; clears the latch. */
void gateway_monitor_ack_diagnostics(gateway_monitor_t *monitor);
void gateway_monitor_reset_diagnostics(gateway_monitor_t *monitor);

#endif
