#ifndef GATEWAY_MONITOR_H
#define GATEWAY_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry_protocol.h"

#define GATEWAY_TIMEOUT_MS            250U
#define GATEWAY_ECU_STATUS_TIMEOUT_MS 500U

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

typedef struct {
    uint32_t last_rx_ms;
    uint8_t expected_counter;
    bool has_received_frame;
    telemetry_powertrain_t latest;

    uint32_t last_status_rx_ms;
    uint8_t expected_status_counter;
    bool has_received_status;
    telemetry_ecu_status_t latest_status;

    uint8_t last_expected_counter;
    uint8_t last_received_counter;
    uint32_t fault_flags;
    gateway_range_field_t last_range_field;

    uint8_t crc_error_count;
    uint8_t range_error_count;
    uint8_t counter_error_count;
    uint16_t rx_frame_count;
} gateway_monitor_t;

void gateway_monitor_init(gateway_monitor_t *monitor);
void gateway_monitor_receive(gateway_monitor_t *monitor,
                             const uint8_t frame[TELEMETRY_CAN_DLC],
                             uint32_t now_ms);
void gateway_monitor_receive_ecu_status(gateway_monitor_t *monitor,
                                        const uint8_t frame[TELEMETRY_CAN_DLC],
                                        uint32_t now_ms);
void gateway_monitor_tick(gateway_monitor_t *monitor, uint32_t now_ms);
void gateway_monitor_build_diagnostics(const gateway_monitor_t *monitor,
                                       uint8_t rolling_counter,
                                       uint8_t frame[TELEMETRY_CAN_DLC]);
void gateway_monitor_reset_diagnostics(gateway_monitor_t *monitor);

#endif
