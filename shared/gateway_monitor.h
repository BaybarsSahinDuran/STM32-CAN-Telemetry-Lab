#ifndef GATEWAY_MONITOR_H
#define GATEWAY_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry_protocol.h"

#define GATEWAY_TIMEOUT_MS 250U

typedef enum {
    GATEWAY_FAULT_NONE    = 0U,
    GATEWAY_FAULT_TIMEOUT = 1U << 0U,
    GATEWAY_FAULT_CRC     = 1U << 1U,
    GATEWAY_FAULT_RANGE   = 1U << 2U,
    GATEWAY_FAULT_COUNTER = 1U << 3U
} gateway_fault_t;

typedef struct {
    uint32_t last_rx_ms;
    uint8_t expected_counter;
    bool has_received_frame;
    uint32_t fault_flags;
    telemetry_powertrain_t latest;
} gateway_monitor_t;

void gateway_monitor_init(gateway_monitor_t *monitor);
void gateway_monitor_receive(gateway_monitor_t *monitor,
                             const uint8_t frame[TELEMETRY_CAN_DLC],
                             uint32_t now_ms);
void gateway_monitor_tick(gateway_monitor_t *monitor, uint32_t now_ms);

#endif
