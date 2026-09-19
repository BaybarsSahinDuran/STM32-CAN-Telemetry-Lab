#include "gateway_monitor.h"

void gateway_monitor_init(gateway_monitor_t *monitor)
{
    monitor->last_rx_ms = 0U;
    monitor->expected_counter = 0U;
    monitor->has_received_frame = false;
    monitor->fault_flags = GATEWAY_FAULT_NONE;
}

void gateway_monitor_receive(gateway_monitor_t *monitor,
                             const uint8_t frame[TELEMETRY_CAN_DLC],
                             uint32_t now_ms)
{
    telemetry_powertrain_t decoded;
    telemetry_decode_result_t result = telemetry_decode_powertrain(frame, &decoded);

    if (result == TELEMETRY_ERROR_CRC) {
        monitor->fault_flags |= GATEWAY_FAULT_CRC;
        return;
    }
    if (result == TELEMETRY_ERROR_RANGE) {
        monitor->fault_flags |= GATEWAY_FAULT_RANGE;
        return;
    }

    if (monitor->has_received_frame && decoded.rolling_counter != monitor->expected_counter) {
        monitor->fault_flags |= GATEWAY_FAULT_COUNTER;
    }

    monitor->latest = decoded;
    monitor->expected_counter = (uint8_t)(decoded.rolling_counter + 1U);
    monitor->last_rx_ms = now_ms;
    monitor->has_received_frame = true;
    monitor->fault_flags &= ~GATEWAY_FAULT_TIMEOUT;
}

void gateway_monitor_tick(gateway_monitor_t *monitor, uint32_t now_ms)
{
    if (monitor->has_received_frame &&
        (uint32_t)(now_ms - monitor->last_rx_ms) > GATEWAY_TIMEOUT_MS) {
        monitor->fault_flags |= GATEWAY_FAULT_TIMEOUT;
    }
}
