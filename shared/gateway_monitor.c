#include "gateway_monitor.h"

#include <stddef.h>

static uint8_t sat_inc_u8(uint8_t value)
{
    return (value < 255U) ? (uint8_t)(value + 1U) : 255U;
}

static gateway_range_field_t detect_powertrain_range_field(
    const telemetry_powertrain_t *decoded)
{
    if (decoded->rpm > TELEMETRY_RPM_MAX) {
        return GATEWAY_RANGE_FIELD_RPM;
    }
    if (decoded->speed_deci_kph > TELEMETRY_SPEED_DECI_KPH_MAX) {
        return GATEWAY_RANGE_FIELD_SPEED;
    }
    if (decoded->coolant_c < TELEMETRY_COOLANT_MIN_C ||
        decoded->coolant_c > TELEMETRY_COOLANT_MAX_C) {
        return GATEWAY_RANGE_FIELD_COOLANT;
    }
    if (decoded->throttle_percent > TELEMETRY_THROTTLE_MAX) {
        return GATEWAY_RANGE_FIELD_THROTTLE;
    }
    return GATEWAY_RANGE_FIELD_NONE;
}

static gateway_range_field_t detect_ecu_status_range_field(
    const uint8_t frame[TELEMETRY_CAN_DLC],
    const telemetry_ecu_status_t *decoded)
{
    if (frame[0] > (uint8_t)ECU_STATE_FAULT) {
        return GATEWAY_RANGE_FIELD_ECU_STATE;
    }
    if ((decoded->status_flags & (uint8_t)(~ECU_STATUS_FLAGS_VALID_MASK)) != 0U) {
        return GATEWAY_RANGE_FIELD_ECU_FLAGS;
    }
    if (decoded->battery_mv < TELEMETRY_BATTERY_MV_MIN ||
        decoded->battery_mv > TELEMETRY_BATTERY_MV_MAX) {
        return GATEWAY_RANGE_FIELD_BATTERY;
    }
    return GATEWAY_RANGE_FIELD_NONE;
}

static void clear_per_frame_faults(gateway_monitor_t *monitor)
{
    monitor->fault_flags &= ~(GATEWAY_FAULT_CRC |
                              GATEWAY_FAULT_RANGE |
                              GATEWAY_FAULT_COUNTER);
    monitor->last_range_field = GATEWAY_RANGE_FIELD_NONE;
}

void gateway_monitor_init(gateway_monitor_t *monitor)
{
    monitor->last_rx_ms = 0U;
    monitor->expected_counter = 0U;
    monitor->has_received_frame = false;

    monitor->last_status_rx_ms = 0U;
    monitor->expected_status_counter = 0U;
    monitor->has_received_status = false;

    monitor->last_expected_counter = 0U;
    monitor->last_received_counter = 0U;
    monitor->fault_flags = GATEWAY_FAULT_NONE;
    monitor->last_range_field = GATEWAY_RANGE_FIELD_NONE;

    monitor->crc_error_count = 0U;
    monitor->range_error_count = 0U;
    monitor->counter_error_count = 0U;
    monitor->rx_frame_count = 0U;
}

void gateway_monitor_receive(gateway_monitor_t *monitor,
                             const uint8_t frame[TELEMETRY_CAN_DLC],
                             uint32_t now_ms)
{
    telemetry_powertrain_t decoded;
    telemetry_decode_result_t result = telemetry_decode_powertrain(frame, &decoded);

    clear_per_frame_faults(monitor);

    if (result == TELEMETRY_ERROR_CRC) {
        monitor->fault_flags |= GATEWAY_FAULT_CRC;
        monitor->crc_error_count = sat_inc_u8(monitor->crc_error_count);
        return;
    }
    if (result == TELEMETRY_ERROR_RANGE) {
        monitor->fault_flags |= GATEWAY_FAULT_RANGE;
        monitor->last_range_field = detect_powertrain_range_field(&decoded);
        monitor->range_error_count = sat_inc_u8(monitor->range_error_count);
        return;
    }

    if (monitor->has_received_frame && decoded.rolling_counter != monitor->expected_counter) {
        monitor->last_expected_counter = monitor->expected_counter;
        monitor->last_received_counter = decoded.rolling_counter;
        monitor->fault_flags |= GATEWAY_FAULT_COUNTER;
        monitor->counter_error_count = sat_inc_u8(monitor->counter_error_count);
    }

    monitor->latest = decoded;
    monitor->expected_counter = (uint8_t)(decoded.rolling_counter + 1U);
    monitor->last_rx_ms = now_ms;
    monitor->has_received_frame = true;
    monitor->rx_frame_count = (uint16_t)(monitor->rx_frame_count + 1U);
    monitor->fault_flags &= ~GATEWAY_FAULT_TIMEOUT;
}

void gateway_monitor_receive_ecu_status(gateway_monitor_t *monitor,
                                        const uint8_t frame[TELEMETRY_CAN_DLC],
                                        uint32_t now_ms)
{
    telemetry_ecu_status_t decoded;
    telemetry_decode_result_t result = telemetry_decode_ecu_status(frame, &decoded);

    clear_per_frame_faults(monitor);

    if (result == TELEMETRY_ERROR_CRC) {
        monitor->fault_flags |= GATEWAY_FAULT_CRC;
        monitor->crc_error_count = sat_inc_u8(monitor->crc_error_count);
        return;
    }
    if (result == TELEMETRY_ERROR_RANGE) {
        monitor->fault_flags |= GATEWAY_FAULT_RANGE;
        monitor->last_range_field = detect_ecu_status_range_field(frame, &decoded);
        monitor->range_error_count = sat_inc_u8(monitor->range_error_count);
        return;
    }

    if (monitor->has_received_status &&
        decoded.rolling_counter != monitor->expected_status_counter) {
        monitor->last_expected_counter = monitor->expected_status_counter;
        monitor->last_received_counter = decoded.rolling_counter;
        monitor->fault_flags |= GATEWAY_FAULT_COUNTER;
        monitor->counter_error_count = sat_inc_u8(monitor->counter_error_count);
    }

    monitor->latest_status = decoded;
    monitor->expected_status_counter = (uint8_t)(decoded.rolling_counter + 1U);
    monitor->last_status_rx_ms = now_ms;
    monitor->has_received_status = true;
    monitor->rx_frame_count = (uint16_t)(monitor->rx_frame_count + 1U);
    monitor->fault_flags &= ~GATEWAY_FAULT_STATUS_TIMEOUT;
}

void gateway_monitor_tick(gateway_monitor_t *monitor, uint32_t now_ms)
{
    if (monitor->has_received_frame &&
        (uint32_t)(now_ms - monitor->last_rx_ms) > GATEWAY_TIMEOUT_MS) {
        monitor->fault_flags |= GATEWAY_FAULT_TIMEOUT;
    }

    if (monitor->has_received_status &&
        (uint32_t)(now_ms - monitor->last_status_rx_ms) > GATEWAY_ECU_STATUS_TIMEOUT_MS) {
        monitor->fault_flags |= GATEWAY_FAULT_STATUS_TIMEOUT;
    }
}

void gateway_monitor_build_diagnostics(const gateway_monitor_t *monitor,
                                       uint8_t rolling_counter,
                                       uint8_t frame[TELEMETRY_CAN_DLC])
{
    telemetry_gateway_diagnostics_t diag = {
        .active_fault_flags = (uint8_t)(monitor->fault_flags & GATEWAY_DIAG_FAULT_FLAGS_MASK),
        .crc_error_count = monitor->crc_error_count,
        .range_error_count = monitor->range_error_count,
        .counter_error_count = monitor->counter_error_count,
        .rx_frame_count = monitor->rx_frame_count,
        .rolling_counter = rolling_counter
    };

    telemetry_encode_gateway_diagnostics(&diag, frame);
}

void gateway_monitor_reset_diagnostics(gateway_monitor_t *monitor)
{
    if (monitor == NULL) {
        return;
    }
    monitor->crc_error_count = 0U;
    monitor->range_error_count = 0U;
    monitor->counter_error_count = 0U;
    monitor->rx_frame_count = 0U;
}
