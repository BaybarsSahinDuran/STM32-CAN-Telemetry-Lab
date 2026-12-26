#include "gateway_monitor.h"

#include <stddef.h>

#define TIMEOUT_FAULTS ((uint32_t)GATEWAY_FAULT_TIMEOUT | \
                        (uint32_t)GATEWAY_FAULT_STATUS_TIMEOUT)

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

/* A CRC-bad frame may have used up a counter value, so each one widens the window. */
static void check_counter(gateway_monitor_t *monitor,
                          gateway_stream_t *stream,
                          uint8_t received)
{
    uint8_t ahead = (uint8_t)(received - stream->expected_counter);

    if (stream->counter_synced && ahead > stream->unverified_frames) {
        stream->last_expected_counter = stream->expected_counter;
        stream->last_received_counter = received;
        stream->frame_faults |= GATEWAY_FAULT_COUNTER;
        monitor->counter_error_count = sat_inc_u8(monitor->counter_error_count);
    }

    stream->expected_counter = (uint8_t)(received + 1U);
    stream->unverified_frames = 0U;
    stream->counter_synced = true;
}

/* received_counter and range_field are only read when the CRC passed. */
static void track_frame(gateway_monitor_t *monitor,
                        gateway_stream_t *stream,
                        telemetry_decode_result_t result,
                        uint8_t received_counter,
                        gateway_range_field_t range_field,
                        uint32_t timeout_flag,
                        uint32_t now_ms)
{
    stream->frame_faults = GATEWAY_FAULT_NONE;
    stream->last_range_field = GATEWAY_RANGE_FIELD_NONE;

    if (result == TELEMETRY_ERROR_CRC) {
        stream->frame_faults = GATEWAY_FAULT_CRC;
        stream->unverified_frames = sat_inc_u8(stream->unverified_frames);
        monitor->crc_error_count = sat_inc_u8(monitor->crc_error_count);
    } else {
        if (result == TELEMETRY_ERROR_RANGE) {
            stream->frame_faults = GATEWAY_FAULT_RANGE;
            stream->last_range_field = range_field;
            monitor->range_error_count = sat_inc_u8(monitor->range_error_count);
        }
        check_counter(monitor, stream, received_counter);
        stream->last_rx_ms = now_ms;
        stream->seen = true;
        monitor->fault_flags &= ~timeout_flag;
    }

    monitor->fault_flags = (monitor->fault_flags & TIMEOUT_FAULTS) |
                           monitor->powertrain.frame_faults |
                           monitor->status.frame_faults;
    monitor->latched_faults |= stream->frame_faults;
}

static void check_timeout(gateway_monitor_t *monitor,
                          const gateway_stream_t *stream,
                          uint32_t limit_ms,
                          uint32_t timeout_flag,
                          uint32_t now_ms)
{
    if ((monitor->fault_flags & timeout_flag) == 0U &&
        gateway_monitor_elapsed_ms(now_ms, stream->last_rx_ms) > limit_ms) {
        monitor->fault_flags |= timeout_flag;
        monitor->latched_faults |= timeout_flag;
    }
}

uint32_t gateway_monitor_elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    if ((uint32_t)(since_ms - now_ms) <= GATEWAY_TIMESTAMP_SKEW_MS) {
        return 0U;
    }
    return now_ms - since_ms;
}

void gateway_monitor_init(gateway_monitor_t *monitor, uint32_t start_ms)
{
    *monitor = (gateway_monitor_t){0};
    monitor->powertrain.last_rx_ms = start_ms;
    monitor->status.last_rx_ms = start_ms;
}

void gateway_monitor_receive(gateway_monitor_t *monitor,
                             const uint8_t frame[TELEMETRY_CAN_DLC],
                             uint32_t now_ms)
{
    telemetry_powertrain_t decoded = {0};
    telemetry_decode_result_t result = telemetry_decode_powertrain(frame, &decoded);

    track_frame(monitor, &monitor->powertrain, result, decoded.rolling_counter,
                detect_powertrain_range_field(&decoded),
                GATEWAY_FAULT_TIMEOUT, now_ms);

    if (result == TELEMETRY_OK) {
        monitor->latest = decoded;
        monitor->has_received_frame = true;
        monitor->rx_frame_count = (uint16_t)(monitor->rx_frame_count + 1U);
    }
}

void gateway_monitor_receive_ecu_status(gateway_monitor_t *monitor,
                                        const uint8_t frame[TELEMETRY_CAN_DLC],
                                        uint32_t now_ms)
{
    telemetry_ecu_status_t decoded = {0};
    telemetry_decode_result_t result = telemetry_decode_ecu_status(frame, &decoded);

    track_frame(monitor, &monitor->status, result, decoded.rolling_counter,
                detect_ecu_status_range_field(frame, &decoded),
                GATEWAY_FAULT_STATUS_TIMEOUT, now_ms);

    if (result == TELEMETRY_OK) {
        monitor->latest_status = decoded;
        monitor->has_received_status = true;
        monitor->rx_frame_count = (uint16_t)(monitor->rx_frame_count + 1U);
    }
}

void gateway_monitor_tick(gateway_monitor_t *monitor, uint32_t now_ms)
{
    check_timeout(monitor, &monitor->powertrain, GATEWAY_TIMEOUT_MS,
                  GATEWAY_FAULT_TIMEOUT, now_ms);
    check_timeout(monitor, &monitor->status, GATEWAY_ECU_STATUS_TIMEOUT_MS,
                  GATEWAY_FAULT_STATUS_TIMEOUT, now_ms);
}

void gateway_monitor_build_diagnostics(const gateway_monitor_t *monitor,
                                       uint8_t rolling_counter,
                                       uint8_t frame[TELEMETRY_CAN_DLC])
{
    /*
     * Frame faults (CRC, RANGE, COUNTER) are events and come from the latch only:
     * their live bits stay set until the next frame, which may never arrive.
     */
    uint32_t active_timeouts = monitor->fault_flags &
                               (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT);
    telemetry_gateway_diagnostics_t diag = {
        .active_fault_flags = (uint8_t)(
            (active_timeouts | monitor->latched_faults) &
            GATEWAY_DIAG_FAULT_FLAGS_MASK),
        .crc_error_count = monitor->crc_error_count,
        .range_error_count = monitor->range_error_count,
        .counter_error_count = monitor->counter_error_count,
        .rx_frame_count = monitor->rx_frame_count,
        .rolling_counter = rolling_counter
    };

    telemetry_encode_gateway_diagnostics(&diag, frame);
}

void gateway_monitor_ack_diagnostics(gateway_monitor_t *monitor)
{
    if (monitor == NULL) {
        return;
    }
    monitor->latched_faults = GATEWAY_FAULT_NONE;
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
    monitor->latched_faults = GATEWAY_FAULT_NONE;
}
