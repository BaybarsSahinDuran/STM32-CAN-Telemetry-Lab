#include "gateway_logger.h"

#include <stdio.h>

static gateway_monitor_t monitor;
static gateway_logger_write_fn custom_writer;
static uint32_t last_timeout_report_ms;
static bool timeout_reported;
static uint32_t last_status_timeout_report_ms;
static bool status_timeout_reported;
static uint8_t diag_rolling_counter;

static const char *range_field_message(gateway_range_field_t field)
{
    switch (field) {
    case GATEWAY_RANGE_FIELD_RPM:
        return "engine speed out of range";
    case GATEWAY_RANGE_FIELD_SPEED:
        return "vehicle speed out of range";
    case GATEWAY_RANGE_FIELD_COOLANT:
        return "coolant temperature out of range";
    case GATEWAY_RANGE_FIELD_THROTTLE:
        return "throttle position out of range";
    case GATEWAY_RANGE_FIELD_ECU_STATE:
        return "ecu state out of range";
    case GATEWAY_RANGE_FIELD_ECU_FLAGS:
        return "ecu status flags out of range";
    case GATEWAY_RANGE_FIELD_BATTERY:
        return "battery voltage out of range";
    case GATEWAY_RANGE_FIELD_NONE:
    default:
        return "value out of range";
    }
}

static const char *ecu_state_name(ecu_state_t state)
{
    switch (state) {
    case ECU_STATE_INIT:
        return "INIT";
    case ECU_STATE_RUNNING:
        return "RUNNING";
    case ECU_STATE_DERATED:
        return "DERATED";
    case ECU_STATE_FAULT:
        return "FAULT";
    default:
        return "UNKNOWN";
    }
}

static size_t finalize_formatted(int written, char *buffer, size_t buffer_size)
{
    if (written < 0) {
        buffer[0] = '\0';
        return 0U;
    }
    return ((size_t)written >= buffer_size) ? (buffer_size - 1U) : (size_t)written;
}

size_t gateway_logger_format_status(const gateway_monitor_t *monitor_state,
                                    uint32_t now_ms,
                                    char *buffer,
                                    size_t buffer_size)
{
    int written;

    if (monitor_state == NULL || buffer == NULL || buffer_size == 0U) {
        return 0U;
    }

    if ((monitor_state->fault_flags & GATEWAY_FAULT_CRC) != 0U) {
        written = snprintf(buffer, buffer_size,
                           "FAULT   crc: checksum mismatch\r\n");
    } else if ((monitor_state->fault_flags & GATEWAY_FAULT_RANGE) != 0U) {
        written = snprintf(buffer, buffer_size,
                           "FAULT   payload: %s\r\n",
                           range_field_message(monitor_state->last_range_field));
    } else if ((monitor_state->fault_flags & GATEWAY_FAULT_COUNTER) != 0U) {
        written = snprintf(buffer, buffer_size,
                           "FAULT   counter: expected=%u received=%u\r\n",
                           (unsigned)monitor_state->last_expected_counter,
                           (unsigned)monitor_state->last_received_counter);
    } else if ((monitor_state->fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U) {
        uint32_t elapsed_ms = now_ms - monitor_state->last_rx_ms;
        written = snprintf(buffer, buffer_size,
                           "FAULT   timeout: no telemetry received for %lu ms\r\n",
                           (unsigned long)elapsed_ms);
    } else if (monitor_state->has_received_frame) {
        written = snprintf(
            buffer, buffer_size,
            "OK      rpm=%u speed=%u.%u km/h coolant=%d C throttle=%u%% counter=%u\r\n",
            (unsigned)monitor_state->latest.rpm,
            (unsigned)(monitor_state->latest.speed_deci_kph / 10U),
            (unsigned)(monitor_state->latest.speed_deci_kph % 10U),
            (int)monitor_state->latest.coolant_c,
            (unsigned)monitor_state->latest.throttle_percent,
            (unsigned)monitor_state->latest.rolling_counter);
    } else {
        buffer[0] = '\0';
        return 0U;
    }

    return finalize_formatted(written, buffer, buffer_size);
}

size_t gateway_logger_format_ecu_status(const gateway_monitor_t *monitor_state,
                                        char *buffer,
                                        size_t buffer_size)
{
    int written;

    if (monitor_state == NULL || buffer == NULL || buffer_size == 0U) {
        return 0U;
    }

    if ((monitor_state->fault_flags & (GATEWAY_FAULT_CRC |
                                       GATEWAY_FAULT_RANGE |
                                       GATEWAY_FAULT_COUNTER)) != 0U) {
        return gateway_logger_format_status(monitor_state, 0U, buffer, buffer_size);
    }

    if (!monitor_state->has_received_status) {
        buffer[0] = '\0';
        return 0U;
    }

    written = snprintf(
        buffer, buffer_size,
        "STATUS  state=%s battery=%u.%02u V flags=0x%02X uptime=%us counter=%u\r\n",
        ecu_state_name(monitor_state->latest_status.state),
        (unsigned)(monitor_state->latest_status.battery_mv / 1000U),
        (unsigned)((monitor_state->latest_status.battery_mv % 1000U) / 10U),
        (unsigned)monitor_state->latest_status.status_flags,
        (unsigned)monitor_state->latest_status.uptime_sec,
        (unsigned)monitor_state->latest_status.rolling_counter);

    return finalize_formatted(written, buffer, buffer_size);
}

static void emit_line(const char *line)
{
    if (custom_writer != NULL) {
        custom_writer(line);
    } else {
        printf("%s", line);
    }
}

static void report_powertrain_status(uint32_t now_ms)
{
    char line[128];

    if (gateway_logger_format_status(&monitor, now_ms, line, sizeof(line)) > 0U) {
        emit_line(line);
    }
}

static void report_ecu_status(void)
{
    char line[128];

    if (gateway_logger_format_ecu_status(&monitor, line, sizeof(line)) > 0U) {
        emit_line(line);
    }
}

void gateway_logger_set_writer(gateway_logger_write_fn writer)
{
    custom_writer = writer;
}

void gateway_logger_receive(const uint8_t frame[8], uint32_t now_ms)
{
    gateway_monitor_receive(&monitor, frame, now_ms);
    if ((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) == 0U) {
        timeout_reported = false;
    }
    report_powertrain_status(now_ms);
}

void gateway_logger_receive_ecu_status(const uint8_t frame[8], uint32_t now_ms)
{
    gateway_monitor_receive_ecu_status(&monitor, frame, now_ms);
    if ((monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) == 0U) {
        status_timeout_reported = false;
    }
    report_ecu_status();
}

bool gateway_logger_receive_can(uint32_t std_id,
                                const uint8_t frame[8],
                                uint32_t now_ms)
{
    if (std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
        gateway_logger_receive(frame, now_ms);
        return true;
    }
    if (std_id == TELEMETRY_CAN_ID_ECU_STATUS) {
        gateway_logger_receive_ecu_status(frame, now_ms);
        return true;
    }
    return false;
}

void gateway_logger_tick(uint32_t now_ms)
{
    gateway_monitor_tick(&monitor, now_ms);

    if ((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U) {
        if (!timeout_reported ||
            (uint32_t)(now_ms - last_timeout_report_ms) >= GATEWAY_TIMEOUT_MS) {
            /* Clear already-reported per-frame flags while preserving timeout bits */
            monitor.fault_flags &= ~(GATEWAY_FAULT_CRC |
                                     GATEWAY_FAULT_RANGE |
                                     GATEWAY_FAULT_COUNTER);
            last_timeout_report_ms = now_ms;
            timeout_reported = true;
            report_powertrain_status(now_ms);
        }
    }

    if ((monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) != 0U) {
        if (!status_timeout_reported ||
            (uint32_t)(now_ms - last_status_timeout_report_ms) >=
                GATEWAY_ECU_STATUS_TIMEOUT_MS) {
            char line[128];
            uint32_t elapsed_ms = now_ms - monitor.last_status_rx_ms;
            int written = snprintf(
                line, sizeof(line),
                "FAULT   timeout: no ecu status received for %lu ms\r\n",
                (unsigned long)elapsed_ms);

            monitor.fault_flags &= ~(GATEWAY_FAULT_CRC |
                                     GATEWAY_FAULT_RANGE |
                                     GATEWAY_FAULT_COUNTER);
            last_status_timeout_report_ms = now_ms;
            status_timeout_reported = true;
            if (finalize_formatted(written, line, sizeof(line)) > 0U) {
                emit_line(line);
            }
        }
    }
}

void gateway_logger_build_diagnostics(uint8_t frame[8])
{
    gateway_monitor_build_diagnostics(&monitor, diag_rolling_counter++, frame);
}

void gateway_logger_init(void)
{
    gateway_monitor_init(&monitor);
    custom_writer = NULL;
    last_timeout_report_ms = 0U;
    timeout_reported = false;
    last_status_timeout_report_ms = 0U;
    status_timeout_reported = false;
    diag_rolling_counter = 0U;
}
