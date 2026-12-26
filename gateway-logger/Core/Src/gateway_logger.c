#include "gateway_logger.h"

/*
 * Deterministic, bounds-checked ASCII formatter.
 * Avoids pulling newlib <stdio.h> _svfprintf_r / _malloc_r / _sbrk into bare-metal
 * Cortex-M firmware images and keeps stack usage tiny and predictable.
 */
typedef struct {
    char *buf;
    size_t cap;
    size_t len;
} fmt_buf_t;

static void fmt_init(fmt_buf_t *f, char *buffer, size_t capacity)
{
    f->buf = buffer;
    f->cap = capacity;
    f->len = 0U;
    if (buffer != NULL && capacity > 0U) {
        buffer[0] = '\0';
    }
}

static void fmt_char(fmt_buf_t *f, char c)
{
    if (f->buf == NULL || f->cap == 0U) {
        return;
    }
    if ((f->len + 1U) < f->cap) {
        f->buf[f->len++] = c;
        f->buf[f->len] = '\0';
    }
}

static void fmt_str(fmt_buf_t *f, const char *s)
{
    size_t i = 0U;

    if (s == NULL) {
        return;
    }
    while (s[i] != '\0') {
        fmt_char(f, s[i]);
        ++i;
    }
}

static void fmt_u32(fmt_buf_t *f, uint32_t value)
{
    char tmp[10];
    size_t n = 0U;

    if (value == 0U) {
        fmt_char(f, '0');
        return;
    }
    while (value > 0U) {
        tmp[n++] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (n > 0U) {
        --n;
        fmt_char(f, tmp[n]);
    }
}

static void fmt_i32(fmt_buf_t *f, int32_t value)
{
    if (value < 0) {
        uint32_t mag = (uint32_t)(-(value + 1)) + 1U;
        fmt_char(f, '-');
        fmt_u32(f, mag);
    } else {
        fmt_u32(f, (uint32_t)value);
    }
}

static void fmt_u32_pad2(fmt_buf_t *f, uint32_t value)
{
    if (value < 10U) {
        fmt_char(f, '0');
    }
    fmt_u32(f, value);
}

static void fmt_hex8(fmt_buf_t *f, uint8_t value)
{
    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    fmt_char(f, HEX_DIGITS[(value >> 4U) & 0x0FU]);
    fmt_char(f, HEX_DIGITS[value & 0x0FU]);
}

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

static const char *can_mode_name(can_operating_mode_t mode)
{
    switch (mode) {
    case CAN_OPERATING_NORMAL:
        return "NORMAL";
    case CAN_OPERATING_LOOPBACK:
        return "LOOPBACK";
    case CAN_OPERATING_SILENT_LOOPBACK:
        return "SILENT_LOOPBACK";
    default:
        return "UNKNOWN";
    }
}

static const char *can_lec_name(can_lec_t lec)
{
    switch (lec) {
    case CAN_LEC_NONE:
        return "NONE";
    case CAN_LEC_STUFF:
        return "STUFF";
    case CAN_LEC_FORM:
        return "FORM";
    case CAN_LEC_ACK:
        return "ACK";
    case CAN_LEC_BIT_RECESSIVE:
        return "BIT_REC";
    case CAN_LEC_BIT_DOMINANT:
        return "BIT_DOM";
    case CAN_LEC_CRC:
        return "CRC";
    case CAN_LEC_UNCHANGED:
    default:
        return "IDLE";
    }
}

static const char *can_err_state_name(const can_bus_health_t *health)
{
    if (health->bus_off) {
        return "BUS_OFF";
    }
    if (health->error_passive) {
        return "ERR_PASSIVE";
    }
    if (health->error_warning) {
        return "ERR_WARN";
    }
    return "ERR_ACTIVE";
}

static void fmt_frame_fault(fmt_buf_t *f, const gateway_stream_t *stream)
{
    if ((stream->frame_faults & GATEWAY_FAULT_CRC) != 0U) {
        fmt_str(f, "FAULT   crc: checksum mismatch\r\n");
    } else if ((stream->frame_faults & GATEWAY_FAULT_RANGE) != 0U) {
        fmt_str(f, "FAULT   payload: ");
        fmt_str(f, range_field_message(stream->last_range_field));
        fmt_str(f, "\r\n");
    } else if ((stream->frame_faults & GATEWAY_FAULT_COUNTER) != 0U) {
        fmt_str(f, "FAULT   counter: expected=");
        fmt_u32(f, stream->last_expected_counter);
        fmt_str(f, " received=");
        fmt_u32(f, stream->last_received_counter);
        fmt_str(f, "\r\n");
    }
}

static void fmt_timeout(fmt_buf_t *f,
                        const gateway_stream_t *stream,
                        const char *message_name,
                        uint32_t now_ms)
{
    uint32_t elapsed_ms = gateway_monitor_elapsed_ms(now_ms, stream->last_rx_ms);

    fmt_str(f, stream->seen ? "FAULT   timeout: no valid " : "FAULT   timeout: no ");
    fmt_str(f, message_name);
    fmt_str(f, stream->seen ? " for " : " since start (");
    fmt_u32(f, elapsed_ms);
    fmt_str(f, stream->seen ? " ms\r\n" : " ms)\r\n");
}

size_t gateway_logger_format_status(const gateway_monitor_t *monitor_state,
                                    uint32_t now_ms,
                                    char *buffer,
                                    size_t buffer_size)
{
    fmt_buf_t f;

    if (monitor_state == NULL || buffer == NULL || buffer_size == 0U) {
        return 0U;
    }
    fmt_init(&f, buffer, buffer_size);

    if (monitor_state->powertrain.frame_faults != GATEWAY_FAULT_NONE) {
        fmt_frame_fault(&f, &monitor_state->powertrain);
    } else if ((monitor_state->fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U) {
        fmt_timeout(&f, &monitor_state->powertrain, "telemetry", now_ms);
    } else if (monitor_state->has_received_frame) {
        fmt_str(&f, "OK      rpm=");
        fmt_u32(&f, monitor_state->latest.rpm);
        fmt_str(&f, " speed=");
        fmt_u32(&f, (uint32_t)monitor_state->latest.speed_deci_kph / 10U);
        fmt_char(&f, '.');
        fmt_u32(&f, (uint32_t)monitor_state->latest.speed_deci_kph % 10U);
        fmt_str(&f, " km/h coolant=");
        fmt_i32(&f, monitor_state->latest.coolant_c);
        fmt_str(&f, " C throttle=");
        fmt_u32(&f, monitor_state->latest.throttle_percent);
        fmt_str(&f, "% counter=");
        fmt_u32(&f, monitor_state->latest.rolling_counter);
        fmt_str(&f, "\r\n");
    }

    return f.len;
}

size_t gateway_logger_format_ecu_status(const gateway_monitor_t *monitor_state,
                                        char *buffer,
                                        size_t buffer_size)
{
    fmt_buf_t f;

    if (monitor_state == NULL || buffer == NULL || buffer_size == 0U) {
        return 0U;
    }
    fmt_init(&f, buffer, buffer_size);

    if (monitor_state->status.frame_faults != GATEWAY_FAULT_NONE) {
        fmt_frame_fault(&f, &monitor_state->status);
        return f.len;
    }
    if (!monitor_state->has_received_status) {
        return 0U;
    }

    fmt_str(&f, "STATUS  state=");
    fmt_str(&f, ecu_state_name(monitor_state->latest_status.state));
    fmt_str(&f, " battery=");
    fmt_u32(&f, (uint32_t)monitor_state->latest_status.battery_mv / 1000U);
    fmt_char(&f, '.');
    fmt_u32_pad2(&f, ((uint32_t)monitor_state->latest_status.battery_mv % 1000U) / 10U);
    fmt_str(&f, " V flags=0x");
    fmt_hex8(&f, monitor_state->latest_status.status_flags);
    fmt_str(&f, " uptime=");
    fmt_u32(&f, monitor_state->latest_status.uptime_sec);
    fmt_str(&f, "s counter=");
    fmt_u32(&f, monitor_state->latest_status.rolling_counter);
    fmt_str(&f, "\r\n");

    return f.len;
}

size_t gateway_logger_format_bus_health(const can_bus_health_t *health,
                                        const gateway_monitor_t *monitor_state,
                                        char *buffer,
                                        size_t buffer_size)
{
    fmt_buf_t f;

    if (health == NULL || monitor_state == NULL || buffer == NULL ||
        buffer_size == 0U) {
        return 0U;
    }
    fmt_init(&f, buffer, buffer_size);

    fmt_str(&f, "BUS     mode=");
    fmt_str(&f, can_mode_name(health->mode));
    fmt_str(&f, " state=");
    fmt_str(&f, can_err_state_name(health));
    fmt_str(&f, health->synchronized ? " sync=OK" : " sync=WAIT");
    fmt_str(&f, " tec=");
    fmt_u32(&f, health->tec);
    fmt_str(&f, " rec=");
    fmt_u32(&f, health->rec);
    fmt_str(&f, " lec=");
    fmt_str(&f, can_lec_name(health->last_error_code));
    fmt_str(&f, " boff=");
    fmt_u32(&f, health->bus_off_events);
    fmt_str(&f, " ovr=");
    fmt_u32(&f, health->rx_fifo_overruns);
    fmt_str(&f, " qdrop=");
    fmt_u32(&f, health->rx_queue_drops);
    fmt_str(&f, " txdrop=");
    fmt_u32(&f, health->tx_mailbox_drops);
    fmt_str(&f, " rx=");
    fmt_u32(&f, monitor_state->rx_frame_count);
    fmt_str(&f, " crc_err=");
    fmt_u32(&f, monitor_state->crc_error_count);
    fmt_str(&f, " rng_err=");
    fmt_u32(&f, monitor_state->range_error_count);
    fmt_str(&f, " cnt_err=");
    fmt_u32(&f, monitor_state->counter_error_count);
    fmt_str(&f, "\r\n");

    return f.len;
}

static void emit_buffer(const gateway_logger_t *logger,
                        const char *line,
                        size_t length)
{
    if (logger != NULL && logger->sink != NULL && length > 0U) {
        logger->sink(line, length, logger->sink_ctx);
    }
}

void gateway_logger_init(gateway_logger_t *logger,
                         gateway_logger_sink_fn sink,
                         void *sink_ctx,
                         uint32_t start_ms)
{
    if (logger == NULL) {
        return;
    }

    gateway_monitor_init(&logger->monitor, start_ms);
    logger->sink = sink;
    logger->sink_ctx = sink_ctx;
    logger->last_timeout_report_ms = start_ms;
    logger->timeout_reported = false;
    logger->last_status_timeout_report_ms = start_ms;
    logger->status_timeout_reported = false;
    logger->diag_rolling_counter = 0U;
}

void gateway_logger_receive_powertrain(gateway_logger_t *logger,
                                       const uint8_t frame[TELEMETRY_CAN_DLC],
                                       uint32_t now_ms)
{
    char line[160];
    size_t len;

    if (logger == NULL || frame == NULL) {
        return;
    }

    gateway_monitor_receive(&logger->monitor, frame, now_ms);
    if ((logger->monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) == 0U) {
        logger->timeout_reported = false;
    }

    len = gateway_logger_format_status(&logger->monitor, now_ms, line, sizeof(line));
    emit_buffer(logger, line, len);
}

void gateway_logger_receive_ecu_status(gateway_logger_t *logger,
                                       const uint8_t frame[TELEMETRY_CAN_DLC],
                                       uint32_t now_ms)
{
    char line[160];
    size_t len;

    if (logger == NULL || frame == NULL) {
        return;
    }

    gateway_monitor_receive_ecu_status(&logger->monitor, frame, now_ms);
    if ((logger->monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) == 0U) {
        logger->status_timeout_reported = false;
    }

    len = gateway_logger_format_ecu_status(&logger->monitor, line, sizeof(line));
    emit_buffer(logger, line, len);
}

bool gateway_logger_receive_can(gateway_logger_t *logger,
                                uint16_t std_id,
                                const uint8_t frame[TELEMETRY_CAN_DLC],
                                uint32_t now_ms,
                                uint32_t *out_frame_faults)
{
    if (out_frame_faults != NULL) {
        *out_frame_faults = GATEWAY_FAULT_NONE;
    }
    if (logger == NULL || frame == NULL) {
        return false;
    }

    if (std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
        gateway_logger_receive_powertrain(logger, frame, now_ms);
        if (out_frame_faults != NULL) {
            *out_frame_faults = logger->monitor.powertrain.frame_faults;
        }
        return true;
    }
    if (std_id == TELEMETRY_CAN_ID_ECU_STATUS) {
        gateway_logger_receive_ecu_status(logger, frame, now_ms);
        if (out_frame_faults != NULL) {
            *out_frame_faults = logger->monitor.status.frame_faults;
        }
        return true;
    }
    return false;
}

static void report_timeout(const gateway_logger_t *logger,
                           const gateway_stream_t *stream,
                           const char *message_name,
                           uint32_t now_ms,
                           bool *reported,
                           uint32_t *last_report_ms)
{
    char line[96];
    fmt_buf_t f;

    if (*reported && gateway_monitor_elapsed_ms(now_ms, *last_report_ms) <
                         GATEWAY_TIMEOUT_REPORT_INTERVAL_MS) {
        return;
    }
    *reported = true;
    *last_report_ms = now_ms;

    fmt_init(&f, line, sizeof(line));
    fmt_timeout(&f, stream, message_name, now_ms);
    emit_buffer(logger, line, f.len);
}

void gateway_logger_tick(gateway_logger_t *logger, uint32_t now_ms)
{
    if (logger == NULL) {
        return;
    }

    gateway_monitor_tick(&logger->monitor, now_ms);

    if ((logger->monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U) {
        report_timeout(logger, &logger->monitor.powertrain, "telemetry", now_ms,
                       &logger->timeout_reported,
                       &logger->last_timeout_report_ms);
    }
    if ((logger->monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) != 0U) {
        report_timeout(logger, &logger->monitor.status, "ecu status", now_ms,
                       &logger->status_timeout_reported,
                       &logger->last_status_timeout_report_ms);
    }
}

void gateway_logger_build_diagnostics(gateway_logger_t *logger,
                                      uint8_t frame[TELEMETRY_CAN_DLC])
{
    if (logger == NULL || frame == NULL) {
        return;
    }

    gateway_monitor_build_diagnostics(
        &logger->monitor, logger->diag_rolling_counter++, frame);
}

void gateway_logger_ack_diagnostics(gateway_logger_t *logger)
{
    if (logger == NULL) {
        return;
    }
    gateway_monitor_ack_diagnostics(&logger->monitor);
}

void gateway_logger_report_bus_health(gateway_logger_t *logger,
                                      const can_bus_health_t *health)
{
    char line[256]; /* Worst case is 197 characters */
    size_t len;

    if (logger == NULL || health == NULL) {
        return;
    }

    len = gateway_logger_format_bus_health(
        health, &logger->monitor, line, sizeof(line));
    emit_buffer(logger, line, len);
}
