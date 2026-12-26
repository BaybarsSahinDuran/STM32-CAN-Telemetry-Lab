#ifndef GATEWAY_LOGGER_H
#define GATEWAY_LOGGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_frame.h"
#include "gateway_monitor.h"

typedef void (*gateway_logger_sink_fn)(const char *data,
                                       size_t length,
                                       void *user_ctx);

/* Persistent timeouts are reported once when raised, then at this interval */
#define GATEWAY_TIMEOUT_REPORT_INTERVAL_MS 1000U

/* Re-entrant, zero-global-state gateway logger instance */
typedef struct {
    gateway_monitor_t monitor;
    gateway_logger_sink_fn sink;
    void *sink_ctx;
    uint32_t last_timeout_report_ms;
    bool timeout_reported;
    uint32_t last_status_timeout_report_ms;
    bool status_timeout_reported;
    uint8_t diag_rolling_counter;
} gateway_logger_t;

void gateway_logger_init(gateway_logger_t *logger,
                         gateway_logger_sink_fn sink,
                         void *sink_ctx,
                         uint32_t start_ms);

void gateway_logger_receive_powertrain(gateway_logger_t *logger,
                                       const uint8_t frame[TELEMETRY_CAN_DLC],
                                       uint32_t now_ms);
void gateway_logger_receive_ecu_status(gateway_logger_t *logger,
                                       const uint8_t frame[TELEMETRY_CAN_DLC],
                                       uint32_t now_ms);
/*
 * Dispatches one received frame. Returns false for unknown identifiers.
 * out_frame_faults (optional) receives the CRC/RANGE/COUNTER result of this frame.
 */
bool gateway_logger_receive_can(gateway_logger_t *logger,
                                uint16_t std_id,
                                const uint8_t frame[TELEMETRY_CAN_DLC],
                                uint32_t now_ms,
                                uint32_t *out_frame_faults);
void gateway_logger_tick(gateway_logger_t *logger, uint32_t now_ms);
void gateway_logger_build_diagnostics(gateway_logger_t *logger,
                                      uint8_t frame[TELEMETRY_CAN_DLC]);
/* Call only when the frame from build_diagnostics was accepted for transmission. */
void gateway_logger_ack_diagnostics(gateway_logger_t *logger);
void gateway_logger_report_bus_health(gateway_logger_t *logger,
                                      const can_bus_health_t *health);

size_t gateway_logger_format_status(const gateway_monitor_t *monitor,
                                    uint32_t now_ms,
                                    char *buffer,
                                    size_t buffer_size);
size_t gateway_logger_format_ecu_status(const gateway_monitor_t *monitor,
                                        char *buffer,
                                        size_t buffer_size);
size_t gateway_logger_format_bus_health(const can_bus_health_t *health,
                                        const gateway_monitor_t *monitor,
                                        char *buffer,
                                        size_t buffer_size);

#endif
