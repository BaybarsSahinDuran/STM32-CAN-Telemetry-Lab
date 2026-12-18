#ifndef GATEWAY_LOGGER_H
#define GATEWAY_LOGGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gateway_monitor.h"

typedef void (*gateway_logger_write_fn)(const char *line);

void gateway_logger_init(void);
void gateway_logger_set_writer(gateway_logger_write_fn writer);
void gateway_logger_receive(const uint8_t frame[8], uint32_t now_ms);
void gateway_logger_receive_ecu_status(const uint8_t frame[8], uint32_t now_ms);
bool gateway_logger_receive_can(uint32_t std_id,
                                const uint8_t frame[8],
                                uint32_t now_ms);
void gateway_logger_tick(uint32_t now_ms);
void gateway_logger_build_diagnostics(uint8_t frame[8]);

size_t gateway_logger_format_status(const gateway_monitor_t *monitor,
                                    uint32_t now_ms,
                                    char *buffer,
                                    size_t buffer_size);
size_t gateway_logger_format_ecu_status(const gateway_monitor_t *monitor,
                                        char *buffer,
                                        size_t buffer_size);

#endif
