#ifndef GATEWAY_LOGGER_H
#define GATEWAY_LOGGER_H

#include <stdint.h>

void gateway_logger_init(void);
void gateway_logger_receive(const uint8_t frame[8], uint32_t now_ms);
void gateway_logger_tick(uint32_t now_ms);

#endif
