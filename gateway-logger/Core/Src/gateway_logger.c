#include "gateway_logger.h"

#include <stdio.h>

#include "gateway_monitor.h"

static gateway_monitor_t monitor;

static void report_status(void)
{
    if (monitor.fault_flags == GATEWAY_FAULT_NONE) {
        printf("OK      rpm=%u speed=%u.%u km/h coolant=%d C throttle=%u%% counter=%u\r\n",
               monitor.latest.rpm,
               monitor.latest.speed_deci_kph / 10U,
               monitor.latest.speed_deci_kph % 10U,
               monitor.latest.coolant_c,
               monitor.latest.throttle_percent,
               monitor.latest.rolling_counter);
    } else {
        printf("FAULT   flags=0x%02lX\r\n", (unsigned long)monitor.fault_flags);
    }
}

void gateway_logger_receive(const uint8_t frame[8], uint32_t now_ms)
{
    gateway_monitor_receive(&monitor, frame, now_ms);
    report_status();
}

void gateway_logger_tick(uint32_t now_ms)
{
    static uint32_t last_report_ms;
    gateway_monitor_tick(&monitor, now_ms);

    if ((uint32_t)(now_ms - last_report_ms) >= 250U) {
        last_report_ms = now_ms;
        report_status();
    }
}

void gateway_logger_init(void)
{
    gateway_monitor_init(&monitor);
}
