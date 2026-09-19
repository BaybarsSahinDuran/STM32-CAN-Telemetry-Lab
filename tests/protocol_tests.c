#include <assert.h>
#include <stdio.h>

#include "gateway_monitor.h"

int main(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t source = {
        .rpm = 2450U,
        .speed_deci_kph = 623U,
        .coolant_c = 91,
        .throttle_percent = 38U,
        .rolling_counter = 42U
    };
    telemetry_powertrain_t decoded;
    gateway_monitor_t monitor;

    telemetry_encode_powertrain(&source, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_OK);
    assert(decoded.rpm == 2450U);
    assert(decoded.speed_deci_kph == 623U);
    assert(decoded.coolant_c == 91);

    gateway_monitor_init(&monitor);
    gateway_monitor_receive(&monitor, frame, 100U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    source.rolling_counter = 44U;
    telemetry_encode_powertrain(&source, frame);
    gateway_monitor_receive(&monitor, frame, 120U);
    assert((monitor.fault_flags & GATEWAY_FAULT_COUNTER) != 0U);

    gateway_monitor_tick(&monitor, 371U);
    assert((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U);

    puts("protocol tests passed");
    return 0;
}
