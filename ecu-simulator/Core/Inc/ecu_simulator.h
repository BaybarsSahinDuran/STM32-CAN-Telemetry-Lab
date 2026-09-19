#ifndef ECU_SIMULATOR_H
#define ECU_SIMULATOR_H

#include <stdint.h>

/* Called every 20 ms from the ECU main loop or a timer callback. */
void ecu_simulator_send_telemetry(uint32_t now_ms);

#endif
