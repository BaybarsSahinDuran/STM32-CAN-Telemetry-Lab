#ifndef ECU_SIMULATOR_H
#define ECU_SIMULATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry_protocol.h"

typedef enum {
    ECU_FAULT_INJECT_NONE = 0,
    ECU_FAULT_INJECT_CRC,
    ECU_FAULT_INJECT_COUNTER_SKIP,
    ECU_FAULT_INJECT_COOLANT_RANGE,
    ECU_FAULT_INJECT_BATTERY_RANGE,
    ECU_FAULT_INJECT_TX_PAUSE
} ecu_fault_inject_t;

typedef struct {
    uint32_t last_powertrain_tx_ms;
    uint32_t last_status_tx_ms;
    uint32_t pause_tx_until_ms;
    uint32_t last_gateway_diag_rx_ms;
    bool has_gateway_diag;
    telemetry_gateway_diagnostics_t latest_gateway_diag;

    int16_t latest_coolant_c;
    uint8_t powertrain_counter;
    uint8_t status_counter;
    bool tx_drop_latched;
    ecu_fault_inject_t pending_fault;
    uint8_t fault_cycle_index;
} ecu_simulator_t;

void ecu_simulator_init(ecu_simulator_t *ecu);

/* Periodic non-blocking step invoked from main loop; transmits 0x100 & 0x101 */
void ecu_simulator_step(ecu_simulator_t *ecu, uint32_t now_ms);

/* Processes incoming CAN frames (e.g. 0x200 GATEWAY_DIAGNOSTICS) */
void ecu_simulator_on_can_rx(ecu_simulator_t *ecu,
                             uint16_t std_id,
                             const uint8_t *data,
                             uint8_t dlc,
                             uint32_t now_ms);

/* Queues the next demonstration fault in the cycle (triggered via PB12) */
void ecu_simulator_trigger_next_fault(ecu_simulator_t *ecu, uint32_t now_ms);

#endif
