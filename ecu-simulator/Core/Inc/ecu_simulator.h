#ifndef ECU_SIMULATOR_H
#define ECU_SIMULATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry_protocol.h"

#define ECU_INIT_DURATION_MS        1500U

/* Must exceed both gateway timeouts (0x100: 250 ms, 0x101: 500 ms) */
#define ECU_TX_PAUSE_MS             650U

/* In-range episodes: value ramps to its extreme at half time, then back */
#define ECU_OVERHEAT_EPISODE_MS     12000U
#define ECU_OVERHEAT_PEAK_C         118
#define ECU_OVERHEAT_WARN_C         105
#define ECU_OVERHEAT_CLEAR_C        100

#define ECU_LOW_BATTERY_EPISODE_MS  8000U
#define ECU_LOW_BATTERY_TROUGH_MV   10800
#define ECU_LOW_BATTERY_WARN_MV     11500
#define ECU_LOW_BATTERY_CLEAR_MV    12000

/* Implausible values outside the protocol's valid ranges */
#define ECU_INJECTED_COOLANT_C      168
#define ECU_INJECTED_BATTERY_MV     5100U

/*
 * ECU_STATE_FAULT is reserved: no simulated condition is severe enough to stop
 * the ECU, so it is never transmitted.
 */

typedef enum {
    ECU_FAULT_INJECT_NONE = 0,
    ECU_FAULT_INJECT_CRC,
    ECU_FAULT_INJECT_COUNTER_SKIP,
    ECU_FAULT_INJECT_COOLANT_RANGE,
    ECU_FAULT_INJECT_BATTERY_RANGE,
    ECU_FAULT_INJECT_TX_PAUSE
} ecu_fault_inject_t;

typedef struct {
    uint32_t start_ms;
    bool active;
} ecu_episode_t;

typedef struct {
    uint32_t start_ms;
    uint32_t uptime_sec;     /* Counted, so it continues when the tick wraps */
    uint32_t uptime_mark_ms; /* Tick at the last full second */
    bool started;
    bool init_complete;

    uint32_t last_powertrain_tx_ms;
    uint32_t last_status_tx_ms;
    uint32_t pause_tx_until_ms;
    bool tx_paused;
    uint32_t last_gateway_diag_rx_ms;
    bool has_gateway_diag;
    telemetry_gateway_diagnostics_t latest_gateway_diag;

    int16_t latest_coolant_c;
    uint8_t powertrain_counter;
    uint8_t status_counter;
    bool tx_drop_latched;
    bool sensor_fault_latched; /* Implausible value sent, not yet reported in 0x101 */
    bool overheat_active;
    bool low_battery_active;
    ecu_episode_t overheat_episode;
    ecu_episode_t low_battery_episode;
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

/*
 * Starts the next step of the PB12 cycle: CRC, counter skip, coolant range,
 * battery range, TX pause, overheat episode, low-battery episode.
 */
void ecu_simulator_trigger_next_fault(ecu_simulator_t *ecu, uint32_t now_ms);

#endif
