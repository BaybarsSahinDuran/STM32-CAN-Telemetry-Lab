#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define TELEMETRY_CAN_ID_POWERTRAIN   0x100U
#define TELEMETRY_CAN_ID_ECU_STATUS   0x101U
#define TELEMETRY_CAN_ID_GATEWAY_DIAG 0x200U
#define TELEMETRY_CAN_DLC             8U

#define TELEMETRY_PERIOD_POWERTRAIN_MS   20U
#define TELEMETRY_PERIOD_ECU_STATUS_MS   100U
#define TELEMETRY_PERIOD_GATEWAY_DIAG_MS 500U

#define TELEMETRY_RPM_MAX            8000U
#define TELEMETRY_SPEED_DECI_KPH_MAX 3000U
#define TELEMETRY_COOLANT_OFFSET_C   40
#define TELEMETRY_COOLANT_MIN_C      (-40)
#define TELEMETRY_COOLANT_MAX_C      150
#define TELEMETRY_THROTTLE_MAX       100U

#define TELEMETRY_BATTERY_MV_MIN     6000U
#define TELEMETRY_BATTERY_MV_MAX     18000U

typedef enum {
    ECU_STATE_INIT    = 0U,
    ECU_STATE_RUNNING = 1U,
    ECU_STATE_DERATED = 2U,
    ECU_STATE_FAULT   = 3U
} ecu_state_t;

typedef enum {
    ECU_STATUS_FLAG_NONE          = 0U,
    ECU_STATUS_FLAG_OVERHEAT_WARN = 1U << 0U,
    ECU_STATUS_FLAG_LOW_BATTERY   = 1U << 1U,
    ECU_STATUS_FLAG_SENSOR_FAULT  = 1U << 2U,
    ECU_STATUS_FLAG_CAN_TX_DROP   = 1U << 3U
} ecu_status_flag_t;

#define ECU_STATUS_FLAGS_VALID_MASK   0x0FU
#define GATEWAY_DIAG_FAULT_FLAGS_MASK 0x1FU

typedef struct {
    uint16_t rpm;
    uint16_t speed_deci_kph;
    int16_t coolant_c;
    uint8_t throttle_percent;
    uint8_t rolling_counter;
} telemetry_powertrain_t;

typedef struct {
    ecu_state_t state;
    uint8_t status_flags;
    uint16_t battery_mv;
    uint16_t uptime_sec;
    uint8_t rolling_counter;
} telemetry_ecu_status_t;

typedef struct {
    uint8_t active_fault_flags;
    uint8_t crc_error_count;
    uint8_t range_error_count;
    uint8_t counter_error_count;
    uint16_t rx_frame_count;
    uint8_t rolling_counter;
} telemetry_gateway_diagnostics_t;

typedef enum {
    TELEMETRY_OK = 0,
    TELEMETRY_ERROR_CRC,
    TELEMETRY_ERROR_RANGE
} telemetry_decode_result_t;

/* CRC-8/SAE-J1850: poly 0x1D, init 0xFF, final XOR 0xFF. "123456789" -> 0x4B. */
uint8_t telemetry_crc8(const uint8_t *data, uint8_t length);

void telemetry_encode_powertrain(const telemetry_powertrain_t *telemetry,
                                 uint8_t frame[TELEMETRY_CAN_DLC]);
telemetry_decode_result_t telemetry_decode_powertrain(
    const uint8_t frame[TELEMETRY_CAN_DLC], telemetry_powertrain_t *telemetry);

void telemetry_encode_ecu_status(const telemetry_ecu_status_t *status,
                                 uint8_t frame[TELEMETRY_CAN_DLC]);
telemetry_decode_result_t telemetry_decode_ecu_status(
    const uint8_t frame[TELEMETRY_CAN_DLC], telemetry_ecu_status_t *status);

void telemetry_encode_gateway_diagnostics(
    const telemetry_gateway_diagnostics_t *diag,
    uint8_t frame[TELEMETRY_CAN_DLC]);
telemetry_decode_result_t telemetry_decode_gateway_diagnostics(
    const uint8_t frame[TELEMETRY_CAN_DLC],
    telemetry_gateway_diagnostics_t *diag);

#endif
