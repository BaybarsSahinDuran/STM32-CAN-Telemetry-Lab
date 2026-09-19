#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define TELEMETRY_CAN_ID_POWERTRAIN 0x100U
#define TELEMETRY_CAN_DLC            8U

#define TELEMETRY_RPM_MAX            8000U
#define TELEMETRY_SPEED_DECI_KPH_MAX 3000U
#define TELEMETRY_COOLANT_MIN_C      (-40)
#define TELEMETRY_COOLANT_MAX_C      150
#define TELEMETRY_THROTTLE_MAX       100U

typedef struct {
    uint16_t rpm;
    uint16_t speed_deci_kph;
    int8_t coolant_c;
    uint8_t throttle_percent;
    uint8_t rolling_counter;
} telemetry_powertrain_t;

typedef enum {
    TELEMETRY_OK = 0,
    TELEMETRY_ERROR_CRC,
    TELEMETRY_ERROR_RANGE
} telemetry_decode_result_t;

uint8_t telemetry_crc8(const uint8_t *data, uint8_t length);
void telemetry_encode_powertrain(const telemetry_powertrain_t *telemetry,
                                 uint8_t frame[TELEMETRY_CAN_DLC]);
telemetry_decode_result_t telemetry_decode_powertrain(
    const uint8_t frame[TELEMETRY_CAN_DLC], telemetry_powertrain_t *telemetry);

#endif
