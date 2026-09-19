#include "telemetry_protocol.h"

uint8_t telemetry_crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0xFFU;
    uint8_t index;

    for (index = 0U; index < length; ++index) {
        uint8_t bit;
        crc ^= data[index];
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1U) ^ 0x1DU)
                                : (uint8_t)(crc << 1U);
        }
    }
    return crc;
}

void telemetry_encode_powertrain(const telemetry_powertrain_t *telemetry,
                                 uint8_t frame[TELEMETRY_CAN_DLC])
{
    frame[0] = (uint8_t)(telemetry->rpm & 0xFFU);
    frame[1] = (uint8_t)(telemetry->rpm >> 8U);
    frame[2] = (uint8_t)(telemetry->speed_deci_kph & 0xFFU);
    frame[3] = (uint8_t)(telemetry->speed_deci_kph >> 8U);
    frame[4] = (uint8_t)telemetry->coolant_c;
    frame[5] = telemetry->throttle_percent;
    frame[6] = telemetry->rolling_counter;
    frame[7] = telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U);
}

telemetry_decode_result_t telemetry_decode_powertrain(
    const uint8_t frame[TELEMETRY_CAN_DLC], telemetry_powertrain_t *telemetry)
{
    if (telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U) != frame[7]) {
        return TELEMETRY_ERROR_CRC;
    }

    telemetry->rpm = (uint16_t)frame[0] | ((uint16_t)frame[1] << 8U);
    telemetry->speed_deci_kph = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8U);
    telemetry->coolant_c = (int8_t)frame[4];
    telemetry->throttle_percent = frame[5];
    telemetry->rolling_counter = frame[6];

    if (telemetry->rpm > TELEMETRY_RPM_MAX ||
        telemetry->speed_deci_kph > TELEMETRY_SPEED_DECI_KPH_MAX ||
        telemetry->coolant_c < TELEMETRY_COOLANT_MIN_C ||
        telemetry->coolant_c > TELEMETRY_COOLANT_MAX_C ||
        telemetry->throttle_percent > TELEMETRY_THROTTLE_MAX) {
        return TELEMETRY_ERROR_RANGE;
    }
    return TELEMETRY_OK;
}
