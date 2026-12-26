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
    return (uint8_t)(crc ^ 0xFFU);
}

void telemetry_encode_powertrain(const telemetry_powertrain_t *telemetry,
                                 uint8_t frame[TELEMETRY_CAN_DLC])
{
    int32_t encoded_coolant = (int32_t)telemetry->coolant_c + TELEMETRY_COOLANT_OFFSET_C;
    uint8_t raw_coolant = (encoded_coolant < 0 || encoded_coolant > 255)
                              ? 0xFFU
                              : (uint8_t)encoded_coolant;

    frame[0] = (uint8_t)(telemetry->rpm & 0xFFU);
    frame[1] = (uint8_t)(telemetry->rpm >> 8U);
    frame[2] = (uint8_t)(telemetry->speed_deci_kph & 0xFFU);
    frame[3] = (uint8_t)(telemetry->speed_deci_kph >> 8U);
    frame[4] = raw_coolant;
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
    telemetry->coolant_c = (int16_t)((int16_t)frame[4] - TELEMETRY_COOLANT_OFFSET_C);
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

void telemetry_encode_ecu_status(const telemetry_ecu_status_t *status,
                                 uint8_t frame[TELEMETRY_CAN_DLC])
{
    frame[0] = (uint8_t)status->state;
    frame[1] = status->status_flags;
    frame[2] = (uint8_t)(status->battery_mv & 0xFFU);
    frame[3] = (uint8_t)(status->battery_mv >> 8U);
    frame[4] = (uint8_t)(status->uptime_sec & 0xFFU);
    frame[5] = (uint8_t)(status->uptime_sec >> 8U);
    frame[6] = status->rolling_counter;
    frame[7] = telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U);
}

telemetry_decode_result_t telemetry_decode_ecu_status(
    const uint8_t frame[TELEMETRY_CAN_DLC], telemetry_ecu_status_t *status)
{
    uint8_t raw_state = frame[0];

    if (telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U) != frame[7]) {
        return TELEMETRY_ERROR_CRC;
    }

    status->state = (raw_state <= (uint8_t)ECU_STATE_FAULT)
                        ? (ecu_state_t)raw_state
                        : ECU_STATE_FAULT;
    status->status_flags = frame[1];
    status->battery_mv = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8U);
    status->uptime_sec = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8U);
    status->rolling_counter = frame[6];

    if (raw_state > (uint8_t)ECU_STATE_FAULT ||
        (status->status_flags & (uint8_t)(~ECU_STATUS_FLAGS_VALID_MASK)) != 0U ||
        status->battery_mv < TELEMETRY_BATTERY_MV_MIN ||
        status->battery_mv > TELEMETRY_BATTERY_MV_MAX) {
        return TELEMETRY_ERROR_RANGE;
    }
    return TELEMETRY_OK;
}

void telemetry_encode_gateway_diagnostics(
    const telemetry_gateway_diagnostics_t *diag,
    uint8_t frame[TELEMETRY_CAN_DLC])
{
    frame[0] = diag->active_fault_flags;
    frame[1] = diag->crc_error_count;
    frame[2] = diag->range_error_count;
    frame[3] = diag->counter_error_count;
    frame[4] = (uint8_t)(diag->rx_frame_count & 0xFFU);
    frame[5] = (uint8_t)(diag->rx_frame_count >> 8U);
    frame[6] = diag->rolling_counter;
    frame[7] = telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U);
}

telemetry_decode_result_t telemetry_decode_gateway_diagnostics(
    const uint8_t frame[TELEMETRY_CAN_DLC],
    telemetry_gateway_diagnostics_t *diag)
{
    if (telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U) != frame[7]) {
        return TELEMETRY_ERROR_CRC;
    }

    diag->active_fault_flags = frame[0];
    diag->crc_error_count = frame[1];
    diag->range_error_count = frame[2];
    diag->counter_error_count = frame[3];
    diag->rx_frame_count = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8U);
    diag->rolling_counter = frame[6];

    if ((diag->active_fault_flags &
         (uint8_t)(~GATEWAY_DIAG_FAULT_FLAGS_MASK)) != 0U) {
        return TELEMETRY_ERROR_RANGE;
    }
    return TELEMETRY_OK;
}
