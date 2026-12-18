#include "ecu_simulator.h"

#include <stdbool.h>

#include "main.h"
#include "telemetry_protocol.h"

extern CAN_HandleTypeDef hcan1;

static bool tx_drop_detected;
static int16_t latest_coolant_c = 75;

static void transmit_standard_frame(uint32_t std_id,
                                    const uint8_t frame[TELEMETRY_CAN_DLC])
{
    CAN_TxHeaderTypeDef header = {
        .StdId = std_id,
        .ExtId = 0U,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = TELEMETRY_CAN_DLC,
        .TransmitGlobalTime = DISABLE
    };
    uint32_t mailbox;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) {
        if (HAL_CAN_AddTxMessage(&hcan1, &header, (uint8_t *)frame, &mailbox) != HAL_OK) {
            tx_drop_detected = true;
        }
    } else {
        tx_drop_detected = true;
    }
}

void ecu_simulator_send_telemetry(uint32_t now_ms)
{
    static uint8_t rolling_counter;
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t telemetry = {
        .rpm = (uint16_t)(900U + ((now_ms / 10U) % 5200U)),
        .speed_deci_kph = (uint16_t)((now_ms / 20U) % 1200U),
        .coolant_c = (int16_t)(75 + ((now_ms / 1000U) % 25U)),
        .throttle_percent = (uint8_t)((now_ms / 25U) % 101U),
        .rolling_counter = rolling_counter++
    };

    latest_coolant_c = telemetry.coolant_c;
    telemetry_encode_powertrain(&telemetry, frame);
    transmit_standard_frame(TELEMETRY_CAN_ID_POWERTRAIN, frame);
}

void ecu_simulator_send_status(uint32_t now_ms)
{
    static uint8_t status_counter;
    uint8_t flags = ECU_STATUS_FLAG_NONE;
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_ecu_status_t status;

    if (latest_coolant_c >= 105) {
        flags |= ECU_STATUS_FLAG_OVERHEAT_WARN;
    }
    if (tx_drop_detected) {
        flags |= ECU_STATUS_FLAG_CAN_TX_DROP;
        tx_drop_detected = false;
    }

    status.state = ((flags & ECU_STATUS_FLAG_OVERHEAT_WARN) != 0U)
                       ? ECU_STATE_DERATED
                       : ECU_STATE_RUNNING;
    status.status_flags = flags;
    status.battery_mv = (uint16_t)(13800U + ((now_ms / 100U) % 400U));
    status.uptime_sec = (uint16_t)(now_ms / 1000U);
    status.rolling_counter = status_counter++;

    telemetry_encode_ecu_status(&status, frame);
    transmit_standard_frame(TELEMETRY_CAN_ID_ECU_STATUS, frame);
}
