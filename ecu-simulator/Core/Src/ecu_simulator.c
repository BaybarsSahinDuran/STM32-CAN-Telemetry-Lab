#include "ecu_simulator.h"

#include "main.h"
#include "telemetry_protocol.h"

extern CAN_HandleTypeDef hcan1;

void ecu_simulator_send_telemetry(uint32_t now_ms)
{
    CAN_TxHeaderTypeDef header = {
        .StdId = TELEMETRY_CAN_ID_POWERTRAIN,
        .ExtId = 0U,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = TELEMETRY_CAN_DLC,
        .TransmitGlobalTime = DISABLE
    };
    static uint8_t rolling_counter;
    uint32_t mailbox;
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t telemetry = {
        .rpm = (uint16_t)(900U + ((now_ms / 10U) % 5200U)),
        .speed_deci_kph = (uint16_t)((now_ms / 20U) % 1200U),
        .coolant_c = (int8_t)(75 + ((now_ms / 1000U) % 25U)),
        .throttle_percent = (uint8_t)((now_ms / 25U) % 101U),
        .rolling_counter = rolling_counter++
    };

    telemetry_encode_powertrain(&telemetry, frame);

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) {
        (void)HAL_CAN_AddTxMessage(&hcan1, &header, frame, &mailbox);
    }
}
