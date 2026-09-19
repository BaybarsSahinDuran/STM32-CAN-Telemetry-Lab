/* Integration template; retain CubeMX-generated initialization functions. */
#include "main.h"
#include "gateway_logger.h"
#include "telemetry_protocol.h"

extern CAN_HandleTypeDef hcan1;

int main(void)
{
    CAN_RxHeaderTypeDef header;
    uint8_t frame[TELEMETRY_CAN_DLC];

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_CAN1_Init();
    HAL_CAN_Start(&hcan1);
    gateway_logger_init();

    while (1) {
        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U &&
            HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &header, frame) == HAL_OK &&
            header.IDE == CAN_ID_STD && header.StdId == TELEMETRY_CAN_ID_POWERTRAIN &&
            header.RTR == CAN_RTR_DATA && header.DLC == TELEMETRY_CAN_DLC) {
            gateway_logger_receive(frame, HAL_GetTick());
        }
        gateway_logger_tick(HAL_GetTick());
    }
}
