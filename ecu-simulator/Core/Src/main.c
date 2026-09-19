/*
 * Integration template. Keep CubeMX-generated SystemClock_Config(),
 * MX_GPIO_Init() and MX_CAN1_Init() in your generated project.
 */
#include "main.h"
#include "ecu_simulator.h"

extern CAN_HandleTypeDef hcan1;

int main(void)
{
    uint32_t last_tx_ms = 0U;

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_CAN1_Init();
    HAL_CAN_Start(&hcan1);

    while (1) {
        uint32_t now_ms = HAL_GetTick();
        if ((uint32_t)(now_ms - last_tx_ms) >= 20U) {
            last_tx_ms = now_ms;
            ecu_simulator_send_telemetry(now_ms);
        }
    }
}
