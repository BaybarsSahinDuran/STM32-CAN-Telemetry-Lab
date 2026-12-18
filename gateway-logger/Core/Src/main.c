/* Integration template; retain CubeMX-generated initialization functions. */
#include "main.h"
#include "gateway_logger.h"
#include "telemetry_protocol.h"

extern CAN_HandleTypeDef hcan1;

static void send_gateway_diagnostics(void)
{
    CAN_TxHeaderTypeDef tx_header = {
        .StdId = TELEMETRY_CAN_ID_GATEWAY_DIAG,
        .ExtId = 0U,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = TELEMETRY_CAN_DLC,
        .TransmitGlobalTime = DISABLE
    };
    uint32_t mailbox;
    uint8_t tx_frame[TELEMETRY_CAN_DLC];

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) {
        gateway_logger_build_diagnostics(tx_frame);
        (void)HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_frame, &mailbox);
    }
}

int main(void)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_frame[TELEMETRY_CAN_DLC];
    uint32_t last_diag_tx_ms = 0U;

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_CAN1_Init();
    HAL_CAN_Start(&hcan1);
    gateway_logger_init();

    while (1) {
        uint32_t now_ms = HAL_GetTick();

        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U &&
            HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_frame) == HAL_OK &&
            rx_header.IDE == CAN_ID_STD &&
            rx_header.RTR == CAN_RTR_DATA &&
            rx_header.DLC == TELEMETRY_CAN_DLC) {
            (void)gateway_logger_receive_can(rx_header.StdId, rx_frame, now_ms);
        }

        gateway_logger_tick(now_ms);

        if ((uint32_t)(now_ms - last_diag_tx_ms) >=
            TELEMETRY_PERIOD_GATEWAY_DIAG_MS) {
            last_diag_tx_ms = now_ms;
            send_gateway_diagnostics();
        }
    }
}
