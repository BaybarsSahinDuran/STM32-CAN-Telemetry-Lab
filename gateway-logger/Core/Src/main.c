/*
 * STM32F407 Discovery — CAN Gateway & Diagnostic Logger Firmware
 *
 * Hardware Mapping:
 *   CAN1   : PD0 (RX, internal pull-up), PD1 (TX) @ 500 kbit/s (AF9, P2 header)
 *   USART2 : PA2 (TX), PA3 (RX) @ 115200 8N1 via DMA1_Stream6 (FTDI232 console)
 *   LEDs   : PD12 Green (Valid RX), PD13 Orange (Timeout/Warn),
 *            PD14 Red (Fault/Bus-Off), PD15 Blue (0x200 TX / Loopback Mode)
 *   Button : PA0 Blue User Button
 *            - Hold at boot or Long-press (>=1.2s): Toggle NORMAL <-> SILENT_LOOPBACK
 *            - Short-press (<0.5s): Inject fault (in Loopback) or print BUS report
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp_f407.h"
#include "bxcan_driver.h"
#include "gateway_logger.h"
#include "telemetry_protocol.h"
#include "uart_dma_f407.h"

#define UART_CONSOLE_BAUDRATE     115200UL
#define BUTTON_DEBOUNCE_MS        30U
#define BUTTON_LONG_PRESS_MS      1200U
#define RED_FAULT_LATCH_MS        250U
#define CLI_LINE_MAX              64U

typedef enum {
    INJECT_NONE = 0,
    INJECT_CRC,
    INJECT_COUNTER_SKIP,
    INJECT_COOLANT_RANGE,
    INJECT_BATTERY_RANGE,
    INJECT_TIMEOUT_PAUSE
} loopback_fault_t;

static gateway_logger_t g_logger;
static can_operating_mode_t g_can_mode = CAN_OPERATING_NORMAL;

/* Synthetic ECU state used only when running in 1-board SILENT_LOOPBACK mode */
static uint8_t g_sim_pt_counter;
static uint8_t g_sim_st_counter;
static uint32_t g_sim_pause_until_ms;
static loopback_fault_t g_pending_fault = INJECT_NONE;
static uint8_t g_next_button_fault_idx;

static void uart_sink_adapter(const char *data, size_t length, void *user_ctx)
{
    (void)user_ctx;
    (void)uart_dma_f407_write(data, length);
}

static void print_banner(void)
{
    uart_dma_f407_puts(
        "\r\n============================================================\r\n"
        " STM32F407 Discovery - CAN Telemetry Gateway & Logger\r\n"
        " CAN1: PD0(RX)/PD1(TX) 500 kbit/s | USART2: PA2/PA3 DMA\r\n"
        " Commands: help | status | loopback | normal | clear\r\n"
        "           inject crc | inject range | inject skip | inject timeout\r\n"
        "============================================================\r\n");
    if (g_can_mode == CAN_OPERATING_SILENT_LOOPBACK) {
        uart_dma_f407_puts("INFO    mode=SILENT_LOOPBACK (1-board hardware self-test active)\r\n");
    } else {
        uart_dma_f407_puts("INFO    mode=NORMAL (2-board transceiver bus active; long-press PA0 for self-test)\r\n");
    }
}

static void switch_operating_mode(can_operating_mode_t new_mode)
{
    bxcan_status_t st = bxcan_set_mode(bsp_f407_apb1_hz(),
                                       new_mode,
                                       bsp_f407_millis);
    if (st == BXCAN_OK) {
        g_can_mode = new_mode;
        gateway_logger_init(&g_logger, uart_sink_adapter, NULL);
        bxcan_clear_counters();
        g_sim_pause_until_ms = 0U;
        g_pending_fault = INJECT_NONE;

        if (new_mode == CAN_OPERATING_SILENT_LOOPBACK) {
            uart_dma_f407_puts("INFO    switched to SILENT_LOOPBACK (1-board hardware self-test)\r\n");
        } else {
            uart_dma_f407_puts("INFO    switched to NORMAL (2-board external transceiver mode)\r\n");
        }
    } else {
        uart_dma_f407_puts("FAULT   can: mode switch handshake timeout (check PD0 RX line)\r\n");
    }
}

static void trigger_next_loopback_fault(uint32_t now_ms)
{
    switch (g_next_button_fault_idx % 5U) {
    case 0U:
        g_pending_fault = INJECT_CRC;
        uart_dma_f407_puts("INJECT  next 0x100 frame -> corrupted CRC\r\n");
        break;
    case 1U:
        g_pending_fault = INJECT_COUNTER_SKIP;
        uart_dma_f407_puts("INJECT  next 0x100 frame -> rolling counter skip (+2)\r\n");
        break;
    case 2U:
        g_pending_fault = INJECT_COOLANT_RANGE;
        uart_dma_f407_puts("INJECT  next 0x100 frame -> coolant 168 C (out of range)\r\n");
        break;
    case 3U:
        g_pending_fault = INJECT_BATTERY_RANGE;
        uart_dma_f407_puts("INJECT  next 0x101 frame -> battery 5.10 V (out of range)\r\n");
        break;
    default:
        g_sim_pause_until_ms = now_ms + 360U;
        uart_dma_f407_puts("INJECT  pausing loopback TX for 360 ms (triggers TIMEOUT)\r\n");
        break;
    }
    ++g_next_button_fault_idx;
}

static void run_loopback_synthetic_ecu(uint32_t now_ms)
{
    static uint32_t last_pt_ms;
    static uint32_t last_st_ms;
    uint8_t frame[TELEMETRY_CAN_DLC];

    if (g_sim_pause_until_ms != 0U) {
        if ((int32_t)(now_ms - g_sim_pause_until_ms) < 0) {
            return;
        }
        g_sim_pause_until_ms = 0U;
    }

    if ((uint32_t)(now_ms - last_pt_ms) >= TELEMETRY_PERIOD_POWERTRAIN_MS) {
        telemetry_powertrain_t pt;
        last_pt_ms = now_ms;

        if (g_pending_fault == INJECT_COUNTER_SKIP) {
            g_sim_pt_counter = (uint8_t)(g_sim_pt_counter + 2U);
            g_pending_fault = INJECT_NONE;
        }

        pt.rpm = (uint16_t)(1100U + ((now_ms / 12U) % 4800U));
        pt.speed_deci_kph = (uint16_t)(150U + ((now_ms / 25U) % 1150U));
        pt.coolant_c = (int16_t)(78 + ((now_ms / 1000U) % 18U));
        pt.throttle_percent = (uint8_t)(15U + ((now_ms / 30U) % 75U));
        pt.rolling_counter = g_sim_pt_counter++;

        if (g_pending_fault == INJECT_COOLANT_RANGE) {
            pt.coolant_c = 168;
            g_pending_fault = INJECT_NONE;
        }

        telemetry_encode_powertrain(&pt, frame);
        if (g_pending_fault == INJECT_CRC) {
            frame[0] ^= 0x5AU;
            g_pending_fault = INJECT_NONE;
        }

        (void)bxcan_transmit_std(TELEMETRY_CAN_ID_POWERTRAIN,
                                 frame,
                                 TELEMETRY_CAN_DLC);
    }

    if ((uint32_t)(now_ms - last_st_ms) >= TELEMETRY_PERIOD_ECU_STATUS_MS) {
        telemetry_ecu_status_t st = {
            .state = ECU_STATE_RUNNING,
            .status_flags = ECU_STATUS_FLAG_NONE,
            .battery_mv = (uint16_t)(13850U + ((now_ms / 100U) % 300U)),
            .uptime_sec = (uint16_t)(now_ms / 1000U),
            .rolling_counter = g_sim_st_counter++
        };
        last_st_ms = now_ms;

        if (g_pending_fault == INJECT_BATTERY_RANGE) {
            st.battery_mv = 5100U;
            g_pending_fault = INJECT_NONE;
        }

        telemetry_encode_ecu_status(&st, frame);
        (void)bxcan_transmit_std(TELEMETRY_CAN_ID_ECU_STATUS,
                                 frame,
                                 TELEMETRY_CAN_DLC);
    }
}

static void handle_cli_command(const char *cmd, uint32_t now_ms)
{
    can_bus_health_t health;

    if (cmd[0] == '\0') {
        return;
    }

    if (strcmp(cmd, "help") == 0) {
        uart_dma_f407_puts(
            "CMD     status | loopback | normal | clear | "
            "inject crc | inject range | inject skip | inject battery | inject timeout\r\n");
    } else if (strcmp(cmd, "status") == 0) {
        bxcan_get_health(&health);
        gateway_logger_report_bus_health(&g_logger, &health);
    } else if (strcmp(cmd, "loopback") == 0) {
        switch_operating_mode(CAN_OPERATING_SILENT_LOOPBACK);
    } else if (strcmp(cmd, "normal") == 0) {
        switch_operating_mode(CAN_OPERATING_NORMAL);
    } else if (strcmp(cmd, "clear") == 0) {
        gateway_monitor_reset_diagnostics(&g_logger.monitor);
        bxcan_clear_counters();
        uart_dma_f407_puts("INFO    diagnostic counters cleared\r\n");
    } else if (strcmp(cmd, "inject crc") == 0) {
        g_pending_fault = INJECT_CRC;
        uart_dma_f407_puts("INJECT  queued CRC fault\r\n");
    } else if (strcmp(cmd, "inject range") == 0) {
        g_pending_fault = INJECT_COOLANT_RANGE;
        uart_dma_f407_puts("INJECT  queued coolant range fault (168 C)\r\n");
    } else if (strcmp(cmd, "inject skip") == 0) {
        g_pending_fault = INJECT_COUNTER_SKIP;
        uart_dma_f407_puts("INJECT  queued rolling counter skip\r\n");
    } else if (strcmp(cmd, "inject battery") == 0) {
        g_pending_fault = INJECT_BATTERY_RANGE;
        uart_dma_f407_puts("INJECT  queued battery range fault (5.10 V)\r\n");
    } else if (strcmp(cmd, "inject timeout") == 0) {
        g_sim_pause_until_ms = now_ms + 360U;
        uart_dma_f407_puts("INJECT  pausing loopback TX for 360 ms\r\n");
    } else {
        uart_dma_f407_puts("INFO    unknown command (type 'help')\r\n");
    }
}

static void poll_uart_cli(uint32_t now_ms)
{
    static char line_buf[CLI_LINE_MAX];
    static size_t line_len;
    uint8_t ch;

    while (uart_dma_f407_read_byte(&ch)) {
        if (ch == (uint8_t)'\r' || ch == (uint8_t)'\n') {
            if (line_len > 0U) {
                line_buf[line_len] = '\0';
                handle_cli_command(line_buf, now_ms);
                line_len = 0U;
            }
        } else if (ch >= 0x20U && ch < 0x7FU) {
            if (line_len < (CLI_LINE_MAX - 1U)) {
                line_buf[line_len++] = (char)ch;
            }
        }
    }
}

static void poll_user_button(uint32_t now_ms, bool ignore_initial_hold)
{
    static bool raw_prev;
    static bool debounced_pressed;
    static bool long_handled;
    static uint32_t last_change_ms;
    static uint32_t press_start_ms;
    static bool waiting_initial_release;
    bool raw_now = bsp_f407_button_pressed();

    if (ignore_initial_hold) {
        waiting_initial_release = true;
    }
    if (waiting_initial_release) {
        if (!raw_now) {
            waiting_initial_release = false;
        }
        return;
    }

    if (raw_now != raw_prev) {
        raw_prev = raw_now;
        last_change_ms = now_ms;
    }

    if ((uint32_t)(now_ms - last_change_ms) >= BUTTON_DEBOUNCE_MS &&
        raw_now != debounced_pressed) {
        debounced_pressed = raw_now;
        if (debounced_pressed) {
            press_start_ms = now_ms;
            long_handled = false;
        } else if (!long_handled) {
            /* Short press released */
            if (g_can_mode == CAN_OPERATING_SILENT_LOOPBACK) {
                trigger_next_loopback_fault(now_ms);
            } else {
                can_bus_health_t health;
                bxcan_get_health(&health);
                gateway_logger_report_bus_health(&g_logger, &health);
            }
        }
    }

    if (debounced_pressed && !long_handled &&
        (uint32_t)(now_ms - press_start_ms) >= BUTTON_LONG_PRESS_MS) {
        long_handled = true;
        switch_operating_mode((g_can_mode == CAN_OPERATING_NORMAL)
                                  ? CAN_OPERATING_SILENT_LOOPBACK
                                  : CAN_OPERATING_NORMAL);
    }
}

int main(void)
{
    uint32_t last_diag_tx_ms = 0U;
    uint32_t red_led_until_ms = 0U;
    uint32_t blue_led_until_ms = 0U;
    bool boot_button_held;
    bxcan_status_t can_st;

    bsp_f407_init();
    uart_dma_f407_init(bsp_f407_apb1_hz(), UART_CONSOLE_BAUDRATE);
    gateway_logger_init(&g_logger, uart_sink_adapter, NULL);

    /* Hold PA0 at power-on to boot directly into 1-board SILENT_LOOPBACK mode */
    boot_button_held = bsp_f407_button_pressed();
    g_can_mode = boot_button_held
                     ? CAN_OPERATING_SILENT_LOOPBACK
                     : CAN_OPERATING_NORMAL;

    can_st = bxcan_init_500k(bsp_f407_apb1_hz(), g_can_mode, bsp_f407_millis);
    /* Filter Bank 0: ID 0x100 with mask 0x7FE accepts 0x100 and 0x101 only */
    (void)bxcan_configure_filter_std_mask(0U, 0x100U, 0x7FEU);

    print_banner();
    if (can_st != BXCAN_OK) {
        uart_dma_f407_puts("FAULT   can: bxCAN startup handshake timeout\r\n");
        bsp_f407_led_set(F407_LED_RED, true);
    }
    if (boot_button_held) {
        poll_user_button(bsp_f407_millis(), true);
    }

    for (;;) {
        uint32_t now_ms = bsp_f407_millis();
        can_frame_t rx_frame;
        can_bus_health_t health;

        if (g_can_mode == CAN_OPERATING_SILENT_LOOPBACK) {
            run_loopback_synthetic_ecu(now_ms);
        }

        /* 1. Drain ISR-populated lock-free CAN RX ring buffer */
        while (bxcan_receive(&rx_frame)) {
            if (rx_frame.dlc == TELEMETRY_CAN_DLC &&
                gateway_logger_receive_can(&g_logger,
                                           rx_frame.std_id,
                                           rx_frame.data,
                                           rx_frame.timestamp_ms)) {
                uint32_t flags = g_logger.monitor.fault_flags;
                if ((flags & (GATEWAY_FAULT_CRC |
                              GATEWAY_FAULT_RANGE |
                              GATEWAY_FAULT_COUNTER)) != 0U) {
                    red_led_until_ms = now_ms + RED_FAULT_LATCH_MS;
                } else {
                    bsp_f407_led_toggle(F407_LED_GREEN);
                }
            }
        }

        /* 2. Periodic protocol timeout monitor */
        gateway_logger_tick(&g_logger, now_ms);

        /* 3. Publish 0x200 GATEWAY_DIAGNOSTICS every 500 ms */
        if ((uint32_t)(now_ms - last_diag_tx_ms) >=
            TELEMETRY_PERIOD_GATEWAY_DIAG_MS) {
            uint8_t diag_frame[TELEMETRY_CAN_DLC];
            last_diag_tx_ms = now_ms;
            gateway_logger_build_diagnostics(&g_logger, diag_frame);
            (void)bxcan_transmit_std(TELEMETRY_CAN_ID_GATEWAY_DIAG,
                                     diag_frame,
                                     TELEMETRY_CAN_DLC);
            blue_led_until_ms = now_ms + 80U;
        }

        /* 4. Update Discovery diagnostic LEDs from live protocol & silicon state */
        bxcan_get_health(&health);
        bsp_f407_led_set(
            F407_LED_ORANGE,
            ((g_logger.monitor.fault_flags &
              (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT)) != 0U) ||
                health.error_warning || health.error_passive);

        bsp_f407_led_set(
            F407_LED_RED,
            health.bus_off || ((int32_t)(now_ms - red_led_until_ms) < 0));

        if (g_can_mode == CAN_OPERATING_SILENT_LOOPBACK) {
            bsp_f407_led_set(F407_LED_BLUE, ((now_ms / 250U) % 2U) == 0U);
        } else {
            bsp_f407_led_set(F407_LED_BLUE,
                             ((int32_t)(now_ms - blue_led_until_ms) < 0));
        }

        /* 5. Poll PA0 button and non-blocking FTDI232 UART CLI */
        poll_user_button(now_ms, false);
        poll_uart_cli(now_ms);
    }
}
