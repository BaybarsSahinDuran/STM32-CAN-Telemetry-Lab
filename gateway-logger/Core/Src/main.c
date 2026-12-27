/*
 * STM32F407 Discovery — CAN Gateway & Diagnostic Logger Firmware
 *
 * Hardware Mapping:
 *   CAN1   : PD0 (RX, internal pull-up), PD1 (TX) @ 500 kbit/s (AF9, P2 header)
 *   USART2 : PA2 (TX), PA3 (RX) @ 115200 8N1 via DMA1_Stream6 (FTDI232 console)
 *   LEDs   : PD12 Green  toggles per valid frame, off while telemetry is missing
 *            PD13 Orange on during timeouts and CAN error warning/passive
 *            PD14 Red    250 ms pulse per faulty frame; solid while CAN is down
 *                        (init failed, bus never idle, or Bus-Off)
 *            PD15 Blue   80 ms pulse per queued 0x200, 2 Hz blink in loopback
 *   Button : PA0 Blue User Button
 *            - Hold at boot or Long-press (>=1.2s): Toggle NORMAL <-> SILENT_LOOPBACK
 *            - Short-press (<1.2s): Inject fault (in Loopback) or print status report
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp_f407.h"
#include "bxcan_driver.h"
#include "gateway_logger.h"
#include "system_guard.h"
#include "telemetry_protocol.h"
#include "uart_dma_f407.h"

#define UART_CONSOLE_BAUDRATE     115200UL
#define BUTTON_DEBOUNCE_MS        30U
#define BUTTON_LONG_PRESS_MS      1200U
#define RED_FAULT_PULSE_MS        250U
#define BLUE_DIAG_PULSE_MS        80U
/* Longer than both GATEWAY_TIMEOUT_MS and GATEWAY_ECU_STATUS_TIMEOUT_MS */
#define TIMEOUT_INJECT_PAUSE_MS   650U
#define CLI_LINE_MAX              64U
/* The longest reply, "status" with a crash report, is below this */
#define CLI_REPLY_MAX             1280U
/* The 1 KB boot report needs about 90 ms at 115200 baud */
#define REPORT_FLUSH_TIMEOUT_MS   200U
/* Lets the announcement leave the UART before a deliberate crash */
#define CRASH_TEST_DELAY_MS       50U
#define GATEWAY_ELF_NAME          "gateway_logger_f407vg.elf"

typedef enum {
    INJECT_NONE = 0,
    INJECT_CRC,
    INJECT_COUNTER_SKIP,
    INJECT_COOLANT_RANGE,
    INJECT_BATTERY_RANGE,
    INJECT_TIMEOUT_PAUSE
} loopback_fault_t;

/* Expires permanently, so it cannot re-trigger when the tick wraps around */
typedef struct {
    bool active;
    uint32_t start_ms;
    uint32_t duration_ms;
} one_shot_t;

static gateway_logger_t g_logger;
static const system_guard_boot_t *g_boot_info;
static can_operating_mode_t g_can_mode = CAN_OPERATING_NORMAL;
static bool g_can_running;       /* bxCAN is configured in g_can_mode */
static bool g_can_sync_pending;  /* Report once when the bus is finally idle */

/* Synthetic ECU state used only when running in 1-board SILENT_LOOPBACK mode */
static uint8_t g_sim_pt_counter;
static uint8_t g_sim_st_counter;
static one_shot_t g_sim_pause;
static loopback_fault_t g_pending_fault = INJECT_NONE;
static uint8_t g_next_button_fault_idx;

static void one_shot_start(one_shot_t *timer,
                           uint32_t now_ms,
                           uint32_t duration_ms)
{
    timer->active = true;
    timer->start_ms = now_ms;
    timer->duration_ms = duration_ms;
}

static bool one_shot_active(one_shot_t *timer, uint32_t now_ms)
{
    if (timer->active &&
        (uint32_t)(now_ms - timer->start_ms) >= timer->duration_ms) {
        timer->active = false;
    }
    return timer->active;
}

static bool loopback_running(void)
{
    return g_can_running && g_can_mode == CAN_OPERATING_SILENT_LOOPBACK;
}

static void uart_sink_adapter(const char *data, size_t length, void *user_ctx)
{
    (void)user_ctx;
    (void)uart_dma_f407_write(data, length);
}

static void print_u32(uint32_t value)
{
    char digits[11];
    size_t pos = sizeof(digits) - 1U;

    digits[pos] = '\0';
    do {
        digits[--pos] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    uart_dma_f407_puts(&digits[pos]);
}

static void print_board_status(void)
{
    if (bsp_f407_using_hse()) {
        uart_dma_f407_puts("INFO    clock=HSE (8 MHz crystal)");
    } else {
        uart_dma_f407_puts("WARN    clock=HSI fallback (crystal did not start), "
                           "not accurate enough for a real CAN bus");
    }
    uart_dma_f407_puts(" uart_tx_dropped=");
    print_u32(uart_dma_f407_tx_drops());
    uart_dma_f407_puts(" bytes\r\n");
}

static void print_reset_cause(void)
{
    bool abnormal = g_boot_info->cause == RESET_CAUSE_CRASH ||
                    g_boot_info->cause == RESET_CAUSE_WATCHDOG ||
                    g_boot_info->cause == RESET_CAUSE_BROWNOUT;

    uart_dma_f407_puts(abnormal ? "WARN    last_reset=" : "INFO    last_reset=");
    uart_dma_f407_puts(reset_cause_name(g_boot_info->cause));
    uart_dma_f407_puts(" rcc_csr=");
    crash_print_hex32(uart_dma_f407_puts, g_boot_info->reset_flags);
    uart_dma_f407_puts("\r\n");
}

static void print_crash_report(void)
{
    if (g_boot_info->crash_valid) {
        crash_record_print(&g_boot_info->crash, GATEWAY_ELF_NAME, uart_dma_f407_puts);
    }
}

/* Waits until the text is out, in case the same crash follows at once */
static void flush_uart(void)
{
    uint32_t start_ms = bsp_f407_millis();

    while (uart_dma_f407_tx_free() < UART_DMA_TX_RING_SIZE &&
           (uint32_t)(bsp_f407_millis() - start_ms) < REPORT_FLUSH_TIMEOUT_MS) {
    }
}

static void print_status(void)
{
    can_bus_health_t health;

    bxcan_get_health(&health);
    gateway_logger_report_bus_health(&g_logger, &health);
    if (!g_can_running) {
        uart_dma_f407_puts("FAULT   can: not running, type 'normal' or 'loopback' to retry\r\n");
    }
    print_board_status();
    print_reset_cause();
    print_crash_report();
}

static void print_banner(void)
{
    uart_dma_f407_puts(
        "\r\n============================================================\r\n"
        " STM32F407 Discovery - CAN Telemetry Gateway & Logger\r\n"
        " CAN1: PD0(RX)/PD1(TX) 500 kbit/s | USART2: PA2/PA3 DMA\r\n"
        " Commands: help | status | loopback | normal | clear\r\n"
        " Loopback: inject crc | inject range | inject skip\r\n"
        "           inject battery | inject timeout\r\n"
        " Reset demo: crash test | hang test\r\n"
        "============================================================\r\n");
}

/* Leaves g_can_mode unchanged unless the hardware really adopted the mode. */
static bxcan_status_t start_can(can_operating_mode_t mode)
{
    bxcan_status_t st;

    if (g_can_running) {
        st = bxcan_set_mode(bsp_f407_apb1_hz(), mode, bsp_f407_millis);
    } else {
        st = bxcan_init_500k(bsp_f407_apb1_hz(), mode, bsp_f407_millis);
    }
    /* Filter Bank 0: ID 0x100 with mask 0x7FE accepts 0x100 and 0x101 only */
    (void)bxcan_configure_filter_std_mask(0U, 0x100U, 0x7FEU);

    g_can_running = (st == BXCAN_OK) || (st == BXCAN_ERR_START_TIMEOUT);
    g_can_sync_pending = (st == BXCAN_ERR_START_TIMEOUT);
    if (g_can_running) {
        g_can_mode = mode;
    }
    return st;
}

static void report_can_start(bxcan_status_t st)
{
    if (!g_can_running) {
        uart_dma_f407_puts("FAULT   can: bxCAN did not enter the requested mode, CAN is stopped "
                           "(type 'normal' or 'loopback' to retry)\r\n");
        return;
    }

    if (g_can_mode == CAN_OPERATING_SILENT_LOOPBACK) {
        uart_dma_f407_puts("INFO    mode=SILENT_LOOPBACK (1-board hardware self-test active)\r\n");
    } else {
        uart_dma_f407_puts("INFO    mode=NORMAL (2-board transceiver bus; long-press PA0 for self-test)\r\n");
    }
    if (st == BXCAN_ERR_START_TIMEOUT) {
        uart_dma_f407_puts("WARN    can: bus is not idle, no frames until it is "
                           "(check transceiver, PD0 RX and CANH/CANL)\r\n");
    }
}

static void switch_operating_mode(can_operating_mode_t new_mode)
{
    bxcan_status_t st = start_can(new_mode);

    g_sim_pause.active = false;
    g_pending_fault = INJECT_NONE;
    if (g_can_running) {
        /* The handshake may take tens of ms, so sample the time after it */
        gateway_logger_init(&g_logger, uart_sink_adapter, NULL, bsp_f407_millis());
        bxcan_clear_counters();
    }
    report_can_start(st);
}

/* One pending fault at a time: a second request must not replace the first silently */
static void queue_fault(loopback_fault_t fault, const char *message)
{
    if (g_pending_fault != INJECT_NONE) {
        uart_dma_f407_puts("INFO    previous fault not sent yet, try again\r\n");
        return;
    }
    g_pending_fault = fault;
    uart_dma_f407_puts(message);
}

static void inject_timeout(uint32_t now_ms)
{
    one_shot_start(&g_sim_pause, now_ms, TIMEOUT_INJECT_PAUSE_MS);
    uart_dma_f407_puts("INJECT  pausing loopback TX for 650 ms (0x100 and 0x101 TIMEOUT)\r\n");
}

static void trigger_next_loopback_fault(uint32_t now_ms)
{
    if (g_pending_fault != INJECT_NONE) {
        uart_dma_f407_puts("INFO    previous fault not sent yet, try again\r\n");
        return;
    }

    switch (g_next_button_fault_idx % 5U) {
    case 0U:
        queue_fault(INJECT_CRC, "INJECT  next 0x100 frame -> corrupted CRC\r\n");
        break;
    case 1U:
        queue_fault(INJECT_COUNTER_SKIP, "INJECT  next 0x100 frame -> rolling counter skip (+2)\r\n");
        break;
    case 2U:
        queue_fault(INJECT_COOLANT_RANGE, "INJECT  next 0x100 frame -> coolant 168 C (out of range)\r\n");
        break;
    case 3U:
        queue_fault(INJECT_BATTERY_RANGE, "INJECT  next 0x101 frame -> battery 5.10 V (out of range)\r\n");
        break;
    default:
        inject_timeout(now_ms);
        break;
    }
    ++g_next_button_fault_idx;
}

static void run_loopback_synthetic_ecu(uint32_t now_ms)
{
    static uint32_t last_pt_ms;
    static uint32_t last_st_ms;
    uint8_t frame[TELEMETRY_CAN_DLC];

    if (one_shot_active(&g_sim_pause, now_ms)) {
        return;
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

static void run_crash_test(void)
{
    uint32_t start_ms = bsp_f407_millis();

    uart_dma_f407_puts("INFO    crash test: reading an invalid address, "
                       "the crash report follows after the reset\r\n");
    while ((uint32_t)(bsp_f407_millis() - start_ms) < CRASH_TEST_DELAY_MS) {
    }
    system_guard_crash_test();
}

static void handle_cli_command(const char *cmd, uint32_t now_ms)
{
    if (cmd[0] == '\0') {
        return;
    }

    if (strcmp(cmd, "help") == 0) {
        uart_dma_f407_puts(
            "CMD     status | loopback | normal | clear | in loopback: "
            "inject crc | inject range | inject skip | inject battery | inject timeout"
            " | reset demo: crash test | hang test\r\n");
    } else if (strcmp(cmd, "status") == 0) {
        print_status();
    } else if (strcmp(cmd, "loopback") == 0) {
        switch_operating_mode(CAN_OPERATING_SILENT_LOOPBACK);
    } else if (strcmp(cmd, "normal") == 0) {
        switch_operating_mode(CAN_OPERATING_NORMAL);
    } else if (strcmp(cmd, "clear") == 0) {
        gateway_monitor_reset_diagnostics(&g_logger.monitor);
        bxcan_clear_counters();
        uart_dma_f407_puts("INFO    diagnostic counters cleared\r\n");
    } else if (strncmp(cmd, "inject ", 7U) == 0 && !loopback_running()) {
        uart_dma_f407_puts("INFO    inject works only in loopback mode, nothing queued "
                           "(type 'loopback' first)\r\n");
    } else if (strcmp(cmd, "inject crc") == 0) {
        queue_fault(INJECT_CRC, "INJECT  queued CRC fault\r\n");
    } else if (strcmp(cmd, "inject range") == 0) {
        queue_fault(INJECT_COOLANT_RANGE, "INJECT  queued coolant range fault (168 C)\r\n");
    } else if (strcmp(cmd, "inject skip") == 0) {
        queue_fault(INJECT_COUNTER_SKIP, "INJECT  queued rolling counter skip\r\n");
    } else if (strcmp(cmd, "inject battery") == 0) {
        queue_fault(INJECT_BATTERY_RANGE, "INJECT  queued battery range fault (5.10 V)\r\n");
    } else if (strcmp(cmd, "inject timeout") == 0) {
        inject_timeout(now_ms);
    } else if (strcmp(cmd, "crash test") == 0) {
        run_crash_test();
    } else if (strcmp(cmd, "hang test") == 0) {
        uart_dma_f407_puts("INFO    hang test: main loop stopped, "
                           "the watchdog resets the board within 1.4 s\r\n");
        system_guard_hang_test();
    } else {
        uart_dma_f407_puts("INFO    unknown command (type 'help')\r\n");
    }
}

/*
 * At most one command per call: "normal" and "loopback" can block for 78 ms, so
 * a pasted list of them must not keep the main loop from refreshing the IWDG.
 * Commands wait until the whole reply fits into the UART ring.
 */
static void poll_uart_cli(uint32_t now_ms)
{
    static char line_buf[CLI_LINE_MAX];
    static size_t line_len;
    uint8_t ch;

    while (uart_dma_f407_tx_free() >= CLI_REPLY_MAX &&
           uart_dma_f407_read_byte(&ch)) {
        if (ch == (uint8_t)'\r' || ch == (uint8_t)'\n') {
            if (line_len > 0U) {
                line_buf[line_len] = '\0';
                line_len = 0U;
                handle_cli_command(line_buf, now_ms);
                return;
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
    static bool status_pending;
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
            if (loopback_running()) {
                trigger_next_loopback_fault(now_ms);
            } else {
                status_pending = true;
            }
        }
    }

    /* Like a CLI command: wait until the whole reply fits into the UART ring */
    if (status_pending && uart_dma_f407_tx_free() >= CLI_REPLY_MAX) {
        status_pending = false;
        print_status();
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
    one_shot_t red_pulse = {false, 0U, 0U};
    one_shot_t blue_pulse = {false, 0U, 0U};
    bool boot_button_held;
    bxcan_status_t can_st;

    g_boot_info = system_guard_boot();
    bsp_f407_init();
    uart_dma_f407_init(bsp_f407_apb1_hz(), UART_CONSOLE_BAUDRATE);

    /* Before anything that could crash again; the watchdog does not run yet */
    print_reset_cause();
    if (g_boot_info->crash_valid) {
        print_crash_report();
        flush_uart();
    }

    /* Hold PA0 at power-on to boot directly into 1-board SILENT_LOOPBACK mode */
    boot_button_held = bsp_f407_button_pressed();
    can_st = start_can(boot_button_held ? CAN_OPERATING_SILENT_LOOPBACK
                                        : CAN_OPERATING_NORMAL);
    gateway_logger_init(&g_logger, uart_sink_adapter, NULL, bsp_f407_millis());

    /* 0.6 KB, 1.4 KB with a crash report (host-tested): must stay below the 2048-byte UART TX ring */
    print_banner();
    print_board_status();
    report_can_start(can_st);
    if (boot_button_held) {
        poll_user_button(bsp_f407_millis(), true);
    }

    /* Last, because the boot steps above may block (crystal, CAN handshake) */
    if (!system_guard_start(bsp_f407_millis)) {
        uart_dma_f407_puts("WARN    watchdog: timeout not confirmed by the hardware\r\n");
    }

    for (;;) {
        uint32_t now_ms = bsp_f407_millis();
        can_frame_t rx_frame;
        can_bus_health_t health;
        uint32_t frame_faults;
        bool can_down;
        bool telemetry_missing;

        if (loopback_running()) {
            run_loopback_synthetic_ecu(now_ms);
        }

        /* 1. Drain ISR-populated lock-free CAN RX ring buffer */
        while (bxcan_receive(&rx_frame)) {
            frame_faults = GATEWAY_FAULT_NONE;
            if (rx_frame.dlc == TELEMETRY_CAN_DLC &&
                gateway_logger_receive_can(&g_logger,
                                           rx_frame.std_id,
                                           rx_frame.data,
                                           rx_frame.timestamp_ms,
                                           &frame_faults)) {
                if (frame_faults != GATEWAY_FAULT_NONE) {
                    one_shot_start(&red_pulse, now_ms, RED_FAULT_PULSE_MS);
                } else {
                    bsp_f407_led_toggle(F407_LED_GREEN);
                }
            }
        }

        /* ISR timestamps may be newer than the first sample: take the time again */
        now_ms = bsp_f407_millis();

        /* 2. Periodic protocol timeout monitor */
        gateway_logger_tick(&g_logger, now_ms);

        /* 3. Publish 0x200 GATEWAY_DIAGNOSTICS every 500 ms */
        if (g_can_running && (uint32_t)(now_ms - last_diag_tx_ms) >=
                                 TELEMETRY_PERIOD_GATEWAY_DIAG_MS) {
            uint8_t diag_frame[TELEMETRY_CAN_DLC];
            last_diag_tx_ms = now_ms;
            gateway_logger_build_diagnostics(&g_logger, diag_frame);
            if (bxcan_transmit_std(TELEMETRY_CAN_ID_GATEWAY_DIAG,
                                   diag_frame,
                                   TELEMETRY_CAN_DLC) == BXCAN_OK) {
                gateway_logger_ack_diagnostics(&g_logger);
                one_shot_start(&blue_pulse, now_ms, BLUE_DIAG_PULSE_MS);
            }
        }

        /* 4. Update Discovery diagnostic LEDs from live protocol & silicon state */
        bxcan_get_health(&health);
        if (g_can_sync_pending && health.synchronized) {
            g_can_sync_pending = false;
            uart_dma_f407_puts("INFO    can: bus is idle now, bxCAN synchronized\r\n");
        }

        can_down = !g_can_running || !health.synchronized || health.bus_off;
        telemetry_missing =
            (g_logger.monitor.fault_flags &
             (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT)) != 0U;

        bsp_f407_led_set(F407_LED_ORANGE,
                         telemetry_missing ||
                             health.error_warning || health.error_passive);

        bsp_f407_led_set(F407_LED_RED,
                         one_shot_active(&red_pulse, now_ms) || can_down);

        /* The toggle may have stopped in the ON state */
        if (can_down || telemetry_missing) {
            bsp_f407_led_set(F407_LED_GREEN, false);
        }

        if (loopback_running()) {
            bsp_f407_led_set(F407_LED_BLUE, ((now_ms / 250U) % 2U) == 0U);
        } else {
            bsp_f407_led_set(F407_LED_BLUE,
                             one_shot_active(&blue_pulse, now_ms));
        }

        /* 5. Poll PA0 button and non-blocking FTDI232 UART CLI */
        poll_user_button(now_ms, false);
        poll_uart_cli(now_ms);

        /* 6. The only watchdog refresh: a full pass, and the tick is alive */
        system_guard_refresh(bsp_f407_millis());
    }
}
