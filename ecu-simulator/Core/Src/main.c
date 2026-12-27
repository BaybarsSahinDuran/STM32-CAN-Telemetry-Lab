/*
 * STM32F103 (C6 Low-Density & C8 Medium-Density) — CAN ECU Simulator Firmware
 *
 * Hardware Mapping (BluePill):
 *   CAN1 : PB8 (CAN_RX, internal pull-up) / PB9 (CAN_TX, AF PP) @ 500 kbit/s
 *          (Remapped so PA11/PA12 remain free for Micro-USB power/bootloader)
 *   PC13 : Onboard active-low diagnostic LED, highest priority first
 *          (flash groups repeat every 1.2 s):
 *          - on with short gaps : First 3.6 s after a watchdog reset (1 gap per
 *                                 1.2 s) or a crash (2 gaps); then as below
 *          - 2 flashes          : Bus-Off state
 *          - 3 flashes          : CAN not running (init failed, bus never idle,
 *                                 or self-test frames not coming back)
 *          - 1 flash            : HSI clock fallback in NORMAL mode; bit timing is
 *                                 too inaccurate for a real bus (check crystal)
 *          - 900 ms slow blink  : Waiting for CAN peer ACK (TEC/REC warning)
 *          - 100 ms blink (5 Hz): Gateway 0x200 heartbeat seen, or self-test OK
 *          - 250 ms blink (2 Hz): Healthy CAN TX (no Gateway 0x200 seen yet)
 *   PB12 : Touch briefly to GND for the next demo step (CRC, counter skip, coolant
 *          range, battery range, TX pause, overheat, low battery)
 *   PB13 : Jumper to GND at boot to start in 1-board SILENT_LOOPBACK self-test
 */
#include <stdbool.h>
#include <stdint.h>

#include "bsp_f103.h"
#include "bxcan_driver.h"
#include "ecu_simulator.h"
#include "system_guard.h"
#include "telemetry_protocol.h"

#define FAULT_PIN_DEBOUNCE_MS      30U
#define GATEWAY_HEARTBEAT_FRESH_MS 1500U
#define SELF_TEST_FRESH_MS         300U

#define LED_FLASH_CYCLE_MS 1200U
#define LED_FLASH_SLOT_MS  250U
#define LED_FLASH_ON_MS    100U
#define LED_RESET_CODE_MS  (3U * LED_FLASH_CYCLE_MS)

typedef struct {
    uint32_t last_rx_ms;
    bool seen;
} rx_stamp_t;

static ecu_simulator_t g_ecu;

/* Own frames received back in SILENT_LOOPBACK */
static rx_stamp_t g_self_powertrain;
static rx_stamp_t g_self_status;

static void note_self_test_frame(const can_frame_t *frame)
{
    rx_stamp_t *stamp;

    if (frame->std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
        stamp = &g_self_powertrain;
    } else if (frame->std_id == TELEMETRY_CAN_ID_ECU_STATUS) {
        stamp = &g_self_status;
    } else {
        return;
    }
    stamp->last_rx_ms = frame->timestamp_ms;
    stamp->seen = true;
}

static bool is_fresh(const rx_stamp_t *stamp, uint32_t now_ms)
{
    return stamp->seen &&
           ((uint32_t)(now_ms - stamp->last_rx_ms) <= SELF_TEST_FRESH_MS);
}

static void poll_fault_trigger_pin(uint32_t now_ms)
{
    static bool raw_prev;
    static bool debounced_active;
    static uint32_t last_change_ms;
    bool raw_now = bsp_f103_fault_pin_active();

    if (raw_now != raw_prev) {
        raw_prev = raw_now;
        last_change_ms = now_ms;
    }

    if ((uint32_t)(now_ms - last_change_ms) >= FAULT_PIN_DEBOUNCE_MS &&
        raw_now != debounced_active) {
        debounced_active = raw_now;
        if (debounced_active) {
            ecu_simulator_trigger_next_fault(&g_ecu, now_ms);
        }
    }
}

static bool led_flash_group(uint32_t elapsed_ms, uint32_t flashes)
{
    uint32_t phase = elapsed_ms % LED_FLASH_CYCLE_MS;

    return (phase / LED_FLASH_SLOT_MS) < flashes &&
           (phase % LED_FLASH_SLOT_MS) < LED_FLASH_ON_MS;
}

/* Inverted flash groups, so they cannot be confused with the CAN codes */
static bool show_reset_code(uint32_t now_ms, reset_cause_t cause)
{
    static bool finished; /* Keeps it from returning when the tick wraps */
    uint32_t gaps;

    if (cause == RESET_CAUSE_WATCHDOG) {
        gaps = 1U;
    } else if (cause == RESET_CAUSE_CRASH) {
        gaps = 2U;
    } else {
        return false;
    }
    if (finished || now_ms >= LED_RESET_CODE_MS) {
        finished = true;
        return false;
    }
    /* Half a cycle late: starts lit, so even a fast crash loop is visible */
    bsp_f103_led_set(!led_flash_group(now_ms + (LED_FLASH_CYCLE_MS / 2U), gaps));
    return true;
}

static void update_diagnostic_led(uint32_t now_ms,
                                  can_operating_mode_t mode,
                                  bool can_started,
                                  const can_bus_health_t *health)
{
    uint32_t flashes = 0U;
    uint32_t interval_ms;
    bool loopback = (mode == CAN_OPERATING_SILENT_LOOPBACK);
    bool gateway_alive =
        g_ecu.has_gateway_diag &&
        ((uint32_t)(now_ms - g_ecu.last_gateway_diag_rx_ms) <=
         GATEWAY_HEARTBEAT_FRESH_MS);

    if (health->bus_off) {
        flashes = 2U;
    } else if (!can_started || !health->synchronized ||
               (loopback && !(is_fresh(&g_self_powertrain, now_ms) &&
                              is_fresh(&g_self_status, now_ms)))) {
        flashes = 3U;
    } else if (!loopback && !bsp_f103_using_hse()) {
        flashes = 1U;
    }

    if (flashes != 0U) {
        bsp_f103_led_set(led_flash_group(now_ms, flashes));
        return;
    }

    if (health->error_passive || health->error_warning) {
        interval_ms = 900U; /* Waiting for peer transceiver ACK on bus */
    } else if (gateway_alive || loopback) {
        interval_ms = 100U; /* Full bidirectional bus or loopback active */
    } else {
        interval_ms = 250U; /* Transmitting cleanly */
    }

    bsp_f103_led_set(((now_ms / interval_ms) % 2U) == 0U);
}

int main(void)
{
    can_operating_mode_t mode;
    bxcan_status_t can_st;
    bool can_started;
    reset_cause_t reset_cause = system_guard_boot()->cause;

    bsp_f103_init();
    ecu_simulator_init(&g_ecu);

    mode = bsp_f103_loopback_jumper_active()
               ? CAN_OPERATING_SILENT_LOOPBACK
               : CAN_OPERATING_NORMAL;

    can_st = bxcan_init_500k(bsp_f103_apb1_hz(), mode, bsp_f103_millis);
    /* After a start timeout the hardware still joins once the bus is idle */
    can_started = (can_st == BXCAN_OK) || (can_st == BXCAN_ERR_START_TIMEOUT);

    if (mode == CAN_OPERATING_SILENT_LOOPBACK) {
        /* Accept own 0x100/0x101 frames in self-test loopback mode */
        (void)bxcan_configure_filter_std_mask(0U, 0x100U, 0x7FEU);
    } else {
        /* Accept 0x200 GATEWAY_DIAGNOSTICS heartbeat from F407 Gateway */
        (void)bxcan_configure_filter_std_mask(
            0U, TELEMETRY_CAN_ID_GATEWAY_DIAG, 0x7FFU);
    }

    /* Last, because the boot steps above may block (crystal, CAN handshake) */
    (void)system_guard_start(bsp_f103_millis);

    for (;;) {
        uint32_t now_ms = bsp_f103_millis();
        can_frame_t rx_frame;
        can_bus_health_t health;

        ecu_simulator_step(&g_ecu, now_ms);

        while (bxcan_receive(&rx_frame)) {
            note_self_test_frame(&rx_frame);
            ecu_simulator_on_can_rx(&g_ecu,
                                    rx_frame.std_id,
                                    rx_frame.data,
                                    rx_frame.dlc,
                                    rx_frame.timestamp_ms);
        }

        /* RX timestamps come from the ISR and may be newer than the first sample */
        now_ms = bsp_f103_millis();
        poll_fault_trigger_pin(now_ms);
        bxcan_get_health(&health);
        if (!show_reset_code(now_ms, reset_cause)) {
            update_diagnostic_led(now_ms, mode, can_started, &health);
        }

        /* The only watchdog refresh: a full pass, and the tick is alive */
        system_guard_refresh(bsp_f103_millis());
    }
}
