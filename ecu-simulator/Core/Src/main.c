/*
 * STM32F103 (C6 Low-Density & C8 Medium-Density) — CAN ECU Simulator Firmware
 *
 * Hardware Mapping (BluePill):
 *   CAN1 : PB8 (CAN_RX, internal pull-up) / PB9 (CAN_TX, AF PP) @ 500 kbit/s
 *          (Remapped so PA11/PA12 remain free for Micro-USB power/bootloader)
 *   PC13 : Onboard active-low diagnostic LED:
 *          - 100 ms blink (5 Hz): Healthy CAN TX + Gateway 0x200 heartbeat seen
 *          - 250 ms blink (2 Hz): Healthy CAN TX (no Gateway 0x200 seen yet)
 *          - 900 ms slow blink  : Waiting for CAN peer ACK (TEC/REC warning)
 *          - Double-strobe      : Bus-Off state
 *   PB12 : Touch briefly to GND to inject next fault (CRC/Skip/Range/Timeout)
 *   PB13 : Jumper to GND at boot to start in 1-board SILENT_LOOPBACK self-test
 */
#include <stdbool.h>
#include <stdint.h>

#include "bsp_f103.h"
#include "bxcan_driver.h"
#include "ecu_simulator.h"
#include "telemetry_protocol.h"

#define FAULT_PIN_DEBOUNCE_MS      30U
#define GATEWAY_HEARTBEAT_FRESH_MS 1500U

static ecu_simulator_t g_ecu;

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

static void update_diagnostic_led(uint32_t now_ms,
                                  can_operating_mode_t mode,
                                  const can_bus_health_t *health)
{
    static uint32_t last_toggle_ms;
    uint32_t interval_ms;
    bool gateway_alive =
        g_ecu.has_gateway_diag &&
        ((uint32_t)(now_ms - g_ecu.last_gateway_diag_rx_ms) <=
         GATEWAY_HEARTBEAT_FRESH_MS);

    if (health->bus_off) {
        /* Rapid double-strobe pattern during Bus-Off */
        uint32_t phase = now_ms % 600U;
        bool on = (phase < 60U) || (phase >= 140U && phase < 200U);
        bsp_f103_led_set(on);
        return;
    }

    if (health->error_passive || health->error_warning) {
        interval_ms = 900U; /* Waiting for peer transceiver ACK on bus */
    } else if (gateway_alive || mode == CAN_OPERATING_SILENT_LOOPBACK) {
        interval_ms = 100U; /* Full bidirectional bus or loopback active */
    } else {
        interval_ms = 250U; /* Transmitting cleanly */
    }

    if ((uint32_t)(now_ms - last_toggle_ms) >= interval_ms) {
        last_toggle_ms = now_ms;
        bsp_f103_led_toggle();
    }
}

int main(void)
{
    can_operating_mode_t mode;

    bsp_f103_init();
    ecu_simulator_init(&g_ecu);

    mode = bsp_f103_loopback_jumper_active()
               ? CAN_OPERATING_SILENT_LOOPBACK
               : CAN_OPERATING_NORMAL;

    (void)bxcan_init_500k(bsp_f103_apb1_hz(), mode, bsp_f103_millis);

    if (mode == CAN_OPERATING_SILENT_LOOPBACK) {
        /* Accept own 0x100/0x101 frames in self-test loopback mode */
        (void)bxcan_configure_filter_std_mask(0U, 0x100U, 0x7FEU);
    } else {
        /* Accept 0x200 GATEWAY_DIAGNOSTICS heartbeat from F407 Gateway */
        (void)bxcan_configure_filter_std_mask(
            0U, TELEMETRY_CAN_ID_GATEWAY_DIAG, 0x7FFU);
    }

    for (;;) {
        uint32_t now_ms = bsp_f103_millis();
        can_frame_t rx_frame;
        can_bus_health_t health;

        ecu_simulator_step(&g_ecu, now_ms);

        while (bxcan_receive(&rx_frame)) {
            ecu_simulator_on_can_rx(&g_ecu,
                                    rx_frame.std_id,
                                    rx_frame.data,
                                    rx_frame.dlc,
                                    rx_frame.timestamp_ms);
        }

        poll_fault_trigger_pin(now_ms);
        bxcan_get_health(&health);
        update_diagnostic_led(now_ms, mode, &health);
    }
}
