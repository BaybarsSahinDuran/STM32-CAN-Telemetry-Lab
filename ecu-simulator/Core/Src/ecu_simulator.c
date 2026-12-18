#include "ecu_simulator.h"

#include <string.h>

#include "bxcan_driver.h"

/* Integer triangle wave helper in [0, amplitude] over period_ms */
static uint32_t triangle_wave_u32(uint32_t now_ms,
                                  uint32_t period_ms,
                                  uint32_t amplitude)
{
    uint32_t half = period_ms / 2U;
    uint32_t phase;

    if (half == 0U) {
        return 0U;
    }
    phase = now_ms % period_ms;
    if (phase <= half) {
        return (phase * amplitude) / half;
    }
    return ((period_ms - phase) * amplitude) / half;
}

void ecu_simulator_init(ecu_simulator_t *ecu)
{
    if (ecu == NULL) {
        return;
    }
    memset(ecu, 0, sizeof(*ecu));
    ecu->latest_coolant_c = 78;
}

void ecu_simulator_trigger_next_fault(ecu_simulator_t *ecu, uint32_t now_ms)
{
    if (ecu == NULL) {
        return;
    }

    switch (ecu->fault_cycle_index % 5U) {
    case 0U:
        ecu->pending_fault = ECU_FAULT_INJECT_CRC;
        break;
    case 1U:
        ecu->pending_fault = ECU_FAULT_INJECT_COUNTER_SKIP;
        break;
    case 2U:
        ecu->pending_fault = ECU_FAULT_INJECT_COOLANT_RANGE;
        break;
    case 3U:
        ecu->pending_fault = ECU_FAULT_INJECT_BATTERY_RANGE;
        break;
    default:
        ecu->pause_tx_until_ms = now_ms + 360U;
        ecu->pending_fault = ECU_FAULT_INJECT_NONE;
        break;
    }
    ++ecu->fault_cycle_index;
}

void ecu_simulator_step(ecu_simulator_t *ecu, uint32_t now_ms)
{
    uint8_t frame[TELEMETRY_CAN_DLC];

    if (ecu == NULL) {
        return;
    }

    if (ecu->pause_tx_until_ms != 0U) {
        if ((int32_t)(now_ms - ecu->pause_tx_until_ms) < 0) {
            return;
        }
        ecu->pause_tx_until_ms = 0U;
    }

    /* 1. 0x100 TELEMETRY_POWERTRAIN every 20 ms */
    if ((uint32_t)(now_ms - ecu->last_powertrain_tx_ms) >=
        TELEMETRY_PERIOD_POWERTRAIN_MS) {
        uint32_t speed_wave = triangle_wave_u32(now_ms, 18000U, 1450U);
        uint32_t gear_saw = ((now_ms % 4500U) * 3400U) / 4500U;
        uint32_t warmup = now_ms / 1000U;
        int16_t coolant = (warmup < 16U) ? (int16_t)(78U + warmup) : 94;
        telemetry_powertrain_t pt;

        ecu->last_powertrain_tx_ms = now_ms;

        if (ecu->pending_fault == ECU_FAULT_INJECT_COUNTER_SKIP) {
            ecu->powertrain_counter = (uint8_t)(ecu->powertrain_counter + 2U);
            ecu->pending_fault = ECU_FAULT_INJECT_NONE;
        }

        pt.rpm = (uint16_t)(1100U + gear_saw + (speed_wave / 3U));
        if (pt.rpm > 6800U) {
            pt.rpm = 6800U;
        }
        pt.speed_deci_kph = (uint16_t)(120U + speed_wave);
        pt.coolant_c = coolant;
        pt.throttle_percent = (uint8_t)(12U + triangle_wave_u32(now_ms, 6000U, 72U));
        pt.rolling_counter = ecu->powertrain_counter++;

        ecu->latest_coolant_c = pt.coolant_c;

        if (ecu->pending_fault == ECU_FAULT_INJECT_COOLANT_RANGE) {
            pt.coolant_c = 168;
            ecu->pending_fault = ECU_FAULT_INJECT_NONE;
        }

        telemetry_encode_powertrain(&pt, frame);
        if (ecu->pending_fault == ECU_FAULT_INJECT_CRC) {
            frame[0] ^= 0x5AU;
            ecu->pending_fault = ECU_FAULT_INJECT_NONE;
        }

        if (bxcan_transmit_std(TELEMETRY_CAN_ID_POWERTRAIN,
                               frame,
                               TELEMETRY_CAN_DLC) != BXCAN_OK) {
            ecu->tx_drop_latched = true;
        }
    }

    /* 2. 0x101 ECU_STATUS every 100 ms */
    if ((uint32_t)(now_ms - ecu->last_status_tx_ms) >=
        TELEMETRY_PERIOD_ECU_STATUS_MS) {
        uint8_t flags = ECU_STATUS_FLAG_NONE;
        telemetry_ecu_status_t st;

        ecu->last_status_tx_ms = now_ms;

        if (ecu->latest_coolant_c >= 105) {
            flags |= ECU_STATUS_FLAG_OVERHEAT_WARN;
        }
        if (ecu->tx_drop_latched) {
            flags |= ECU_STATUS_FLAG_CAN_TX_DROP;
            ecu->tx_drop_latched = false;
        }

        st.state = ((flags & ECU_STATUS_FLAG_OVERHEAT_WARN) != 0U)
                       ? ECU_STATE_DERATED
                       : ECU_STATE_RUNNING;
        st.status_flags = flags;
        st.battery_mv = (uint16_t)(13850U + triangle_wave_u32(now_ms, 5000U, 300U));
        st.uptime_sec = (uint16_t)(now_ms / 1000U);
        st.rolling_counter = ecu->status_counter++;

        if (ecu->pending_fault == ECU_FAULT_INJECT_BATTERY_RANGE) {
            st.battery_mv = 5100U;
            ecu->pending_fault = ECU_FAULT_INJECT_NONE;
        }

        telemetry_encode_ecu_status(&st, frame);
        if (bxcan_transmit_std(TELEMETRY_CAN_ID_ECU_STATUS,
                               frame,
                               TELEMETRY_CAN_DLC) != BXCAN_OK) {
            ecu->tx_drop_latched = true;
        }
    }
}

void ecu_simulator_on_can_rx(ecu_simulator_t *ecu,
                             uint16_t std_id,
                             const uint8_t *data,
                             uint8_t dlc,
                             uint32_t now_ms)
{
    telemetry_gateway_diagnostics_t diag;

    if (ecu == NULL || data == NULL || dlc != TELEMETRY_CAN_DLC) {
        return;
    }

    if (std_id == TELEMETRY_CAN_ID_GATEWAY_DIAG &&
        telemetry_decode_gateway_diagnostics(data, &diag) == TELEMETRY_OK) {
        ecu->latest_gateway_diag = diag;
        ecu->last_gateway_diag_rx_ms = now_ms;
        ecu->has_gateway_diag = true;
    }
}
