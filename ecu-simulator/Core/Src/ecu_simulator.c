#include "ecu_simulator.h"

#include <string.h>

#include "bxcan_driver.h"

#define FAULT_CYCLE_LENGTH 7U
#define EPISODE_SCALE      1000U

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

/* A running episode is not restarted, so the signal never jumps */
static void episode_start(ecu_episode_t *episode, uint32_t now_ms)
{
    if (!episode->active) {
        episode->start_ms = now_ms;
        episode->active = true;
    }
}

/* Blends base towards extreme and back while the episode is active */
static int32_t episode_apply(ecu_episode_t *episode,
                             uint32_t now_ms,
                             uint32_t duration_ms,
                             int32_t base,
                             int32_t extreme)
{
    uint32_t elapsed_ms = now_ms - episode->start_ms;
    int32_t weight;

    if (!episode->active) {
        return base;
    }
    if (elapsed_ms >= duration_ms) {
        episode->active = false;
        return base;
    }
    weight = (int32_t)triangle_wave_u32(elapsed_ms, duration_ms, EPISODE_SCALE);
    return base + (((extreme - base) * weight) / (int32_t)EPISODE_SCALE);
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

    switch (ecu->fault_cycle_index) {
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
    case 4U:
        ecu->pause_tx_until_ms = now_ms + ECU_TX_PAUSE_MS;
        ecu->tx_paused = true;
        ecu->pending_fault = ECU_FAULT_INJECT_NONE;
        break;
    case 5U:
        episode_start(&ecu->overheat_episode, now_ms);
        break;
    default:
        episode_start(&ecu->low_battery_episode, now_ms);
        break;
    }
    ecu->fault_cycle_index =
        (uint8_t)((ecu->fault_cycle_index + 1U) % FAULT_CYCLE_LENGTH);
}

static void update_uptime(ecu_simulator_t *ecu, uint32_t now_ms)
{
    uint32_t seconds = (uint32_t)(now_ms - ecu->uptime_mark_ms) / 1000U;

    ecu->uptime_sec += seconds;
    ecu->uptime_mark_ms += seconds * 1000U;
}

void ecu_simulator_step(ecu_simulator_t *ecu, uint32_t now_ms)
{
    uint8_t frame[TELEMETRY_CAN_DLC];

    if (ecu == NULL) {
        return;
    }

    if (!ecu->started) {
        ecu->started = true;
        ecu->start_ms = now_ms;
    }
    update_uptime(ecu, now_ms); /* The mark starts at 0, the tick value at reset */

    /* Latched so INIT cannot return when the 32-bit tick wraps */
    if ((uint32_t)(now_ms - ecu->start_ms) >= ECU_INIT_DURATION_MS) {
        ecu->init_complete = true;
    }

    if (ecu->tx_paused) {
        if ((int32_t)(now_ms - ecu->pause_tx_until_ms) < 0) {
            return;
        }
        ecu->tx_paused = false;
    }

    /* 1. 0x100 TELEMETRY_POWERTRAIN every 20 ms */
    if ((uint32_t)(now_ms - ecu->last_powertrain_tx_ms) >=
        TELEMETRY_PERIOD_POWERTRAIN_MS) {
        uint32_t speed_wave = triangle_wave_u32(now_ms, 18000U, 1450U);
        uint32_t gear_saw = ((now_ms % 4500U) * 3400U) / 4500U;
        uint32_t warmup = ecu->uptime_sec;
        int32_t coolant = (warmup < 16U) ? (int32_t)(78U + warmup) : 94;
        ecu_fault_inject_t injected = ECU_FAULT_INJECT_NONE;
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
        pt.coolant_c = (int16_t)episode_apply(&ecu->overheat_episode,
                                              now_ms,
                                              ECU_OVERHEAT_EPISODE_MS,
                                              coolant,
                                              ECU_OVERHEAT_PEAK_C);
        pt.throttle_percent = (uint8_t)(12U + triangle_wave_u32(now_ms, 6000U, 72U));
        pt.rolling_counter = ecu->powertrain_counter++;

        ecu->latest_coolant_c = pt.coolant_c;

        if (ecu->pending_fault == ECU_FAULT_INJECT_COOLANT_RANGE) {
            pt.coolant_c = ECU_INJECTED_COOLANT_C;
            injected = ECU_FAULT_INJECT_COOLANT_RANGE;
        }

        telemetry_encode_powertrain(&pt, frame);
        if (ecu->pending_fault == ECU_FAULT_INJECT_CRC) {
            frame[0] ^= 0x5AU;
            injected = ECU_FAULT_INJECT_CRC;
        }

        if (bxcan_transmit_std(TELEMETRY_CAN_ID_POWERTRAIN,
                               frame,
                               TELEMETRY_CAN_DLC) != BXCAN_OK) {
            ecu->tx_drop_latched = true;
        } else if (injected != ECU_FAULT_INJECT_NONE) {
            /* Consumed only once queued; a dropped frame retries the injection */
            ecu->pending_fault = ECU_FAULT_INJECT_NONE;
            if (injected == ECU_FAULT_INJECT_COOLANT_RANGE) {
                ecu->sensor_fault_latched = true;
            }
        }
    }

    /* 2. 0x101 ECU_STATUS every 100 ms */
    if ((uint32_t)(now_ms - ecu->last_status_tx_ms) >=
        TELEMETRY_PERIOD_ECU_STATUS_MS) {
        uint8_t flags = ECU_STATUS_FLAG_NONE;
        int32_t battery_mv = episode_apply(
            &ecu->low_battery_episode,
            now_ms,
            ECU_LOW_BATTERY_EPISODE_MS,
            (int32_t)(13850U + triangle_wave_u32(now_ms, 5000U, 300U)),
            ECU_LOW_BATTERY_TROUGH_MV);
        bool battery_injected = false;
        telemetry_ecu_status_t st;

        ecu->last_status_tx_ms = now_ms;

        if (ecu->latest_coolant_c >= ECU_OVERHEAT_WARN_C) {
            ecu->overheat_active = true;
        } else if (ecu->latest_coolant_c <= ECU_OVERHEAT_CLEAR_C) {
            ecu->overheat_active = false;
        }
        if (battery_mv <= ECU_LOW_BATTERY_WARN_MV) {
            ecu->low_battery_active = true;
        } else if (battery_mv >= ECU_LOW_BATTERY_CLEAR_MV) {
            ecu->low_battery_active = false;
        }

        if (ecu->overheat_active) {
            flags |= ECU_STATUS_FLAG_OVERHEAT_WARN;
        }
        if (ecu->low_battery_active) {
            flags |= ECU_STATUS_FLAG_LOW_BATTERY;
        }
        if (ecu->sensor_fault_latched) {
            flags |= ECU_STATUS_FLAG_SENSOR_FAULT;
        }
        if (ecu->tx_drop_latched) {
            flags |= ECU_STATUS_FLAG_CAN_TX_DROP;
            ecu->tx_drop_latched = false;
        }

        if (!ecu->init_complete) {
            st.state = ECU_STATE_INIT;
        } else if (ecu->overheat_active) {
            st.state = ECU_STATE_DERATED;
        } else {
            st.state = ECU_STATE_RUNNING;
        }
        st.status_flags = flags;
        st.battery_mv = (uint16_t)battery_mv;
        st.uptime_sec = (uint16_t)ecu->uptime_sec;
        st.rolling_counter = ecu->status_counter++;

        if (ecu->pending_fault == ECU_FAULT_INJECT_BATTERY_RANGE) {
            st.battery_mv = ECU_INJECTED_BATTERY_MV;
            battery_injected = true;
        }

        telemetry_encode_ecu_status(&st, frame);
        if (bxcan_transmit_std(TELEMETRY_CAN_ID_ECU_STATUS,
                               frame,
                               TELEMETRY_CAN_DLC) != BXCAN_OK) {
            ecu->tx_drop_latched = true;
        } else {
            if (battery_injected) {
                ecu->pending_fault = ECU_FAULT_INJECT_NONE;
            }
            /* This frame carried any older report; its own bad value is next */
            ecu->sensor_fault_latched = battery_injected;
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
