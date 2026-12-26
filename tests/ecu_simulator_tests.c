#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "bxcan_driver.h"
#include "ecu_simulator.h"
#include "gateway_monitor.h"

#define MAX_RECORDS 4096U
#define PRESSES_BEFORE_OVERHEAT    5U
#define PRESSES_BEFORE_LOW_BATTERY 6U

typedef struct {
    uint32_t at_ms;
    uint16_t std_id;
    uint8_t data[TELEMETRY_CAN_DLC];
} tx_record_t;

static tx_record_t g_records[MAX_RECORDS];
static uint32_t g_record_count;
static uint32_t g_now_ms;
static uint32_t g_rejected_count;
static bool g_tx_full;

bxcan_status_t bxcan_transmit_std(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    assert(data != NULL);
    assert(dlc == TELEMETRY_CAN_DLC);
    assert(std_id == TELEMETRY_CAN_ID_POWERTRAIN ||
           std_id == TELEMETRY_CAN_ID_ECU_STATUS);

    if (g_tx_full) {
        ++g_rejected_count;
        return BXCAN_ERR_TX_FULL;
    }
    assert(g_record_count < MAX_RECORDS);
    g_records[g_record_count].at_ms = g_now_ms;
    g_records[g_record_count].std_id = std_id;
    memcpy(g_records[g_record_count].data, data, TELEMETRY_CAN_DLC);
    ++g_record_count;
    return BXCAN_OK;
}

static void clear_records(void)
{
    g_record_count = 0U;
    g_rejected_count = 0U;
}

static void start(ecu_simulator_t *ecu, uint32_t start_ms)
{
    clear_records();
    g_tx_full = false;
    g_now_ms = start_ms;
    ecu_simulator_init(ecu);
}

/* Steps once per millisecond, as the firmware main loop does at least */
static void run_ms(ecu_simulator_t *ecu, uint32_t duration_ms)
{
    uint32_t i;

    for (i = 0U; i < duration_ms; ++i) {
        ecu_simulator_step(ecu, g_now_ms);
        ++g_now_ms;
    }
}

static void press(ecu_simulator_t *ecu, uint32_t count)
{
    while (count-- > 0U) {
        ecu_simulator_trigger_next_fault(ecu, g_now_ms);
    }
}

/* Reaches a later cycle step without its predecessors acting on the bus */
static void start_past_cycle_steps(ecu_simulator_t *ecu, uint32_t steps)
{
    uint32_t i;

    start(ecu, 0U);
    for (i = 0U; i < steps; ++i) {
        press(ecu, 1U);
        run_ms(ecu, 1000U);
    }
    run_ms(ecu, 20000U);
    clear_records();
}

static uint32_t count_id(uint16_t std_id)
{
    uint32_t i;
    uint32_t count = 0U;

    for (i = 0U; i < g_record_count; ++i) {
        count += (g_records[i].std_id == std_id) ? 1U : 0U;
    }
    return count;
}

static const tx_record_t *nth(uint16_t std_id, uint32_t index)
{
    uint32_t i;

    for (i = 0U; i < g_record_count; ++i) {
        if (g_records[i].std_id == std_id && index-- == 0U) {
            return &g_records[i];
        }
    }
    assert(false);
    return NULL;
}

static telemetry_powertrain_t valid_powertrain(const tx_record_t *record)
{
    telemetry_powertrain_t pt;

    assert(telemetry_decode_powertrain(record->data, &pt) == TELEMETRY_OK);
    return pt;
}

static telemetry_ecu_status_t valid_status(const tx_record_t *record)
{
    telemetry_ecu_status_t st;

    assert(telemetry_decode_ecu_status(record->data, &st) == TELEMETRY_OK);
    return st;
}

/* Every record after the first must be one period and one counter step later */
static void assert_nominal_stream(uint16_t std_id, uint32_t period_ms)
{
    uint32_t count = count_id(std_id);
    uint32_t i;

    assert(count > 1U);
    for (i = 1U; i < count; ++i) {
        const tx_record_t *prev = nth(std_id, i - 1U);
        const tx_record_t *cur = nth(std_id, i);

        assert((uint32_t)(cur->at_ms - prev->at_ms) == period_ms);
        assert(cur->data[6] == (uint8_t)(prev->data[6] + 1U));
    }
}

static void test_periods(void)
{
    ecu_simulator_t ecu;

    start(&ecu, 0U);
    run_ms(&ecu, 10001U);
    assert(count_id(TELEMETRY_CAN_ID_POWERTRAIN) == 500U);
    assert(count_id(TELEMETRY_CAN_ID_ECU_STATUS) == 100U);
    assert_nominal_stream(TELEMETRY_CAN_ID_POWERTRAIN, TELEMETRY_PERIOD_POWERTRAIN_MS);
    assert_nominal_stream(TELEMETRY_CAN_ID_ECU_STATUS, TELEMETRY_PERIOD_ECU_STATUS_MS);
}

/* No flags, valid values, no missed counter or period over the whole run */
static void check_long_run(uint32_t start_ms, uint32_t chunks)
{
    ecu_simulator_t ecu;
    tx_record_t last[2];
    bool seen[2] = {false, false};
    bool left_init = false;
    uint32_t chunk;
    uint32_t i;

    start(&ecu, start_ms);
    for (chunk = 0U; chunk < chunks; ++chunk) {
        clear_records();
        run_ms(&ecu, 10000U);
        for (i = 0U; i < g_record_count; ++i) {
            const tx_record_t *rec = &g_records[i];
            uint32_t s = (rec->std_id == TELEMETRY_CAN_ID_POWERTRAIN) ? 0U : 1U;

            if (s == 0U) {
                (void)valid_powertrain(rec);
            } else {
                telemetry_ecu_status_t st = valid_status(rec);

                assert(st.status_flags == ECU_STATUS_FLAG_NONE);
                assert(st.state == ECU_STATE_RUNNING ||
                       (st.state == ECU_STATE_INIT && !left_init));
                left_init = left_init || st.state == ECU_STATE_RUNNING;
            }
            if (seen[s]) {
                assert((uint32_t)(rec->at_ms - last[s].at_ms) ==
                       ((s == 0U) ? TELEMETRY_PERIOD_POWERTRAIN_MS
                                  : TELEMETRY_PERIOD_ECU_STATUS_MS));
                assert(rec->data[6] == (uint8_t)(last[s].data[6] + 1U));
            }
            last[s] = *rec;
            seen[s] = true;
        }
    }
    assert(left_init);
}

static void test_uptime_continues_after_tick_wrap(void)
{
    ecu_simulator_t ecu;

    ecu_simulator_init(&ecu);
    ecu_simulator_step(&ecu, 5999U);
    assert(ecu.uptime_sec == 5U);
    ecu_simulator_step(&ecu, 6000U);
    assert(ecu.uptime_sec == 6U);

    /* 2^32 ms = 4294967.296 s */
    ecu_simulator_step(&ecu, UINT32_MAX);
    assert(ecu.uptime_sec == 4294967U);
    ecu_simulator_step(&ecu, 703U);
    assert(ecu.uptime_sec == 4294967U);
    ecu_simulator_step(&ecu, 704U);
    assert(ecu.uptime_sec == 4294968U);
    assert(ecu.latest_coolant_c != 78); /* No second warm-up */
}

static void test_long_run_and_tick_wrap(void)
{
    check_long_run(0U, 360U);                  /* One hour from boot */
    check_long_run(UINT32_MAX - 30000U, 12U);  /* Two minutes across the wrap */
}

static void test_init_to_running(void)
{
    ecu_simulator_t ecu;
    uint32_t count;
    uint32_t i;

    start(&ecu, 0U);
    run_ms(&ecu, ECU_INIT_DURATION_MS + 1000U);
    count = count_id(TELEMETRY_CAN_ID_ECU_STATUS);
    for (i = 0U; i < count; ++i) {
        const tx_record_t *rec = nth(TELEMETRY_CAN_ID_ECU_STATUS, i);

        assert(valid_status(rec).state ==
               ((rec->at_ms < ECU_INIT_DURATION_MS) ? ECU_STATE_INIT
                                                    : ECU_STATE_RUNNING));
    }
}

/* Runs one injection and returns how many frames failed to decode */
static uint32_t run_injection(uint32_t preceding_steps,
                              uint16_t expected_id,
                              telemetry_decode_result_t expected_result,
                              telemetry_powertrain_t *bad_pt,
                              telemetry_ecu_status_t *bad_st)
{
    ecu_simulator_t ecu;
    uint32_t bad = 0U;
    uint32_t i;

    start_past_cycle_steps(&ecu, preceding_steps);
    press(&ecu, 1U);
    run_ms(&ecu, 2000U);
    assert_nominal_stream(TELEMETRY_CAN_ID_POWERTRAIN, TELEMETRY_PERIOD_POWERTRAIN_MS);
    assert_nominal_stream(TELEMETRY_CAN_ID_ECU_STATUS, TELEMETRY_PERIOD_ECU_STATUS_MS);

    for (i = 0U; i < g_record_count; ++i) {
        telemetry_powertrain_t pt;
        telemetry_ecu_status_t st;
        telemetry_decode_result_t result;

        if (g_records[i].std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
            result = telemetry_decode_powertrain(g_records[i].data, &pt);
            if (result != TELEMETRY_OK && result != TELEMETRY_ERROR_CRC) {
                *bad_pt = pt;
            }
        } else {
            result = telemetry_decode_ecu_status(g_records[i].data, &st);
            if (result != TELEMETRY_OK && result != TELEMETRY_ERROR_CRC) {
                *bad_st = st;
            }
        }
        if (result != TELEMETRY_OK) {
            assert(g_records[i].std_id == expected_id);
            assert(result == expected_result);
            ++bad;
        }
    }
    return bad;
}

/* SENSOR_FAULT must appear in exactly one 0x101: the first after the bad frame */
static void assert_sensor_fault_reported_once(uint16_t bad_id)
{
    bool bad_seen = false;
    bool expect_flag = false;
    uint32_t reports = 0U;
    uint32_t i;

    for (i = 0U; i < g_record_count; ++i) {
        const tx_record_t *rec = &g_records[i];

        if (rec->std_id == TELEMETRY_CAN_ID_ECU_STATUS) {
            uint8_t expected = expect_flag ? (uint8_t)ECU_STATUS_FLAG_SENSOR_FAULT
                                           : (uint8_t)ECU_STATUS_FLAG_NONE;
            assert(rec->data[1] == expected);
            reports += expect_flag ? 1U : 0U;
            expect_flag = false;
        }
        if (rec->std_id == bad_id && !bad_seen) {
            telemetry_powertrain_t pt;
            telemetry_ecu_status_t st;
            telemetry_decode_result_t result =
                (bad_id == TELEMETRY_CAN_ID_POWERTRAIN)
                    ? telemetry_decode_powertrain(rec->data, &pt)
                    : telemetry_decode_ecu_status(rec->data, &st);
            if (result == TELEMETRY_ERROR_RANGE) {
                bad_seen = true;
                expect_flag = true;
            }
        }
    }
    assert(reports == 1U);
}

static void test_single_frame_injections(void)
{
    telemetry_powertrain_t pt = {0};
    telemetry_ecu_status_t st = {0};
    uint32_t i;

    assert(run_injection(0U, TELEMETRY_CAN_ID_POWERTRAIN, TELEMETRY_ERROR_CRC,
                         &pt, &st) == 1U);
    for (i = 0U; i < count_id(TELEMETRY_CAN_ID_ECU_STATUS); ++i) {
        assert(valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, i)).status_flags ==
               ECU_STATUS_FLAG_NONE);
    }

    assert(run_injection(2U, TELEMETRY_CAN_ID_POWERTRAIN, TELEMETRY_ERROR_RANGE,
                         &pt, &st) == 1U);
    assert(pt.coolant_c == ECU_INJECTED_COOLANT_C);
    assert_sensor_fault_reported_once(TELEMETRY_CAN_ID_POWERTRAIN);

    assert(run_injection(3U, TELEMETRY_CAN_ID_ECU_STATUS, TELEMETRY_ERROR_RANGE,
                         &pt, &st) == 1U);
    assert(st.battery_mv == ECU_INJECTED_BATTERY_MV);
    assert_sensor_fault_reported_once(TELEMETRY_CAN_ID_ECU_STATUS);
}

static void test_counter_skip(void)
{
    ecu_simulator_t ecu;
    uint32_t skips = 0U;
    uint32_t i;

    start_past_cycle_steps(&ecu, 1U);
    run_ms(&ecu, 100U);
    press(&ecu, 1U);
    run_ms(&ecu, 2000U);

    for (i = 1U; i < count_id(TELEMETRY_CAN_ID_POWERTRAIN); ++i) {
        uint8_t prev = valid_powertrain(nth(TELEMETRY_CAN_ID_POWERTRAIN, i - 1U)).rolling_counter;
        uint8_t cur = valid_powertrain(nth(TELEMETRY_CAN_ID_POWERTRAIN, i)).rolling_counter;
        uint8_t delta = (uint8_t)(cur - prev);

        if (delta != 1U) {
            assert(delta == 3U);
            ++skips;
        }
    }
    assert(skips == 1U);
    assert_nominal_stream(TELEMETRY_CAN_ID_ECU_STATUS, TELEMETRY_PERIOD_ECU_STATUS_MS);
}

static void check_tx_pause(uint32_t start_ms)
{
    ecu_simulator_t ecu;
    uint32_t pressed_at;
    uint32_t i;
    uint32_t longest_gap[2] = {0U, 0U};

    start(&ecu, start_ms);
    run_ms(&ecu, 2000U);
    press(&ecu, 4U);
    run_ms(&ecu, 2000U); /* Flushes the battery injection queued by the 4th press */
    clear_records();
    run_ms(&ecu, 300U);

    pressed_at = g_now_ms;
    press(&ecu, 1U);
    run_ms(&ecu, 2000U);

    for (i = 0U; i < g_record_count; ++i) {
        uint32_t since_press = g_records[i].at_ms - pressed_at;
        assert(since_press >= ECU_TX_PAUSE_MS);
    }
    for (i = 0U; i < 2U; ++i) {
        uint16_t id = (i == 0U) ? TELEMETRY_CAN_ID_POWERTRAIN : TELEMETRY_CAN_ID_ECU_STATUS;
        uint32_t gaps = 0U;
        uint32_t n;

        for (n = 1U; n < count_id(id); ++n) {
            uint32_t gap = nth(id, n)->at_ms - nth(id, n - 1U)->at_ms;

            /* Nothing is lost, so the counter stays continuous over the gap */
            assert(nth(id, n)->data[6] == (uint8_t)(nth(id, n - 1U)->data[6] + 1U));
            if (gap >= ECU_TX_PAUSE_MS) {
                assert(nth(id, n)->at_ms == pressed_at + ECU_TX_PAUSE_MS);
                ++gaps;
            }
            longest_gap[i] = (gap > longest_gap[i]) ? gap : longest_gap[i];
        }
        assert(gaps == 1U);
    }
    assert(longest_gap[0] > GATEWAY_TIMEOUT_MS);
    assert(longest_gap[1] > GATEWAY_ECU_STATUS_TIMEOUT_MS);
}

static void test_tx_pause(void)
{
    check_tx_pause(0U);
    check_tx_pause(UINT32_MAX - 4500U); /* Tick wraps during the pause */
    /* Pause deadline lands exactly on tick 0 */
    check_tx_pause(0U - (4300U + ECU_TX_PAUSE_MS));
}

static void test_tx_full(void)
{
    ecu_simulator_t ecu;
    uint32_t flagged = 0U;
    uint32_t i;

    start(&ecu, 0U);
    run_ms(&ecu, 2010U);
    clear_records();
    g_tx_full = true;
    run_ms(&ecu, 20U);
    g_tx_full = false;
    assert(g_rejected_count == 1U);
    run_ms(&ecu, 1000U);
    for (i = 0U; i < count_id(TELEMETRY_CAN_ID_ECU_STATUS); ++i) {
        if (valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, i)).status_flags ==
            ECU_STATUS_FLAG_CAN_TX_DROP) {
            assert(i == 0U);
            ++flagged;
        }
    }
    assert(flagged == 1U);

    /* A rejected 0x101 keeps the drop pending for the next accepted one */
    clear_records();
    g_tx_full = true;
    run_ms(&ecu, 500U);
    g_tx_full = false;
    assert(g_record_count == 0U);
    run_ms(&ecu, 300U);
    assert(valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, 0U)).status_flags ==
           ECU_STATUS_FLAG_CAN_TX_DROP);
    assert(valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, 1U)).status_flags ==
           ECU_STATUS_FLAG_NONE);
}

static void test_injection_survives_tx_full(void)
{
    ecu_simulator_t ecu;
    telemetry_powertrain_t pt;

    start_past_cycle_steps(&ecu, 2U);
    g_tx_full = true;
    press(&ecu, 1U);
    run_ms(&ecu, 500U);
    g_tx_full = false;
    run_ms(&ecu, 500U);

    assert(telemetry_decode_powertrain(nth(TELEMETRY_CAN_ID_POWERTRAIN, 0U)->data, &pt) ==
           TELEMETRY_ERROR_RANGE);
    (void)valid_powertrain(nth(TELEMETRY_CAN_ID_POWERTRAIN, 1U));
    assert(valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, 0U)).status_flags ==
           (ECU_STATUS_FLAG_SENSOR_FAULT | ECU_STATUS_FLAG_CAN_TX_DROP));
    assert(valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, 1U)).status_flags ==
           ECU_STATUS_FLAG_NONE);
}

static void test_overheat_episode(void)
{
    ecu_simulator_t ecu;
    int16_t coolant = 0;
    int16_t peak = 0;
    bool warned = false;
    uint32_t entries = 0U;
    uint32_t exits = 0U;
    bool held_in_band = false;
    uint32_t i;

    start_past_cycle_steps(&ecu, PRESSES_BEFORE_OVERHEAT);
    press(&ecu, 1U);
    run_ms(&ecu, ECU_OVERHEAT_EPISODE_MS + 2000U);

    for (i = 0U; i < g_record_count; ++i) {
        telemetry_ecu_status_t st;
        bool warn;

        if (g_records[i].std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
            int16_t next = valid_powertrain(&g_records[i]).coolant_c;

            assert(coolant == 0 || (next - coolant <= 1 && coolant - next <= 1));
            coolant = next;
            peak = (coolant > peak) ? coolant : peak;
            continue;
        }
        st = valid_status(&g_records[i]);
        warn = (st.status_flags & ECU_STATUS_FLAG_OVERHEAT_WARN) != 0U;
        assert((st.status_flags & (uint8_t)~ECU_STATUS_FLAG_OVERHEAT_WARN) == 0U);
        assert(st.state == (warn ? ECU_STATE_DERATED : ECU_STATE_RUNNING));
        if (warn && !warned) {
            assert(coolant >= ECU_OVERHEAT_WARN_C);
            ++entries;
        }
        if (!warn && warned) {
            assert(coolant <= ECU_OVERHEAT_CLEAR_C);
            ++exits;
        }
        held_in_band = held_in_band || (warn && coolant < ECU_OVERHEAT_WARN_C);
        warned = warn;
    }
    /* The 20 ms sampling may miss the exact peak by one truncated degree */
    assert(peak >= ECU_OVERHEAT_PEAK_C - 1 && peak <= ECU_OVERHEAT_PEAK_C);
    assert(entries == 1U && exits == 1U);
    assert(held_in_band);
    assert(coolant == 94);
}

static void test_low_battery_episode(void)
{
    ecu_simulator_t ecu;
    uint16_t lowest = UINT16_MAX;
    bool warned = false;
    uint32_t entries = 0U;
    uint32_t exits = 0U;
    bool held_in_band = false;
    uint32_t i;

    start_past_cycle_steps(&ecu, PRESSES_BEFORE_LOW_BATTERY);
    press(&ecu, 1U);
    run_ms(&ecu, ECU_LOW_BATTERY_EPISODE_MS + 2000U);

    for (i = 0U; i < count_id(TELEMETRY_CAN_ID_ECU_STATUS); ++i) {
        telemetry_ecu_status_t st = valid_status(nth(TELEMETRY_CAN_ID_ECU_STATUS, i));
        bool warn = st.status_flags == ECU_STATUS_FLAG_LOW_BATTERY;

        assert(warn || st.status_flags == ECU_STATUS_FLAG_NONE);
        assert(st.state == ECU_STATE_RUNNING);
        if (warn && !warned) {
            assert(st.battery_mv <= ECU_LOW_BATTERY_WARN_MV);
            ++entries;
        }
        if (!warn && warned) {
            assert(st.battery_mv >= ECU_LOW_BATTERY_CLEAR_MV);
            ++exits;
        }
        held_in_band = held_in_band || (warn && st.battery_mv > ECU_LOW_BATTERY_WARN_MV);
        warned = warn;
        lowest = (st.battery_mv < lowest) ? st.battery_mv : lowest;
    }
    assert(lowest >= ECU_LOW_BATTERY_TROUGH_MV && lowest < ECU_LOW_BATTERY_TROUGH_MV + 200);
    assert(entries == 1U && exits == 1U);
    assert(held_in_band);
    assert(!warned);

    /* The eighth press starts the cycle again with the CRC injection */
    clear_records();
    press(&ecu, 1U);
    run_ms(&ecu, 100U);
    {
        telemetry_powertrain_t pt;
        assert(telemetry_decode_powertrain(nth(TELEMETRY_CAN_ID_POWERTRAIN, 0U)->data,
                                           &pt) == TELEMETRY_ERROR_CRC);
    }
}

static void test_gateway_diagnostics_reception(void)
{
    ecu_simulator_t ecu;
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_gateway_diagnostics_t diag = {
        .active_fault_flags = 0x05U,
        .crc_error_count = 3U,
        .range_error_count = 2U,
        .counter_error_count = 1U,
        .rx_frame_count = 1234U,
        .rolling_counter = 9U
    };

    start(&ecu, 0U);
    telemetry_encode_gateway_diagnostics(&diag, frame);

    ecu_simulator_on_can_rx(&ecu, TELEMETRY_CAN_ID_ECU_STATUS, frame, TELEMETRY_CAN_DLC, 10U);
    ecu_simulator_on_can_rx(&ecu, TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, 7U, 10U);
    frame[1] ^= 0x01U;
    ecu_simulator_on_can_rx(&ecu, TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, TELEMETRY_CAN_DLC, 10U);
    assert(!ecu.has_gateway_diag);
    assert(ecu.last_gateway_diag_rx_ms == 0U);

    frame[1] ^= 0x01U;
    ecu_simulator_on_can_rx(&ecu, TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, TELEMETRY_CAN_DLC, 77U);
    assert(ecu.has_gateway_diag);
    assert(ecu.last_gateway_diag_rx_ms == 77U);
    assert(ecu.latest_gateway_diag.active_fault_flags == 0x05U);
    assert(ecu.latest_gateway_diag.crc_error_count == 3U);
    assert(ecu.latest_gateway_diag.range_error_count == 2U);
    assert(ecu.latest_gateway_diag.counter_error_count == 1U);
    assert(ecu.latest_gateway_diag.rx_frame_count == 1234U);
    assert(ecu.latest_gateway_diag.rolling_counter == 9U);

    /* A later corrupt frame must not refresh or overwrite the good one */
    frame[2] ^= 0x01U;
    ecu_simulator_on_can_rx(&ecu, TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, TELEMETRY_CAN_DLC, 99U);
    assert(ecu.last_gateway_diag_rx_ms == 77U);
    assert(ecu.latest_gateway_diag.range_error_count == 2U);
}

static void test_null_safety(void)
{
    ecu_simulator_t ecu;
    uint8_t frame[TELEMETRY_CAN_DLC] = {0};

    start(&ecu, 0U);
    ecu_simulator_init(NULL);
    ecu_simulator_step(NULL, 100U);
    ecu_simulator_trigger_next_fault(NULL, 100U);
    ecu_simulator_on_can_rx(NULL, TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, TELEMETRY_CAN_DLC, 1U);
    ecu_simulator_on_can_rx(&ecu, TELEMETRY_CAN_ID_GATEWAY_DIAG, NULL, TELEMETRY_CAN_DLC, 1U);
    assert(g_record_count == 0U);
    assert(!ecu.has_gateway_diag);
}

int main(void)
{
    test_periods();
    test_uptime_continues_after_tick_wrap();
    test_long_run_and_tick_wrap();
    test_init_to_running();
    test_single_frame_injections();
    test_counter_skip();
    test_tx_pause();
    test_tx_full();
    test_injection_survives_tx_full();
    test_overheat_episode();
    test_low_battery_episode();
    test_gateway_diagnostics_reception();
    test_null_safety();

    puts("ecu simulator tests passed");
    return 0;
}
