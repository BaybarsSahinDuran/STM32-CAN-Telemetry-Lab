#include <assert.h>
#include <stdio.h>

#include "gateway_monitor.h"

static void test_nominal_and_boundary_values(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t decoded;

    telemetry_powertrain_t nominal = {
        .rpm = 2450U,
        .speed_deci_kph = 623U,
        .coolant_c = 91,
        .throttle_percent = 38U,
        .rolling_counter = 42U
    };
    telemetry_encode_powertrain(&nominal, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_OK);
    assert(decoded.rpm == 2450U);
    assert(decoded.speed_deci_kph == 623U);
    assert(decoded.coolant_c == 91);
    assert(decoded.throttle_percent == 38U);
    assert(decoded.rolling_counter == 42U);

    telemetry_powertrain_t min_bounds = {
        .rpm = 0U,
        .speed_deci_kph = 0U,
        .coolant_c = TELEMETRY_COOLANT_MIN_C,
        .throttle_percent = 0U,
        .rolling_counter = 0U
    };
    telemetry_encode_powertrain(&min_bounds, frame);
    assert(frame[4] == 0U);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_OK);
    assert(decoded.rpm == 0U);
    assert(decoded.speed_deci_kph == 0U);
    assert(decoded.coolant_c == TELEMETRY_COOLANT_MIN_C);
    assert(decoded.throttle_percent == 0U);
    assert(decoded.rolling_counter == 0U);

    telemetry_powertrain_t max_bounds = {
        .rpm = TELEMETRY_RPM_MAX,
        .speed_deci_kph = TELEMETRY_SPEED_DECI_KPH_MAX,
        .coolant_c = TELEMETRY_COOLANT_MAX_C,
        .throttle_percent = TELEMETRY_THROTTLE_MAX,
        .rolling_counter = 255U
    };
    telemetry_encode_powertrain(&max_bounds, frame);
    assert(frame[4] == (uint8_t)(TELEMETRY_COOLANT_MAX_C + TELEMETRY_COOLANT_OFFSET_C));
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_OK);
    assert(decoded.rpm == TELEMETRY_RPM_MAX);
    assert(decoded.speed_deci_kph == TELEMETRY_SPEED_DECI_KPH_MAX);
    assert(decoded.coolant_c == TELEMETRY_COOLANT_MAX_C);
    assert(decoded.throttle_percent == TELEMETRY_THROTTLE_MAX);
    assert(decoded.rolling_counter == 255U);
}

static void test_crc_corruption_detection(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t decoded;
    gateway_monitor_t monitor;
    telemetry_powertrain_t source = {
        .rpm = 1800U,
        .speed_deci_kph = 500U,
        .coolant_c = 88,
        .throttle_percent = 25U,
        .rolling_counter = 10U
    };

    gateway_monitor_init(&monitor);
    telemetry_encode_powertrain(&source, frame);
    gateway_monitor_receive(&monitor, frame, 100U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
    assert(monitor.expected_counter == 11U);

    /* Corrupt payload byte without updating CRC */
    frame[0] ^= 0x01U;
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_CRC);
    gateway_monitor_receive(&monitor, frame, 120U);
    assert((monitor.fault_flags & GATEWAY_FAULT_CRC) != 0U);
    assert(monitor.latest.rpm == 1800U);
    assert(monitor.expected_counter == 11U);

    /* Corrupt CRC byte directly */
    telemetry_encode_powertrain(&source, frame);
    frame[7] ^= 0x80U;
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_CRC);
}

static void test_range_validation(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t decoded;
    gateway_monitor_t monitor;
    telemetry_powertrain_t valid = {
        .rpm = 2000U,
        .speed_deci_kph = 800U,
        .coolant_c = 90,
        .throttle_percent = 30U,
        .rolling_counter = 1U
    };
    telemetry_powertrain_t invalid;

    /* RPM > 8000 */
    invalid = valid;
    invalid.rpm = TELEMETRY_RPM_MAX + 1U;
    telemetry_encode_powertrain(&invalid, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    /* Speed > 300.0 km/h */
    invalid = valid;
    invalid.speed_deci_kph = TELEMETRY_SPEED_DECI_KPH_MAX + 1U;
    telemetry_encode_powertrain(&invalid, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    /* Coolant > 150 C (e.g. 151 C and extreme 300 C saturation) */
    invalid = valid;
    invalid.coolant_c = TELEMETRY_COOLANT_MAX_C + 1;
    telemetry_encode_powertrain(&invalid, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    invalid.coolant_c = 300;
    telemetry_encode_powertrain(&invalid, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    /* Coolant < -40 C (saturates to invalid wire value instead of wrapping) */
    invalid = valid;
    invalid.coolant_c = TELEMETRY_COOLANT_MIN_C - 1;
    telemetry_encode_powertrain(&invalid, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    /* Throttle > 100% */
    invalid = valid;
    invalid.throttle_percent = TELEMETRY_THROTTLE_MAX + 1U;
    telemetry_encode_powertrain(&invalid, frame);
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    /* Gateway monitor sets GATEWAY_FAULT_RANGE on out-of-range coolant frame */
    gateway_monitor_init(&monitor);
    telemetry_encode_powertrain(&valid, frame);
    gateway_monitor_receive(&monitor, frame, 50U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    invalid = valid;
    invalid.coolant_c = 155;
    invalid.rolling_counter = 2U;
    telemetry_encode_powertrain(&invalid, frame);
    gateway_monitor_receive(&monitor, frame, 70U);
    assert((monitor.fault_flags & GATEWAY_FAULT_RANGE) != 0U);
    assert(monitor.latest.coolant_c == 90);
}

static void test_counter_wraparound_and_timeout_recovery(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    gateway_monitor_t monitor;
    telemetry_powertrain_t source = {
        .rpm = 2450U,
        .speed_deci_kph = 623U,
        .coolant_c = 91,
        .throttle_percent = 38U,
        .rolling_counter = 255U
    };

    gateway_monitor_init(&monitor);
    telemetry_encode_powertrain(&source, frame);
    gateway_monitor_receive(&monitor, frame, 100U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    /* 255 -> 0 wrap-around must not raise counter fault */
    source.rolling_counter = 0U;
    telemetry_encode_powertrain(&source, frame);
    gateway_monitor_receive(&monitor, frame, 120U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    /* Exact timeout threshold: +250 ms is OK, +251 ms raises TIMEOUT */
    gateway_monitor_tick(&monitor, 370U);
    assert((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) == 0U);

    gateway_monitor_tick(&monitor, 371U);
    assert((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U);

    /* Next valid frame clears TIMEOUT, while counter skip (0 -> 2) raises COUNTER */
    source.rolling_counter = 2U;
    telemetry_encode_powertrain(&source, frame);
    gateway_monitor_receive(&monitor, frame, 380U);
    assert((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) == 0U);
    assert((monitor.fault_flags & GATEWAY_FAULT_COUNTER) != 0U);
}

static void test_ecu_status_codec_and_monitor(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_ecu_status_t decoded;
    gateway_monitor_t monitor;
    telemetry_ecu_status_t status = {
        .state = ECU_STATE_RUNNING,
        .status_flags = ECU_STATUS_FLAG_OVERHEAT_WARN | ECU_STATUS_FLAG_CAN_TX_DROP,
        .battery_mv = 13850U,
        .uptime_sec = 3600U,
        .rolling_counter = 255U
    };
    telemetry_ecu_status_t bad;

    telemetry_encode_ecu_status(&status, frame);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_OK);
    assert(decoded.state == ECU_STATE_RUNNING);
    assert(decoded.status_flags == status.status_flags);
    assert(decoded.battery_mv == 13850U);
    assert(decoded.uptime_sec == 3600U);
    assert(decoded.rolling_counter == 255U);

    /* Battery boundary values: 6000 mV and 18000 mV */
    status.battery_mv = TELEMETRY_BATTERY_MV_MIN;
    telemetry_encode_ecu_status(&status, frame);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_OK);

    status.battery_mv = TELEMETRY_BATTERY_MV_MAX;
    telemetry_encode_ecu_status(&status, frame);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_OK);

    /* Out-of-range battery, reserved flag bit, and invalid state */
    bad = status;
    bad.battery_mv = TELEMETRY_BATTERY_MV_MIN - 1U;
    telemetry_encode_ecu_status(&bad, frame);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    bad = status;
    bad.battery_mv = TELEMETRY_BATTERY_MV_MAX + 1U;
    telemetry_encode_ecu_status(&bad, frame);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    bad = status;
    bad.status_flags = 0x10U;
    telemetry_encode_ecu_status(&bad, frame);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    frame[0] = 9U;
    frame[7] = telemetry_crc8(frame, TELEMETRY_CAN_DLC - 1U);
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_ERROR_RANGE);

    frame[3] ^= 0x01U;
    assert(telemetry_decode_ecu_status(frame, &decoded) == TELEMETRY_ERROR_CRC);

    /* Monitor tracking: 255 -> 0 wraparound and 500 ms status timeout */
    gateway_monitor_init(&monitor);
    status.battery_mv = 13850U;
    status.rolling_counter = 255U;
    telemetry_encode_ecu_status(&status, frame);
    gateway_monitor_receive_ecu_status(&monitor, frame, 100U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    status.rolling_counter = 0U;
    telemetry_encode_ecu_status(&status, frame);
    gateway_monitor_receive_ecu_status(&monitor, frame, 200U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    gateway_monitor_tick(&monitor, 700U); /* 200 + 500 ms: still OK */
    assert((monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) == 0U);

    gateway_monitor_tick(&monitor, 701U); /* 200 + 501 ms: status timeout */
    assert((monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) != 0U);

    status.rolling_counter = 1U;
    telemetry_encode_ecu_status(&status, frame);
    gateway_monitor_receive_ecu_status(&monitor, frame, 720U);
    assert((monitor.fault_flags & GATEWAY_FAULT_STATUS_TIMEOUT) == 0U);
}

static void test_gateway_diagnostics_codec_and_counters(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    uint8_t diag_frame[TELEMETRY_CAN_DLC];
    telemetry_gateway_diagnostics_t decoded_diag;
    gateway_monitor_t monitor;
    unsigned i;
    telemetry_powertrain_t pt = {
        .rpm = 2200U,
        .speed_deci_kph = 500U,
        .coolant_c = 85,
        .throttle_percent = 30U,
        .rolling_counter = 0U
    };

    gateway_monitor_init(&monitor);

    /* 1 valid frame -> rx_frame_count = 1 */
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 20U);

    /* 1 counter skip (0 -> 2) -> counter_error_count = 1, rx_frame_count = 2 */
    pt.rolling_counter = 2U;
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 40U);

    /* 1 range fault -> range_error_count = 1 */
    pt.coolant_c = 160;
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 60U);

    /* 300 CRC faults -> crc_error_count must saturate at 255 (never wrap to 44) */
    pt.coolant_c = 85;
    telemetry_encode_powertrain(&pt, frame);
    frame[0] ^= 0x55U;
    for (i = 0U; i < 300U; ++i) {
        gateway_monitor_receive(&monitor, frame, 80U);
    }

    gateway_monitor_tick(&monitor, 300U); /* triggers GATEWAY_FAULT_TIMEOUT */

    gateway_monitor_build_diagnostics(&monitor, 9U, diag_frame);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &decoded_diag) ==
           TELEMETRY_OK);
    assert(decoded_diag.active_fault_flags ==
           (GATEWAY_FAULT_CRC | GATEWAY_FAULT_TIMEOUT));
    assert(decoded_diag.crc_error_count == 255U);
    assert(decoded_diag.range_error_count == 1U);
    assert(decoded_diag.counter_error_count == 1U);
    assert(decoded_diag.rx_frame_count == 2U);
    assert(decoded_diag.rolling_counter == 9U);

    /* Reserved fault flag bit in byte 0 must be rejected with RANGE error */
    diag_frame[0] = 0x80U;
    diag_frame[7] = telemetry_crc8(diag_frame, TELEMETRY_CAN_DLC - 1U);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &decoded_diag) ==
           TELEMETRY_ERROR_RANGE);

    /* Corrupted byte must fail CRC */
    diag_frame[1] ^= 0x01U;
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &decoded_diag) ==
           TELEMETRY_ERROR_CRC);
}

int main(void)
{
    test_nominal_and_boundary_values();
    test_crc_corruption_detection();
    test_range_validation();
    test_counter_wraparound_and_timeout_recovery();
    test_ecu_status_codec_and_monitor();
    test_gateway_diagnostics_codec_and_counters();

    puts("protocol tests passed");
    return 0;
}
