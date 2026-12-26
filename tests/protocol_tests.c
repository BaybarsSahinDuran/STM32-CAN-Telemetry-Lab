#include <assert.h>
#include <stdio.h>
#include <string.h>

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

    gateway_monitor_init(&monitor, 0U);
    telemetry_encode_powertrain(&source, frame);
    gateway_monitor_receive(&monitor, frame, 100U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
    assert(monitor.powertrain.expected_counter == 11U);

    /* Corrupt payload byte without updating CRC */
    frame[0] ^= 0x01U;
    assert(telemetry_decode_powertrain(frame, &decoded) == TELEMETRY_ERROR_CRC);
    gateway_monitor_receive(&monitor, frame, 120U);
    assert((monitor.fault_flags & GATEWAY_FAULT_CRC) != 0U);
    assert(monitor.latest.rpm == 1800U);
    assert(monitor.powertrain.expected_counter == 11U);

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
    gateway_monitor_init(&monitor, 0U);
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

    gateway_monitor_init(&monitor, 0U);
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
    gateway_monitor_init(&monitor, 0U);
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

    gateway_monitor_init(&monitor, 0U);

    /* 1 valid frame -> rx_frame_count = 1 */
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 20U);

    /* 1 counter skip (0 -> 2) -> counter_error_count = 1, rx_frame_count = 2 */
    pt.rolling_counter = 2U;
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 40U);

    /* 1 range fault -> range_error_count = 1 */
    pt.coolant_c = 160;
    pt.rolling_counter = 3U;
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 60U);

    /* 300 CRC faults -> crc_error_count must saturate at 255 (never wrap to 44) */
    pt.coolant_c = 85;
    telemetry_encode_powertrain(&pt, frame);
    frame[0] ^= 0x55U;
    for (i = 0U; i < 300U; ++i) {
        gateway_monitor_receive(&monitor, frame, 80U);
    }

    gateway_monitor_tick(&monitor, 311U); /* 251 ms after the range-bad frame */

    gateway_monitor_build_diagnostics(&monitor, 9U, diag_frame);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &decoded_diag) ==
           TELEMETRY_OK);
    assert(decoded_diag.active_fault_flags ==
           (GATEWAY_FAULT_CRC | GATEWAY_FAULT_TIMEOUT |
            GATEWAY_FAULT_RANGE | GATEWAY_FAULT_COUNTER));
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

static void test_crc_known_answers_and_golden_frames(void)
{
    /* Expected bytes were computed outside this code base */
    static const uint8_t CHECK[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static const uint8_t ZEROS[4] = {0U};
    static const uint8_t MIXED[] = {0x0FU, 0xAAU, 0x00U, 0x55U};
    static const uint8_t ONES[] = {0xFFU, 0xFFU, 0xFFU, 0xFFU};
    static const uint8_t GOLDEN_100[TELEMETRY_CAN_DLC] = {
        0x92U, 0x09U, 0x6FU, 0x02U, 0x83U, 0x26U, 0x2AU, 0x38U};
    static const uint8_t GOLDEN_101[TELEMETRY_CAN_DLC] = {
        0x01U, 0x09U, 0x1AU, 0x36U, 0x10U, 0x0EU, 0x07U, 0xF4U};
    static const uint8_t GOLDEN_200[TELEMETRY_CAN_DLC] = {
        0x1FU, 0x03U, 0x02U, 0x01U, 0x34U, 0x12U, 0x09U, 0x9BU};
    const telemetry_powertrain_t pt = {
        .rpm = 2450U, .speed_deci_kph = 623U, .coolant_c = 91,
        .throttle_percent = 38U, .rolling_counter = 42U
    };
    const telemetry_ecu_status_t status = {
        .state = ECU_STATE_RUNNING, .status_flags = 0x09U,
        .battery_mv = 13850U, .uptime_sec = 3600U, .rolling_counter = 7U
    };
    const telemetry_gateway_diagnostics_t diag = {
        .active_fault_flags = 0x1FU, .crc_error_count = 3U,
        .range_error_count = 2U, .counter_error_count = 1U,
        .rx_frame_count = 0x1234U, .rolling_counter = 9U
    };
    uint8_t frame[TELEMETRY_CAN_DLC];

    assert(telemetry_crc8(CHECK, sizeof(CHECK)) == 0x4BU);
    assert(telemetry_crc8(ZEROS, sizeof(ZEROS)) == 0x59U);
    assert(telemetry_crc8(MIXED, sizeof(MIXED)) == 0x79U);
    assert(telemetry_crc8(ONES, sizeof(ONES)) == 0x74U);

    telemetry_encode_powertrain(&pt, frame);
    assert(memcmp(frame, GOLDEN_100, sizeof(frame)) == 0);
    telemetry_encode_ecu_status(&status, frame);
    assert(memcmp(frame, GOLDEN_101, sizeof(frame)) == 0);
    telemetry_encode_gateway_diagnostics(&diag, frame);
    assert(memcmp(frame, GOLDEN_200, sizeof(frame)) == 0);
}

typedef enum {
    FRAME_GOOD,
    FRAME_BAD_CRC,
    FRAME_BAD_RANGE
} frame_kind_t;

static void send(gateway_monitor_t *monitor,
                 uint16_t std_id,
                 frame_kind_t kind,
                 uint8_t counter,
                 uint32_t now_ms)
{
    uint8_t frame[TELEMETRY_CAN_DLC];

    if (std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
        telemetry_powertrain_t pt = {
            .rpm = 2000U, .speed_deci_kph = 500U, .coolant_c = 90,
            .throttle_percent = 30U, .rolling_counter = counter
        };
        if (kind == FRAME_BAD_RANGE) {
            pt.rpm = TELEMETRY_RPM_MAX + 1U;
        }
        telemetry_encode_powertrain(&pt, frame);
    } else {
        telemetry_ecu_status_t status = {
            .state = ECU_STATE_RUNNING, .battery_mv = 13850U,
            .uptime_sec = 1U, .rolling_counter = counter
        };
        if (kind == FRAME_BAD_RANGE) {
            status.battery_mv = TELEMETRY_BATTERY_MV_MAX + 1U;
        }
        telemetry_encode_ecu_status(&status, frame);
    }
    if (kind == FRAME_BAD_CRC) {
        frame[2] ^= 0x04U;
    }

    if (std_id == TELEMETRY_CAN_ID_POWERTRAIN) {
        gateway_monitor_receive(monitor, frame, now_ms);
    } else {
        gateway_monitor_receive_ecu_status(monitor, frame, now_ms);
    }
}

static const uint16_t STREAM_IDS[] = {
    TELEMETRY_CAN_ID_POWERTRAIN, TELEMETRY_CAN_ID_ECU_STATUS
};
#define STREAM_ID_COUNT (sizeof(STREAM_IDS) / sizeof(STREAM_IDS[0]))

static uint8_t diag_flags(const gateway_monitor_t *monitor)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_gateway_diagnostics_t diag;

    gateway_monitor_build_diagnostics(monitor, 0U, frame);
    assert(telemetry_decode_gateway_diagnostics(frame, &diag) == TELEMETRY_OK);
    return diag.active_fault_flags;
}

static void test_elapsed_and_timestamp_skew(void)
{
    static const uint32_t STARTS[] = {1000U, 0xFFFFFFFFU, 0U, 0xFFFFFF80U};
    gateway_monitor_t monitor;
    size_t i;

    assert(gateway_monitor_elapsed_ms(100U, 100U) == 0U);
    assert(gateway_monitor_elapsed_ms(101U, 100U) == 1U);
    assert(gateway_monitor_elapsed_ms(100U, 101U) == 0U);
    assert(gateway_monitor_elapsed_ms(0xFFFFFFFFU, 0U) == 0U);
    assert(gateway_monitor_elapsed_ms(5U, 0xFFFFFFFBU) == 10U);
    assert(gateway_monitor_elapsed_ms(0U, GATEWAY_TIMESTAMP_SKEW_MS) == 0U);
    assert(gateway_monitor_elapsed_ms(0U, GATEWAY_TIMESTAMP_SKEW_MS + 1U) ==
           0U - (GATEWAY_TIMESTAMP_SKEW_MS + 1U));

    for (i = 0U; i < sizeof(STARTS) / sizeof(STARTS[0]); ++i) {
        uint32_t now_ms = STARTS[i];

        /* Both frames were stamped one tick after the loop sampled now_ms */
        gateway_monitor_init(&monitor, now_ms);
        send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_GOOD, 0U, now_ms + 1U);
        send(&monitor, TELEMETRY_CAN_ID_ECU_STATUS, FRAME_GOOD, 0U, now_ms + 1U);
        gateway_monitor_tick(&monitor, now_ms);
        assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

        gateway_monitor_tick(&monitor, now_ms + 251U);
        assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
        gateway_monitor_tick(&monitor, now_ms + 252U);
        assert(monitor.fault_flags == GATEWAY_FAULT_TIMEOUT);
        gateway_monitor_tick(&monitor, now_ms + 501U);
        assert(monitor.fault_flags == GATEWAY_FAULT_TIMEOUT);
        gateway_monitor_tick(&monitor, now_ms + 502U);
        assert(monitor.fault_flags ==
               (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT));
    }
}

static void test_bad_frame_then_good_frame(void)
{
    gateway_monitor_t monitor;
    size_t i;

    for (i = 0U; i < STREAM_ID_COUNT; ++i) {
        uint16_t id = STREAM_IDS[i];

        gateway_monitor_init(&monitor, 0U);
        send(&monitor, id, FRAME_GOOD, 254U, 20U);
        send(&monitor, id, FRAME_BAD_CRC, 255U, 40U);
        assert(monitor.fault_flags == GATEWAY_FAULT_CRC);
        send(&monitor, id, FRAME_GOOD, 0U, 60U);
        assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
        assert(monitor.crc_error_count == 1U);
        assert(monitor.counter_error_count == 0U);

        send(&monitor, id, FRAME_BAD_RANGE, 1U, 80U);
        assert(monitor.fault_flags == GATEWAY_FAULT_RANGE);
        send(&monitor, id, FRAME_GOOD, 2U, 100U);
        assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
        assert(monitor.range_error_count == 1U);
        assert(monitor.counter_error_count == 0U);
        assert(monitor.rx_frame_count == 3U);
    }
}

static void test_real_loss_next_to_bad_frame(void)
{
    gateway_monitor_t monitor;
    size_t i;

    for (i = 0U; i < STREAM_ID_COUNT; ++i) {
        uint16_t id = STREAM_IDS[i];
        const gateway_stream_t *stream = (id == TELEMETRY_CAN_ID_POWERTRAIN)
                                             ? &monitor.powertrain
                                             : &monitor.status;

        /* 11 corrupted, 12 lost */
        gateway_monitor_init(&monitor, 0U);
        send(&monitor, id, FRAME_GOOD, 10U, 20U);
        send(&monitor, id, FRAME_BAD_CRC, 11U, 40U);
        send(&monitor, id, FRAME_GOOD, 13U, 80U);
        assert(monitor.fault_flags == GATEWAY_FAULT_COUNTER);
        assert(monitor.counter_error_count == 1U);
        assert(stream->last_expected_counter == 11U);
        assert(stream->last_received_counter == 13U);

        /* The window closes again after one CRC-valid frame */
        send(&monitor, id, FRAME_GOOD, 14U, 100U);
        assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
        send(&monitor, id, FRAME_GOOD, 16U, 120U);
        assert(monitor.counter_error_count == 2U);

        /* A counter behind the expected value is never inside the window */
        send(&monitor, id, FRAME_BAD_CRC, 17U, 140U);
        send(&monitor, id, FRAME_GOOD, 16U, 160U);
        assert(monitor.counter_error_count == 3U);

        /* 17 lost, 18 out of range: one frame, both faults, latest kept */
        send(&monitor, id, FRAME_BAD_RANGE, 18U, 180U);
        assert(monitor.fault_flags ==
               (GATEWAY_FAULT_RANGE | GATEWAY_FAULT_COUNTER));
        assert(monitor.range_error_count == 1U);
        assert(monitor.counter_error_count == 4U);
        assert(((id == TELEMETRY_CAN_ID_POWERTRAIN)
                    ? monitor.latest.rolling_counter
                    : monitor.latest_status.rolling_counter) == 16U);
        assert(monitor.rx_frame_count == 5U);
    }
}

static void test_unverified_frame_count_saturates(void)
{
    gateway_monitor_t monitor;
    unsigned i;

    gateway_monitor_init(&monitor, 0U);
    send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_GOOD, 0U, 0U);
    for (i = 0U; i < 256U; ++i) {
        send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_BAD_CRC, 0U, 0U);
    }
    assert(monitor.powertrain.unverified_frames == 255U);
    send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_GOOD, 1U, 0U);
    assert(monitor.counter_error_count == 0U);
    assert(monitor.powertrain.unverified_frames == 0U);
}

static void test_interleaved_streams_are_independent(void)
{
    static const frame_kind_t BAD_KINDS[] = {FRAME_BAD_CRC, FRAME_BAD_RANGE};
    static const uint32_t BAD_FLAGS[] = {GATEWAY_FAULT_CRC, GATEWAY_FAULT_RANGE};
    gateway_monitor_t monitor;
    size_t i;
    size_t k;

    for (i = 0U; i < STREAM_ID_COUNT; ++i) {
        uint16_t faulty = STREAM_IDS[i];
        uint16_t healthy = STREAM_IDS[1U - i];

        for (k = 0U; k < 2U; ++k) {
            gateway_monitor_init(&monitor, 0U);
            send(&monitor, faulty, FRAME_GOOD, 10U, 10U);
            send(&monitor, healthy, FRAME_GOOD, 200U, 11U);
            send(&monitor, faulty, BAD_KINDS[k], 11U, 20U);
            send(&monitor, healthy, FRAME_GOOD, 201U, 21U);
            assert(monitor.fault_flags == BAD_FLAGS[k]);
            send(&monitor, faulty, FRAME_GOOD, 12U, 30U);
            assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
            send(&monitor, healthy, FRAME_GOOD, 202U, 31U);
            assert(monitor.counter_error_count == 0U);

            /* A corrupted frame opens the window of its own stream only */
            send(&monitor, faulty, FRAME_BAD_CRC, 13U, 40U);
            send(&monitor, healthy, FRAME_GOOD, 204U, 41U);
            assert(monitor.fault_flags ==
                   (GATEWAY_FAULT_CRC | GATEWAY_FAULT_COUNTER));
        }
    }
}

static void test_fault_latch_between_diagnostics(void)
{
    const uint16_t id = TELEMETRY_CAN_ID_POWERTRAIN;
    gateway_monitor_t monitor;

    gateway_monitor_init(&monitor, 0U);
    send(&monitor, id, FRAME_GOOD, 0U, 20U);
    send(&monitor, id, FRAME_BAD_CRC, 1U, 40U);
    send(&monitor, id, FRAME_GOOD, 2U, 60U);
    send(&monitor, id, FRAME_BAD_RANGE, 3U, 80U);
    send(&monitor, id, FRAME_GOOD, 5U, 100U);
    send(&monitor, id, FRAME_GOOD, 6U, 120U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);

    /* No ack (transmission failed): the next frame still carries the faults */
    assert(diag_flags(&monitor) ==
           (GATEWAY_FAULT_CRC | GATEWAY_FAULT_RANGE | GATEWAY_FAULT_COUNTER));
    send(&monitor, id, FRAME_GOOD, 7U, 140U);
    assert(diag_flags(&monitor) ==
           (GATEWAY_FAULT_CRC | GATEWAY_FAULT_RANGE | GATEWAY_FAULT_COUNTER));

    gateway_monitor_ack_diagnostics(&monitor);
    assert(diag_flags(&monitor) == GATEWAY_FAULT_NONE);

    /* A timeout that recovered before the next 0x200 is latched as well */
    gateway_monitor_tick(&monitor, 391U);
    send(&monitor, id, FRAME_GOOD, 8U, 400U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
    assert(diag_flags(&monitor) == GATEWAY_FAULT_TIMEOUT);

    /* Ack must not hide a fault that is still live */
    gateway_monitor_tick(&monitor, 651U);
    gateway_monitor_ack_diagnostics(&monitor);
    assert(diag_flags(&monitor) ==
           (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT));
}

/* The last frame before a lost ECU must not keep its fault in 0x200 forever */
static void test_dead_stream_reports_only_the_timeout(void)
{
    const frame_kind_t kinds[] = {FRAME_BAD_CRC, FRAME_BAD_RANGE};
    size_t i;

    for (i = 0U; i < sizeof(kinds) / sizeof(kinds[0]); ++i) {
        const uint8_t event = (kinds[i] == FRAME_BAD_CRC) ? GATEWAY_FAULT_CRC
                                                          : GATEWAY_FAULT_RANGE;
        gateway_monitor_t monitor;

        gateway_monitor_init(&monitor, 0U);
        send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_GOOD, 0U, 20U);
        send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, kinds[i], 1U, 40U);
        assert(diag_flags(&monitor) == event);

        gateway_monitor_ack_diagnostics(&monitor);
        assert(diag_flags(&monitor) == GATEWAY_FAULT_NONE);

        gateway_monitor_tick(&monitor, 100000U);
        gateway_monitor_ack_diagnostics(&monitor);
        assert(diag_flags(&monitor) ==
               (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT));
    }
}

static void test_absent_ecu_and_single_absent_message(void)
{
    static const uint32_t STARTS[] = {0U, 5000U, 0xFFFFFFF0U};
    gateway_monitor_t monitor;
    uint32_t t;
    size_t i;

    for (i = 0U; i < sizeof(STARTS) / sizeof(STARTS[0]); ++i) {
        gateway_monitor_init(&monitor, STARTS[i]);
        gateway_monitor_tick(&monitor, STARTS[i] + 250U);
        assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
        gateway_monitor_tick(&monitor, STARTS[i] + 251U);
        assert(monitor.fault_flags == GATEWAY_FAULT_TIMEOUT);
        gateway_monitor_tick(&monitor, STARTS[i] + 500U);
        assert(monitor.fault_flags == GATEWAY_FAULT_TIMEOUT);
        gateway_monitor_tick(&monitor, STARTS[i] + 501U);
        assert(monitor.fault_flags ==
               (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT));
    }

    for (i = 0U; i < STREAM_ID_COUNT; ++i) {
        uint8_t counter = 0U;

        gateway_monitor_init(&monitor, 0U);
        for (t = 20U; t <= 1000U; t += 20U) {
            send(&monitor, STREAM_IDS[i], FRAME_GOOD, counter++, t);
            gateway_monitor_tick(&monitor, t);
        }
        assert(monitor.fault_flags ==
               ((STREAM_IDS[i] == TELEMETRY_CAN_ID_POWERTRAIN)
                    ? (uint32_t)GATEWAY_FAULT_STATUS_TIMEOUT
                    : (uint32_t)GATEWAY_FAULT_TIMEOUT));
    }
}

static void test_liveness_of_bad_frames(void)
{
    gateway_monitor_t monitor;
    uint8_t counter = 0U;
    uint32_t t;

    /* Out-of-range data proves that the ECU is alive */
    gateway_monitor_init(&monitor, 0U);
    for (t = 20U; t <= 2000U; t += 20U) {
        send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_BAD_RANGE, counter, t);
        send(&monitor, TELEMETRY_CAN_ID_ECU_STATUS, FRAME_BAD_RANGE, counter, t);
        ++counter;
        gateway_monitor_tick(&monitor, t);
        assert(monitor.fault_flags == GATEWAY_FAULT_RANGE);
    }
    assert(monitor.latched_faults == GATEWAY_FAULT_RANGE);
    assert(!monitor.has_received_frame && !monitor.has_received_status);

    /* An out-of-range frame ends a timeout */
    gateway_monitor_tick(&monitor, 2251U);
    assert((monitor.fault_flags & GATEWAY_FAULT_TIMEOUT) != 0U);
    send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_BAD_RANGE, counter, 2260U);
    assert(monitor.fault_flags == GATEWAY_FAULT_RANGE);

    /* CRC-bad frames prove nothing: the timeout is raised and stays */
    gateway_monitor_init(&monitor, 0U);
    for (t = 20U; t <= 1000U; t += 20U) {
        send(&monitor, TELEMETRY_CAN_ID_POWERTRAIN, FRAME_BAD_CRC, 0U, t);
        send(&monitor, TELEMETRY_CAN_ID_ECU_STATUS, FRAME_BAD_CRC, 0U, t);
        gateway_monitor_tick(&monitor, t);
    }
    assert(monitor.fault_flags == (GATEWAY_FAULT_CRC | GATEWAY_FAULT_TIMEOUT |
                                   GATEWAY_FAULT_STATUS_TIMEOUT));
}

static void test_reset_diagnostics(void)
{
    const uint16_t id = TELEMETRY_CAN_ID_POWERTRAIN;
    gateway_monitor_t monitor;

    gateway_monitor_init(&monitor, 0U);
    send(&monitor, id, FRAME_GOOD, 0U, 20U);
    send(&monitor, id, FRAME_BAD_CRC, 1U, 40U);
    send(&monitor, id, FRAME_BAD_RANGE, 2U, 60U);
    send(&monitor, id, FRAME_GOOD, 5U, 80U);
    send(&monitor, id, FRAME_GOOD, 6U, 100U);

    gateway_monitor_reset_diagnostics(&monitor);
    assert(monitor.crc_error_count == 0U);
    assert(monitor.range_error_count == 0U);
    assert(monitor.counter_error_count == 0U);
    assert(monitor.rx_frame_count == 0U);
    assert(diag_flags(&monitor) == GATEWAY_FAULT_NONE);

    /* Counter tracking survives the reset */
    send(&monitor, id, FRAME_GOOD, 7U, 120U);
    assert(monitor.fault_flags == GATEWAY_FAULT_NONE);
    assert(monitor.rx_frame_count == 1U);

    gateway_monitor_reset_diagnostics(NULL);
    gateway_monitor_ack_diagnostics(NULL);
}

int main(void)
{
    test_nominal_and_boundary_values();
    test_crc_corruption_detection();
    test_range_validation();
    test_counter_wraparound_and_timeout_recovery();
    test_ecu_status_codec_and_monitor();
    test_gateway_diagnostics_codec_and_counters();
    test_crc_known_answers_and_golden_frames();
    test_elapsed_and_timestamp_skew();
    test_bad_frame_then_good_frame();
    test_real_loss_next_to_bad_frame();
    test_unverified_frame_count_saturates();
    test_interleaved_streams_are_independent();
    test_fault_latch_between_diagnostics();
    test_dead_stream_reports_only_the_timeout();
    test_absent_ecu_and_single_absent_message();
    test_liveness_of_bad_frames();
    test_reset_diagnostics();

    puts("protocol tests passed");
    return 0;
}
