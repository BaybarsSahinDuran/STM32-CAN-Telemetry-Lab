#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gateway_logger.h"

typedef struct {
    char last_line[256];
    unsigned line_count;
} capture_ctx_t;

static void capture_sink(const char *data, size_t length, void *user_ctx)
{
    capture_ctx_t *ctx = (capture_ctx_t *)user_ctx;
    size_t copy_len = (length < (sizeof(ctx->last_line) - 1U))
                          ? length
                          : (sizeof(ctx->last_line) - 1U);
    memcpy(ctx->last_line, data, copy_len);
    ctx->last_line[copy_len] = '\0';
    ++ctx->line_count;
}

static void reset_capture(capture_ctx_t *ctx)
{
    ctx->last_line[0] = '\0';
    ctx->line_count = 0U;
}

static void test_powertrain_logging_and_timeouts(void)
{
    gateway_logger_t logger;
    capture_ctx_t cap;
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t tx = {
        .rpm = 2450U,
        .speed_deci_kph = 623U,
        .coolant_c = 91,
        .throttle_percent = 38U,
        .rolling_counter = 42U
    };
    telemetry_powertrain_t bad;

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap, 0U);

    /* 1. Startup stays silent up to the timeout threshold */
    gateway_logger_tick(&logger, 0U);
    gateway_logger_tick(&logger, 250U);
    assert(cap.line_count == 0U);

    /* 2. Valid 0x100 frame produces exact diagnostic format */
    telemetry_encode_powertrain(&tx, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_POWERTRAIN, frame, 100U, NULL));
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=42\r\n") == 0);

    /* Unknown CAN ID is ignored cleanly */
    assert(!gateway_logger_receive_can(&logger, 0x7FFU, frame, 110U, NULL));
    assert(cap.line_count == 1U);

    /* Ticks while bus is healthy must not emit duplicate OK lines */
    gateway_logger_tick(&logger, 200U);
    gateway_logger_tick(&logger, 350U);
    assert(cap.line_count == 1U);

    /* 3. Counter discontinuity reports expected vs received */
    tx.rolling_counter = 45U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive_powertrain(&logger, frame, 120U);
    assert(cap.line_count == 2U);
    assert(strcmp(cap.last_line,
                  "FAULT   counter: expected=43 received=45\r\n") == 0);

    /* Next sequential frame recovers back to OK */
    tx.rolling_counter = 46U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive_powertrain(&logger, frame, 140U);
    assert(cap.line_count == 3U);
    assert(strcmp(cap.last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=46\r\n") == 0);

    /* 4. Field-specific out-of-range messages */
    bad = tx;
    bad.coolant_c = 155;
    bad.rolling_counter = 47U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 160U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: coolant temperature out of range\r\n") == 0);

    bad = tx;
    bad.rpm = 8500U;
    bad.rolling_counter = 48U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 180U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: engine speed out of range\r\n") == 0);

    bad = tx;
    bad.speed_deci_kph = 3050U;
    bad.rolling_counter = 49U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 200U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: vehicle speed out of range\r\n") == 0);

    bad = tx;
    bad.throttle_percent = 110U;
    bad.rolling_counter = 50U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 220U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: throttle position out of range\r\n") == 0);

    /* 5. CRC mismatch fault */
    tx.rolling_counter = 51U;
    telemetry_encode_powertrain(&tx, frame);
    frame[2] ^= 0xFFU;
    gateway_logger_receive_powertrain(&logger, frame, 240U);
    assert(strcmp(cap.last_line,
                  "FAULT   crc: checksum mismatch\r\n") == 0);
    assert(logger.monitor.counter_error_count == 1U);

    /* 6. Timeout is measured from the last CRC-valid frame (220 ms) */
    reset_capture(&cap);
    gateway_logger_tick(&logger, 470U);
    assert(cap.line_count == 0U);

    gateway_logger_tick(&logger, 471U);
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no valid telemetry for 251 ms\r\n") == 0);
    assert(logger.monitor.fault_flags ==
           (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_CRC));

    gateway_logger_tick(&logger, 500U);
    assert(cap.line_count == 1U);

    /* 7. Fresh valid frame clears timeout and resumes OK stream */
    tx.rolling_counter = 52U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive_powertrain(&logger, frame, 501U);
    assert(cap.line_count == 2U);
    assert(strcmp(cap.last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=52\r\n") == 0);
}

static void test_ecu_status_diagnostics_and_bus_health(void)
{
    gateway_logger_t logger;
    capture_ctx_t cap;
    uint8_t frame[TELEMETRY_CAN_DLC];
    uint8_t diag_frame[TELEMETRY_CAN_DLC];
    telemetry_gateway_diagnostics_t diag;
    telemetry_ecu_status_t status = {
        .state = ECU_STATE_RUNNING,
        .status_flags = ECU_STATUS_FLAG_NONE,
        .battery_mv = 13850U,
        .uptime_sec = 12U,
        .rolling_counter = 5U
    };
    telemetry_ecu_status_t bad_status;
    can_bus_health_t bus = {
        .mode = CAN_OPERATING_SILENT_LOOPBACK,
        .tec = 0U,
        .rec = 0U,
        .last_error_code = CAN_LEC_NONE,
        .error_warning = false,
        .error_passive = false,
        .bus_off = false,
        .synchronized = true,
        .bus_off_events = 0U,
        .rx_fifo_overruns = 0U,
        .rx_queue_drops = 0U,
        .tx_mailbox_drops = 0U
    };

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap, 0U);

    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 100U, NULL));
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "STATUS  state=RUNNING battery=13.85 V flags=0x00 uptime=12s counter=5\r\n") == 0);

    bad_status = status;
    bad_status.battery_mv = 5200U;
    bad_status.rolling_counter = 6U;
    telemetry_encode_ecu_status(&bad_status, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 200U, NULL));
    assert(strcmp(cap.last_line,
                  "FAULT   payload: battery voltage out of range\r\n") == 0);

    status.rolling_counter = 8U;
    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 300U, NULL));
    assert(strcmp(cap.last_line,
                  "FAULT   counter: expected=7 received=8\r\n") == 0);

    reset_capture(&cap);
    gateway_logger_tick(&logger, 800U); /* 0x100 was never sent */
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no valid telemetry since start (800 ms)\r\n") == 0);

    gateway_logger_tick(&logger, 801U);
    assert(cap.line_count == 2U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no valid ecu status for 501 ms\r\n") == 0);

    gateway_logger_build_diagnostics(&logger, diag_frame);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &diag) == TELEMETRY_OK);
    assert(diag.active_fault_flags ==
           (GATEWAY_FAULT_TIMEOUT | GATEWAY_FAULT_STATUS_TIMEOUT |
            GATEWAY_FAULT_RANGE | GATEWAY_FAULT_COUNTER));
    assert(diag.crc_error_count == 0U);
    assert(diag.range_error_count == 1U);
    assert(diag.counter_error_count == 1U);
    assert(diag.rx_frame_count == 2U);
    assert(diag.rolling_counter == 0U);

    gateway_logger_report_bus_health(&logger, &bus);
    assert(strcmp(
        cap.last_line,
        "BUS     mode=SILENT_LOOPBACK state=ERR_ACTIVE sync=OK tec=0 rec=0 lec=NONE "
        "boff=0 ovr=0 qdrop=0 txdrop=0 rx=2 crc_err=0 rng_err=1 cnt_err=1\r\n") == 0);
}

static void test_startup_and_repeated_timeout_lines(void)
{
    gateway_logger_t logger;
    capture_ctx_t cap;
    uint32_t t;

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap, 5000U);

    gateway_logger_tick(&logger, 5250U);
    assert(cap.line_count == 0U);
    gateway_logger_tick(&logger, 5251U);
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no valid telemetry since start (251 ms)\r\n") == 0);
    gateway_logger_tick(&logger, 5501U);
    assert(cap.line_count == 2U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no valid ecu status since start (501 ms)\r\n") == 0);

    for (t = 5502U; t < 6251U; ++t) {
        gateway_logger_tick(&logger, t);
    }
    assert(cap.line_count == 2U);
    gateway_logger_tick(&logger, 6251U);
    assert(cap.line_count == 3U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no valid telemetry since start (1251 ms)\r\n") == 0);
    gateway_logger_tick(&logger, 6500U);
    assert(cap.line_count == 3U);
    gateway_logger_tick(&logger, 6501U);
    assert(cap.line_count == 4U);
}

static void test_timestamp_ahead_of_main_loop(void)
{
    gateway_logger_t logger;
    capture_ctx_t cap;
    uint8_t frame[TELEMETRY_CAN_DLC];
    const telemetry_powertrain_t pt = {.rpm = 2000U, .rolling_counter = 1U};
    const telemetry_ecu_status_t status = {
        .state = ECU_STATE_RUNNING, .battery_mv = 13850U, .rolling_counter = 1U
    };

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap, 0xFFFFFFF0U);
    telemetry_encode_powertrain(&pt, frame);
    gateway_logger_receive_powertrain(&logger, frame, 0U);
    telemetry_encode_ecu_status(&status, frame);
    gateway_logger_receive_ecu_status(&logger, frame, 0U);
    assert(cap.line_count == 2U);

    gateway_logger_tick(&logger, 0xFFFFFFFFU);
    assert(cap.line_count == 2U);
    assert(logger.monitor.fault_flags == GATEWAY_FAULT_NONE);
}

static void test_frame_result_is_per_message(void)
{
    gateway_logger_t logger;
    capture_ctx_t cap;
    uint8_t frame[TELEMETRY_CAN_DLC];
    uint32_t faults = 0xFFFFFFFFU;
    telemetry_powertrain_t pt = {.rpm = 2000U, .rolling_counter = 1U};
    telemetry_ecu_status_t status = {
        .state = ECU_STATE_RUNNING, .battery_mv = 13850U, .rolling_counter = 1U
    };

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap, 0U);

    /* A bad 0x100 must not leak into the following 0x101 line */
    telemetry_encode_powertrain(&pt, frame);
    frame[0] ^= 0x01U;
    assert(gateway_logger_receive_can(
        &logger, TELEMETRY_CAN_ID_POWERTRAIN, frame, 10U, &faults));
    assert(faults == GATEWAY_FAULT_CRC);
    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(
        &logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 11U, &faults));
    assert(faults == GATEWAY_FAULT_NONE);
    assert(strncmp(cap.last_line, "STATUS  ", 8U) == 0);
    assert(logger.monitor.fault_flags == GATEWAY_FAULT_CRC);

    /* And the other way round */
    status.battery_mv = 5000U;
    status.rolling_counter = 2U;
    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(
        &logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 20U, &faults));
    assert(faults == GATEWAY_FAULT_RANGE);
    telemetry_encode_powertrain(&pt, frame);
    assert(gateway_logger_receive_can(
        &logger, TELEMETRY_CAN_ID_POWERTRAIN, frame, 21U, &faults));
    assert(faults == GATEWAY_FAULT_NONE);
    assert(strncmp(cap.last_line, "OK      ", 8U) == 0);

    /* RANGE wins over COUNTER in the log; both are returned */
    pt.rpm = 9000U;
    pt.rolling_counter = 9U;
    telemetry_encode_powertrain(&pt, frame);
    assert(gateway_logger_receive_can(
        &logger, TELEMETRY_CAN_ID_POWERTRAIN, frame, 30U, &faults));
    assert(faults == (GATEWAY_FAULT_RANGE | GATEWAY_FAULT_COUNTER));
    assert(strcmp(cap.last_line,
                  "FAULT   payload: engine speed out of range\r\n") == 0);

    assert(!gateway_logger_receive_can(&logger, 0x7FFU, frame, 40U, &faults));
    assert(faults == GATEWAY_FAULT_NONE);
}

static void test_diagnostics_ack(void)
{
    gateway_logger_t logger;
    uint8_t frame[TELEMETRY_CAN_DLC] = {0U}; /* CRC of zeros is not zero */
    telemetry_gateway_diagnostics_t diag;
    const telemetry_powertrain_t pt = {.rpm = 2000U, .rolling_counter = 1U};

    gateway_logger_init(&logger, NULL, NULL, 0U);
    gateway_logger_receive_powertrain(&logger, frame, 10U);
    telemetry_encode_powertrain(&pt, frame);
    gateway_logger_receive_powertrain(&logger, frame, 20U);

    gateway_logger_build_diagnostics(&logger, frame);
    gateway_logger_build_diagnostics(&logger, frame);
    assert(telemetry_decode_gateway_diagnostics(frame, &diag) == TELEMETRY_OK);
    assert(diag.active_fault_flags == GATEWAY_FAULT_CRC);

    gateway_logger_ack_diagnostics(&logger);
    gateway_logger_build_diagnostics(&logger, frame);
    assert(telemetry_decode_gateway_diagnostics(frame, &diag) == TELEMETRY_OK);
    assert(diag.active_fault_flags == GATEWAY_FAULT_NONE);
    assert(diag.rolling_counter == 2U);
}

static void test_values_and_names_that_are_easy_to_misprint(void)
{
    gateway_monitor_t monitor;
    can_bus_health_t health = {0};
    char line[256];
    telemetry_powertrain_t pt = {.rpm = 900U, .coolant_c = -7, .rolling_counter = 1U};
    telemetry_ecu_status_t status = {
        .state = ECU_STATE_RUNNING, .status_flags = 0x0AU, .battery_mv = 13050U,
        .rolling_counter = 1U
    };
    uint8_t frame[TELEMETRY_CAN_DLC];

    gateway_monitor_init(&monitor, 0U);
    telemetry_encode_powertrain(&pt, frame);
    gateway_monitor_receive(&monitor, frame, 10U);
    telemetry_encode_ecu_status(&status, frame);
    gateway_monitor_receive_ecu_status(&monitor, frame, 10U);

    (void)gateway_logger_format_status(&monitor, 10U, line, sizeof(line));
    assert(strstr(line, "coolant=-7 C") != NULL);
    (void)gateway_logger_format_ecu_status(&monitor, line, sizeof(line));
    assert(strstr(line, "battery=13.05 V flags=0x0A") != NULL);

    health.error_warning = true;
    (void)gateway_logger_format_bus_health(&health, &monitor, line, sizeof(line));
    assert(strstr(line, "state=ERR_WARN ") != NULL);
    health.bus_off = true;
    (void)gateway_logger_format_bus_health(&health, &monitor, line, sizeof(line));
    assert(strstr(line, "state=BUS_OFF ") != NULL);
}

static void test_worst_case_bus_line_is_not_truncated(void)
{
    gateway_logger_t logger;
    capture_ctx_t cap;
    const can_bus_health_t bus = {
        .mode = CAN_OPERATING_SILENT_LOOPBACK,
        .tec = 255U,
        .rec = 255U,
        .last_error_code = CAN_LEC_BIT_RECESSIVE,
        .error_passive = true,
        .synchronized = false,
        .bus_off_events = UINT32_MAX,
        .rx_fifo_overruns = UINT32_MAX,
        .rx_queue_drops = UINT32_MAX,
        .tx_mailbox_drops = UINT32_MAX
    };

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap, 0U);
    logger.monitor.rx_frame_count = UINT16_MAX;
    logger.monitor.crc_error_count = UINT8_MAX;
    logger.monitor.range_error_count = UINT8_MAX;
    logger.monitor.counter_error_count = UINT8_MAX;

    gateway_logger_report_bus_health(&logger, &bus);
    assert(strcmp(
        cap.last_line,
        "BUS     mode=SILENT_LOOPBACK state=ERR_PASSIVE sync=WAIT tec=255 rec=255 "
        "lec=BIT_REC boff=4294967295 ovr=4294967295 qdrop=4294967295 "
        "txdrop=4294967295 rx=65535 crc_err=255 rng_err=255 cnt_err=255\r\n") == 0);
}

int main(void)
{
    test_powertrain_logging_and_timeouts();
    test_ecu_status_diagnostics_and_bus_health();
    test_startup_and_repeated_timeout_lines();
    test_timestamp_ahead_of_main_loop();
    test_frame_result_is_per_message();
    test_diagnostics_ack();
    test_values_and_names_that_are_easy_to_misprint();
    test_worst_case_bus_line_is_not_truncated();

    puts("gateway logger tests passed");
    return 0;
}
