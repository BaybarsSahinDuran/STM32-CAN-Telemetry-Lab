#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gateway_logger.h"

typedef struct {
    char last_line[192];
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
    gateway_logger_init(&logger, capture_sink, &cap);

    /* 1. Startup ticks before any received frame must remain silent */
    gateway_logger_tick(&logger, 0U);
    gateway_logger_tick(&logger, 250U);
    gateway_logger_tick(&logger, 500U);
    assert(cap.line_count == 0U);

    /* 2. Valid 0x100 frame produces exact diagnostic format */
    telemetry_encode_powertrain(&tx, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_POWERTRAIN, frame, 100U));
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=42\r\n") == 0);

    /* Unknown CAN ID is ignored cleanly */
    assert(!gateway_logger_receive_can(&logger, 0x7FFU, frame, 110U));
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
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 180U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: engine speed out of range\r\n") == 0);

    bad = tx;
    bad.speed_deci_kph = 3050U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 200U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: vehicle speed out of range\r\n") == 0);

    bad = tx;
    bad.throttle_percent = 110U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive_powertrain(&logger, frame, 220U);
    assert(strcmp(cap.last_line,
                  "FAULT   payload: throttle position out of range\r\n") == 0);

    /* 5. CRC mismatch fault */
    tx.rolling_counter = 47U;
    telemetry_encode_powertrain(&tx, frame);
    frame[2] ^= 0xFFU;
    gateway_logger_receive_powertrain(&logger, frame, 240U);
    assert(strcmp(cap.last_line,
                  "FAULT   crc: checksum mismatch\r\n") == 0);

    /* 6. Timeout reporting and periodic throttle (last valid frame was at 140 ms) */
    reset_capture(&cap);
    gateway_logger_tick(&logger, 390U);
    assert(cap.line_count == 0U);

    gateway_logger_tick(&logger, 391U);
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no telemetry received for 251 ms\r\n") == 0);

    gateway_logger_tick(&logger, 500U);
    assert(cap.line_count == 1U);

    gateway_logger_tick(&logger, 641U);
    assert(cap.line_count == 2U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no telemetry received for 501 ms\r\n") == 0);

    /* 7. Fresh valid frame clears timeout and resumes OK stream */
    tx.rolling_counter = 47U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive_powertrain(&logger, frame, 660U);
    assert(cap.line_count == 3U);
    assert(strcmp(cap.last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=47\r\n") == 0);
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
        .bus_off_events = 0U,
        .rx_fifo_overruns = 0U,
        .rx_queue_drops = 0U,
        .tx_mailbox_drops = 0U
    };

    reset_capture(&cap);
    gateway_logger_init(&logger, capture_sink, &cap);

    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 100U));
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "STATUS  state=RUNNING battery=13.85 V flags=0x00 uptime=12s counter=5\r\n") == 0);

    bad_status = status;
    bad_status.battery_mv = 5200U;
    bad_status.rolling_counter = 6U;
    telemetry_encode_ecu_status(&bad_status, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 200U));
    assert(strcmp(cap.last_line,
                  "FAULT   payload: battery voltage out of range\r\n") == 0);

    status.rolling_counter = 8U;
    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(&logger, TELEMETRY_CAN_ID_ECU_STATUS, frame, 300U));
    assert(strcmp(cap.last_line,
                  "FAULT   counter: expected=6 received=8\r\n") == 0);

    reset_capture(&cap);
    gateway_logger_tick(&logger, 800U);
    assert(cap.line_count == 0U);

    gateway_logger_tick(&logger, 801U);
    assert(cap.line_count == 1U);
    assert(strcmp(cap.last_line,
                  "FAULT   timeout: no ecu status received for 501 ms\r\n") == 0);

    gateway_logger_build_diagnostics(&logger, diag_frame);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &diag) == TELEMETRY_OK);
    assert(diag.active_fault_flags == GATEWAY_FAULT_STATUS_TIMEOUT);
    assert(diag.crc_error_count == 0U);
    assert(diag.range_error_count == 1U);
    assert(diag.counter_error_count == 1U);
    assert(diag.rx_frame_count == 2U);
    assert(diag.rolling_counter == 0U);

    gateway_logger_report_bus_health(&logger, &bus);
    assert(strcmp(
        cap.last_line,
        "BUS     mode=SILENT_LOOPBACK state=ERR_ACTIVE tec=0 rec=0 lec=NONE "
        "boff=0 ovr=0 qdrop=0 txdrop=0 rx=2 crc_err=0 rng_err=1 cnt_err=1\r\n") == 0);
}

int main(void)
{
    test_powertrain_logging_and_timeouts();
    test_ecu_status_diagnostics_and_bus_health();

    puts("gateway logger tests passed");
    return 0;
}
