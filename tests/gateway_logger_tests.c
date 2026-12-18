#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gateway_logger.h"

static char last_line[128];
static unsigned line_count;

static void capture_writer(const char *line)
{
    strncpy(last_line, line, sizeof(last_line) - 1U);
    last_line[sizeof(last_line) - 1U] = '\0';
    ++line_count;
}

static void reset_capture(void)
{
    last_line[0] = '\0';
    line_count = 0U;
}

static void test_powertrain_logging_and_timeouts(void)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t tx = {
        .rpm = 2450U,
        .speed_deci_kph = 623U,
        .coolant_c = 91,
        .throttle_percent = 38U,
        .rolling_counter = 42U
    };
    telemetry_powertrain_t bad;

    gateway_logger_init();
    gateway_logger_set_writer(capture_writer);
    reset_capture();

    /* 1. Startup ticks before any received frame must remain silent */
    gateway_logger_tick(0U);
    gateway_logger_tick(250U);
    gateway_logger_tick(500U);
    assert(line_count == 0U);

    /* 2. Valid 0x100 frame produces exact README diagnostic format */
    telemetry_encode_powertrain(&tx, frame);
    assert(gateway_logger_receive_can(TELEMETRY_CAN_ID_POWERTRAIN, frame, 100U));
    assert(line_count == 1U);
    assert(strcmp(last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=42\r\n") == 0);

    /* Unknown CAN ID is ignored cleanly */
    assert(!gateway_logger_receive_can(0x7FFU, frame, 110U));
    assert(line_count == 1U);

    /* Ticks while bus is healthy must not emit duplicate OK lines */
    gateway_logger_tick(200U);
    gateway_logger_tick(350U);
    assert(line_count == 1U);

    /* 3. Counter discontinuity reports expected vs received */
    tx.rolling_counter = 45U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive(frame, 120U);
    assert(line_count == 2U);
    assert(strcmp(last_line,
                  "FAULT   counter: expected=43 received=45\r\n") == 0);

    /* Next sequential frame recovers back to OK */
    tx.rolling_counter = 46U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive(frame, 140U);
    assert(line_count == 3U);
    assert(strcmp(last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=46\r\n") == 0);

    /* 4. Field-specific out-of-range messages */
    bad = tx;
    bad.coolant_c = 155;
    bad.rolling_counter = 47U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive(frame, 160U);
    assert(strcmp(last_line,
                  "FAULT   payload: coolant temperature out of range\r\n") == 0);

    bad = tx;
    bad.rpm = 8500U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive(frame, 180U);
    assert(strcmp(last_line,
                  "FAULT   payload: engine speed out of range\r\n") == 0);

    bad = tx;
    bad.speed_deci_kph = 3050U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive(frame, 200U);
    assert(strcmp(last_line,
                  "FAULT   payload: vehicle speed out of range\r\n") == 0);

    bad = tx;
    bad.throttle_percent = 110U;
    telemetry_encode_powertrain(&bad, frame);
    gateway_logger_receive(frame, 220U);
    assert(strcmp(last_line,
                  "FAULT   payload: throttle position out of range\r\n") == 0);

    /* 5. CRC mismatch fault */
    tx.rolling_counter = 47U;
    telemetry_encode_powertrain(&tx, frame);
    frame[2] ^= 0xFFU;
    gateway_logger_receive(frame, 240U);
    assert(strcmp(last_line,
                  "FAULT   crc: checksum mismatch\r\n") == 0);

    /* 6. Timeout reporting and periodic throttle (last valid frame was at 140 ms) */
    reset_capture();
    gateway_logger_tick(390U);
    assert(line_count == 0U);

    gateway_logger_tick(391U);
    assert(line_count == 1U);
    assert(strcmp(last_line,
                  "FAULT   timeout: no telemetry received for 251 ms\r\n") == 0);

    gateway_logger_tick(500U);
    assert(line_count == 1U);

    gateway_logger_tick(641U);
    assert(line_count == 2U);
    assert(strcmp(last_line,
                  "FAULT   timeout: no telemetry received for 501 ms\r\n") == 0);

    /* 7. Fresh valid frame clears timeout and resumes OK stream */
    tx.rolling_counter = 47U;
    telemetry_encode_powertrain(&tx, frame);
    gateway_logger_receive(frame, 660U);
    assert(line_count == 3U);
    assert(strcmp(last_line,
                  "OK      rpm=2450 speed=62.3 km/h coolant=91 C throttle=38% counter=47\r\n") == 0);
}

static void test_ecu_status_and_gateway_diagnostics(void)
{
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

    gateway_logger_init();
    gateway_logger_set_writer(capture_writer);
    reset_capture();

    /* Valid 0x101 ECU_STATUS frame */
    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(TELEMETRY_CAN_ID_ECU_STATUS, frame, 100U));
    assert(line_count == 1U);
    assert(strcmp(last_line,
                  "STATUS  state=RUNNING battery=13.85 V flags=0x00 uptime=12s counter=5\r\n") == 0);

    /* Out-of-range battery voltage on 0x101 */
    bad_status = status;
    bad_status.battery_mv = 5200U;
    bad_status.rolling_counter = 6U;
    telemetry_encode_ecu_status(&bad_status, frame);
    assert(gateway_logger_receive_can(TELEMETRY_CAN_ID_ECU_STATUS, frame, 200U));
    assert(strcmp(last_line,
                  "FAULT   payload: battery voltage out of range\r\n") == 0);

    /* Counter jump on 0x101 (expected 6, received 8) */
    status.rolling_counter = 8U;
    telemetry_encode_ecu_status(&status, frame);
    assert(gateway_logger_receive_can(TELEMETRY_CAN_ID_ECU_STATUS, frame, 300U));
    assert(strcmp(last_line,
                  "FAULT   counter: expected=6 received=8\r\n") == 0);

    /* 0x101 timeout after > 500 ms */
    reset_capture();
    gateway_logger_tick(800U);
    assert(line_count == 0U);

    gateway_logger_tick(801U);
    assert(line_count == 1U);
    assert(strcmp(last_line,
                  "FAULT   timeout: no ecu status received for 501 ms\r\n") == 0);

    /* 0x200 GATEWAY_DIAGNOSTICS reflects accumulated counters and rolling counter */
    gateway_logger_build_diagnostics(diag_frame);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &diag) == TELEMETRY_OK);
    assert(diag.active_fault_flags == GATEWAY_FAULT_STATUS_TIMEOUT);
    assert(diag.crc_error_count == 0U);
    assert(diag.range_error_count == 1U);
    assert(diag.counter_error_count == 1U);
    assert(diag.rx_frame_count == 2U);
    assert(diag.rolling_counter == 0U);

    gateway_logger_build_diagnostics(diag_frame);
    assert(telemetry_decode_gateway_diagnostics(diag_frame, &diag) == TELEMETRY_OK);
    assert(diag.rolling_counter == 1U);
}

int main(void)
{
    test_powertrain_logging_and_timeouts();
    test_ecu_status_and_gateway_diagnostics();

    puts("gateway logger tests passed");
    return 0;
}
