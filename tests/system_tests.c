/*
 * System tests: real ECU and gateway application code on the virtual CAN bench.
 *
 * Expected bytes and log lines are written out from README.md instead of being
 * produced by the production codec, so a mistake shared by both nodes is found.
 *
 * Run with --update-golden to rewrite tests/bench/golden (docs/virtual-bench.md).
 */
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench_scenarios.h"
#include "virtual_bench.h"

#define ID_POWERTRAIN 0x100U
#define ID_ECU_STATUS 0x101U
#define ID_DIAG       0x200U

/* README.md: fault flags in byte 0 of 0x200 */
#define FLAG_TIMEOUT        0x01U
#define FLAG_CRC            0x02U
#define FLAG_RANGE          0x04U
#define FLAG_COUNTER        0x08U
#define FLAG_STATUS_TIMEOUT 0x10U

/*
 * Both nodes boot at 0 ms, so frames are queued at multiples of 20, 100 and
 * 500 ms. Acting 50 ms after a 0x200 leaves room before the next frame (+60 ms).
 */
#define T_ACT_MS 5050U

static virtual_bench_t g_bench;
static char g_expected[BENCH_UART_CAPACITY];
static size_t g_expected_length;

/* -------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* -------------------------------------------------------------------------- */

static void start_ideal(void)
{
    const bench_config_t config = {0};

    bench_init(&g_bench, &config);
}

static void start_and_run_to_action(void)
{
    start_ideal();
    bench_run_ms(&g_bench, T_ACT_MS);
    bench_clear_records(&g_bench);
}

static void run_until_ms(uint32_t at_ms)
{
    assert(at_ms >= bench_now_ms(&g_bench));
    bench_run_ms(&g_bench, at_ms - bench_now_ms(&g_bench));
}

static uint32_t count_frames(uint16_t std_id)
{
    uint32_t count = 0U;
    uint32_t i;

    for (i = 0U; i < g_bench.trace_count; ++i) {
        count += (g_bench.trace[i].std_id == std_id) ? 1U : 0U;
    }
    return count;
}

/* First frame with this ID that was queued in the given millisecond */
static const bench_trace_t *frame_queued_at(uint16_t std_id, uint32_t at_ms)
{
    uint32_t i;

    for (i = 0U; i < g_bench.trace_count; ++i) {
        if (g_bench.trace[i].std_id == std_id &&
            g_bench.trace[i].queued_us / 1000U == at_ms) {
            return &g_bench.trace[i];
        }
    }
    fprintf(stderr, "no 0x%03X queued at %u ms\n", (unsigned)std_id, (unsigned)at_ms);
    assert(false);
    return NULL;
}

/* Bitwise reference for the CRC-8/SAE-J1850 definition in README.md */
static uint8_t reference_crc8(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFU;
    uint32_t bit;

    for (bit = 0U; bit < length * 8U; ++bit) {
        uint32_t in = ((uint32_t)data[bit / 8U] >> (7U - (bit % 8U))) & 1U;
        uint32_t feedback = ((crc >> 7U) & 1U) ^ in;

        crc = ((crc << 1U) & 0xFFU) ^ (feedback * 0x1DU);
    }
    return (uint8_t)(crc ^ 0xFFU);
}

/* Checks bytes 0-3 and the CRC of the 0x200 frame queued at at_ms */
static void assert_diag(uint32_t at_ms,
                        uint32_t flags,
                        uint32_t crc_errors,
                        uint32_t range_errors,
                        uint32_t counter_errors)
{
    const uint8_t *d = frame_queued_at(ID_DIAG, at_ms)->data;

    if (d[0] != flags || d[1] != crc_errors || d[2] != range_errors ||
        d[3] != counter_errors) {
        fprintf(stderr, "0x200 at %u ms: %02X %u %u %u, expected %02X %u %u %u\n",
                (unsigned)at_ms, d[0], d[1], d[2], d[3], (unsigned)flags,
                (unsigned)crc_errors, (unsigned)range_errors,
                (unsigned)counter_errors);
        assert(false);
    }
    assert(d[7] == reference_crc8(d, 7U));
}

static uint32_t count_log(const char *text)
{
    const char *at = g_bench.uart;
    uint32_t count = 0U;

    while ((at = strstr(at, text)) != NULL) {
        at += strlen(text);
        ++count;
    }
    return count;
}

/* The text must be a complete line and appear exactly once */
static void assert_logged_once(const char *line)
{
    size_t length = strlen(line);
    const char *at = g_bench.uart;
    uint32_t count = 0U;

    while ((at = strstr(at, line)) != NULL) {
        if ((at == g_bench.uart || at[-1] == '\n') &&
            strncmp(&at[length], "\r\n", 2U) == 0) {
            ++count;
        }
        at += length;
    }
    if (count != 1U) {
        fprintf(stderr, "logged %u times: %s\n", (unsigned)count, line);
        assert(false);
    }
}

static void expect_line(const char *format, ...)
{
    va_list args;
    int length;

    va_start(args, format);
    length = vsnprintf(&g_expected[g_expected_length],
                       sizeof(g_expected) - g_expected_length, format, args);
    va_end(args);
    assert(length > 0);
    g_expected_length += (size_t)length;
    assert(g_expected_length + 3U < sizeof(g_expected));
    memcpy(&g_expected[g_expected_length], "\r\n", 3U);
    g_expected_length += 2U;
}

static void report_first_difference(const char *name,
                                    const char *expected,
                                    size_t expected_length)
{
    size_t line_start = 0U;
    size_t i = 0U;
    uint32_t line = 1U;

    while (i < expected_length && i < g_bench.uart_length &&
           expected[i] == g_bench.uart[i]) {
        if (expected[i] == '\n') {
            ++line;
            line_start = i + 1U;
        }
        ++i;
    }
    fprintf(stderr, "%s: first difference in line %u\n  expected: %.*s\n  actual:   %.*s\n",
            name, (unsigned)line,
            (int)strcspn(&expected[line_start], "\r\n"), &expected[line_start],
            (int)strcspn(&g_bench.uart[line_start], "\r\n"), &g_bench.uart[line_start]);
}

static void assert_log_equals_expected(void)
{
    if (g_expected_length != g_bench.uart_length ||
        memcmp(g_expected, g_bench.uart, g_expected_length) != 0) {
        g_expected[g_expected_length] = '\0';
        report_first_difference("UART log", g_expected, g_expected_length);
        assert(false);
    }
}

/* Derives the whole expected UART log from the raw bytes seen on the bus */
static void assert_log_matches_healthy_bus(void)
{
    static const char *const STATES[] = {"INIT", "RUNNING", "DERATED", "FAULT"};
    uint32_t i;

    g_expected_length = 0U;
    for (i = 0U; i < g_bench.trace_count; ++i) {
        const uint8_t *d = g_bench.trace[i].data;

        assert(g_bench.trace[i].dlc == 8U);
        assert(d[7] == reference_crc8(d, 7U));
        if (g_bench.trace[i].std_id == ID_POWERTRAIN) {
            uint32_t speed = d[2] + (256U * d[3]);

            expect_line("OK      rpm=%u speed=%u.%u km/h coolant=%d C throttle=%u%% counter=%u",
                        (unsigned)(d[0] + (256U * d[1])),
                        (unsigned)(speed / 10U), (unsigned)(speed % 10U),
                        (int)d[4] - 40, (unsigned)d[5], (unsigned)d[6]);
        } else if (g_bench.trace[i].std_id == ID_ECU_STATUS) {
            uint32_t millivolt = d[2] + (256U * d[3]);

            assert(d[0] <= 3U);
            expect_line("STATUS  state=%s battery=%u.%02u V flags=0x%02X uptime=%us counter=%u",
                        STATES[d[0]], (unsigned)(millivolt / 1000U),
                        (unsigned)((millivolt % 1000U) / 10U), (unsigned)d[1],
                        (unsigned)(d[4] + (256U * d[5])), (unsigned)d[6]);
        }
    }
    assert_log_equals_expected();
}

/* No fault flag or error count in any 0x200, and correct RX counts and counters */
static void assert_all_diags_clean(void)
{
    uint32_t diags = 0U;
    uint32_t i;

    for (i = 0U; i < g_bench.trace_count; ++i) {
        const bench_trace_t *rec = &g_bench.trace[i];

        if (rec->std_id == ID_DIAG) {
            uint32_t received = 0U;
            uint32_t k;

            /* Every ECU frame that was complete when this 0x200 was built */
            for (k = 0U; k < i; ++k) {
                received += (g_bench.trace[k].std_id != ID_DIAG &&
                             g_bench.trace[k].end_us <= rec->queued_us) ? 1U : 0U;
            }

            assert(rec->data[0] == 0U && rec->data[1] == 0U);
            assert(rec->data[2] == 0U && rec->data[3] == 0U);
            assert(rec->data[4] + (256U * rec->data[5]) == received);
            assert(rec->data[6] == (uint8_t)diags);
            assert(rec->data[7] == reference_crc8(rec->data, 7U));
            ++diags;
        }
    }
    assert(diags > 0U);
}

static void assert_period(uint16_t std_id, uint32_t period_us)
{
    const bench_trace_t *prev = NULL;
    uint32_t i;

    for (i = 0U; i < g_bench.trace_count; ++i) {
        const bench_trace_t *rec = &g_bench.trace[i];

        if (rec->std_id != std_id) {
            continue;
        }
        if (prev != NULL) {
            assert(rec->queued_us - prev->queued_us == period_us);
            assert(rec->data[6] == (uint8_t)(prev->data[6] + 1U));
        }
        prev = rec;
    }
    assert(prev != NULL);
}

/* -------------------------------------------------------------------------- */
/* The bench itself                                                           */
/* -------------------------------------------------------------------------- */

/* Lengths computed with a separate bit-level script */
static void test_bench_frame_length(void)
{
    static const uint8_t ZEROS[8] = {0};
    static const uint8_t ONES[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    static const uint8_t ALTERNATING[8] = {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55};
    static const uint8_t STATUS[8] = {0x01, 0x00, 0x1A, 0x36, 0x05, 0x00, 0x31, 0x7E};

    assert(bench_frame_bits(0x100U, ZEROS, 8U) == 126U);
    assert(bench_frame_bits(0x100U, ALTERNATING, 8U) == 113U);
    assert(bench_frame_bits(0x101U, STATUS, 8U) == 120U);
    assert(bench_frame_bits(0x200U, ZEROS, 0U) == 51U);
    assert(bench_frame_bits(0x7FFU, ONES, 8U) == 126U);
}

static void test_bench_arbitration_and_mailboxes(void)
{
    static const uint8_t DATA[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const bench_trace_t *t = g_bench.trace;

    /* Same instant: the lowest offered ID wins, but each node keeps FIFO order */
    start_ideal();
    bench_run_ms(&g_bench, 10U);
    assert(bench_transmit(&g_bench, BENCH_GATEWAY, 0x200U, DATA, 8U) == BXCAN_OK);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x101U, DATA, 8U) == BXCAN_OK);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_OK);
    bench_run_ms(&g_bench, 5U);
    assert(g_bench.trace_count == 3U);
    assert(t[0].std_id == 0x101U && t[1].std_id == 0x100U && t[2].std_id == 0x200U);
    assert(t[0].start_us == 10000U);
    assert(t[0].end_us == 10000U + (2U * bench_frame_bits(0x101U, DATA, 8U)));
    assert(t[1].start_us == t[0].end_us && t[2].start_us == t[1].end_us);

    /* A running frame is never interrupted by a more important one */
    start_ideal();
    bench_run_ms(&g_bench, 10U);
    bench_delay_next(&g_bench, 0x100U, 50U, 1U);
    assert(bench_transmit(&g_bench, BENCH_GATEWAY, 0x200U, DATA, 8U) == BXCAN_OK);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_OK);
    bench_run_ms(&g_bench, 5U);
    assert(g_bench.trace_count == 2U);
    assert(t[0].std_id == 0x200U && t[1].std_id == 0x100U);
    assert(t[1].start_us == t[0].end_us);

    /* Three mailboxes, then failure */
    start_ideal();
    bench_run_ms(&g_bench, 10U);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_OK);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_OK);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_OK);
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_ERR_TX_FULL);
    assert(g_bench.node[BENCH_ECU].tx_mailbox_drops == 1U);
}

/* Unplugged in the middle of a frame: it is not received, but sent again later */
static void test_bench_disconnect_aborts_frame(void)
{
    static const uint8_t DATA[8] = {0};

    start_ideal();
    bench_run_ms(&g_bench, 10U);
    bench_delay_next(&g_bench, 0x100U, 900U, 1U); /* On the wire 900..~1150 us */
    assert(bench_transmit(&g_bench, BENCH_ECU, 0x100U, DATA, 8U) == BXCAN_OK);
    bench_run_ms(&g_bench, 1U);
    assert(g_bench.wire[0].busy && g_bench.trace_count == 0U);
    bench_set_connected(&g_bench, BENCH_ECU, false);
    bench_run_ms(&g_bench, 5U);
    assert(g_bench.trace_count == 0U);
    assert(g_bench.node[BENCH_ECU].ack_errors > 0U);
    bench_set_connected(&g_bench, BENCH_ECU, true);
    bench_run_ms(&g_bench, 1U);
    assert(count_frames(0x100U) == 1U);
}

/* -------------------------------------------------------------------------- */
/* Normal operation                                                           */
/* -------------------------------------------------------------------------- */

static void test_healthy_minute(void)
{
    start_ideal();
    bench_run_ms(&g_bench, 60010U);

    assert(count_frames(ID_POWERTRAIN) == 3000U);
    assert(count_frames(ID_ECU_STATUS) == 600U);
    assert(count_frames(ID_DIAG) == 120U);
    assert(g_bench.trace_count == 3720U);
    assert_period(ID_POWERTRAIN, 20000U);
    assert_period(ID_ECU_STATUS, 100000U);
    assert_period(ID_DIAG, 500000U);

    assert_all_diags_clean();
    assert_log_matches_healthy_bus();
    assert(count_log("FAULT") == 0U);
    assert(g_bench.gateway_faulty_frames == 0U);
    assert(g_bench.gateway.monitor.rx_frame_count == 3600U);
    assert(g_bench.node[BENCH_ECU].tx_mailbox_drops == 0U);
    assert(g_bench.node[BENCH_GATEWAY].tx_mailbox_drops == 0U);
    assert(can_ringbuf_drops(&g_bench.node[BENCH_GATEWAY].rx_ring) == 0U);

    /* INIT for the first 1.5 s, RUNNING afterwards */
    assert(frame_queued_at(ID_ECU_STATUS, 1400U)->data[0] == 0U);
    assert(frame_queued_at(ID_ECU_STATUS, 1500U)->data[0] == 1U);
}

static void test_heartbeat_seen_by_ecu(void)
{
    const ecu_simulator_t *ecu = &g_bench.ecu;
    uint32_t heartbeat_ms;

    start_ideal();
    bench_run_ms(&g_bench, 499U);
    assert(!ecu->has_gateway_diag);
    bench_run_ms(&g_bench, 2U);
    assert(ecu->has_gateway_diag);
    assert(ecu->last_gateway_diag_rx_ms == 500U);

    run_until_ms(5010U);
    assert(ecu->last_gateway_diag_rx_ms == 5000U);
    assert(ecu->latest_gateway_diag.active_fault_flags == 0U);
    assert(ecu->latest_gateway_diag.rolling_counter == 9U);
    /* Built at 5000 ms, before the two ECU frames of that instant arrived */
    assert(ecu->latest_gateway_diag.rx_frame_count == 249U + 49U);

    /* A corrupted heartbeat is ignored */
    bench_corrupt_next(&g_bench, ID_DIAG, 0U, 0x01U, 1U);
    run_until_ms(5510U);
    assert(ecu->last_gateway_diag_rx_ms == 5000U);
    assert(ecu->latest_gateway_diag.rolling_counter == 9U);

    /* The ECU sees what the gateway detected */
    bench_corrupt_next(&g_bench, ID_POWERTRAIN, 0U, 0x01U, 1U);
    run_until_ms(6010U);
    assert(ecu->latest_gateway_diag.active_fault_flags == FLAG_CRC);
    assert(ecu->latest_gateway_diag.crc_error_count == 1U);

    /* No new heartbeat once the gateway is off */
    heartbeat_ms = ecu->last_gateway_diag_rx_ms;
    bench_power_off(&g_bench, BENCH_GATEWAY);
    bench_run_ms(&g_bench, 3000U);
    assert(ecu->last_gateway_diag_rx_ms == heartbeat_ms);
}

static void test_different_start_times(void)
{
    bench_config_t config = {0};

    /* ECU first: its frames wait in the mailboxes until the gateway can ACK */
    config.node[BENCH_GATEWAY].power_on_ms = 3007U;
    bench_init(&g_bench, &config);
    bench_run_ms(&g_bench, 3000U);
    assert(g_bench.trace_count == 0U);
    assert(g_bench.node[BENCH_ECU].tec == 128U);
    assert(g_bench.node[BENCH_ECU].tx_mailbox_drops == 150U + 30U - 3U);
    bench_run_ms(&g_bench, 2000U);
    /* Old frames 0, 1, 2, then the gap; the first 0x101 cannot be judged */
    assert(count_log("FAULT") == 1U);
    assert_logged_once("FAULT   counter: expected=3 received=150");
    assert(frame_queued_at(ID_ECU_STATUS, 3100U)->data[1] == 0x08U); /* TX_DROP */
    assert(frame_queued_at(ID_ECU_STATUS, 3200U)->data[1] == 0x00U);
    assert_diag(3507U, FLAG_COUNTER, 0U, 0U, 1U);
    assert_diag(4007U, 0U, 0U, 0U, 1U);

    /* Gateway first, but the ECU appears before the 250 ms limit */
    config = (bench_config_t){0};
    config.node[BENCH_ECU].power_on_ms = 203U;
    bench_init(&g_bench, &config);
    bench_run_ms(&g_bench, 10010U);
    assert_all_diags_clean();
    assert_log_matches_healthy_bus();
}

static void test_clock_drift(void)
{
    static const int32_t PPM[2] = {10000, -10000};
    uint32_t i;

    for (i = 0U; i < 2U; ++i) {
        bench_config_t config = {0};
        uint32_t fast = (PPM[i] > 0) ? 1U : 0U;

        config.node[BENCH_ECU].clock_ppm = PPM[i];
        config.node[BENCH_GATEWAY].clock_ppm = -PPM[i];
        bench_init(&g_bench, &config);
        bench_run_ms(&g_bench, 60010U);

        /* 60610 or 59409 ECU ticks, 59409 or 60610 gateway ticks */
        assert(count_frames(ID_POWERTRAIN) == (fast ? 3030U : 2970U));
        assert(count_frames(ID_ECU_STATUS) == (fast ? 606U : 594U));
        assert(count_frames(ID_DIAG) == (fast ? 118U : 121U));
        assert_all_diags_clean();
        assert_log_matches_healthy_bus();
    }
}

/* -------------------------------------------------------------------------- */
/* Missing nodes                                                              */
/* -------------------------------------------------------------------------- */

static void test_no_ecu_ever(void)
{
    bench_config_t config = {0};
    can_bus_health_t health;
    uint32_t i;

    config.node[BENCH_ECU].absent = true;
    bench_init(&g_bench, &config);
    bench_run_ms(&g_bench, 10010U);

    /* Raised just after 250 and 500 ms, then repeated once per second */
    g_expected_length = 0U;
    for (i = 0U; i < 10U; ++i) {
        expect_line("FAULT   timeout: no valid telemetry since start (%u ms)",
                    (unsigned)(251U + (1000U * i)));
        expect_line("FAULT   timeout: no valid ecu status since start (%u ms)",
                    (unsigned)(501U + (1000U * i)));
    }
    assert_log_equals_expected();

    /* Nobody acknowledges: error passive, never Bus-Off, mailboxes stay full */
    assert(g_bench.trace_count == 0U);
    bench_get_health(&g_bench, BENCH_GATEWAY, &health);
    assert(health.tec == 128U && health.error_passive && !health.bus_off);
    assert(health.tx_mailbox_drops == 20U - 3U);
    bench_clear_records(&g_bench);
    bench_report_gateway_health(&g_bench);
    assert(strcmp(g_bench.uart,
                  "BUS     mode=NORMAL state=ERR_PASSIVE sync=OK tec=128 rec=0 "
                  "lec=ACK boff=0 ovr=0 qdrop=0 txdrop=17 rx=0 crc_err=0 "
                  "rng_err=0 cnt_err=0\r\n") == 0);
}

static void test_ecu_appears_late(void)
{
    bench_config_t config = {0};

    config.node[BENCH_ECU].power_on_ms = 10000U;
    bench_init(&g_bench, &config);
    bench_run_ms(&g_bench, 11010U);

    /* The three 0x200 frames that waited in the mailboxes tell the whole story */
    assert(count_frames(ID_DIAG) == 3U + 2U);
    assert_diag(500U, FLAG_TIMEOUT, 0U, 0U, 0U);
    assert_diag(1000U, FLAG_TIMEOUT | FLAG_STATUS_TIMEOUT, 0U, 0U, 0U);
    assert_diag(1500U, FLAG_TIMEOUT | FLAG_STATUS_TIMEOUT, 0U, 0U, 0U);
    assert_diag(10500U, 0U, 0U, 0U, 0U);
    assert_diag(11000U, 0U, 0U, 0U, 0U);
    assert(g_bench.gateway.monitor.fault_flags == GATEWAY_FAULT_NONE);
}

static void test_ecu_lost_and_returned(void)
{
    start_and_run_to_action();
    bench_set_connected(&g_bench, BENCH_ECU, false);

    run_until_ms(5290U);
    assert(count_log("FAULT") == 0U);
    run_until_ms(5292U);
    assert(count_log("FAULT") == 1U);
    run_until_ms(7050U);
    assert(strcmp(g_bench.uart,
                  "FAULT   timeout: no valid telemetry for 251 ms\r\n"
                  "FAULT   timeout: no valid ecu status for 501 ms\r\n"
                  "FAULT   timeout: no valid telemetry for 1251 ms\r\n"
                  "FAULT   timeout: no valid ecu status for 1501 ms\r\n") == 0);
    assert(g_bench.trace_count == 0U);

    bench_set_connected(&g_bench, BENCH_ECU, true);
    run_until_ms(8510U);

    /* 5060, 5080 and 5100 ms were still in the mailboxes, the rest is lost */
    assert(count_log("FAULT") == 4U + 2U);
    assert_logged_once("FAULT   counter: expected=255 received=96");
    assert_logged_once("FAULT   counter: expected=50 received=70");
    assert(frame_queued_at(ID_ECU_STATUS, 7100U)->data[1] == 0x08U); /* TX_DROP */

    assert_diag(5500U, FLAG_TIMEOUT, 0U, 0U, 0U);
    assert_diag(6000U, FLAG_TIMEOUT | FLAG_STATUS_TIMEOUT, 0U, 0U, 0U);
    assert_diag(6500U, FLAG_TIMEOUT | FLAG_STATUS_TIMEOUT, 0U, 0U, 0U);
    assert_diag(7500U, FLAG_COUNTER, 0U, 0U, 2U);
    assert_diag(8000U, 0U, 0U, 0U, 2U);
}

/* Each new silence is reported at once, even within a second of the last report */
static void test_repeated_short_losses(void)
{
    start_and_run_to_action();
    bench_set_connected(&g_bench, BENCH_ECU, false);
    run_until_ms(5350U);
    assert(count_log("FAULT   timeout: no valid telemetry for 251 ms\r\n") == 1U);
    bench_set_connected(&g_bench, BENCH_ECU, true);
    run_until_ms(5750U);
    bench_set_connected(&g_bench, BENCH_ECU, false);
    run_until_ms(6050U);
    assert(count_log("FAULT   timeout: no valid telemetry for 251 ms\r\n") == 2U);
}

static void test_ecu_reboot(void)
{
    start_and_run_to_action();
    bench_reboot(&g_bench, BENCH_ECU, 50U);
    run_until_ms(7010U);

    assert(count_log("FAULT") == 2U);
    assert_logged_once("FAULT   counter: expected=252 received=0");
    assert_logged_once("FAULT   counter: expected=50 received=0");
    assert_diag(5500U, FLAG_COUNTER, 0U, 0U, 2U);
    assert_diag(6000U, 0U, 0U, 0U, 2U);

    /* The ECU went through INIT again and its uptime restarted */
    assert(frame_queued_at(ID_ECU_STATUS, 5200U)->data[0] == 0U);
    assert(frame_queued_at(ID_ECU_STATUS, 5200U)->data[4] == 0U);
    assert(frame_queued_at(ID_ECU_STATUS, 6600U)->data[0] == 1U);
}

/* -------------------------------------------------------------------------- */
/* ECU fault cycle (PB12)                                                     */
/* -------------------------------------------------------------------------- */

typedef struct {
    const char *log_line;
    uint8_t first_flags;  /* 0x200 at +450 ms */
    uint8_t second_flags; /* 0x200 at +950 ms */
    uint8_t crc_errors;
    uint8_t range_errors;
    uint8_t counter_errors;
} cycle_step_t;

static void test_fault_cycle(void)
{
    /* Error counts are cumulative over the cycle */
    static const cycle_step_t STEPS[5] = {
        {"FAULT   crc: checksum mismatch", FLAG_CRC, 0U, 1U, 0U, 0U},
        {"FAULT   counter: expected=46 received=48", FLAG_COUNTER, 0U, 1U, 0U, 1U},
        {"FAULT   payload: coolant temperature out of range", FLAG_RANGE, 0U, 1U, 1U, 1U},
        {"FAULT   payload: battery voltage out of range", FLAG_RANGE, 0U, 1U, 2U, 1U},
        {"FAULT   timeout: no valid telemetry for 251 ms",
         FLAG_TIMEOUT, FLAG_STATUS_TIMEOUT, 1U, 2U, 1U},
    };
    uint32_t at_ms = T_ACT_MS;
    uint32_t highest_coolant = 0U;
    uint32_t lowest_battery = UINT32_MAX;
    uint32_t i;

    start_and_run_to_action();
    for (i = 0U; i < 5U; ++i) {
        const cycle_step_t *s = &STEPS[i];

        bench_press_ecu_fault_button(&g_bench);
        run_until_ms(at_ms + 1000U);
        assert(count_log("FAULT") == ((i == 4U) ? 2U : 1U));
        assert_logged_once(s->log_line);
        assert_diag(at_ms + 450U, s->first_flags,
                    s->crc_errors, s->range_errors, s->counter_errors);
        assert_diag(at_ms + 950U, s->second_flags,
                    s->crc_errors, s->range_errors, s->counter_errors);
        /* The ECU reports its own implausible values once as SENSOR */
        assert(count_log("flags=0x04") == ((i == 2U || i == 3U) ? 1U : 0U));
        if (i == 4U) {
            assert_logged_once("FAULT   timeout: no valid ecu status for 501 ms");
        }
        bench_clear_records(&g_bench);
        at_ms += 1000U;
    }

    /* Step 6, overheat: a true but in-range condition is not a gateway fault */
    bench_press_ecu_fault_button(&g_bench);
    run_until_ms(at_ms + 13000U);
    for (i = 0U; i < g_bench.trace_count; ++i) {
        const bench_trace_t *rec = &g_bench.trace[i];

        if (rec->std_id == ID_POWERTRAIN && rec->data[4] > highest_coolant) {
            highest_coolant = rec->data[4];
        }
        /* DERATED exactly while OVERHEAT is set */
        if (rec->std_id == ID_ECU_STATUS) {
            assert((rec->data[0] == 2U && rec->data[1] == 0x01U) ||
                   (rec->data[0] == 1U && rec->data[1] == 0x00U));
        }
    }
    /* 118 C peak; the 20 ms grid may miss the very top by one degree */
    assert(highest_coolant == 117U + 40U || highest_coolant == 118U + 40U);
    assert(count_log("state=DERATED") > 10U);
    assert(count_log("state=DERATED") == count_log("flags=0x01"));
    assert(count_log("FAULT") == 0U);
    for (i = 450U; i < 13000U; i += 500U) {
        assert_diag(at_ms + i, 0U, 1U, 2U, 1U);
    }
    assert(frame_queued_at(ID_ECU_STATUS, at_ms + 12950U)->data[1] == 0U);
    bench_clear_records(&g_bench);
    at_ms += 13000U;

    /* Step 7, low battery */
    bench_press_ecu_fault_button(&g_bench);
    run_until_ms(at_ms + 9000U);
    for (i = 0U; i < g_bench.trace_count; ++i) {
        const uint8_t *d = g_bench.trace[i].data;

        if (g_bench.trace[i].std_id == ID_ECU_STATUS) {
            uint32_t millivolt = d[2] + (256U * d[3]);

            lowest_battery = (millivolt < lowest_battery) ? millivolt : lowest_battery;
            assert(d[0] == 1U && (d[1] == 0x00U || d[1] == 0x02U));
        }
    }
    assert(lowest_battery >= 10800U && lowest_battery < 10900U);
    assert(count_log("flags=0x02") > 10U);
    assert(count_log("FAULT") == 0U);
    for (i = 450U; i < 9000U; i += 500U) {
        assert_diag(at_ms + i, 0U, 1U, 2U, 1U);
    }
    assert(frame_queued_at(ID_ECU_STATUS, at_ms + 8950U)->data[1] == 0U);
    bench_clear_records(&g_bench);
    at_ms += 9000U;

    /* The cycle starts again with the CRC fault */
    bench_press_ecu_fault_button(&g_bench);
    run_until_ms(at_ms + 1000U);
    assert_logged_once("FAULT   crc: checksum mismatch");
    assert_diag(at_ms + 450U, FLAG_CRC, 2U, 2U, 1U);
}

/* -------------------------------------------------------------------------- */
/* Faults on the bus                                                          */
/* -------------------------------------------------------------------------- */

static void test_corrupted_frame_counted_once(void)
{
    static const uint16_t IDS[2] = {ID_POWERTRAIN, ID_ECU_STATUS};
    uint32_t i;

    for (i = 0U; i < 2U; ++i) {
        start_and_run_to_action();
        /* Even the counter byte itself: still one CRC fault and nothing else */
        bench_corrupt_next(&g_bench, IDS[i], 6U, 0x40U, 1U);
        run_until_ms(6010U);
        assert(count_log("FAULT") == 1U);
        assert_logged_once("FAULT   crc: checksum mismatch");
        assert_diag(5500U, FLAG_CRC, 1U, 0U, 0U);
        assert_diag(6000U, 0U, 1U, 0U, 0U);
        assert(g_bench.gateway_faulty_frames == 1U);
    }
}

static void test_every_single_bit_error_detected(void)
{
    static const uint16_t IDS[2] = {ID_POWERTRAIN, ID_ECU_STATUS};
    uint32_t injected = 0U;
    uint32_t i;
    uint32_t bit;

    start_and_run_to_action();
    for (i = 0U; i < 2U; ++i) {
        for (bit = 0U; bit < 64U; ++bit) {
            bench_corrupt_next(&g_bench, IDS[i], (uint8_t)(bit / 8U),
                               (uint8_t)(1U << (bit % 8U)), 1U);
            bench_run_ms(&g_bench, 200U);
            ++injected;
            assert(g_bench.gateway.monitor.crc_error_count == injected);
        }
    }
    assert(count_log("FAULT") == injected);
    assert(g_bench.gateway.monitor.range_error_count == 0U);
    assert(g_bench.gateway.monitor.counter_error_count == 0U);
}

/* A fault of the last frame is reported once, then only the silence is */
static void test_fault_of_last_frame_is_reported_once(void)
{
    start_and_run_to_action();
    bench_corrupt_next(&g_bench, ID_POWERTRAIN, 0U, 0x01U, 1U);
    bench_run_ms(&g_bench, 20U);
    bench_set_connected(&g_bench, BENCH_ECU, false);
    run_until_ms(6050U);
    bench_set_connected(&g_bench, BENCH_ECU, true);
    run_until_ms(6510U);
    assert_diag(5500U, FLAG_CRC | FLAG_TIMEOUT, 1U, 0U, 0U);
    assert_diag(6000U, FLAG_TIMEOUT | FLAG_STATUS_TIMEOUT, 1U, 0U, 0U);
    assert_diag(6500U, FLAG_COUNTER, 1U, 0U, 2U);
}

/* 0x200 does not get a mailbox at 7000 ms: the next one must report the fault */
static void test_fault_survives_unsent_diagnostics(void)
{
    start_and_run_to_action();
    bench_delay_next(&g_bench, ID_DIAG, 1600000U, 1U);
    run_until_ms(6610U);
    bench_corrupt_next(&g_bench, ID_POWERTRAIN, 0U, 0x01U, 1U);
    run_until_ms(8010U);
    assert(g_bench.node[BENCH_GATEWAY].tx_mailbox_drops == 1U);
    assert_diag(6500U, 0U, 0U, 0U, 0U);
    assert_diag(7500U, FLAG_CRC, 1U, 0U, 0U);
    assert_diag(8000U, 0U, 1U, 0U, 0U);
}

/* The error count stops at 255, and a link with only bad frames times out */
static void test_permanent_corruption(void)
{
    start_and_run_to_action();
    bench_corrupt_next(&g_bench, ID_POWERTRAIN, 3U, 0x10U, 300U);
    run_until_ms(13010U);
    assert(count_log("FAULT   crc: checksum mismatch\r\n") == 300U);
    /* 5060..5480 ms; the frame of 5500 ms is still on its way */
    assert_diag(5500U, FLAG_CRC | FLAG_TIMEOUT, 22U, 0U, 0U);
    assert_diag(10000U, FLAG_CRC | FLAG_TIMEOUT, 247U, 0U, 0U);
    assert_diag(11000U, FLAG_CRC | FLAG_TIMEOUT, 255U, 0U, 0U);
    assert(frame_queued_at(ID_DIAG, 13000U)->data[1] == 255U);
    assert(frame_queued_at(ID_DIAG, 13000U)->data[0] == 0U);
}

static void test_dropped_frames(void)
{
    /* One lost 0x100 */
    start_and_run_to_action();
    bench_drop_next(&g_bench, ID_POWERTRAIN, 1U);
    run_until_ms(6010U);
    assert(count_log("FAULT") == 1U);
    assert_logged_once("FAULT   counter: expected=252 received=253");
    assert_diag(5500U, FLAG_COUNTER, 0U, 0U, 1U);
    assert_diag(6000U, 0U, 0U, 0U, 1U);

    /* One lost 0x101 */
    start_and_run_to_action();
    bench_drop_next(&g_bench, ID_ECU_STATUS, 1U);
    run_until_ms(6010U);
    assert(count_log("FAULT") == 1U);
    assert_logged_once("FAULT   counter: expected=50 received=51");
    assert_diag(5500U, FLAG_COUNTER, 0U, 0U, 1U);

    /* A burst is one gap */
    start_and_run_to_action();
    bench_drop_next(&g_bench, ID_POWERTRAIN, 5U);
    run_until_ms(6010U);
    assert_logged_once("FAULT   counter: expected=252 received=1");
    assert_diag(5500U, FLAG_COUNTER, 0U, 0U, 1U);

    /* An old CRC fault must not excuse a frame lost later */
    start_and_run_to_action();
    bench_corrupt_next(&g_bench, ID_POWERTRAIN, 0U, 0x01U, 1U);
    bench_run_ms(&g_bench, 100U);
    bench_drop_next(&g_bench, ID_POWERTRAIN, 1U);
    run_until_ms(6010U);
    assert(count_log("FAULT") == 2U);
    assert_diag(5500U, FLAG_CRC | FLAG_COUNTER, 1U, 0U, 1U);
}

static void test_delayed_frame(void)
{
    /* 30 ms late: the next frame queues behind it, nothing is lost */
    start_and_run_to_action();
    bench_delay_next(&g_bench, ID_POWERTRAIN, 30000U, 1U);
    run_until_ms(6010U);
    assert(frame_queued_at(ID_POWERTRAIN, 5060U)->start_us == 5090000U);
    assert(frame_queued_at(ID_POWERTRAIN, 5080U)->start_us > 5090000U);
    assert(count_log("FAULT") == 0U);
    assert_diag(5500U, 0U, 0U, 0U, 0U);

    /* 95 ms late: mailboxes overflow and the ECU itself reports TX_DROP */
    start_and_run_to_action();
    bench_delay_next(&g_bench, ID_POWERTRAIN, 95000U, 1U);
    run_until_ms(6010U);
    assert(g_bench.node[BENCH_ECU].tx_mailbox_drops == 3U);
    assert(count_log("FAULT") == 2U);
    assert_logged_once("FAULT   counter: expected=255 received=1");
    assert_logged_once("FAULT   counter: expected=50 received=51");
    assert(frame_queued_at(ID_ECU_STATUS, 5200U)->data[1] == 0x08U);
    assert(frame_queued_at(ID_ECU_STATUS, 5300U)->data[1] == 0x00U);
    assert_diag(5500U, FLAG_COUNTER, 0U, 0U, 2U);
}

/* -------------------------------------------------------------------------- */
/* Gateway main loop stall                                                    */
/* -------------------------------------------------------------------------- */

static void test_gateway_stall(void)
{
    can_bus_health_t health;

    /* 500 ms: 30 frames fit in the 32-slot ring and keep their ISR timestamps */
    start_and_run_to_action();
    bench_stall(&g_bench, BENCH_GATEWAY, 500U);
    run_until_ms(6560U);
    assert(can_ringbuf_drops(&g_bench.node[BENCH_GATEWAY].rx_ring) == 0U);
    assert(count_log("FAULT") == 0U);
    assert_diag(5550U, 0U, 0U, 0U, 0U);

    /* 1000 ms: 60 frames arrive, the newest 28 are lost */
    start_and_run_to_action();
    bench_stall(&g_bench, BENCH_GATEWAY, 1000U);
    run_until_ms(7060U);
    bench_get_health(&g_bench, BENCH_GATEWAY, &health);
    assert(health.rx_queue_drops == 28U);
    assert(count_log("FAULT") == 4U);
    assert_logged_once("FAULT   timeout: no valid telemetry for 470 ms");
    assert_logged_once("FAULT   timeout: no valid ecu status for 550 ms");
    assert_logged_once("FAULT   counter: expected=23 received=46");
    assert_logged_once("FAULT   counter: expected=55 received=60");
    assert_diag(6050U, FLAG_TIMEOUT | FLAG_STATUS_TIMEOUT, 0U, 0U, 0U);
    assert_diag(6550U, FLAG_COUNTER, 0U, 0U, 2U);
    assert_diag(7050U, 0U, 0U, 0U, 2U);
}

/* -------------------------------------------------------------------------- */
/* uint32 millisecond wrap                                                    */
/* -------------------------------------------------------------------------- */

static void test_tick_wrap(void)
{
    bench_config_t config = {0};
    uint32_t i;

    /* Both ticks wrap during a healthy minute, 2 s apart */
    config.node[BENCH_ECU].first_tick_ms = 0U - 7000U;
    config.node[BENCH_GATEWAY].first_tick_ms = 0U - 5000U;
    bench_init(&g_bench, &config);
    bench_run_ms(&g_bench, 60010U);
    /* The first frames leave at once because the last TX time starts as 0 */
    assert(count_frames(ID_POWERTRAIN) == 3001U);
    assert(count_frames(ID_ECU_STATUS) == 601U);
    assert(count_frames(ID_DIAG) == 121U);
    assert_period(ID_POWERTRAIN, 20000U);
    assert_period(ID_ECU_STATUS, 100000U);
    assert_period(ID_DIAG, 500000U);
    assert_all_diags_clean();
    assert_log_matches_healthy_bus();

    /* INIT is not entered again when the ECU tick wraps at 7000 ms */
    assert(frame_queued_at(ID_ECU_STATUS, 1400U)->data[0] == 0U);
    assert(frame_queued_at(ID_ECU_STATUS, 1500U)->data[0] == 1U);
    assert(frame_queued_at(ID_ECU_STATUS, 7100U)->data[0] == 1U);

    /* The gateway tick wraps 50 ms after the ECU is unplugged */
    config.node[BENCH_ECU].first_tick_ms = 0U;
    config.node[BENCH_GATEWAY].first_tick_ms = 0U - (T_ACT_MS + 50U);
    bench_init(&g_bench, &config);
    bench_run_ms(&g_bench, T_ACT_MS);
    bench_clear_records(&g_bench);
    bench_set_connected(&g_bench, BENCH_ECU, false);
    bench_run_ms(&g_bench, 2000U);
    assert(strcmp(g_bench.uart,
                  "FAULT   timeout: no valid telemetry for 251 ms\r\n"
                  "FAULT   timeout: no valid ecu status for 501 ms\r\n"
                  "FAULT   timeout: no valid telemetry for 1251 ms\r\n"
                  "FAULT   timeout: no valid ecu status for 1501 ms\r\n") == 0);

    /* The ECU tick wraps 250 ms into its 650 ms TX pause */
    config.node[BENCH_ECU].first_tick_ms = 0U - (T_ACT_MS + 250U);
    config.node[BENCH_GATEWAY].first_tick_ms = 0U;
    bench_init(&g_bench, &config);
    for (i = 0U; i < 4U; ++i) {
        bench_run_ms(&g_bench, 1000U);
        bench_press_ecu_fault_button(&g_bench);
    }
    run_until_ms(T_ACT_MS);
    bench_clear_records(&g_bench);
    bench_press_ecu_fault_button(&g_bench);
    run_until_ms(7010U);
    assert(g_bench.trace[0].std_id == ID_DIAG);
    assert(g_bench.trace[1].std_id == ID_POWERTRAIN);
    assert(g_bench.trace[1].queued_us == (T_ACT_MS + 650U) * 1000U);
    assert(count_log("FAULT") == 2U);
    assert_diag(5500U, FLAG_TIMEOUT, 1U, 2U, 1U);
    assert_diag(6000U, FLAG_STATUS_TIMEOUT, 1U, 2U, 1U);
}

/* -------------------------------------------------------------------------- */
/* Golden UART logs                                                           */
/* -------------------------------------------------------------------------- */

static void golden_path(char *path, size_t size, const char *file)
{
    int length = snprintf(path, size, "%s/%s", BENCH_GOLDEN_DIR, file);

    assert(length > 0 && (size_t)length < size);
}

static void write_log(const char *path)
{
    FILE *file = fopen(path, "wb");

    if (file == NULL ||
        fwrite(g_bench.uart, 1U, g_bench.uart_length, file) != g_bench.uart_length ||
        fclose(file) != 0) {
        fprintf(stderr, "cannot write %s\n", path);
        exit(EXIT_FAILURE);
    }
}

static void update_golden_logs(void)
{
    char path[512];
    uint32_t i;

    for (i = 0U; i < BENCH_SCENARIO_COUNT; ++i) {
        if (BENCH_SCENARIOS[i].golden_file != NULL) {
            BENCH_SCENARIOS[i].run(&g_bench);
            golden_path(path, sizeof(path), BENCH_SCENARIOS[i].golden_file);
            write_log(path);
            printf("wrote %s\n", path);
        }
    }
}

static void test_golden_logs(void)
{
    uint32_t compared = 0U;
    uint32_t i;

    for (i = 0U; i < BENCH_SCENARIO_COUNT; ++i) {
        const bench_scenario_t *scenario = &BENCH_SCENARIOS[i];
        char path[512];
        FILE *file;

        /* Run every scenario, so the demo tool cannot rot */
        scenario->run(&g_bench);
        assert(g_bench.uart_length > 0U);
        if (scenario->golden_file == NULL) {
            continue;
        }

        golden_path(path, sizeof(path), scenario->golden_file);
        file = fopen(path, "rb");
        if (file == NULL) {
            fprintf(stderr, "cannot open %s\n", path);
            exit(EXIT_FAILURE);
        }
        g_expected_length = fread(g_expected, 1U, sizeof(g_expected) - 1U, file);
        (void)fclose(file);
        g_expected[g_expected_length] = '\0';

        if (g_expected_length != g_bench.uart_length ||
            memcmp(g_expected, g_bench.uart, g_expected_length) != 0) {
            char actual[128];

            report_first_difference(path, g_expected, g_expected_length);
            (void)snprintf(actual, sizeof(actual), "%s.actual.log", scenario->name);
            write_log(actual);
            fprintf(stderr, "full output: %s (in the working directory)\n", actual);
            exit(EXIT_FAILURE);
        }
        ++compared;
    }
    assert(compared == 2U);
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--update-golden") == 0) {
        update_golden_logs();
        return EXIT_SUCCESS;
    }

    test_bench_frame_length();
    test_bench_arbitration_and_mailboxes();
    test_bench_disconnect_aborts_frame();
    test_healthy_minute();
    test_heartbeat_seen_by_ecu();
    test_different_start_times();
    test_clock_drift();
    test_no_ecu_ever();
    test_ecu_appears_late();
    test_ecu_lost_and_returned();
    test_repeated_short_losses();
    test_ecu_reboot();
    test_fault_cycle();
    test_corrupted_frame_counted_once();
    test_every_single_bit_error_detected();
    test_fault_of_last_frame_is_reported_once();
    test_fault_survives_unsent_diagnostics();
    test_permanent_corruption();
    test_dropped_frames();
    test_delayed_frame();
    test_gateway_stall();
    test_tick_wrap();
    test_golden_logs();
    puts("system tests passed");
    return EXIT_SUCCESS;
}
