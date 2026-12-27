/*
 * crash_record.c and system_guard.c against a simulated IWDG/RCC, plus the real
 * gateway main() to check the boot output size and where the watchdog is fed.
 */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32f4xx.h"

/* Included for g_crash_record, which stands in for the .noinit RAM */
#include "../firmware/common/system_guard.c"

#define main gateway_main
#include "../gateway-logger/Core/Src/main.c"
#undef main

#define UART_TX_RING_BYTES 2048U
#define LSI_MAX_HZ         47000U
#define KR_IDLE            0U

/* -------------------------------------------------------------------------- */
/* Simulated hardware                                                         */
/* -------------------------------------------------------------------------- */

DBGMCU_TypeDef fake_dbgmcu;
static RCC_TypeDef g_rcc;
static IWDG_TypeDef g_iwdg;

static bool g_wdg_running;
static bool g_wdg_unlocked;
static bool g_wdg_sr_stuck;
static uint32_t g_wdg_sr_polls_left;
static uint32_t g_wdg_pr;
static uint32_t g_wdg_rlr;
static uint32_t g_wdg_reloads;
static uint32_t g_wdg_protocol_errors;

static uint32_t g_now_ms;
static uint32_t g_ms_per_call;

RCC_TypeDef *fake_rcc(void)
{
    if ((g_rcc.CSR & RCC_CSR_RMVF) != 0U) {
        g_rcc.CSR = 0U;
    }
    return &g_rcc;
}

/* Handles the register write made after the previous call, then SR */
IWDG_TypeDef *fake_iwdg(void)
{
    uint32_t key = g_iwdg.KR;

    if (g_iwdg.PR != g_wdg_pr || g_iwdg.RLR != g_wdg_rlr) {
        if (!g_wdg_unlocked) {
            ++g_wdg_protocol_errors;
        }
        g_wdg_pr = g_iwdg.PR;
        g_wdg_rlr = g_iwdg.RLR;
        g_wdg_sr_polls_left = 3U;
    }
    if (key != KR_IDLE) {
        g_iwdg.KR = KR_IDLE;
        g_wdg_unlocked = (key == 0x5555U);
        if (key == 0xCCCCU) {
            g_wdg_running = true;
        } else if (key == 0xAAAAU) {
            ++g_wdg_reloads;
        } else if (key != 0x5555U) {
            ++g_wdg_protocol_errors;
        }
    }

    /* Updates finish only while the watchdog (and so the LSI) runs */
    if (g_wdg_running && !g_wdg_sr_stuck && g_wdg_sr_polls_left > 0U) {
        --g_wdg_sr_polls_left;
    }
    g_iwdg.SR = (g_wdg_sr_stuck || g_wdg_sr_polls_left > 0U)
                    ? (IWDG_SR_PVU | IWDG_SR_RVU)
                    : 0U;
    return &g_iwdg;
}

static uint32_t wdg_reloads(void)
{
    (void)fake_iwdg();
    return g_wdg_reloads;
}

static void hw_reset(uint32_t reset_flags)
{
    memset(&g_rcc, 0, sizeof(g_rcc));
    memset(&g_iwdg, 0, sizeof(g_iwdg));
    memset(&fake_dbgmcu, 0, sizeof(fake_dbgmcu));
    g_rcc.CSR = reset_flags;
    g_iwdg.RLR = 0xFFFU;
    g_wdg_running = false;
    g_wdg_unlocked = false;
    g_wdg_sr_stuck = false;
    g_wdg_sr_polls_left = 0U;
    g_wdg_pr = 0U;
    g_wdg_rlr = 0xFFFU;
    g_wdg_reloads = 0U;
    g_wdg_protocol_errors = 0U;
    g_now_ms = 0U;
    g_ms_per_call = 1U;
}

static uint32_t fake_millis(void)
{
    g_now_ms += g_ms_per_call;
    return g_now_ms;
}

/* -------------------------------------------------------------------------- */
/* Everything else that gateway main() needs                                  */
/* -------------------------------------------------------------------------- */

static jmp_buf g_exit_main;
static char g_uart[16384];
static size_t g_uart_len;
static const char *g_uart_rx = "";
static size_t g_uart_sent;
static bool g_uart_stuck;
static uint32_t g_uart_resume_pass; /* g_uart_stuck ends with this many passes left */
static bool g_status_before_resume;
static uint32_t g_max_uart_pending;
static size_t g_sent_at_can_start;
static uint32_t g_can_start_ms;
static uint32_t g_passes_left;
static uint32_t g_button_down_pass; /* PA0 is held from here ... */
static uint32_t g_button_up_pass;   /* ... to here, in passes left */
static uint32_t g_boot_uart_len;
static bool g_hse = true;
static bxcan_status_t g_can_result = BXCAN_OK;
static uint32_t g_mode_switches;
static uint32_t g_reloads_at_pass;
static uint32_t g_max_reloads_per_pass;
static uint32_t g_max_switches_per_pass;
static uint32_t g_switches_at_pass;

void bsp_f407_init(void) {}
uint32_t bsp_f407_millis(void) { return fake_millis(); }
uint32_t bsp_f407_apb1_hz(void) { return 42000000U; }
bool bsp_f407_using_hse(void) { return g_hse; }
void bsp_f407_led_set(f407_led_t led, bool on) { (void)led; (void)on; }
void bsp_f407_led_toggle(f407_led_t led) { (void)led; }
bool bsp_f407_button_pressed(void)
{
    return g_passes_left < g_button_down_pass && g_passes_left >= g_button_up_pass;
}

void uart_dma_f407_init(uint32_t apb1_clock_hz, uint32_t baudrate)
{
    (void)apb1_clock_hz;
    (void)baudrate;
}

size_t uart_dma_f407_write(const char *data, size_t length)
{
    assert(g_uart_len + length < sizeof(g_uart));
    memcpy(&g_uart[g_uart_len], data, length);
    g_uart_len += length;
    g_uart[g_uart_len] = '\0';
    return length;
}

void uart_dma_f407_puts(const char *str)
{
    (void)uart_dma_f407_write(str, strlen(str));
}

bool uart_dma_f407_read_byte(uint8_t *out_byte)
{
    if (*g_uart_rx == '\0') {
        return false;
    }
    *out_byte = (uint8_t)*g_uart_rx++;
    return true;
}

uint32_t uart_dma_f407_tx_drops(void) { return UINT32_MAX; }

/* The ring drains at 11 bytes per call; g_uart_stuck stops that */
uint32_t uart_dma_f407_tx_free(void)
{
    uint32_t pending;

    if (!g_uart_stuck && g_uart_sent < g_uart_len) {
        g_uart_sent += 11U;
    }
    pending = (g_uart_sent < g_uart_len) ? (uint32_t)(g_uart_len - g_uart_sent) : 0U;
    if (pending > g_max_uart_pending) {
        g_max_uart_pending = pending;
    }
    return (pending < UART_DMA_TX_RING_SIZE) ? UART_DMA_TX_RING_SIZE - pending : 0U;
}

bxcan_status_t bxcan_init_500k(uint32_t apb1_clock_hz,
                               can_operating_mode_t mode,
                               bxcan_tick_fn tick_ms_fn)
{
    (void)apb1_clock_hz;
    (void)mode;
    (void)tick_ms_fn;
    g_sent_at_can_start = g_uart_sent;
    g_can_start_ms = g_now_ms;
    return g_can_result;
}

bxcan_status_t bxcan_set_mode(uint32_t apb1_clock_hz,
                              can_operating_mode_t mode,
                              bxcan_tick_fn tick_ms_fn)
{
    ++g_mode_switches;
    return bxcan_init_500k(apb1_clock_hz, mode, tick_ms_fn);
}

bxcan_status_t bxcan_configure_filter_std_mask(uint8_t filter_bank,
                                               uint16_t std_id,
                                               uint16_t std_mask)
{
    (void)filter_bank;
    (void)std_id;
    (void)std_mask;
    return BXCAN_OK;
}

bxcan_status_t bxcan_transmit_std(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    (void)std_id;
    (void)data;
    (void)dlc;
    return BXCAN_OK;
}

bool bxcan_receive(can_frame_t *out_frame)
{
    (void)out_frame;
    return false;
}

/* Called once per main-loop pass, so it also counts the passes */
void bxcan_get_health(can_bus_health_t *out_health)
{
    uint32_t reloads = wdg_reloads();

    memset(out_health, 0, sizeof(*out_health));
    out_health->synchronized = true;

    if (g_boot_uart_len == 0U) {
        g_boot_uart_len = (uint32_t)g_uart_len;
    } else {
        if (reloads - g_reloads_at_pass > g_max_reloads_per_pass) {
            g_max_reloads_per_pass = reloads - g_reloads_at_pass;
        }
        if (g_mode_switches - g_switches_at_pass > g_max_switches_per_pass) {
            g_max_switches_per_pass = g_mode_switches - g_switches_at_pass;
        }
    }
    g_reloads_at_pass = reloads;
    g_switches_at_pass = g_mode_switches;

    if (g_uart_stuck && g_passes_left == g_uart_resume_pass) {
        g_uart_stuck = false;
        g_status_before_resume = strstr(g_uart, "BUS     mode=") != NULL;
    }
    if (g_passes_left-- == 0U) {
        longjmp(g_exit_main, 1);
    }
}

void bxcan_clear_counters(void) {}

void system_guard_crash_test(void) { longjmp(g_exit_main, 2); }
void system_guard_hang_test(void) { longjmp(g_exit_main, 3); }

static int run_gateway(uint32_t passes, const char *uart_rx)
{
    int reason;

    g_uart_len = 0U;
    g_uart_sent = 0U;
    g_max_uart_pending = 0U;
    g_uart[0] = '\0';
    g_boot_uart_len = 0U;
    g_can_running = false; /* Startup code clears .bss */
    g_uart_rx = uart_rx;
    g_passes_left = passes;
    g_mode_switches = 0U;
    g_switches_at_pass = 0U;
    g_max_reloads_per_pass = 0U;
    g_max_switches_per_pass = 0U;

    reason = setjmp(g_exit_main);
    if (reason == 0) {
        (void)gateway_main();
    }
    return reason;
}

/* -------------------------------------------------------------------------- */
/* Tests                                                                      */
/* -------------------------------------------------------------------------- */

static void test_reset_cause_priority(void)
{
    /* Combinations as the hardware reports them */
    assert(reset_cause_decode(0x0E000000U, false) == RESET_CAUSE_POWER_ON);
    assert(reset_cause_decode(0x0C000000U, false) == RESET_CAUSE_POWER_ON);
    assert(reset_cause_decode(0x06000000U, false) == RESET_CAUSE_BROWNOUT);
    assert(reset_cause_decode(0x04000000U, false) == RESET_CAUSE_PIN);
    assert(reset_cause_decode(0x14000000U, false) == RESET_CAUSE_SOFTWARE);
    assert(reset_cause_decode(0x24000000U, false) == RESET_CAUSE_WATCHDOG);
    assert(reset_cause_decode(0x44000000U, false) == RESET_CAUSE_WINDOW_WATCHDOG);
    assert(reset_cause_decode(0x84000000U, false) == RESET_CAUSE_LOW_POWER);
    assert(reset_cause_decode(0U, false) == RESET_CAUSE_UNKNOWN);

    /* Power-on flags that nobody cleared do not hide the later reset */
    assert(reset_cause_decode(0x2E000000U, false) == RESET_CAUSE_WATCHDOG);
    assert(reset_cause_decode(0x1E000000U, false) == RESET_CAUSE_SOFTWARE);
    assert(reset_cause_decode(0x34000000U, false) == RESET_CAUSE_WATCHDOG);

    /* A crash is a software reset with a valid record */
    assert(reset_cause_decode(0x14000000U, true) == RESET_CAUSE_CRASH);
    assert(reset_cause_decode(0x0E000000U, true) == RESET_CAUSE_POWER_ON);

    /* RMVF, LSION and LSIRDY are not reset flags */
    assert(reset_cause_decode(0x01000003U, false) == RESET_CAUSE_UNKNOWN);

    assert(strcmp(reset_cause_name(RESET_CAUSE_CRASH), "CRASH") == 0);
    assert(strcmp(reset_cause_name((reset_cause_t)99), "UNKNOWN") == 0);
}

static void test_frame_validation(void)
{
    const uint32_t lo = 0x20000000U;
    const uint32_t hi = 0x20002680U;

    assert(crash_frame_readable(lo, lo, hi, 0U));
    assert(crash_frame_readable(hi - 32U, lo, hi, 0x02000000U));
    assert(!crash_frame_readable(hi - 28U, lo, hi, 0U));
    assert(!crash_frame_readable(hi, lo, hi, 0U));
    assert(!crash_frame_readable(lo - 4U, lo, hi, 0U));
    assert(!crash_frame_readable(lo + 2U, lo, hi, 0U));
    assert(!crash_frame_readable(0U, lo, hi, 0U));
    assert(!crash_frame_readable(0xFFFFFFFCU, lo, hi, 0U));
    assert(!crash_frame_readable(lo + 64U, lo, hi, 0x00001000U)); /* STKERR */
    assert(!crash_frame_readable(lo + 64U, lo, hi, 0x00000010U)); /* MSTKERR */
}

static void make_record(crash_record_t *record, bool with_frame)
{
    static const uint32_t frame[CRASH_REG_COUNT] = {
        0x11111111U, 0x22222222U, 0x33333333U, 0x44444444U,
        0x55555555U, 0x08001235U, 0x08004320U, 0x61000200U
    };

    memset(record, 0xA5, sizeof(*record));
    crash_record_set_frame(record, with_frame ? frame : NULL, 0x20001000U, 0xFFFFFFF9U);
    record->cfsr = 0x00008200U;
    record->hfsr = 0x40000000U;
    record->mmfar = 0x2FFFFFF0U;
    record->bfar = 0x2FFFFFF0U;
    record->uptime_ms = 12345U;
    crash_record_seal(record);
}

static void test_stack_pointer_before_fault(void)
{
    crash_record_t record;
    uint32_t frame[CRASH_REG_COUNT] = {0U};

    crash_record_set_frame(&record, frame, 0x20001000U, 0xFFFFFFF9U);
    assert(record.sp == 0x20001020U && record.frame_valid == 1U);
    crash_record_set_frame(&record, frame, 0x20001000U, 0xFFFFFFE9U); /* FPU */
    assert(record.sp == 0x20001068U);
    frame[CRASH_REG_XPSR] = 0x200U;
    crash_record_set_frame(&record, frame, 0x20001000U, 0xFFFFFFE9U);
    assert(record.sp == 0x2000106CU);
    crash_record_set_frame(&record, NULL, 0x00000004U, 0xFFFFFFF9U);
    assert(record.sp == 4U && record.frame_valid == 0U);
    assert(record.regs[CRASH_REG_PC] == 0U);
}

static void test_checksum_detects_every_single_bit_error(void)
{
    crash_record_t record;
    uint32_t words[sizeof(crash_record_t) / 4U];
    uint32_t bit;

    make_record(&record, true);
    assert(crash_record_valid(&record));
    for (bit = 0U; bit < 8U * sizeof(record); ++bit) {
        memcpy(words, &record, sizeof(record));
        words[bit / 32U] ^= 1UL << (bit % 32U);
        memcpy(&record, words, sizeof(record));
        assert(!crash_record_valid(&record));
        words[bit / 32U] ^= 1UL << (bit % 32U);
        memcpy(&record, words, sizeof(record));
    }
    assert(crash_record_valid(&record));

    /* SRAM contents after power-on */
    memset(&record, 0, sizeof(record));
    assert(!crash_record_valid(&record));
    memset(&record, 0xFF, sizeof(record));
    assert(!crash_record_valid(&record));
}

static void test_report_text(void)
{
    crash_record_t record;

    make_record(&record, true);
    g_uart_len = 0U;
    crash_record_print(&record, "gateway.elf", uart_dma_f407_puts);
    assert(strcmp(g_uart,
        "CRASH   fault: PRECISERR address=0x2FFFFFF0 uptime=12345 ms\r\n"
        "CRASH   cfsr=0x00008200 hfsr=0x40000000 mmfar=0x2FFFFFF0 "
        "bfar=0x2FFFFFF0 exc_return=0xFFFFFFF9\r\n"
        "CRASH   pc=0x08004320 lr=0x08001235 sp=0x20001024 "
        "xpsr=0x61000200 (main loop)\r\n"
        "CRASH   r0=0x11111111 r1=0x22222222 r2=0x33333333 "
        "r3=0x44444444 r12=0x55555555\r\n"
        "CRASH   run: arm-none-eabi-addr2line -pfiae gateway.elf "
        "0x08004320 0x08001232\r\n") == 0);

    /* In an ISR lr is EXC_RETURN or garbage, which addr2line cannot use */
    record.regs[CRASH_REG_LR] = 0xFFFFFFF9U;
    record.regs[CRASH_REG_XPSR] = 0x01000024U;
    g_uart_len = 0U;
    crash_record_print(&record, "gateway.elf", uart_dma_f407_puts);
    assert(strstr(g_uart, "(exception 36)\r\n") != NULL);
    assert(strstr(g_uart, "gateway.elf 0x08004320\r\n") != NULL);

    make_record(&record, false);
    record.cfsr = 0x00001000U;
    g_uart_len = 0U;
    crash_record_print(&record, "gateway.elf", uart_dma_f407_puts);
    assert(strstr(g_uart, "fault: STKERR uptime=") != NULL);
    assert(strstr(g_uart, "stack pointer unusable, sp=0x20001000") != NULL);
    assert(strstr(g_uart, "addr2line") == NULL);
}

static void test_boot_reads_and_clears_flags(void)
{
    const system_guard_boot_t *boot;

    hw_reset(0x24000003U);
    boot = system_guard_boot();
    assert(boot->cause == RESET_CAUSE_WATCHDOG);
    assert(boot->reset_flags == 0x24000000U);
    assert(!boot->crash_valid);
    assert(fake_rcc()->CSR == 0U);
}

static void test_crash_record_reported_once(void)
{
    const system_guard_boot_t *boot;

    hw_reset(0x14000000U);
    make_record(&g_crash_record, true);
    boot = system_guard_boot();
    assert(boot->cause == RESET_CAUSE_CRASH && boot->crash_valid);
    assert(boot->crash.regs[CRASH_REG_PC] == 0x08004320U);

    hw_reset(0x14000000U);
    boot = system_guard_boot();
    assert(boot->cause == RESET_CAUSE_SOFTWARE && !boot->crash_valid);
}

static void test_watchdog_start_and_timeout(void)
{
    uint32_t reloads;

    hw_reset(0U);
    /* As after the ROM bootloader: /256 written while the LSI was off */
    g_iwdg.PR = 6U;
    g_wdg_pr = 6U;
    g_wdg_sr_polls_left = 5U;

    assert(system_guard_start(fake_millis));
    assert(wdg_reloads() == 1U);
    assert(g_wdg_running && g_wdg_protocol_errors == 0U);
    assert(g_wdg_pr == 3U);
    assert(fake_dbgmcu.APB1FZ == DBGMCU_APB1_FZ_DBG_IWDG_STOP);

    /* Fastest LSI, one count lost: still the guaranteed minimum */
    assert(g_wdg_rlr <= 0xFFFU);
    assert(g_wdg_rlr * 32U * 1000U >= SYSTEM_GUARD_MIN_TIMEOUT_MS * LSI_MAX_HZ);

    /* Refresh needs an advancing tick, also across the wrap-around */
    reloads = wdg_reloads();
    system_guard_refresh(g_now_ms);
    assert(wdg_reloads() == reloads);
    system_guard_refresh(UINT32_MAX);
    assert(wdg_reloads() == reloads + 1U);
    system_guard_refresh(UINT32_MAX);
    assert(wdg_reloads() == reloads + 1U);
    system_guard_refresh(0U);
    assert(wdg_reloads() == reloads + 2U);
}

static void test_watchdog_start_with_stuck_update(void)
{
    hw_reset(0U);
    g_wdg_sr_stuck = true;
    assert(!system_guard_start(fake_millis));
    (void)fake_iwdg();
    assert(g_wdg_running);
    assert(g_now_ms < 273U); /* Shorter than the reset-default timeout */
}

static void test_gateway_boot_output_fits_uart_ring(void)
{
    crash_record_t record;

    /* Longest variant of every line, including both failure messages */
    make_record(&record, true);
    record.cfsr = 0xFFFFFFFFU;
    record.hfsr = 0xFFFFFFFFU;
    record.uptime_ms = UINT32_MAX;
    record.regs[CRASH_REG_XPSR] = 0x010001FFU;
    crash_record_seal(&record);

    hw_reset(0x14000000U);
    g_crash_record = record;
    g_wdg_sr_stuck = true;
    g_hse = false;
    g_can_result = BXCAN_ERR_START_TIMEOUT;
    assert(run_gateway(3U, "") == 1);
    printf("gateway boot output, worst case: %u bytes\n", (unsigned)g_boot_uart_len);
    assert(strstr(g_uart, "WARN    last_reset=CRASH rcc_csr=0x14000000\r\n") != NULL);
    assert(strstr(g_uart, "addr2line -pfiae gateway_logger_f407vg.elf") != NULL);
    assert(strstr(g_uart, "timeout not confirmed") != NULL);
    assert(g_boot_uart_len < UART_TX_RING_BYTES);

    /* The longest reply: this BUS line plus at most 100 characters of counters */
    hw_reset(0x14000000U);
    g_crash_record = record;
    assert(run_gateway(3U, "status\r") == 1);
    printf("gateway status reply, worst case: %u bytes\n",
           (unsigned)(g_uart_len - g_boot_uart_len));
    assert(g_uart_len - g_boot_uart_len + 100U <= CLI_REPLY_MAX);

    hw_reset(0x0E000000U);
    g_hse = true;
    g_can_result = BXCAN_OK;
    assert(run_gateway(3U, "") == 1);
    printf("gateway boot output, normal power-on: %u bytes\n", (unsigned)g_boot_uart_len);
    assert(strstr(g_uart, "INFO    last_reset=POWER_ON") != NULL);
    assert(strstr(g_uart, "CRASH   ") == NULL);
}

/* A crash that comes back during CAN start must not cut its own report */
static void test_gateway_sends_crash_report_before_can_start(void)
{
    const char *report_end;
    uint32_t start_ms;

    hw_reset(0x14000000U);
    make_record(&g_crash_record, true);
    g_can_result = BXCAN_OK;
    assert(run_gateway(3U, "") == 1);
    report_end = strstr(g_uart, "0x08004320 0x08001232\r\n");
    assert(report_end != NULL);
    assert(g_sent_at_can_start >= (size_t)(report_end - g_uart) + 23U);

    /* A UART that never drains delays the start, but does not block it */
    hw_reset(0x14000000U);
    make_record(&g_crash_record, true);
    g_uart_stuck = true;
    start_ms = g_now_ms;
    assert(run_gateway(3U, "") == 1);
    assert(g_can_start_ms - start_ms >= 200U && g_can_start_ms - start_ms < 220U);
    g_uart_stuck = false;
}

static void test_gateway_replies_never_overflow_the_uart(void)
{
    static const char PASTE[] =
        "status\rstatus\rstatus\rstatus\rstatus\rstatus\rstatus\rstatus\r";
    const char *line = g_uart;
    uint32_t replies = 0U;

    hw_reset(0x14000000U);
    make_record(&g_crash_record, true);
    assert(run_gateway(2000U, PASTE) == 1);
    while ((line = strstr(line, "last_reset=CRASH")) != NULL) {
        ++replies;
        ++line;
    }
    assert(replies == 9U); /* Boot and eight commands */
    assert(g_max_uart_pending < UART_DMA_TX_RING_SIZE);
}

/* A short press on PA0 waits for the UART like the CLI, and is not lost */
static void test_gateway_button_status_waits_for_uart(void)
{
    const char *reply;

    hw_reset(0x14000000U);
    make_record(&g_crash_record, true);
    g_uart_stuck = true;
    g_uart_resume_pass = 400U;
    g_button_down_pass = 490U;
    g_button_up_pass = 470U;
    assert(run_gateway(500U, "") == 1);
    g_button_down_pass = 0U;
    g_button_up_pass = 0U;

    assert(!g_uart_stuck);
    assert(!g_status_before_resume);
    reply = strstr(g_uart, "BUS     mode=");
    assert(reply != NULL);
    assert(strstr(reply, "last_reset=CRASH") != NULL);
    assert(strstr(reply + 1, "BUS     mode=") == NULL);
    assert(g_max_uart_pending < UART_DMA_TX_RING_SIZE);
}

static void test_gateway_main_loop_feeds_watchdog(void)
{
    hw_reset(0x04000000U);
    assert(run_gateway(20U, "status\r") == 1);
    assert(g_max_reloads_per_pass == 1U);
    assert(wdg_reloads() >= 20U);
    assert(strstr(&g_uart[g_boot_uart_len], "last_reset=RESET_PIN") != NULL);

    /* A dead SysTick stops the refresh although the loop still spins */
    hw_reset(0U);
    (void)run_gateway(0U, "");
    g_ms_per_call = 0U;
    assert(run_gateway(20U, "") == 1);
    assert(wdg_reloads() <= 2U); /* Only the reloads by system_guard_start() */
}

static void test_gateway_runs_one_command_per_pass(void)
{
    hw_reset(0U);
    assert(run_gateway(30U, "normal\rloopback\rnormal\rloopback\rnormal\r") == 1);
    assert(g_mode_switches == 5U);
    assert(g_max_switches_per_pass == 1U);
}

static void test_gateway_reset_demo_needs_exact_words(void)
{
    hw_reset(0U);
    assert(run_gateway(30U, "crash\rhang\rcrash testx\rtest\rCRASH TEST\r") == 1);
    hw_reset(0U);
    assert(run_gateway(30U, "crash test\r") == 2);
    hw_reset(0U);
    assert(run_gateway(30U, "hang test\r") == 3);
}

int main(void)
{
    test_reset_cause_priority();
    test_frame_validation();
    test_stack_pointer_before_fault();
    test_checksum_detects_every_single_bit_error();
    test_report_text();
    test_boot_reads_and_clears_flags();
    test_crash_record_reported_once();
    test_watchdog_start_and_timeout();
    test_watchdog_start_with_stuck_update();
    test_gateway_boot_output_fits_uart_ring();
    test_gateway_sends_crash_report_before_can_start();
    test_gateway_replies_never_overflow_the_uart();
    test_gateway_button_status_waits_for_uart();
    test_gateway_main_loop_feeds_watchdog();
    test_gateway_runs_one_command_per_pass();
    test_gateway_reset_demo_needs_exact_words();
    puts("system_guard_tests passed");
    return EXIT_SUCCESS;
}
