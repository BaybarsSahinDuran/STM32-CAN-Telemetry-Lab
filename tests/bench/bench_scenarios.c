#include "bench_scenarios.h"

/* Half way between two 0x100 frames, so no event coincides with an action */
#define SETTLE_MS 1010U

static void start_ideal(virtual_bench_t *bench)
{
    const bench_config_t config = {0};

    bench_init(bench, &config);
}

static void run_healthy(virtual_bench_t *bench)
{
    start_ideal(bench);
    bench_run_ms(bench, 2010U);
    bench_report_gateway_health(bench);
}

/* The five PB12 steps that the gateway reports as faults */
static void run_fault_cycle(virtual_bench_t *bench)
{
    uint32_t step;

    start_ideal(bench);
    bench_run_ms(bench, 210U);
    for (step = 0U; step < 5U; ++step) {
        bench_press_ecu_fault_button(bench);
        bench_run_ms(bench, 300U);
    }
    bench_run_ms(bench, 1000U);
    bench_report_gateway_health(bench);
}

static void run_no_ecu(virtual_bench_t *bench)
{
    bench_config_t config = {0};

    config.node[BENCH_ECU].absent = true;
    bench_init(bench, &config);
    bench_run_ms(bench, 5010U);
    bench_report_gateway_health(bench);
}

static void run_ecu_lost(virtual_bench_t *bench)
{
    start_ideal(bench);
    bench_run_ms(bench, SETTLE_MS);
    bench_set_connected(bench, BENCH_ECU, false);
    bench_run_ms(bench, 2000U);
    bench_set_connected(bench, BENCH_ECU, true);
    bench_run_ms(bench, 500U);
    bench_report_gateway_health(bench);
}

static void run_ecu_reboot(virtual_bench_t *bench)
{
    start_ideal(bench);
    bench_run_ms(bench, SETTLE_MS);
    bench_reboot(bench, BENCH_ECU, 50U);
    bench_run_ms(bench, 500U);
    bench_report_gateway_health(bench);
}

static void run_gateway_stall(virtual_bench_t *bench)
{
    start_ideal(bench);
    bench_run_ms(bench, SETTLE_MS);
    bench_stall(bench, BENCH_GATEWAY, 1000U);
    bench_run_ms(bench, 1500U);
    bench_report_gateway_health(bench);
}

const bench_scenario_t BENCH_SCENARIOS[] = {
    {"healthy", "two seconds of normal traffic from power-up",
     run_healthy, "healthy.log"},
    {"fault_cycle", "CRC, counter skip, coolant range, battery range, TX pause",
     run_fault_cycle, "fault_cycle.log"},
    {"no_ecu", "gateway alone on the bus, nobody acknowledges",
     run_no_ecu, NULL},
    {"ecu_lost", "ECU unplugged for two seconds",
     run_ecu_lost, NULL},
    {"ecu_reboot", "50 ms power dip on the ECU",
     run_ecu_reboot, NULL},
    {"gateway_stall", "gateway main loop blocked for one second",
     run_gateway_stall, NULL},
};

const uint32_t BENCH_SCENARIO_COUNT =
    (uint32_t)(sizeof(BENCH_SCENARIOS) / sizeof(BENCH_SCENARIOS[0]));
