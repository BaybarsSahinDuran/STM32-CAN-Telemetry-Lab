/*
 * Prints the gateway UART log of one virtual bench scenario.
 * Usage: bench_demo [scenario]     without an argument it lists the scenarios
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench_scenarios.h"

static virtual_bench_t g_bench;

static void print_uart_log(void)
{
    size_t i;

    /* The gateway sends CR LF; stdout adds what the platform needs */
    for (i = 0U; i < g_bench.uart_length; ++i) {
        if (g_bench.uart[i] != '\r') {
            putchar(g_bench.uart[i]);
        }
    }
}

int main(int argc, char **argv)
{
    uint32_t i;

    for (i = 0U; argc == 2 && i < BENCH_SCENARIO_COUNT; ++i) {
        if (strcmp(argv[1], BENCH_SCENARIOS[i].name) == 0) {
            BENCH_SCENARIOS[i].run(&g_bench);
            print_uart_log();
            fprintf(stderr, "-- %s: %u ms of virtual time, %u frames on the bus\n",
                    argv[1], (unsigned)bench_now_ms(&g_bench),
                    (unsigned)g_bench.trace_count);
            return EXIT_SUCCESS;
        }
    }

    fputs("usage: bench_demo <scenario>\n", stderr);
    for (i = 0U; i < BENCH_SCENARIO_COUNT; ++i) {
        fprintf(stderr, "  %-14s %s\n",
                BENCH_SCENARIOS[i].name, BENCH_SCENARIOS[i].description);
    }
    return (argc == 1) ? EXIT_SUCCESS : EXIT_FAILURE;
}
