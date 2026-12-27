#ifndef BENCH_SCENARIOS_H
#define BENCH_SCENARIOS_H

#include "virtual_bench.h"

/* Named runs shared by the golden-log tests and tools/bench_demo.c */
typedef struct {
    const char *name;
    const char *description;
    void (*run)(virtual_bench_t *bench); /* Includes bench_init() */
    const char *golden_file;             /* NULL if no log is committed */
} bench_scenario_t;

extern const bench_scenario_t BENCH_SCENARIOS[];
extern const uint32_t BENCH_SCENARIO_COUNT;

#endif
