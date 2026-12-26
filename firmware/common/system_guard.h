#ifndef SYSTEM_GUARD_H
#define SYSTEM_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#include "crash_record.h"

/*
 * Reliability layer for both nodes: reset cause, independent watchdog (IWDG)
 * and the fault handlers that fill the crash record. See docs/reliability.md.
 */

/*
 * Guaranteed IWDG timeout with the fastest LSI of the chip. Must stay above the
 * longest main-loop pass: 156 ms, two CAN mode switches on the gateway.
 */
#define SYSTEM_GUARD_MIN_TIMEOUT_MS 500U

typedef struct {
    reset_cause_t cause;
    uint32_t reset_flags;  /* RCC->CSR bits 31..25 as found at boot */
    bool crash_valid;      /* crash holds a record not reported before */
    crash_record_t crash;
} system_guard_boot_t;

/*
 * Call once, first thing in main(): reads and clears the reset flags, and
 * moves a pending crash record out of the .noinit RAM so it is reported once.
 */
const system_guard_boot_t *system_guard_boot(void);

/*
 * Starts the IWDG. Only a reset stops it again. Returns false when the timeout
 * was not confirmed by the hardware; the watchdog runs in that case too.
 */
bool system_guard_start(uint32_t (*millis_fn)(void));

/*
 * Call at the end of the main loop and nowhere else, never from an interrupt.
 * Refreshes only when the tick advanced since the last call, so a loop that
 * spins with a dead SysTick is reset as well.
 */
void system_guard_refresh(uint32_t now_ms);

/* Demo helpers, neither returns: provoke a BusFault, or stop refreshing */
void system_guard_crash_test(void);
void system_guard_hang_test(void);

#endif
