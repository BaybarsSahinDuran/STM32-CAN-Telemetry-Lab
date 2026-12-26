#ifndef CRASH_RECORD_H
#define CRASH_RECORD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Hardware-independent half of the reliability layer: reset-cause decoding and
 * the HardFault "black box". Used by system_guard.c and by the host tests.
 */

/* RCC->CSR reset flags: same bits on STM32F1 and STM32F4 (BOR on F4 only) */
#define RESET_FLAG_BOR  0x02000000UL
#define RESET_FLAG_PIN  0x04000000UL
#define RESET_FLAG_POR  0x08000000UL
#define RESET_FLAG_SFT  0x10000000UL
#define RESET_FLAG_IWDG 0x20000000UL
#define RESET_FLAG_WWDG 0x40000000UL
#define RESET_FLAG_LPWR 0x80000000UL
#define RESET_FLAG_ALL  0xFE000000UL

typedef enum {
    RESET_CAUSE_UNKNOWN = 0,     /* No flag set */
    RESET_CAUSE_CRASH,           /* Fault handler saved a record, then reset */
    RESET_CAUSE_WATCHDOG,        /* Independent watchdog */
    RESET_CAUSE_WINDOW_WATCHDOG,
    RESET_CAUSE_LOW_POWER,
    RESET_CAUSE_SOFTWARE,
    RESET_CAUSE_POWER_ON,
    RESET_CAUSE_BROWNOUT,
    RESET_CAUSE_PIN
} reset_cause_t;

reset_cause_t reset_cause_decode(uint32_t rcc_csr, bool crash_record_valid);
const char *reset_cause_name(reset_cause_t cause);

/* Words pushed by the core on exception entry, lowest address first */
enum {
    CRASH_REG_R0 = 0,
    CRASH_REG_R1,
    CRASH_REG_R2,
    CRASH_REG_R3,
    CRASH_REG_R12,
    CRASH_REG_LR,
    CRASH_REG_PC,
    CRASH_REG_XPSR,
    CRASH_REG_COUNT
};

typedef struct {
    uint32_t magic;
    uint32_t frame_valid; /* 0: the stack was unusable, regs[] is all zero */
    uint32_t regs[CRASH_REG_COUNT];
    uint32_t sp;          /* Before the fault, or the bad value itself */
    uint32_t exc_return;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t uptime_ms;   /* Last main-loop progress before the fault */
    uint32_t checksum;    /* CRC-32 of all words above */
} crash_record_t;

/*
 * True when the exception frame at frame_sp may be read: word aligned, inside
 * [ram_start, ram_end) and pushed without a stacking error.
 */
bool crash_frame_readable(uint32_t frame_sp,
                          uint32_t ram_start,
                          uint32_t ram_end,
                          uint32_t cfsr);

/*
 * Stores the registers and the SP from before the fault. frame is NULL when
 * the stack was unusable. The caller fills the remaining fields, then seals.
 */
void crash_record_set_frame(crash_record_t *record,
                            const uint32_t *frame,
                            uint32_t frame_sp,
                            uint32_t exc_return);

void crash_record_seal(crash_record_t *record);
bool crash_record_valid(const crash_record_t *record);

/* Prints the decoded report piecewise, so no text buffer is needed */
typedef void (*crash_puts_fn)(const char *str);
void crash_print_hex32(crash_puts_fn puts_fn, uint32_t value);
void crash_record_print(const crash_record_t *record,
                        const char *elf_name,
                        crash_puts_fn puts_fn);

#endif
