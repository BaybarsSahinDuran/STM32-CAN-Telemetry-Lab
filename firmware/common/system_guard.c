#include "system_guard.h"

#if defined(STM32F407xx)
#include "stm32f4xx.h"
#define GUARD_LSI_MAX_HZ 47000UL /* Datasheet: 17 / 32 / 47 kHz */
#elif defined(STM32F103x6) || defined(STM32F103xB)
#include "stm32f1xx.h"
#define GUARD_LSI_MAX_HZ 60000UL /* Datasheet: 30 / 40 / 60 kHz */
#else
#error "Unsupported STM32 target for system_guard.c"
#endif

#define IWDG_KEY_START  0xCCCCUL
#define IWDG_KEY_UNLOCK 0x5555UL
#define IWDG_KEY_RELOAD 0xAAAAUL

#define GUARD_PR        3UL  /* Prescaler code for LSI / 32 */
#define GUARD_PRESCALER 32UL

/* Rounded up, plus one count because the first one may already be running */
#define GUARD_COUNTS                                                       \
    ((((SYSTEM_GUARD_MIN_TIMEOUT_MS * GUARD_LSI_MAX_HZ) +                  \
       (GUARD_PRESCALER * 1000UL) - 1UL) / (GUARD_PRESCALER * 1000UL)) + 1UL)

_Static_assert(GUARD_COUNTS <= 4096UL, "IWDG reload value has 12 bits");

/*
 * An update takes a few LSI cycles, and up to six cycles of the old prescaler:
 * 6 * 256 / 17 kHz = 90 ms with the /256 left behind by the ROM bootloader.
 */
#define GUARD_UPDATE_TIMEOUT_MS 100U

static system_guard_boot_t g_boot;
static uint32_t g_last_progress_ms;

/* Linker script: top of SRAM, not touched by startup code or ROM bootloader */
__attribute__((section(".noinit"))) static crash_record_t g_crash_record;

_Static_assert(RCC_CSR_PINRSTF == RESET_FLAG_PIN &&
               RCC_CSR_PORRSTF == RESET_FLAG_POR &&
               RCC_CSR_SFTRSTF == RESET_FLAG_SFT &&
               RCC_CSR_IWDGRSTF == RESET_FLAG_IWDG &&
               RCC_CSR_WWDGRSTF == RESET_FLAG_WWDG &&
               RCC_CSR_LPWRRSTF == RESET_FLAG_LPWR,
               "RCC_CSR reset flags moved");

const system_guard_boot_t *system_guard_boot(void)
{
    uint32_t flags = RCC->CSR & RESET_FLAG_ALL;

#ifndef RCC_CSR_BORRSTF
    flags &= ~RESET_FLAG_BOR; /* Reserved bit on STM32F103 */
#endif
    RCC->CSR |= RCC_CSR_RMVF;

    g_boot.reset_flags = flags;
    g_boot.crash_valid = crash_record_valid(&g_crash_record);
    if (g_boot.crash_valid) {
        g_boot.crash = g_crash_record;
    }
    *(volatile uint32_t *)&g_crash_record.magic = 0U;
    g_boot.cause = reset_cause_decode(flags, g_boot.crash_valid);
    return &g_boot;
}

static bool wait_iwdg_update(uint32_t (*millis_fn)(void))
{
    uint32_t start = millis_fn();

    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) {
        if ((uint32_t)(millis_fn() - start) > GUARD_UPDATE_TIMEOUT_MS) {
            return false;
        }
    }
    return true;
}

bool system_guard_start(uint32_t (*millis_fn)(void))
{
    bool confirmed;

    /* Stop the watchdog while a debugger halts the core */
#if defined(STM32F407xx)
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
#else
    /* F103 errata: may have no effect without a debugger, which then sets it */
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;
#endif

    /*
     * Start first: this turns the LSI on, and without it an update that the ROM
     * bootloader left pending in SR would never finish. Even if SR stays busy,
     * the reset defaults give at least 273 ms (4096 * 4 / 60 kHz).
     */
    IWDG->KR = IWDG_KEY_START;
    confirmed = wait_iwdg_update(millis_fn);

    IWDG->KR = IWDG_KEY_UNLOCK;
    IWDG->PR = GUARD_PR;
    IWDG->RLR = GUARD_COUNTS - 1UL;
    confirmed = wait_iwdg_update(millis_fn) && confirmed;
    IWDG->KR = IWDG_KEY_RELOAD;

    g_last_progress_ms = millis_fn();
    return confirmed;
}

void system_guard_refresh(uint32_t now_ms)
{
    if (now_ms != g_last_progress_ms) {
        g_last_progress_ms = now_ms;
        IWDG->KR = IWDG_KEY_RELOAD;
    }
}

#if defined(__arm__)

extern uint32_t _sram_start; /* Linker script symbols: only the addresses count */
extern uint32_t _estack;

void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void system_guard_capture_fault(uint32_t frame_sp, uint32_t exc_return);

/*
 * Runs on the private fault stack, so it works with any value in MSP or PSP.
 * A second fault in here locks the core up, and the watchdog ends that.
 */
__attribute__((noreturn, used))
void system_guard_capture_fault(uint32_t frame_sp, uint32_t exc_return)
{
    uint32_t cfsr = SCB->CFSR;
    const uint32_t *frame = NULL;

    if (crash_frame_readable(frame_sp,
                             (uint32_t)(uintptr_t)&_sram_start,
                             (uint32_t)(uintptr_t)&_estack,
                             cfsr)) {
        frame = (const uint32_t *)(uintptr_t)frame_sp;
    }

    crash_record_set_frame(&g_crash_record, frame, frame_sp, exc_return);
    g_crash_record.cfsr = cfsr;
    g_crash_record.hfsr = SCB->HFSR;
    g_crash_record.mmfar = SCB->MMFAR;
    g_crash_record.bfar = SCB->BFAR;
    g_crash_record.uptime_ms = g_last_progress_ms;
    crash_record_seal(&g_crash_record);

    NVIC_SystemReset(); /* Starts with a DSB, so the record is in SRAM */
}

/*
 * No stack access before MSP is replaced. The watchdog is started first (no
 * effect if it runs already), so that a fault during boot is covered as well.
 */
__attribute__((naked, used))
void HardFault_Handler(void)
{
    __asm volatile(
        "movw  r2, #0xCCCC            \n"
        "ldr   r3, =0x40003000        \n" /* IWDG->KR, same address on F1/F4 */
        "str   r2, [r3]               \n"
        "tst   lr, #4                 \n" /* EXC_RETURN bit 2: frame on PSP */
        "ite   eq                     \n"
        "mrseq r0, msp                \n"
        "mrsne r0, psp                \n"
        "mov   r1, lr                 \n"
        "ldr   r2, =_fault_stack_top  \n"
        "msr   msp, r2                \n"
        "isb                          \n"
        "b     system_guard_capture_fault \n"
        ".ltorg                       \n");
}

_Static_assert(IWDG_BASE == 0x40003000UL, "IWDG address in HardFault_Handler");

/*
 * These three stay disabled in SCB->SHCSR and escalate to HardFault, where CFSR
 * still tells them apart. The vectors are covered in case one gets enabled.
 */
__attribute__((alias("HardFault_Handler"))) void MemManage_Handler(void);
__attribute__((alias("HardFault_Handler"))) void BusFault_Handler(void);
__attribute__((alias("HardFault_Handler"))) void UsageFault_Handler(void);

void system_guard_crash_test(void)
{
    /* Reserved address: a precise BusFault with a valid BFAR */
    (void)*(volatile uint32_t *)0x2FFFFFF0UL;
    __DSB();
    system_guard_hang_test();
}

void system_guard_hang_test(void)
{
    for (;;) {
        __NOP();
    }
}

#endif
