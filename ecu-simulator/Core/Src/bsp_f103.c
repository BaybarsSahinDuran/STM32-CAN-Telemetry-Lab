#include "bsp_f103.h"

#include "bxcan_driver.h"
#include "stm32f1xx.h"

#define F103_HSE_STARTUP_CYCLES 200000UL

static volatile uint32_t g_tick_ms;
static uint32_t g_apb1_hz = 36000000UL;
static bool g_hse_active;

static void configure_clock_f103(void)
{
    uint32_t timeout = F103_HSE_STARTUP_CYCLES;
    bool use_hse = false;

    RCC->CR |= RCC_CR_HSEON;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        --timeout;
    }

    if ((RCC->CR & RCC_CR_HSERDY) != 0U) {
        use_hse = true;
    } else {
        RCC->CR &= ~RCC_CR_HSEON;
        RCC->CR |= RCC_CR_HSION;
        while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
        }
    }

    /* 2 Wait States + Prefetch buffer enabled for 64..72 MHz */
    FLASH->ACR = (FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2);

    /* HCLK = SYSCLK / 1, APB2 = HCLK / 1, APB1 = HCLK / 2 (max 36 MHz) */
    RCC->CFGR &= ~(RCC_CFGR_HPRE |
                   RCC_CFGR_PPRE1 |
                   RCC_CFGR_PPRE2 |
                   RCC_CFGR_PLLSRC |
                   RCC_CFGR_PLLXTPRE |
                   RCC_CFGR_PLLMULL);
    RCC->CFGR |= (RCC_CFGR_HPRE_DIV1 |
                  RCC_CFGR_PPRE2_DIV1 |
                  RCC_CFGR_PPRE1_DIV2);

    if (use_hse) {
        /* 8 MHz HSE * 9 = 72 MHz SYSCLK, 36 MHz APB1 */
        RCC->CFGR |= (RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL9);
        SystemCoreClock = 72000000UL;
        g_apb1_hz = 36000000UL;
    } else {
        /* (8 MHz HSI / 2) * 16 = 64 MHz SYSCLK, 32 MHz APB1 */
        RCC->CFGR |= RCC_CFGR_PLLMULL16;
        SystemCoreClock = 64000000UL;
        g_apb1_hz = 32000000UL;
    }

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }

    g_hse_active = use_hse;
}

static void configure_gpio_f103(void)
{
    RCC->APB2ENR |= (RCC_APB2ENR_AFIOEN |
                     RCC_APB2ENR_IOPBEN |
                     RCC_APB2ENR_IOPCEN);
    (void)RCC->APB2ENR;

    /*
     * Remap CAN1 to PB8/PB9 (REMAP2) so PA11/PA12 remain free for Micro-USB,
     * and release JTAG pins while keeping SWDIO/SWCLK active on PA13/PA14.
     */
    AFIO->MAPR = (AFIO->MAPR & ~(AFIO_MAPR_CAN_REMAP | AFIO_MAPR_SWJ_CFG)) |
                 AFIO_MAPR_CAN_REMAP_REMAP2 |
                 AFIO_MAPR_SWJ_CFG_JTAGDISABLE;

    /*
     * GPIOB CRH (pins 8..15):
     *   PB8  (CAN_RX) : Input with pull-up (CNF=10, MODE=00 -> 0x8, ODR8=1)
     *   PB9  (CAN_TX) : AF Push-Pull 50 MHz (CNF=10, MODE=11 -> 0xB)
     *   PB12 (FAULT)  : Input with pull-up (0x8, ODR12=1)
     *   PB13 (LOOPBK) : Input with pull-up (0x8, ODR13=1)
     */
    GPIOB->CRH &= ~((0xFUL << 0U) |
                    (0xFUL << 4U) |
                    (0xFUL << 16U) |
                    (0xFUL << 20U));
    GPIOB->CRH |= ((0x8UL << 0U) |
                   (0xBUL << 4U) |
                   (0x8UL << 16U) |
                   (0x8UL << 20U));
    GPIOB->BSRR = (GPIO_BSRR_BS8 | GPIO_BSRR_BS12 | GPIO_BSRR_BS13);

    /* PC13 active-low user LED: Output Push-Pull 2 MHz (0x2), initially OFF (HIGH) */
    GPIOC->CRH = (GPIOC->CRH & ~(0xFUL << 20U)) | (0x2UL << 20U);
    GPIOC->BSRR = GPIO_BSRR_BS13;
}

void bsp_f103_init(void)
{
#ifdef F103_VTOR_OFFSET
    SCB->VTOR = FLASH_BASE | ((uint32_t)F103_VTOR_OFFSET & 0x1FFFFE00UL);
#endif

    NVIC_SetPriorityGrouping(3U);
    configure_clock_f103();
    configure_gpio_f103();

    g_tick_ms = 0U;
    (void)SysTick_Config(SystemCoreClock / 1000UL);
    NVIC_SetPriority(SysTick_IRQn, 1U);
}

uint32_t bsp_f103_millis(void)
{
    return g_tick_ms;
}

uint32_t bsp_f103_apb1_hz(void)
{
    return g_apb1_hz;
}

bool bsp_f103_using_hse(void)
{
    return g_hse_active;
}

void bsp_f103_led_set(bool on)
{
    /* BluePill PC13 LED is active-low (LOW = ON, HIGH = OFF) */
    if (on) {
        GPIOC->BSRR = GPIO_BSRR_BR13;
    } else {
        GPIOC->BSRR = GPIO_BSRR_BS13;
    }
}

void bsp_f103_led_toggle(void)
{
    if ((GPIOC->ODR & GPIO_ODR_ODR13) != 0U) {
        GPIOC->BSRR = GPIO_BSRR_BR13;
    } else {
        GPIOC->BSRR = GPIO_BSRR_BS13;
    }
}

bool bsp_f103_fault_pin_active(void)
{
    return ((GPIOB->IDR & GPIO_IDR_IDR12) == 0U);
}

bool bsp_f103_loopback_jumper_active(void)
{
    return ((GPIOB->IDR & GPIO_IDR_IDR13) == 0U);
}

/* Cortex-M3 hardware interrupt vector entry points */
void SysTick_Handler(void)
{
    g_tick_ms = g_tick_ms + 1U;
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    bxcan_isr_rx0(g_tick_ms);
}

void CAN1_SCE_IRQHandler(void)
{
    bxcan_isr_sce();
}
