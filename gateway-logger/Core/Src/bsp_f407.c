#include "bsp_f407.h"

#include "bxcan_driver.h"
#include "stm32f4xx.h"

#define HSE_STARTUP_CYCLES 250000UL

static volatile uint32_t g_tick_ms;
static uint32_t g_apb1_hz = 42000000UL;
static bool g_hse_active;

static void configure_clock_168mhz(void)
{
    uint32_t timeout = HSE_STARTUP_CYCLES;
    bool use_hse = false;

    /* Enable Power Interface clock and select Voltage Scale 1 for 168 MHz */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;

    /* Attempt 8 MHz external crystal (HSE on STM32F407 Discovery) */
    RCC->CR |= RCC_CR_HSEON;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        --timeout;
    }

    if ((RCC->CR & RCC_CR_HSERDY) != 0U) {
        use_hse = true;
    } else {
        /* Clean fallback to internal 16 MHz HSI so boot never deadlocks */
        RCC->CR &= ~RCC_CR_HSEON;
        RCC->CR |= RCC_CR_HSION;
        while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
        }
    }

    /* 5 Wait States + Instruction/Data Cache + Prefetch for 168 MHz @ 3.3V */
    FLASH->ACR = (FLASH_ACR_ICEN |
                  FLASH_ACR_DCEN |
                  FLASH_ACR_PRFTEN |
                  FLASH_ACR_LATENCY_5WS);

    /* HCLK = SYSCLK / 1 (168 MHz), APB1 = HCLK / 4 (42 MHz), APB2 = HCLK / 2 (84 MHz) */
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    RCC->CFGR |= (RCC_CFGR_HPRE_DIV1 |
                  RCC_CFGR_PPRE1_DIV4 |
                  RCC_CFGR_PPRE2_DIV2);

    /* VCO_in = 1 MHz (8/8 or 16/16), VCO_out = 336 MHz, SYSCLK = 336/2 = 168 MHz */
    if (use_hse) {
        RCC->PLLCFGR = (8UL << RCC_PLLCFGR_PLLM_Pos) |
                       (336UL << RCC_PLLCFGR_PLLN_Pos) |
                       (0UL << RCC_PLLCFGR_PLLP_Pos) |
                       RCC_PLLCFGR_PLLSRC_HSE |
                       (7UL << RCC_PLLCFGR_PLLQ_Pos);
    } else {
        RCC->PLLCFGR = (16UL << RCC_PLLCFGR_PLLM_Pos) |
                       (336UL << RCC_PLLCFGR_PLLN_Pos) |
                       (0UL << RCC_PLLCFGR_PLLP_Pos) |
                       (7UL << RCC_PLLCFGR_PLLQ_Pos);
    }

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }

    SystemCoreClock = 168000000UL;
    g_apb1_hz = 42000000UL;
    g_hse_active = use_hse;
}

static void configure_gpio(void)
{
    RCC->AHB1ENR |= (RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIODEN);
    (void)RCC->AHB1ENR;

    /*
     * CAN1 on P2 header: PD0 = CAN1_RX (AF9, internal Pull-Up so unconnected
     * bus stays recessive high), PD1 = CAN1_TX (AF9, Push-Pull, Very High Speed)
     */
    GPIOD->MODER &= ~(GPIO_MODER_MODER0 | GPIO_MODER_MODER1);
    GPIOD->MODER |= (GPIO_MODER_MODER0_1 | GPIO_MODER_MODER1_1);
    GPIOD->OTYPER &= ~(GPIO_OTYPER_OT0 | GPIO_OTYPER_OT1);
    GPIOD->OSPEEDR |= (GPIO_OSPEEDER_OSPEEDR0 | GPIO_OSPEEDER_OSPEEDR1);
    GPIOD->PUPDR &= ~(GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD1);
    GPIOD->PUPDR |= GPIO_PUPDR_PUPD0_0; /* Pull-up on PD0 CAN1_RX */
    GPIOD->AFR[0] &= ~((0xFUL << 0U) | (0xFUL << 4U));
    GPIOD->AFR[0] |= ((9UL << 0U) | (9UL << 4U));

    /* Discovery LEDs PD12..PD15 as push-pull outputs, initially OFF */
    GPIOD->MODER &= ~(GPIO_MODER_MODER12 | GPIO_MODER_MODER13 |
                      GPIO_MODER_MODER14 | GPIO_MODER_MODER15);
    GPIOD->MODER |= (GPIO_MODER_MODER12_0 | GPIO_MODER_MODER13_0 |
                     GPIO_MODER_MODER14_0 | GPIO_MODER_MODER15_0);
    GPIOD->OTYPER &= ~(GPIO_OTYPER_OT12 | GPIO_OTYPER_OT13 |
                       GPIO_OTYPER_OT14 | GPIO_OTYPER_OT15);
    GPIOD->BSRR = ((1UL << (12U + 16U)) | (1UL << (13U + 16U)) |
                   (1UL << (14U + 16U)) | (1UL << (15U + 16U)));

    /* Discovery Blue User Button on PA0 (active-high with pull-down) */
    GPIOA->MODER &= ~GPIO_MODER_MODER0;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~GPIO_PUPDR_PUPD0) | GPIO_PUPDR_PUPD0_1;
}

void bsp_f407_init(void)
{
    /* Correct even when address 0 is not aliased to main Flash */
    SCB->VTOR = FLASH_BASE;

    /* Enable Cortex-M4 FPU CP10/CP11 full access */
    SCB->CPACR |= (0xFUL << 20U);
    __DSB();
    __ISB();

    NVIC_SetPriorityGrouping(3U);
    configure_clock_168mhz();
    configure_gpio();

    g_tick_ms = 0U;
    (void)SysTick_Config(SystemCoreClock / 1000UL);
    NVIC_SetPriority(SysTick_IRQn, 1U);
}

uint32_t bsp_f407_millis(void)
{
    return g_tick_ms;
}

uint32_t bsp_f407_apb1_hz(void)
{
    return g_apb1_hz;
}

bool bsp_f407_using_hse(void)
{
    return g_hse_active;
}

void bsp_f407_led_set(f407_led_t led, bool on)
{
    uint32_t pin = (uint32_t)led;
    if (on) {
        GPIOD->BSRR = (1UL << pin);
    } else {
        GPIOD->BSRR = (1UL << (pin + 16U));
    }
}

void bsp_f407_led_toggle(f407_led_t led)
{
    uint32_t mask = (1UL << (uint32_t)led);
    if ((GPIOD->ODR & mask) != 0U) {
        GPIOD->BSRR = (mask << 16U);
    } else {
        GPIOD->BSRR = mask;
    }
}

bool bsp_f407_button_pressed(void)
{
    return ((GPIOA->IDR & GPIO_IDR_ID0) != 0U);
}

/* Cortex-M4 hardware interrupt vector entry points */
void SysTick_Handler(void)
{
    g_tick_ms = g_tick_ms + 1U;
}

void CAN1_RX0_IRQHandler(void)
{
    bxcan_isr_rx0(g_tick_ms);
}

void CAN1_SCE_IRQHandler(void)
{
    bxcan_isr_sce();
}
