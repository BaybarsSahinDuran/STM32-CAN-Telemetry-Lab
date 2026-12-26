#ifndef BSP_F407_H
#define BSP_F407_H

#include <stdbool.h>
#include <stdint.h>

/* STM32F407 Discovery onboard LEDs on GPIOD */
typedef enum {
    F407_LED_GREEN  = 12U, /* PD12: Toggles per valid CAN RX frame */
    F407_LED_ORANGE = 13U, /* PD13: Timeout / CAN Error Warning */
    F407_LED_RED    = 14U, /* PD14: Pulse = frame fault, solid = CAN down */
    F407_LED_BLUE   = 15U  /* PD15: 0x200 Diagnostics TX / Loopback indicator */
} f407_led_t;

/*
 * Configures FPU, 168 MHz PLL (8 MHz HSE with automatic 16 MHz HSI fallback),
 * 42 MHz APB1, 1 ms SysTick, CAN1 pins (PD0 RX pull-up, PD1 TX AF9),
 * 4 user LEDs (PD12..PD15), and PA0 user push-button.
 */
void bsp_f407_init(void);

uint32_t bsp_f407_millis(void);
uint32_t bsp_f407_apb1_hz(void);
bool bsp_f407_using_hse(void);

void bsp_f407_led_set(f407_led_t led, bool on);
void bsp_f407_led_toggle(f407_led_t led);
bool bsp_f407_button_pressed(void);

#endif
