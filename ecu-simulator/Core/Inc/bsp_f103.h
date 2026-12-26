#ifndef BSP_F103_H
#define BSP_F103_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Initializes STM32F103 (Low-Density C6 or Medium-Density C8):
 *   - Clean start after reset or after the ROM UART bootloader's Go command
 *   - 72 MHz PLL from 8 MHz HSE (automatic 64 MHz HSI-PLL fallback)
 *   - 1 ms SysTick timer
 *   - CAN1 remapped to PB8 (CAN_RX, internal pull-up) / PB9 (CAN_TX, AF PP)
 *     leaving PA11/PA12 completely free for the BluePill Micro-USB connector
 *   - PC13 active-low onboard status LED
 *   - PB12 (fault-injection trigger to GND) & PB13 (loopback jumper to GND)
 * Returns after the input pull-ups have settled (about 2 ms).
 */
void bsp_f103_init(void);

uint32_t bsp_f103_millis(void);
uint32_t bsp_f103_apb1_hz(void);
bool bsp_f103_using_hse(void);

void bsp_f103_led_set(bool on);
void bsp_f103_led_toggle(void);

/* Active-low inputs with internal pull-up (true when shorted to GND) */
bool bsp_f103_fault_pin_active(void);
bool bsp_f103_loopback_jumper_active(void);

#endif
