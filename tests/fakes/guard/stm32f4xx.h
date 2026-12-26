#ifndef FAKE_GUARD_STM32F4XX_H
#define FAKE_GUARD_STM32F4XX_H

/*
 * Host stand-in for the CMSIS device header, limited to what system_guard.c
 * uses. Names and values follow stm32f407xx.h (cmsis-device-f4 v2.6.9).
 */

#include <stdint.h>

#define __IO volatile

typedef struct {
    __IO uint32_t KR;
    __IO uint32_t PR;
    __IO uint32_t RLR;
    __IO uint32_t SR;
} IWDG_TypeDef;

typedef struct {
    __IO uint32_t CSR;
} RCC_TypeDef;

typedef struct {
    __IO uint32_t APB1FZ;
} DBGMCU_TypeDef;

/* Every access goes through the test, which advances the simulated hardware */
IWDG_TypeDef *fake_iwdg(void);
RCC_TypeDef *fake_rcc(void);
extern DBGMCU_TypeDef fake_dbgmcu;

#define IWDG   (fake_iwdg())
#define RCC    (fake_rcc())
#define DBGMCU (&fake_dbgmcu)

#define IWDG_SR_PVU 0x00000001UL
#define IWDG_SR_RVU 0x00000002UL

#define RCC_CSR_RMVF     0x01000000UL
#define RCC_CSR_BORRSTF  0x02000000UL
#define RCC_CSR_PINRSTF  0x04000000UL
#define RCC_CSR_PORRSTF  0x08000000UL
#define RCC_CSR_SFTRSTF  0x10000000UL
#define RCC_CSR_IWDGRSTF 0x20000000UL
#define RCC_CSR_WWDGRSTF 0x40000000UL
#define RCC_CSR_LPWRRSTF 0x80000000UL

#define DBGMCU_APB1_FZ_DBG_IWDG_STOP 0x00001000UL

#endif
