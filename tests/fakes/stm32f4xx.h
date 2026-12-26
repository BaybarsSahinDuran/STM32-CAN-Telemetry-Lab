#ifndef FAKE_STM32F4XX_H
#define FAKE_STM32F4XX_H

/*
 * Host stand-in for the CMSIS device header, limited to what bxcan_driver.c
 * uses. Names, layout and values follow stm32f407xx.h (cmsis-device-f4 v2.6.9).
 */

#include <stdint.h>

#define __IO volatile

typedef enum {
    CAN1_RX0_IRQn = 20,
    CAN1_SCE_IRQn = 22
} IRQn_Type;

typedef struct {
    __IO uint32_t TIR;
    __IO uint32_t TDTR;
    __IO uint32_t TDLR;
    __IO uint32_t TDHR;
} CAN_TxMailBox_TypeDef;

typedef struct {
    __IO uint32_t RIR;
    __IO uint32_t RDTR;
    __IO uint32_t RDLR;
    __IO uint32_t RDHR;
} CAN_FIFOMailBox_TypeDef;

typedef struct {
    __IO uint32_t FR1;
    __IO uint32_t FR2;
} CAN_FilterRegister_TypeDef;

typedef struct {
    __IO uint32_t MCR;
    __IO uint32_t MSR;
    __IO uint32_t TSR;
    __IO uint32_t RF0R;
    __IO uint32_t RF1R;
    __IO uint32_t IER;
    __IO uint32_t ESR;
    __IO uint32_t BTR;
    uint32_t RESERVED0[88];
    CAN_TxMailBox_TypeDef sTxMailBox[3];
    CAN_FIFOMailBox_TypeDef sFIFOMailBox[2];
    uint32_t RESERVED1[12];
    __IO uint32_t FMR;
    __IO uint32_t FM1R;
    uint32_t RESERVED2;
    __IO uint32_t FS1R;
    uint32_t RESERVED3;
    __IO uint32_t FFA1R;
    uint32_t RESERVED4;
    __IO uint32_t FA1R;
    uint32_t RESERVED5[8];
    CAN_FilterRegister_TypeDef sFilterRegister[28];
} CAN_TypeDef;

typedef struct {
    __IO uint32_t APB1ENR;
} RCC_TypeDef;

/* Every CAN1 access goes through the test, which advances the simulated cell */
CAN_TypeDef *fake_can1(void);
extern RCC_TypeDef fake_rcc;

#define CAN1 (fake_can1())
#define RCC  (&fake_rcc)

void NVIC_SetPriority(IRQn_Type irq, uint32_t priority);
void NVIC_EnableIRQ(IRQn_Type irq);
void NVIC_DisableIRQ(IRQn_Type irq);

#define RCC_APB1ENR_CAN1EN 0x02000000UL

#define CAN_MCR_INRQ       0x00000001UL
#define CAN_MCR_SLEEP      0x00000002UL
#define CAN_MCR_TXFP       0x00000004UL
#define CAN_MCR_RFLM       0x00000008UL
#define CAN_MCR_NART       0x00000010UL
#define CAN_MCR_AWUM       0x00000020UL
#define CAN_MCR_ABOM       0x00000040UL
#define CAN_MCR_TTCM       0x00000080UL
#define CAN_MCR_RESET      0x00008000UL
#define CAN_MCR_DBF        0x00010000UL

#define CAN_MSR_INAK       0x00000001UL
#define CAN_MSR_SLAK       0x00000002UL
#define CAN_MSR_ERRI       0x00000004UL
#define CAN_MSR_SAMP       0x00000400UL
#define CAN_MSR_RX         0x00000800UL

#define CAN_TSR_ABRQ0      0x00000080UL
#define CAN_TSR_ABRQ1      0x00008000UL
#define CAN_TSR_ABRQ2      0x00800000UL
#define CAN_TSR_TME0       0x04000000UL
#define CAN_TSR_TME1       0x08000000UL
#define CAN_TSR_TME2       0x10000000UL
#define CAN_TSR_TME        0x1C000000UL

#define CAN_RF0R_FMP0      0x00000003UL
#define CAN_RF0R_FOVR0     0x00000010UL
#define CAN_RF0R_RFOM0     0x00000020UL

#define CAN_IER_FMPIE0     0x00000002UL
#define CAN_IER_EWGIE      0x00000100UL
#define CAN_IER_EPVIE      0x00000200UL
#define CAN_IER_BOFIE      0x00000400UL
#define CAN_IER_ERRIE      0x00008000UL

#define CAN_ESR_EWGF       0x00000001UL
#define CAN_ESR_EPVF       0x00000002UL
#define CAN_ESR_BOFF       0x00000004UL
#define CAN_ESR_LEC        0x00000070UL
#define CAN_ESR_TEC        0x00FF0000UL
#define CAN_ESR_REC        0xFF000000UL

#define CAN_BTR_LBKM       0x40000000UL
#define CAN_BTR_SILM       0x80000000UL

#define CAN_TI0R_TXRQ      0x00000001UL
#define CAN_RI0R_RTR       0x00000002UL
#define CAN_RI0R_IDE       0x00000004UL

#define CAN_FMR_FINIT      0x00000001UL

#endif
