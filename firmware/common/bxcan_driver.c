#include "bxcan_driver.h"

#include <stddef.h>

#if defined(STM32F407xx)
#include "stm32f4xx.h"
#define BXCAN_RX0_IRQN CAN1_RX0_IRQn
#define BXCAN_SCE_IRQN CAN1_SCE_IRQn
#define BXCAN_MAX_FILTER_BANKS 14U
#elif defined(STM32F103x6) || defined(STM32F103xB)
#include "stm32f1xx.h"
#define BXCAN_RX0_IRQN USB_LP_CAN1_RX0_IRQn
#define BXCAN_SCE_IRQN CAN1_SCE_IRQn
#define BXCAN_MAX_FILTER_BANKS 14U
#else
#error "Unsupported STM32 target for bxcan_driver.c"
#endif

#define BXCAN_HANDSHAKE_TIMEOUT_MS 25U

typedef struct {
    uint16_t prescaler;
    uint8_t bs1_tq;
    uint8_t bs2_tq;
    uint8_t sjw_tq;
} bxcan_timing_t;

static can_ringbuf_t g_rx_ring;
static volatile can_operating_mode_t g_current_mode = CAN_OPERATING_NORMAL;
static volatile uint32_t g_bus_off_events;
static volatile uint32_t g_rx_fifo_overruns;
static volatile uint32_t g_tx_mailbox_drops;
static volatile bool g_prev_bus_off;

/*
 * Exact 500 kbit/s timings, sample point 78..81 %, SJW = BS2.
 *
 * Oscillator tolerance per node is the smaller of
 *   SJW / (20 * NBT)  and  min(PS1, PS2) / (2 * (13 * NBT - PS2)),
 * with PS2 = BS2 and the propagation segment taken from BS1 so PS1 >= PS2.
 * The second condition limits every row: +/-0.84 % at 42 MHz, +/-0.87 % at
 * 36 MHz and +/-0.73 % for the 16 TQ rows. The HSI is only about +/-1 % at
 * 25 C and worse over temperature, so HSI-derived clocks suit loopback only.
 */
static bool compute_500k_timing(uint32_t apb1_hz, bxcan_timing_t *out)
{
    switch (apb1_hz) {
    case 42000000UL: /* STM32F407 @ 168 MHz: 14 TQ, 78.6% SP */
        out->prescaler = 6U;
        out->bs1_tq = 10U;
        out->bs2_tq = 3U;
        out->sjw_tq = 3U;
        return true;
    case 36000000UL: /* STM32F103 @ 72 MHz HSE: 18 TQ, 77.8% SP */
        out->prescaler = 4U;
        out->bs1_tq = 13U;
        out->bs2_tq = 4U;
        out->sjw_tq = 4U;
        return true;
    case 32000000UL: /* STM32F103 @ 64 MHz HSI-PLL: 16 TQ, 81.3% SP */
        out->prescaler = 4U;
        out->bs1_tq = 12U;
        out->bs2_tq = 3U;
        out->sjw_tq = 3U;
        return true;
    case 16000000UL: /* Raw 16 MHz HSI (F407): 16 TQ, 81.3% SP */
        out->prescaler = 2U;
        out->bs1_tq = 12U;
        out->bs2_tq = 3U;
        out->sjw_tq = 3U;
        return true;
    case 8000000UL: /* Raw 8 MHz HSI (F103): 16 TQ, 81.3% SP */
        out->prescaler = 1U;
        out->bs1_tq = 12U;
        out->bs2_tq = 3U;
        out->sjw_tq = 3U;
        return true;
    default:
        return false;
    }
}

static bool wait_reg_mask(const volatile uint32_t *reg,
                          uint32_t mask,
                          uint32_t expected,
                          bxcan_tick_fn tick_fn)
{
    uint32_t start = tick_fn();

    while ((*reg & mask) != expected) {
        if ((uint32_t)(tick_fn() - start) > BXCAN_HANDSHAKE_TIMEOUT_MS) {
            return false;
        }
    }
    return true;
}

static void abort_tx_mailboxes(void)
{
    CAN1->TSR = (CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2);
}

/* Shared by init and set_mode. The CAN interrupts stay masked on INIT_TIMEOUT. */
static bxcan_status_t reset_and_start(const bxcan_timing_t *timing,
                                      can_operating_mode_t mode,
                                      bxcan_tick_fn tick_fn)
{
    bool synchronized;
    uint32_t btr = ((uint32_t)(timing->prescaler - 1U) & 0x3FFUL) |
                   (((uint32_t)(timing->bs1_tq - 1U) & 0x0FUL) << 16U) |
                   (((uint32_t)(timing->bs2_tq - 1U) & 0x07UL) << 20U) |
                   (((uint32_t)(timing->sjw_tq - 1U) & 0x03UL) << 24U);

    if (mode == CAN_OPERATING_LOOPBACK) {
        btr |= CAN_BTR_LBKM;
    } else if (mode == CAN_OPERATING_SILENT_LOOPBACK) {
        btr |= (CAN_BTR_LBKM | CAN_BTR_SILM);
    }

    NVIC_DisableIRQ(BXCAN_RX0_IRQN);
    NVIC_DisableIRQ(BXCAN_SCE_IRQN);

    /*
     * A plain INRQ waits for the current bus activity to end, which never
     * happens on a stuck-dominant bus. Master reset ends it, but is only
     * documented to reset MCR and the FIFO fill levels: everything else is
     * rewritten below, except the filters, which must survive.
     */
    abort_tx_mailboxes();
    CAN1->MCR |= CAN_MCR_RESET;
    if (!wait_reg_mask(&CAN1->MCR, CAN_MCR_RESET, 0U, tick_fn)) {
        return BXCAN_ERR_INIT_TIMEOUT;
    }
    can_ringbuf_flush(&g_rx_ring);
    CAN1->RF0R = CAN_RF0R_FOVR0; /* An old overrun must not count in the new mode */

    /* Reset leaves the cell asleep; init needs SLEEP cleared along with INRQ */
    CAN1->MCR = (CAN1->MCR & ~CAN_MCR_SLEEP) | CAN_MCR_INRQ;
    if (!wait_reg_mask(&CAN1->MSR, CAN_MSR_INAK, CAN_MSR_INAK, tick_fn)) {
        return BXCAN_ERR_INIT_TIMEOUT;
    }

    /* Catches a mailbox that was mid-transmission at the first request */
    abort_tx_mailboxes();
    g_prev_bus_off = ((CAN1->ESR & CAN_ESR_BOFF) != 0U);

    /*
     * ABOM: Automatic Bus-Off recovery (ISO 11898-1 128 x 11 recessive bits)
     * AWUM: Automatic wakeup on bus activity
     * TXFP: Strict chronological FIFO transmit order across the 3 TX mailboxes
     */
    CAN1->MCR &= ~(CAN_MCR_TTCM | CAN_MCR_RFLM | CAN_MCR_NART);
    CAN1->MCR |= (CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_TXFP);
    CAN1->BTR = btr;
    g_current_mode = mode;

    /* Enable RX FIFO0 message-pending + Bus-Off / Error-Passive / Warning IRQs */
    CAN1->IER = (CAN_IER_FMPIE0 |
                 CAN_IER_ERRIE |
                 CAN_IER_BOFIE |
                 CAN_IER_EPVIE |
                 CAN_IER_EWGIE);

    /* Leave Initialization Mode (waits for 11 consecutive recessive bits on RX) */
    CAN1->MCR &= ~CAN_MCR_INRQ;
    synchronized = wait_reg_mask(&CAN1->MSR, CAN_MSR_INAK, 0U, tick_fn);

    /* Also without sync: the hardware may still join the bus later */
    NVIC_SetPriority(BXCAN_RX0_IRQN, 2U);
    NVIC_EnableIRQ(BXCAN_RX0_IRQN);

    NVIC_SetPriority(BXCAN_SCE_IRQN, 3U);
    NVIC_EnableIRQ(BXCAN_SCE_IRQN);

    return synchronized ? BXCAN_OK : BXCAN_ERR_START_TIMEOUT;
}

bxcan_status_t bxcan_init_500k(uint32_t apb1_clock_hz,
                               can_operating_mode_t mode,
                               bxcan_tick_fn tick_ms_fn)
{
    bxcan_timing_t timing;

    if (tick_ms_fn == NULL) {
        return BXCAN_ERR_INVALID_ARG;
    }
    if (!compute_500k_timing(apb1_clock_hz, &timing)) {
        return BXCAN_ERR_UNSUPPORTED_CLOCK;
    }

    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    (void)RCC->APB1ENR;

    can_ringbuf_init(&g_rx_ring);
    g_bus_off_events = 0U;
    g_rx_fifo_overruns = 0U;
    g_tx_mailbox_drops = 0U;

    return reset_and_start(&timing, mode, tick_ms_fn);
}

bxcan_status_t bxcan_set_mode(uint32_t apb1_clock_hz,
                              can_operating_mode_t mode,
                              bxcan_tick_fn tick_ms_fn)
{
    bxcan_timing_t timing;

    if (tick_ms_fn == NULL) {
        return BXCAN_ERR_INVALID_ARG;
    }
    if (!compute_500k_timing(apb1_clock_hz, &timing)) {
        return BXCAN_ERR_UNSUPPORTED_CLOCK;
    }

    return reset_and_start(&timing, mode, tick_ms_fn);
}

bxcan_status_t bxcan_configure_filter_std_mask(uint8_t filter_bank,
                                               uint16_t std_id,
                                               uint16_t std_mask)
{
    uint32_t bank_bit;

    if (filter_bank >= BXCAN_MAX_FILTER_BANKS) {
        return BXCAN_ERR_INVALID_ARG;
    }

    bank_bit = (1UL << filter_bank);

    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R &= ~bank_bit;        /* Deactivate bank while editing */
    CAN1->FS1R |= bank_bit;         /* Single 32-bit scale */
    CAN1->FM1R &= ~bank_bit;        /* Identifier + Mask mode */
    CAN1->FFA1R &= ~bank_bit;       /* Route matches to RX FIFO 0 */

    /*
     * 32-bit filter layout: [31:21]=StdId, [2]=IDE(0=Std), [1]=RTR(0=Data).
     * Mask bits 0x06 enforce IDE==0 and RTR==0 in hardware.
     */
    CAN1->sFilterRegister[filter_bank].FR1 =
        ((uint32_t)(std_id & 0x7FFU) << 21U);
    CAN1->sFilterRegister[filter_bank].FR2 =
        ((uint32_t)(std_mask & 0x7FFU) << 21U) | 0x06UL;

    CAN1->FA1R |= bank_bit;         /* Activate filter bank */
    CAN1->FMR &= ~CAN_FMR_FINIT;    /* Leave filter initialization mode */

    return BXCAN_OK;
}

bxcan_status_t bxcan_transmit_std(uint16_t std_id,
                                  const uint8_t *data,
                                  uint8_t dlc)
{
    uint32_t tsr;
    uint8_t mbox;
    uint8_t padded[CAN_MAX_DLC] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    uint8_t i;

    if (data == NULL || dlc > CAN_MAX_DLC) {
        return BXCAN_ERR_INVALID_ARG;
    }

    tsr = CAN1->TSR;
    if ((tsr & CAN_TSR_TME0) != 0U) {
        mbox = 0U;
    } else if ((tsr & CAN_TSR_TME1) != 0U) {
        mbox = 1U;
    } else if ((tsr & CAN_TSR_TME2) != 0U) {
        mbox = 2U;
    } else {
        g_tx_mailbox_drops = g_tx_mailbox_drops + 1U;
        return BXCAN_ERR_TX_FULL;
    }

    for (i = 0U; i < dlc; ++i) {
        padded[i] = data[i];
    }

    CAN1->sTxMailBox[mbox].TDTR = (uint32_t)(dlc & 0x0FU);
    CAN1->sTxMailBox[mbox].TDLR =
        (uint32_t)padded[0] |
        ((uint32_t)padded[1] << 8U) |
        ((uint32_t)padded[2] << 16U) |
        ((uint32_t)padded[3] << 24U);
    CAN1->sTxMailBox[mbox].TDHR =
        (uint32_t)padded[4] |
        ((uint32_t)padded[5] << 8U) |
        ((uint32_t)padded[6] << 16U) |
        ((uint32_t)padded[7] << 24U);

    /* Standard ID, Data Frame (IDE=0, RTR=0) + TXRQ trigger */
    CAN1->sTxMailBox[mbox].TIR =
        ((uint32_t)(std_id & 0x7FFU) << 21U) | CAN_TI0R_TXRQ;

    return BXCAN_OK;
}

bool bxcan_receive(can_frame_t *out_frame)
{
    return can_ringbuf_pop(&g_rx_ring, out_frame);
}

void bxcan_get_health(can_bus_health_t *out_health)
{
    uint32_t esr;

    if (out_health == NULL) {
        return;
    }

    esr = CAN1->ESR;
    out_health->mode = g_current_mode;
    out_health->error_warning = ((esr & CAN_ESR_EWGF) != 0U);
    out_health->error_passive = ((esr & CAN_ESR_EPVF) != 0U);
    out_health->bus_off = ((esr & CAN_ESR_BOFF) != 0U);
    out_health->synchronized =
        ((CAN1->MSR & (CAN_MSR_INAK | CAN_MSR_SLAK)) == 0U);
    out_health->last_error_code = (can_lec_t)((esr & CAN_ESR_LEC) >> 4U);
    out_health->tec = (uint8_t)((esr & CAN_ESR_TEC) >> 16U);
    out_health->rec = (uint8_t)((esr & CAN_ESR_REC) >> 24U);
    out_health->bus_off_events = g_bus_off_events;
    out_health->rx_fifo_overruns = g_rx_fifo_overruns;
    out_health->rx_queue_drops = can_ringbuf_drops(&g_rx_ring);
    out_health->tx_mailbox_drops = g_tx_mailbox_drops;
}

void bxcan_clear_counters(void)
{
    g_bus_off_events = 0U;
    g_rx_fifo_overruns = 0U;
    g_tx_mailbox_drops = 0U;
    g_rx_ring.drop_count = 0U;
}

void bxcan_isr_rx0(uint32_t now_ms)
{
    if ((CAN1->RF0R & CAN_RF0R_FOVR0) != 0U) {
        g_rx_fifo_overruns = g_rx_fifo_overruns + 1U;
        CAN1->RF0R = CAN_RF0R_FOVR0; /* rc_w1: clear overrun flag */
    }

    while ((CAN1->RF0R & CAN_RF0R_FMP0) != 0U) {
        uint32_t rir = CAN1->sFIFOMailBox[0].RIR;
        uint32_t rdtr = CAN1->sFIFOMailBox[0].RDTR;
        uint32_t rdlr = CAN1->sFIFOMailBox[0].RDLR;
        uint32_t rdhr = CAN1->sFIFOMailBox[0].RDHR;

        /* Release hardware mailbox immediately to minimize FIFO occupancy */
        CAN1->RF0R = CAN_RF0R_RFOM0;

        if ((rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) == 0U) {
            can_frame_t frame;
            frame.timestamp_ms = now_ms;
            frame.std_id = (uint16_t)((rir >> 21U) & 0x7FFU);
            frame.dlc = (uint8_t)(rdtr & 0x0FU);
            if (frame.dlc > CAN_MAX_DLC) {
                frame.dlc = CAN_MAX_DLC;
            }
            frame.data[0] = (uint8_t)(rdlr & 0xFFU);
            frame.data[1] = (uint8_t)((rdlr >> 8U) & 0xFFU);
            frame.data[2] = (uint8_t)((rdlr >> 16U) & 0xFFU);
            frame.data[3] = (uint8_t)((rdlr >> 24U) & 0xFFU);
            frame.data[4] = (uint8_t)(rdhr & 0xFFU);
            frame.data[5] = (uint8_t)((rdhr >> 8U) & 0xFFU);
            frame.data[6] = (uint8_t)((rdhr >> 16U) & 0xFFU);
            frame.data[7] = (uint8_t)((rdhr >> 24U) & 0xFFU);

            (void)can_ringbuf_push(&g_rx_ring, &frame);
        }
    }
}

void bxcan_isr_sce(void)
{
    bool is_boff;

    /* rc_w1. Cleared before ESR is read, so a later bus-off raises a new interrupt */
    CAN1->MSR = CAN_MSR_ERRI;
    is_boff = ((CAN1->ESR & CAN_ESR_BOFF) != 0U);

    if (is_boff && !g_prev_bus_off) {
        g_bus_off_events = g_bus_off_events + 1U;
    }
    g_prev_bus_off = is_boff;
}
