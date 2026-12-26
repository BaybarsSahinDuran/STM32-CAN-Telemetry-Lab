#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bxcan_driver.h"
#include "stm32f4xx.h"

/* -------------------------------------------------------------------------- */
/* Simulated bxCAN cell                                                       */
/* -------------------------------------------------------------------------- */

#define APB1_HZ         42000000UL
#define HW_FIFO_DEPTH   3U
#define HW_STEP_LIMIT   100000U
#define IRQ_COUNT       32U

/* Register reset values from RM0090 32.9 */
#define MCR_RESET_VALUE 0x00010002UL
#define TSR_RESET_VALUE 0x1C000000UL
#define FMR_RESET_VALUE 0x2A1C0E01UL
#define BTR_RESET_VALUE 0x01230000UL

typedef struct {
    uint32_t rir;
    uint32_t rdtr;
    uint32_t rdlr;
    uint32_t rdhr;
} hw_frame_t;

static const uint32_t g_tme[3] = {CAN_TSR_TME0, CAN_TSR_TME1, CAN_TSR_TME2};
static const uint32_t g_abrq[3] = {CAN_TSR_ABRQ0, CAN_TSR_ABRQ1, CAN_TSR_ABRQ2};

RCC_TypeDef fake_rcc;

static CAN_TypeDef g_can;
static uint32_t g_now_ms;
static uint32_t g_steps;

/* What the hardware last drove, to tell its own state from driver writes */
static uint32_t g_msr;
static uint32_t g_tsr;
static uint32_t g_rf0r;
static uint32_t g_btr;

static hw_frame_t g_fifo[HW_FIFO_DEPTH];
static uint32_t g_fifo_count;

static bool g_bus_dominant;     /* RX pin held low */
static bool g_activity_stuck;   /* A frame (in mailbox 0) never ends */
static bool g_reset_stuck;      /* MCR.RESET never self-clears */
static bool g_init_stuck;       /* INRQ is never acknowledged */

static uint32_t g_resets;
static bool g_irq_on_during_reset;
static uint32_t g_btr_locked_writes;
static uint32_t g_filter_locked_writes;

/* Filter registers as the hardware holds them; writes need FMR.FINIT */
typedef struct {
    uint32_t fm1r;
    uint32_t fs1r;
    uint32_t ffa1r;
    CAN_FilterRegister_TypeDef banks[28];
} hw_filters_t;
static hw_filters_t g_filters;

static hw_frame_t g_sent[3];         /* Mailbox contents when TXRQ was set */
static uint32_t g_overrun_countdown; /* Steps until a FIFO overrun, 0 = none */
static bool g_bus_off_at_clear;      /* Bus-off right when ERRI is cleared */

static bool g_irq_enabled[IRQ_COUNT];
static uint32_t g_irq_priority[IRQ_COUNT];

void NVIC_SetPriority(IRQn_Type irq, uint32_t priority)
{
    g_irq_priority[irq] = priority;
}

void NVIC_EnableIRQ(IRQn_Type irq)
{
    g_irq_enabled[irq] = true;
}

void NVIC_DisableIRQ(IRQn_Type irq)
{
    g_irq_enabled[irq] = false;
}

static void hw_step_filters(void)
{
    hw_filters_t now;

    memset(&now, 0, sizeof(now));
    now.fm1r = g_can.FM1R;
    now.fs1r = g_can.FS1R;
    now.ffa1r = g_can.FFA1R;
    memcpy(now.banks, (const void *)g_can.sFilterRegister, sizeof(now.banks));

    if (memcmp(&now, &g_filters, sizeof(now)) == 0) {
        return;
    }
    if ((g_can.FMR & CAN_FMR_FINIT) != 0U) {
        g_filters = now;
        return;
    }
    ++g_filter_locked_writes;
    g_can.FM1R = g_filters.fm1r;
    g_can.FS1R = g_filters.fs1r;
    g_can.FFA1R = g_filters.ffa1r;
    memcpy((void *)g_can.sFilterRegister, g_filters.banks, sizeof(g_filters.banks));
}

static void hw_present_fifo(void)
{
    if (g_fifo_count > 0U) {
        g_can.sFIFOMailBox[0].RIR = g_fifo[0].rir;
        g_can.sFIFOMailBox[0].RDTR = g_fifo[0].rdtr;
        g_can.sFIFOMailBox[0].RDLR = g_fifo[0].rdlr;
        g_can.sFIFOMailBox[0].RDHR = g_fifo[0].rdhr;
    } else {
        /* Makes a read after the release visible */
        g_can.sFIFOMailBox[0].RIR = 0xDEADBEE8UL;
        g_can.sFIFOMailBox[0].RDTR = 0xDEADBEEFUL;
        g_can.sFIFOMailBox[0].RDLR = 0xDEADBEEFUL;
        g_can.sFIFOMailBox[0].RDHR = 0xDEADBEEFUL;
    }
    g_rf0r = (g_rf0r & ~CAN_RF0R_FMP0) | g_fifo_count;
    g_can.RF0R = g_rf0r;
}

static void hw_step_reset(void)
{
    if (g_irq_enabled[CAN1_RX0_IRQn] || g_irq_enabled[CAN1_SCE_IRQn]) {
        g_irq_on_during_reset = true;
    }
    if (g_reset_stuck) {
        return;
    }
    /* RM0090 32.9.2: only MCR and the FMP bits are documented to be reset */
    g_can.MCR = MCR_RESET_VALUE;
    g_msr = (g_msr & ~CAN_MSR_INAK) | CAN_MSR_SLAK;
    g_fifo_count = 0U;
    g_activity_stuck = false;
    ++g_resets;
    hw_present_fifo();
}

static void hw_step_mode(void)
{
    bool rx_ignored = ((g_can.BTR & CAN_BTR_LBKM) != 0U);

    if ((g_can.MCR & CAN_MCR_SLEEP) != 0U) {
        return;
    }
    if ((g_can.MCR & CAN_MCR_INRQ) != 0U) {
        if (!g_activity_stuck && !g_init_stuck) {
            g_msr = (g_msr & ~CAN_MSR_SLAK) | CAN_MSR_INAK;
        }
    } else if (!g_bus_dominant || rx_ignored) {
        g_msr &= ~(CAN_MSR_INAK | CAN_MSR_SLAK);
    }
}

static void hw_step_tx(void)
{
    uint32_t written = (g_can.TSR != g_tsr) ? g_can.TSR : 0U;
    uint32_t i;

    for (i = 0U; i < 3U; ++i) {
        bool in_transmission = (i == 0U) && g_activity_stuck;

        if ((written & g_abrq[i]) != 0U && !in_transmission) {
            g_can.sTxMailBox[i].TIR &= ~CAN_TI0R_TXRQ;
        }
        if ((g_can.sTxMailBox[i].TIR & CAN_TI0R_TXRQ) != 0U) {
            if ((g_tsr & g_tme[i]) != 0U) {
                g_sent[i].rir = g_can.sTxMailBox[i].TIR;
                g_sent[i].rdtr = g_can.sTxMailBox[i].TDTR;
                g_sent[i].rdlr = g_can.sTxMailBox[i].TDLR;
                g_sent[i].rdhr = g_can.sTxMailBox[i].TDHR;
            }
            g_tsr &= ~g_tme[i];
        } else {
            g_tsr |= g_tme[i];
        }
    }
    g_can.TSR = g_tsr;
}

/* Applies the effect of the driver's last register write. Bounded by design. */
static void hw_step(void)
{
    if (++g_steps > HW_STEP_LIMIT) {
        fputs("bxcan driver never stopped polling\n", stderr);
        exit(EXIT_FAILURE);
    }

    if (g_can.MSR != g_msr) {
        if ((g_can.MSR & CAN_MSR_ERRI) != 0U && g_bus_off_at_clear) {
            g_can.ESR |= CAN_ESR_BOFF;
            g_bus_off_at_clear = false;
        }
        g_msr &= ~(g_can.MSR & CAN_MSR_ERRI); /* rc_w1 */
    }
    if (g_can.BTR != g_btr) {
        if ((g_msr & CAN_MSR_INAK) == 0U) {
            ++g_btr_locked_writes;
            g_can.BTR = g_btr;
        }
        g_btr = g_can.BTR;
    }
    if (g_can.RF0R != g_rf0r) {
        if ((g_can.RF0R & CAN_RF0R_FOVR0) != 0U) {
            g_rf0r &= ~CAN_RF0R_FOVR0;
        }
        if ((g_can.RF0R & CAN_RF0R_RFOM0) != 0U && g_fifo_count > 0U) {
            --g_fifo_count;
            memmove(&g_fifo[0], &g_fifo[1], g_fifo_count * sizeof(g_fifo[0]));
        }
        hw_present_fifo();
    }
    if (g_overrun_countdown > 0U && --g_overrun_countdown == 0U) {
        g_rf0r |= CAN_RF0R_FOVR0;
        g_can.RF0R = g_rf0r;
    }

    hw_step_filters();
    hw_step_tx();
    if ((g_can.MCR & CAN_MCR_RESET) != 0U) {
        hw_step_reset();
    } else {
        hw_step_mode();
    }
    g_can.MSR = g_msr;
}

CAN_TypeDef *fake_can1(void)
{
    hw_step();
    return &g_can;
}

static uint32_t fake_tick(void)
{
    hw_step();
    return g_now_ms++;
}

static void hw_power_on(void)
{
    memset(&g_can, 0, sizeof(g_can));
    memset(&fake_rcc, 0, sizeof(fake_rcc));
    memset(g_irq_enabled, 0, sizeof(g_irq_enabled));
    memset(g_irq_priority, 0, sizeof(g_irq_priority));

    /* SAMP and RX keep MSR distinguishable from any value the driver writes */
    g_msr = CAN_MSR_SLAK | CAN_MSR_SAMP | CAN_MSR_RX;
    g_tsr = TSR_RESET_VALUE;
    g_rf0r = 0x80000000UL; /* Reserved bit, for the same reason */
    g_btr = BTR_RESET_VALUE;
    g_can.MCR = MCR_RESET_VALUE;
    g_can.MSR = g_msr;
    g_can.TSR = g_tsr;
    g_can.RF0R = g_rf0r;
    g_can.BTR = g_btr;
    g_can.FMR = FMR_RESET_VALUE;

    g_fifo_count = 0U;
    g_bus_dominant = false;
    g_activity_stuck = false;
    g_reset_stuck = false;
    g_init_stuck = false;
    g_resets = 0U;
    g_irq_on_during_reset = false;
    g_btr_locked_writes = 0U;
    g_filter_locked_writes = 0U;
    memset(&g_filters, 0, sizeof(g_filters));
    memset(g_sent, 0, sizeof(g_sent));
    g_overrun_countdown = 0U;
    g_bus_off_at_clear = false;
    g_steps = 0U;
    g_now_ms = 0xFFFFFFF0UL; /* The tick wraps during the first handshakes */
}

static void hw_receive(uint32_t rir, uint32_t dlc, uint32_t low, uint32_t high)
{
    assert(g_fifo_count < HW_FIFO_DEPTH);
    g_fifo[g_fifo_count].rir = rir;
    g_fifo[g_fifo_count].rdtr = dlc;
    g_fifo[g_fifo_count].rdlr = low;
    g_fifo[g_fifo_count].rdhr = high;
    ++g_fifo_count;
    hw_present_fifo();
}

static void start_normal(void)
{
    hw_power_on();
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_NORMAL, fake_tick) == BXCAN_OK);
}

static bool irqs_enabled(void)
{
    return g_irq_enabled[CAN1_RX0_IRQn] && g_irq_enabled[CAN1_SCE_IRQn];
}

static can_bus_health_t read_health(void)
{
    can_bus_health_t health;

    memset(&health, 0xA5, sizeof(health));
    bxcan_get_health(&health);
    return health;
}

/* -------------------------------------------------------------------------- */
/* Tests                                                                      */
/* -------------------------------------------------------------------------- */

static void test_init_registers(void)
{
    const uint32_t ier = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_BOFIE |
                         CAN_IER_EPVIE | CAN_IER_EWGIE;

    start_normal();

    assert((fake_rcc.APB1ENR & RCC_APB1ENR_CAN1EN) != 0U);
    assert(g_can.MCR == (CAN_MCR_DBF | CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_TXFP));
    assert(g_can.IER == ier);
    assert((g_can.BTR & (CAN_BTR_LBKM | CAN_BTR_SILM)) == 0U);
    assert(g_btr_locked_writes == 0U);
    assert(irqs_enabled());
    assert(g_irq_priority[CAN1_RX0_IRQn] == 2U);
    assert(g_irq_priority[CAN1_SCE_IRQn] == 3U);
    assert(read_health().synchronized);
    assert(read_health().mode == CAN_OPERATING_NORMAL);

    hw_power_on();
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_LOOPBACK, fake_tick) == BXCAN_OK);
    assert((g_can.BTR & (CAN_BTR_LBKM | CAN_BTR_SILM)) == CAN_BTR_LBKM);
    assert(read_health().mode == CAN_OPERATING_LOOPBACK);

    hw_power_on();
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_SILENT_LOOPBACK, fake_tick) ==
           BXCAN_OK);
    assert((g_can.BTR & (CAN_BTR_LBKM | CAN_BTR_SILM)) ==
           (CAN_BTR_LBKM | CAN_BTR_SILM));
    assert(read_health().mode == CAN_OPERATING_SILENT_LOOPBACK);
}

static void test_bit_timing_per_clock(void)
{
    static const uint32_t clocks[] = {
        42000000UL, 36000000UL, 32000000UL, 16000000UL, 8000000UL
    };
    size_t i;

    for (i = 0U; i < sizeof(clocks) / sizeof(clocks[0]); ++i) {
        uint32_t brp;
        uint32_t bs1;
        uint32_t bs2;
        uint32_t sjw;
        uint32_t nbt;
        double sample_point;
        double df1;
        double df2;

        hw_power_on();
        assert(bxcan_init_500k(clocks[i], CAN_OPERATING_NORMAL, fake_tick) ==
               BXCAN_OK);

        brp = (g_can.BTR & 0x3FFUL) + 1U;
        bs1 = ((g_can.BTR >> 16U) & 0x0FUL) + 1U;
        bs2 = ((g_can.BTR >> 20U) & 0x07UL) + 1U;
        sjw = ((g_can.BTR >> 24U) & 0x03UL) + 1U;
        nbt = 1U + bs1 + bs2;

        assert(clocks[i] % (brp * nbt) == 0U);
        assert(clocks[i] / (brp * nbt) == 500000UL);
        assert(sjw <= bs2);
        assert(bs1 >= 2U * bs2); /* Leaves PS1 >= PS2 plus a propagation segment */

        sample_point = (double)(1U + bs1) / (double)nbt;
        assert(sample_point > 0.775 && sample_point < 0.855);

        df1 = (double)sjw / (20.0 * nbt);
        df2 = (double)bs2 / (2.0 * (13.0 * nbt - bs2));
        assert(df1 > 0.0072 && df2 > 0.0072);
    }
}

static void test_rejected_arguments(void)
{
    hw_power_on();
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_NORMAL, NULL) ==
           BXCAN_ERR_INVALID_ARG);
    assert(bxcan_init_500k(24000000UL, CAN_OPERATING_NORMAL, fake_tick) ==
           BXCAN_ERR_UNSUPPORTED_CLOCK);
    assert(bxcan_init_500k(0U, CAN_OPERATING_NORMAL, fake_tick) ==
           BXCAN_ERR_UNSUPPORTED_CLOCK);
    assert(g_steps == 0U);
    assert(fake_rcc.APB1ENR == 0U);

    /* A rejected set_mode must leave the running mode alone */
    start_normal();
    g_steps = 0U;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_LOOPBACK, NULL) ==
           BXCAN_ERR_INVALID_ARG);
    assert(bxcan_set_mode(24000000UL, CAN_OPERATING_LOOPBACK, fake_tick) ==
           BXCAN_ERR_UNSUPPORTED_CLOCK);
    assert(g_steps == 0U);
    assert(irqs_enabled());
    assert(read_health().mode == CAN_OPERATING_NORMAL);

    bxcan_get_health(NULL);
}

static void test_init_start_timeout_keeps_irqs(void)
{
    can_frame_t frame;

    hw_power_on();
    g_bus_dominant = true;
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_NORMAL, fake_tick) ==
           BXCAN_ERR_START_TIMEOUT);
    assert(irqs_enabled());
    assert((g_can.IER & CAN_IER_FMPIE0) != 0U);
    assert((g_can.MCR & CAN_MCR_INRQ) == 0U);
    assert(!read_health().synchronized);

    /* The hardware joins on its own and reception works without a restart */
    g_bus_dominant = false;
    assert(read_health().synchronized);
    hw_receive(0x100UL << 21U, 1U, 0x42U, 0U);
    bxcan_isr_rx0(5U);
    assert(bxcan_receive(&frame));
    assert(frame.std_id == 0x100U && frame.data[0] == 0x42U);
}

static void test_set_mode_start_timeout_adopts_mode(void)
{
    hw_power_on();
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_SILENT_LOOPBACK, fake_tick) ==
           BXCAN_OK);

    g_bus_dominant = true;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_NORMAL, fake_tick) ==
           BXCAN_ERR_START_TIMEOUT);
    assert((g_can.BTR & (CAN_BTR_LBKM | CAN_BTR_SILM)) == 0U);
    assert(read_health().mode == CAN_OPERATING_NORMAL);
    assert(!read_health().synchronized);
    assert(irqs_enabled());

    g_bus_dominant = false;
    assert(read_health().synchronized);
}

static void test_set_mode_on_stuck_bus(void)
{
    const uint8_t data[1] = {0x55U};

    start_normal();
    assert(bxcan_transmit_std(0x200U, data, 1U) == BXCAN_OK);
    assert(bxcan_transmit_std(0x201U, data, 1U) == BXCAN_OK);
    g_bus_dominant = true;
    g_activity_stuck = true;

    /* Loopback ignores the RX pin, so it must start despite the fault */
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_SILENT_LOOPBACK, fake_tick) ==
           BXCAN_OK);
    assert(read_health().mode == CAN_OPERATING_SILENT_LOOPBACK);
    assert(read_health().synchronized);
    assert(irqs_enabled());
    assert(g_btr_locked_writes == 0U);

    /* Also the frame that was being transmitted must not leak into the new mode */
    assert((CAN1->TSR & CAN_TSR_TME) == CAN_TSR_TME);
}

static void test_handshake_timeouts(void)
{
    hw_power_on();
    g_reset_stuck = true;
    assert(bxcan_init_500k(APB1_HZ, CAN_OPERATING_NORMAL, fake_tick) ==
           BXCAN_ERR_INIT_TIMEOUT);

    start_normal();
    g_init_stuck = true;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_LOOPBACK, fake_tick) ==
           BXCAN_ERR_INIT_TIMEOUT);
    assert(read_health().mode == CAN_OPERATING_NORMAL);
    assert(!read_health().synchronized);

    /* A later attempt recovers */
    g_init_stuck = false;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_LOOPBACK, fake_tick) == BXCAN_OK);
    assert(irqs_enabled());
}

static void test_set_mode_flushes_rx_and_keeps_counters(void)
{
    const uint8_t data[1] = {0U};
    can_bus_health_t health;
    can_frame_t frame;
    uint32_t i;

    start_normal();
    assert(bxcan_configure_filter_std_mask(0U, 0x100U, 0x7FEU) == BXCAN_OK);

    /* Hardware FIFO overrun: three frames survive, then two too many for the ring */
    for (i = 0U; i < HW_FIFO_DEPTH; ++i) {
        hw_receive(0x100UL << 21U, 8U, i, 0U);
    }
    g_rf0r |= CAN_RF0R_FOVR0;
    g_can.RF0R = g_rf0r;
    bxcan_isr_rx0(0U);
    for (i = HW_FIFO_DEPTH; i < CAN_RINGBUF_CAPACITY + 2U; ++i) {
        hw_receive(0x100UL << 21U, 8U, i, 0U);
        bxcan_isr_rx0(i);
    }
    for (i = 0U; i < 4U; ++i) {
        (void)bxcan_transmit_std(0x200U, data, 1U);
    }
    hw_receive(0x101UL << 21U, 8U, 0U, 0U); /* Still in the hardware FIFO */

    g_irq_on_during_reset = false;
    g_resets = 0U;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_SILENT_LOOPBACK, fake_tick) ==
           BXCAN_OK);

    bxcan_isr_rx0(0U);
    assert(!bxcan_receive(&frame));
    assert(g_resets == 1U);
    assert(!g_irq_on_during_reset);
    assert(irqs_enabled());

    health = read_health();
    assert(health.rx_queue_drops == 2U);
    assert(health.tx_mailbox_drops == 1U);
    assert(health.rx_fifo_overruns == 1U);
    assert((CAN1->TSR & CAN_TSR_TME) == CAN_TSR_TME);

    /* Filters survive and reception continues in the new mode */
    assert(g_can.FA1R == 1U);
    assert(g_can.sFilterRegister[0].FR1 == 0x20000000UL);
    assert(g_can.sFilterRegister[0].FR2 == 0xFFC00006UL);
    assert(g_filter_locked_writes == 0U);
    hw_receive(0x101UL << 21U, 8U, 0x77U, 0U);
    bxcan_isr_rx0(9U);
    assert(bxcan_receive(&frame));
    assert(frame.std_id == 0x101U && frame.data[0] == 0x77U);

    bxcan_clear_counters();
    health = read_health();
    assert(health.rx_queue_drops == 0U);
    assert(health.tx_mailbox_drops == 0U);
    assert(health.rx_fifo_overruns == 0U);
}

static void test_filter_encoding(void)
{
    start_normal();
    assert((g_can.FMR & CAN_FMR_FINIT) != 0U); /* Reset value */
    g_can.FM1R = 0xFFFFFFFFUL;
    g_can.FFA1R = 0xFFFFFFFFUL;

    assert(bxcan_configure_filter_std_mask(3U, 0x100U, 0x7FEU) == BXCAN_OK);
    assert(g_can.sFilterRegister[3].FR1 == 0x20000000UL);
    assert(g_can.sFilterRegister[3].FR2 == 0xFFC00006UL);
    assert(g_can.FA1R == 0x08UL);
    assert(g_can.FS1R == 0x08UL);
    assert(g_can.FM1R == 0xFFFFFFF7UL);
    assert(g_can.FFA1R == 0xFFFFFFF7UL);
    assert(g_can.FMR == (FMR_RESET_VALUE & ~CAN_FMR_FINIT));

    /* Bits above the 11-bit ID are ignored */
    assert(bxcan_configure_filter_std_mask(13U, 0xFFFFU, 0xF800U) == BXCAN_OK);
    assert(g_can.sFilterRegister[13].FR1 == 0xFFE00000UL);
    assert(g_can.sFilterRegister[13].FR2 == 0x00000006UL);
    assert(g_can.FA1R == 0x2008UL);
    assert(g_filter_locked_writes == 0U);

    assert(bxcan_configure_filter_std_mask(14U, 0U, 0U) == BXCAN_ERR_INVALID_ARG);
    assert(g_can.FA1R == 0x2008UL);
}

static void test_transmit_mailboxes(void)
{
    const uint8_t data[8] = {0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U};

    start_normal();
    assert(bxcan_transmit_std(0x100U, data, 8U) == BXCAN_OK);
    assert(g_can.sTxMailBox[0].TIR == ((0x100UL << 21U) | CAN_TI0R_TXRQ));
    assert(g_can.sTxMailBox[0].TDTR == 8U);
    assert(g_can.sTxMailBox[0].TDLR == 0x44332211UL);
    assert(g_can.sTxMailBox[0].TDHR == 0x88776655UL);
    (void)CAN1->TSR;
    assert(g_sent[0].rdtr == 8U); /* All data was in place before TXRQ */
    assert(g_sent[0].rdlr == 0x44332211UL && g_sent[0].rdhr == 0x88776655UL);

    /* Short frames are zero-padded; the ID is masked to 11 bits */
    assert(bxcan_transmit_std(0xFFFFU, data, 3U) == BXCAN_OK);
    assert(g_can.sTxMailBox[1].TIR == ((0x7FFUL << 21U) | CAN_TI0R_TXRQ));
    assert(g_can.sTxMailBox[1].TDTR == 3U);
    assert(g_can.sTxMailBox[1].TDLR == 0x00332211UL);
    assert(g_can.sTxMailBox[1].TDHR == 0U);

    assert(bxcan_transmit_std(0x102U, data, 0U) == BXCAN_OK);
    assert(g_can.sTxMailBox[2].TIR == ((0x102UL << 21U) | CAN_TI0R_TXRQ));
    assert(g_can.sTxMailBox[2].TDLR == 0U);

    assert(bxcan_transmit_std(0x103U, data, 8U) == BXCAN_ERR_TX_FULL);
    assert(bxcan_transmit_std(0x103U, data, 8U) == BXCAN_ERR_TX_FULL);
    assert(read_health().tx_mailbox_drops == 2U);

    /* Mailbox 1 completes and is the only one free */
    g_can.sTxMailBox[1].TIR &= ~CAN_TI0R_TXRQ;
    assert(bxcan_transmit_std(0x104U, data, 8U) == BXCAN_OK);
    assert(g_can.sTxMailBox[1].TIR == ((0x104UL << 21U) | CAN_TI0R_TXRQ));

    assert(bxcan_transmit_std(0x105U, NULL, 1U) == BXCAN_ERR_INVALID_ARG);
    assert(bxcan_transmit_std(0x105U, data, 9U) == BXCAN_ERR_INVALID_ARG);
    assert(read_health().tx_mailbox_drops == 2U);
}

static void test_receive_unpacking(void)
{
    const uint8_t expected[8] = {0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U};
    can_frame_t frame;

    start_normal();
    hw_receive((0x100UL << 21U) | CAN_RI0R_IDE, 8U, 0U, 0U);
    hw_receive((0x100UL << 21U) | CAN_RI0R_RTR, 8U, 0U, 0U);
    hw_receive(0x7FFUL << 21U, 0xABCD000FUL, 0x44332211UL, 0x88776655UL);
    bxcan_isr_rx0(1234U);

    assert(bxcan_receive(&frame));
    assert(frame.std_id == 0x7FFU);
    assert(frame.dlc == CAN_MAX_DLC); /* DLC 9..15 means 8 bytes on the wire */
    assert(frame.timestamp_ms == 1234U);
    assert(memcmp(frame.data, expected, sizeof(expected)) == 0);
    assert(!bxcan_receive(&frame));
}

static void test_receive_several_queued_frames(void)
{
    can_frame_t frame;
    uint32_t i;

    start_normal();
    for (i = 0U; i < HW_FIFO_DEPTH; ++i) {
        hw_receive((0x100UL + i) << 21U, 8U, 0xA0UL + i, 0xB0UL + i);
    }
    bxcan_isr_rx0(1U);
    for (i = 0U; i < HW_FIFO_DEPTH; ++i) {
        assert(bxcan_receive(&frame));
        assert(frame.std_id == 0x100U + i);
        assert(frame.data[0] == 0xA0U + i && frame.data[4] == 0xB0U + i);
    }
    assert(!bxcan_receive(&frame));
}

static void test_fifo_overrun_is_counted_once(void)
{
    /* Raised while the interrupt handler unloads a frame */
    start_normal();
    hw_receive(0x100UL << 21U, 8U, 0U, 0U);
    g_overrun_countdown = 4U;
    bxcan_isr_rx0(0U);
    assert(g_overrun_countdown == 0U);
    bxcan_isr_rx0(0U);
    bxcan_isr_rx0(0U);
    assert(read_health().rx_fifo_overruns == 1U);

    /* Left over from the old mode: must not count in the new one */
    g_rf0r |= CAN_RF0R_FOVR0;
    g_can.RF0R = g_rf0r;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_LOOPBACK, fake_tick) == BXCAN_OK);
    bxcan_isr_rx0(0U);
    assert(read_health().rx_fifo_overruns == 1U);
}

static void test_health_decoding(void)
{
    can_bus_health_t health;

    start_normal();
    g_can.ESR = 0x12345000UL | (5UL << 4U) | CAN_ESR_EPVF;
    health = read_health();
    assert(health.rec == 0x12U);
    assert(health.tec == 0x34U);
    assert(health.last_error_code == CAN_LEC_BIT_DOMINANT);
    assert(!health.error_warning);
    assert(health.error_passive);
    assert(!health.bus_off);

    g_can.ESR = CAN_ESR_EWGF | CAN_ESR_BOFF | CAN_ESR_LEC;
    health = read_health();
    assert(health.error_warning);
    assert(!health.error_passive);
    assert(health.bus_off);
    assert(health.last_error_code == CAN_LEC_UNCHANGED);

    /* Sleep counts as not synchronized */
    g_can.MCR |= CAN_MCR_SLEEP;
    g_msr |= CAN_MSR_SLAK;
    g_can.MSR = g_msr;
    assert(!read_health().synchronized);
}

static void raise_sce(uint32_t esr)
{
    g_can.ESR = esr;
    g_msr |= CAN_MSR_ERRI;
    g_can.MSR = g_msr;
    bxcan_isr_sce();
    assert((CAN1->MSR & CAN_MSR_ERRI) == 0U);
}

static void test_bus_off_during_error_interrupt(void)
{
    start_normal();
    g_bus_off_at_clear = true;
    raise_sce(CAN_ESR_EPVF);
    assert(read_health().bus_off);
    assert(read_health().bus_off_events == 1U);
}

static void test_bus_off_events(void)
{
    start_normal();
    raise_sce(CAN_ESR_EWGF);
    assert(read_health().bus_off_events == 0U);
    raise_sce(CAN_ESR_BOFF);
    raise_sce(CAN_ESR_BOFF | CAN_ESR_EPVF);
    assert(read_health().bus_off_events == 1U);
    raise_sce(0U);
    raise_sce(CAN_ESR_BOFF);
    assert(read_health().bus_off_events == 2U);

    /* A restart that ends bus-off without an interrupt must not hide the next one */
    g_can.ESR = 0U;
    assert(bxcan_set_mode(APB1_HZ, CAN_OPERATING_NORMAL, fake_tick) == BXCAN_OK);
    assert(read_health().bus_off_events == 2U);
    raise_sce(CAN_ESR_BOFF);
    assert(read_health().bus_off_events == 3U);
}

typedef struct {
    const char *name;
    void (*run)(void);
} test_case_t;

static const test_case_t g_tests[] = {
    {"init_registers", test_init_registers},
    {"bit_timing_per_clock", test_bit_timing_per_clock},
    {"rejected_arguments", test_rejected_arguments},
    {"init_start_timeout_keeps_irqs", test_init_start_timeout_keeps_irqs},
    {"set_mode_start_timeout_adopts_mode", test_set_mode_start_timeout_adopts_mode},
    {"set_mode_on_stuck_bus", test_set_mode_on_stuck_bus},
    {"handshake_timeouts", test_handshake_timeouts},
    {"set_mode_flushes_rx_and_keeps_counters",
     test_set_mode_flushes_rx_and_keeps_counters},
    {"filter_encoding", test_filter_encoding},
    {"transmit_mailboxes", test_transmit_mailboxes},
    {"receive_unpacking", test_receive_unpacking},
    {"receive_several_queued_frames", test_receive_several_queued_frames},
    {"fifo_overrun_is_counted_once", test_fifo_overrun_is_counted_once},
    {"health_decoding", test_health_decoding},
    {"bus_off_during_error_interrupt", test_bus_off_during_error_interrupt},
    {"bus_off_events", test_bus_off_events},
};

/* With an argument, runs only the test of that name */
int main(int argc, char **argv)
{
    size_t ran = 0U;
    size_t i;

    for (i = 0U; i < sizeof(g_tests) / sizeof(g_tests[0]); ++i) {
        if (argc < 2 || strcmp(argv[1], g_tests[i].name) == 0) {
            g_tests[i].run();
            ++ran;
        }
    }
    if (ran == 0U) {
        fputs("no such test\n", stderr);
        return EXIT_FAILURE;
    }

    puts("bxcan driver tests passed");
    return 0;
}
