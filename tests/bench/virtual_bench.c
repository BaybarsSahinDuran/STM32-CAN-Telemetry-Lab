#include "virtual_bench.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define US_PER_MS          1000U
#define NO_EVENT           UINT64_MAX
#define CAN_CRC15_POLY     0x4599U
#define CAN_STUFFED_MAX    98U /* SOF..CRC of an 8-byte standard frame */

/* CRC delimiter, ACK slot, ACK delimiter, EOF, interframe space */
#define CAN_TAIL_BITS      13U
/* CRC delimiter, ACK slot, error flag, error delimiter, interframe space */
#define CAN_ACK_ERROR_BITS 19U
#define CAN_SUSPEND_BITS   8U  /* Extra pause of an error-passive transmitter */

#define TEC_ERROR_STEP     8U
#define TEC_WARNING        96U
#define TEC_PASSIVE        128U

/* bxcan_transmit_std() has no node argument, so remember whose code is running */
static virtual_bench_t *g_bench;
static bench_node_id_t g_running_node;

static void bench_fail(const char *message)
{
    fprintf(stderr, "virtual bench: %s\n", message);
    exit(EXIT_FAILURE);
}

/* -------------------------------------------------------------------------- */
/* Frame length                                                               */
/* -------------------------------------------------------------------------- */

typedef struct {
    uint32_t count;
    uint32_t stuff_bits;
    uint32_t run_length;
    uint32_t last_bit;
    uint16_t crc;
} bit_counter_t;

static void count_bit(bit_counter_t *c, uint32_t bit)
{
    uint32_t feedback = bit ^ ((uint32_t)(c->crc >> 14U) & 1U);

    c->crc = (uint16_t)((c->crc << 1U) & 0x7FFFU);
    if (feedback != 0U) {
        c->crc ^= CAN_CRC15_POLY;
    }

    ++c->count;
    if (c->run_length > 0U && bit == c->last_bit) {
        ++c->run_length;
    } else {
        c->run_length = 1U;
        c->last_bit = bit;
    }
    if (c->run_length == 5U) {
        /* The inserted complement bit starts the next run */
        ++c->stuff_bits;
        c->last_bit = bit ^ 1U;
        c->run_length = 1U;
    }
}

static void count_field(bit_counter_t *c, uint32_t value, uint32_t width)
{
    while (width-- > 0U) {
        count_bit(c, (value >> width) & 1U);
    }
}

static uint32_t stuffed_bits(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    bit_counter_t c = {0};
    uint32_t i;

    count_field(&c, 0U, 1U);      /* SOF */
    count_field(&c, std_id, 11U);
    count_field(&c, 0U, 3U);      /* RTR, IDE, r0 */
    count_field(&c, dlc, 4U);
    for (i = 0U; i < dlc; ++i) {
        count_field(&c, data[i], 8U);
    }
    count_field(&c, c.crc, 15U);
    return c.count + c.stuff_bits;
}

uint32_t bench_frame_bits(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    return stuffed_bits(std_id, data, dlc) + CAN_TAIL_BITS;
}

/* -------------------------------------------------------------------------- */
/* Nodes                                                                      */
/* -------------------------------------------------------------------------- */

uint32_t bench_now_ms(const virtual_bench_t *bench)
{
    return (uint32_t)(bench->now_us / US_PER_MS);
}

uint32_t bench_node_tick_ms(const virtual_bench_t *bench, bench_node_id_t id)
{
    const bench_node_t *node = &bench->node[id];
    uint64_t rate = (uint64_t)(1000000 + (int64_t)node->config.clock_ppm);
    uint64_t elapsed_us = ((bench->now_us - node->boot_us) * rate) / 1000000U;

    return node->config.first_tick_ms + (uint32_t)(elapsed_us / US_PER_MS);
}

static void uart_sink(const char *data, size_t length, void *user_ctx)
{
    virtual_bench_t *bench = user_ctx;

    if (length >= BENCH_UART_CAPACITY - bench->uart_length) {
        bench_fail("UART capture is full");
    }
    memcpy(&bench->uart[bench->uart_length], data, length);
    bench->uart_length += length;
    bench->uart[bench->uart_length] = '\0';
}

/* Same hardware filters as the two main.c files configure in NORMAL mode */
static bool filter_accepts(bench_node_id_t id, uint16_t std_id)
{
    if (id == BENCH_GATEWAY) {
        return (std_id & 0x7FEU) == 0x100U;
    }
    return std_id == TELEMETRY_CAN_ID_GATEWAY_DIAG;
}

static void boot_node(virtual_bench_t *bench, bench_node_id_t id)
{
    bench_node_t *node = &bench->node[id];

    node->powered = true;
    node->boot_pending = false;
    node->boot_us = bench->now_us;
    node->next_loop_us = bench->now_us;
    node->mailbox_count = 0U;
    node->tx_mailbox_drops = 0U;
    node->ack_errors = 0U;
    node->tec = 0U;
    node->last_error_code = CAN_LEC_NONE;
    can_ringbuf_init(&node->rx_ring);

    if (id == BENCH_ECU) {
        ecu_simulator_init(&bench->ecu);
    } else {
        gateway_logger_init(&bench->gateway, uart_sink, bench,
                            bench_node_tick_ms(bench, id));
        bench->gateway_last_diag_tx_ms = 0U;
    }
}

/* Same call order as the main loop in ecu-simulator/Core/Src/main.c */
static void ecu_main_loop(virtual_bench_t *bench)
{
    uint32_t now_ms = bench_node_tick_ms(bench, BENCH_ECU);
    can_frame_t rx_frame;

    ecu_simulator_step(&bench->ecu, now_ms);

    while (can_ringbuf_pop(&bench->node[BENCH_ECU].rx_ring, &rx_frame)) {
        ecu_simulator_on_can_rx(&bench->ecu,
                                rx_frame.std_id,
                                rx_frame.data,
                                rx_frame.dlc,
                                rx_frame.timestamp_ms);
    }
}

/* Same call order as the main loop in gateway-logger/Core/Src/main.c */
static void gateway_main_loop(virtual_bench_t *bench)
{
    can_frame_t rx_frame;
    uint32_t frame_faults;
    uint32_t now_ms;

    /* 1. Drain the RX ring */
    while (can_ringbuf_pop(&bench->node[BENCH_GATEWAY].rx_ring, &rx_frame)) {
        frame_faults = GATEWAY_FAULT_NONE;
        if (rx_frame.dlc == TELEMETRY_CAN_DLC &&
            gateway_logger_receive_can(&bench->gateway,
                                       rx_frame.std_id,
                                       rx_frame.data,
                                       rx_frame.timestamp_ms,
                                       &frame_faults) &&
            frame_faults != GATEWAY_FAULT_NONE) {
            ++bench->gateway_faulty_frames;
        }
    }

    now_ms = bench_node_tick_ms(bench, BENCH_GATEWAY);

    /* 2. Timeout monitor */
    gateway_logger_tick(&bench->gateway, now_ms);

    /* 3. Publish 0x200; acknowledge the latched faults only if it was queued */
    if ((uint32_t)(now_ms - bench->gateway_last_diag_tx_ms) >=
        TELEMETRY_PERIOD_GATEWAY_DIAG_MS) {
        uint8_t diag_frame[TELEMETRY_CAN_DLC];

        bench->gateway_last_diag_tx_ms = now_ms;
        gateway_logger_build_diagnostics(&bench->gateway, diag_frame);
        if (bxcan_transmit_std(TELEMETRY_CAN_ID_GATEWAY_DIAG,
                               diag_frame,
                               TELEMETRY_CAN_DLC) == BXCAN_OK) {
            gateway_logger_ack_diagnostics(&bench->gateway);
        }
    }
}

static void run_main_loop(virtual_bench_t *bench, bench_node_id_t id)
{
    g_running_node = id;
    if (id == BENCH_ECU) {
        ecu_main_loop(bench);
    } else {
        gateway_main_loop(bench);
    }
    bench->node[id].next_loop_us += BENCH_LOOP_PERIOD_US;
}

/* -------------------------------------------------------------------------- */
/* TX mailboxes and fault rules                                               */
/* -------------------------------------------------------------------------- */

static void apply_fault_rules(virtual_bench_t *bench, bench_tx_frame_t *frame)
{
    uint32_t i;

    for (i = 0U; i < BENCH_MAX_FAULT_RULES; ++i) {
        bench_fault_rule_t *rule = &bench->rule[i];

        if (rule->remaining == 0U || rule->std_id != frame->std_id) {
            continue;
        }
        --rule->remaining;
        switch (rule->kind) {
        case BENCH_FAULT_DROP:
            frame->dropped = true;
            break;
        case BENCH_FAULT_CORRUPT:
            frame->corrupted = true;
            frame->xor_mask[rule->byte_index] ^= rule->xor_mask;
            break;
        case BENCH_FAULT_DELAY:
        default:
            frame->not_before_us += rule->delay_us;
            break;
        }
    }
}

bxcan_status_t bench_transmit(virtual_bench_t *bench,
                              bench_node_id_t id,
                              uint16_t std_id,
                              const uint8_t *data,
                              uint8_t dlc)
{
    bench_node_t *node = &bench->node[id];
    bench_tx_frame_t *frame;

    if (data == NULL || dlc > CAN_MAX_DLC) {
        return BXCAN_ERR_INVALID_ARG;
    }
    if (node->mailbox_count >= BENCH_TX_MAILBOXES) {
        ++node->tx_mailbox_drops;
        return BXCAN_ERR_TX_FULL;
    }

    frame = &node->mailbox[node->mailbox_count++];
    *frame = (bench_tx_frame_t){0};
    frame->std_id = std_id & 0x7FFU;
    frame->dlc = dlc;
    memcpy(frame->data, data, dlc);
    frame->queued_us = bench->now_us;
    frame->not_before_us = bench->now_us;
    apply_fault_rules(bench, frame);
    return BXCAN_OK;
}

/* Replaces firmware/common/bxcan_driver.c for the application code under test */
bxcan_status_t bxcan_transmit_std(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    return bench_transmit(g_bench, g_running_node, std_id, data, dlc);
}

static void add_rule(virtual_bench_t *bench, const bench_fault_rule_t *rule)
{
    uint32_t i;

    for (i = 0U; i < BENCH_MAX_FAULT_RULES; ++i) {
        if (bench->rule[i].remaining == 0U) {
            bench->rule[i] = *rule;
            return;
        }
    }
    bench_fail("too many active fault rules");
}

void bench_drop_next(virtual_bench_t *bench, uint16_t std_id, uint32_t count)
{
    bench_fault_rule_t rule = {
        .kind = BENCH_FAULT_DROP, .std_id = std_id, .remaining = count
    };
    add_rule(bench, &rule);
}

void bench_corrupt_next(virtual_bench_t *bench,
                        uint16_t std_id,
                        uint8_t byte_index,
                        uint8_t xor_mask,
                        uint32_t count)
{
    bench_fault_rule_t rule = {
        .kind = BENCH_FAULT_CORRUPT, .std_id = std_id, .remaining = count,
        .byte_index = byte_index, .xor_mask = xor_mask
    };

    if (byte_index >= CAN_MAX_DLC) {
        bench_fail("corrupted byte index out of range");
    }
    add_rule(bench, &rule);
}

void bench_delay_next(virtual_bench_t *bench,
                      uint16_t std_id,
                      uint32_t delay_us,
                      uint32_t count)
{
    bench_fault_rule_t rule = {
        .kind = BENCH_FAULT_DELAY, .std_id = std_id, .remaining = count,
        .delay_us = delay_us
    };
    add_rule(bench, &rule);
}

/* -------------------------------------------------------------------------- */
/* Bus                                                                        */
/* -------------------------------------------------------------------------- */

static uint32_t wire_of(const virtual_bench_t *bench, uint32_t id)
{
    return bench->node[id].connected ? 0U : (1U + id);
}

static bool ready_to_send(const virtual_bench_t *bench, uint32_t id)
{
    const bench_node_t *node = &bench->node[id];

    return node->powered && node->mailbox_count > 0U &&
           node->mailbox[0].not_before_us <= bench->now_us;
}

/* TXFP: each node offers its oldest mailbox; the lowest ID wins the bus */
static void start_wire(virtual_bench_t *bench, uint32_t wire_index)
{
    bench_wire_t *wire = &bench->wire[wire_index];
    const bench_node_t *sender;
    const bench_tx_frame_t *frame;
    uint32_t winner = BENCH_NODE_COUNT;
    uint32_t bits;
    uint32_t i;

    if (wire->busy) {
        return;
    }
    for (i = 0U; i < BENCH_NODE_COUNT; ++i) {
        if (wire_of(bench, i) == wire_index && ready_to_send(bench, i) &&
            (winner == BENCH_NODE_COUNT ||
             bench->node[i].mailbox[0].std_id <
                 bench->node[winner].mailbox[0].std_id)) {
            winner = i;
        }
    }
    if (winner == BENCH_NODE_COUNT) {
        return;
    }

    wire->busy = true;
    wire->sender = (bench_node_id_t)winner;
    wire->start_us = bench->now_us;
    wire->receivers = 0U;
    for (i = 0U; i < BENCH_NODE_COUNT; ++i) {
        if (i != winner && wire_of(bench, i) == wire_index &&
            bench->node[i].powered) {
            wire->receivers |= 1U << i;
        }
    }

    sender = &bench->node[winner];
    frame = &sender->mailbox[0];
    if (wire->receivers != 0U) {
        bits = bench_frame_bits(frame->std_id, frame->data, frame->dlc);
    } else {
        bits = stuffed_bits(frame->std_id, frame->data, frame->dlc) +
               CAN_ACK_ERROR_BITS;
        if (sender->tec >= TEC_PASSIVE) {
            bits += CAN_SUSPEND_BITS;
        }
    }
    wire->end_us = wire->start_us + ((uint64_t)bits * BENCH_BIT_TIME_US);
}

static void record_frame(virtual_bench_t *bench,
                         const bench_wire_t *wire,
                         const bench_tx_frame_t *frame)
{
    bench_trace_t *rec;

    if (bench->trace_count >= BENCH_TRACE_CAPACITY) {
        bench_fail("bus trace is full");
    }
    rec = &bench->trace[bench->trace_count++];
    *rec = (bench_trace_t){
        .queued_us = frame->queued_us,
        .start_us = wire->start_us,
        .end_us = wire->end_us,
        .sender = wire->sender,
        .std_id = frame->std_id,
        .dlc = frame->dlc,
        .corrupted = frame->corrupted,
        .dropped = frame->dropped
    };
    memcpy(rec->data, frame->data, sizeof(rec->data));
}

static void complete_wire(virtual_bench_t *bench, bench_wire_t *wire)
{
    bench_node_t *sender = &bench->node[wire->sender];
    bench_tx_frame_t frame = sender->mailbox[0];
    uint32_t i;

    wire->busy = false;
    if (wire->receivers == 0U) {
        /*
         * Nobody drove the ACK slot. The frame stays in its mailbox and is sent
         * again. An error-passive node does not count further ACK errors, so
         * being alone never leads to Bus-Off.
         */
        ++sender->ack_errors;
        sender->last_error_code = CAN_LEC_ACK;
        if (sender->tec < TEC_PASSIVE) {
            sender->tec = (uint8_t)(sender->tec + TEC_ERROR_STEP);
        }
        return;
    }

    sender->last_error_code = CAN_LEC_NONE;
    if (sender->tec > 0U) {
        --sender->tec;
    }
    --sender->mailbox_count;
    memmove(&sender->mailbox[0], &sender->mailbox[1],
            sender->mailbox_count * sizeof(sender->mailbox[0]));

    for (i = 0U; i < CAN_MAX_DLC; ++i) {
        frame.data[i] ^= frame.xor_mask[i];
    }
    record_frame(bench, wire, &frame);
    if (frame.dropped) {
        return;
    }

    for (i = 0U; i < BENCH_NODE_COUNT; ++i) {
        if ((wire->receivers & (1U << i)) != 0U &&
            filter_accepts((bench_node_id_t)i, frame.std_id)) {
            /* What bxcan_isr_rx0() does with a received frame */
            can_frame_t rx = {
                .timestamp_ms = bench_node_tick_ms(bench, (bench_node_id_t)i),
                .std_id = frame.std_id,
                .dlc = frame.dlc
            };
            memcpy(rx.data, frame.data, sizeof(rx.data));
            (void)can_ringbuf_push(&bench->node[i].rx_ring, &rx);
        }
    }
}

/* The node vanishes from its wire: its own frame dies, others lose a receiver */
static void leave_wire(virtual_bench_t *bench, bench_node_id_t id)
{
    bench_wire_t *wire = &bench->wire[wire_of(bench, id)];

    if (wire->busy && wire->sender == id) {
        wire->busy = false;
    }
    wire->receivers &= ~(1U << id);
}

/* -------------------------------------------------------------------------- */
/* Virtual time                                                               */
/* -------------------------------------------------------------------------- */

static uint64_t earliest(uint64_t a, uint64_t b)
{
    return (a < b) ? a : b;
}

static uint64_t next_event_us(const virtual_bench_t *bench)
{
    uint64_t next = NO_EVENT;
    uint32_t i;

    for (i = 0U; i < BENCH_WIRE_COUNT; ++i) {
        if (bench->wire[i].busy) {
            next = earliest(next, bench->wire[i].end_us);
        }
    }
    for (i = 0U; i < BENCH_NODE_COUNT; ++i) {
        const bench_node_t *node = &bench->node[i];

        if (node->boot_pending) {
            next = earliest(next, node->boot_us);
        }
        if (node->powered) {
            next = earliest(next, node->next_loop_us);
            if (node->mailbox_count > 0U &&
                node->mailbox[0].not_before_us > bench->now_us) {
                next = earliest(next, node->mailbox[0].not_before_us);
            }
        }
    }
    return next;
}

/* Order within one instant: finished frames, boots, main loops, new frames */
static void process_instant(virtual_bench_t *bench)
{
    uint32_t i;

    for (i = 0U; i < BENCH_WIRE_COUNT; ++i) {
        if (bench->wire[i].busy && bench->wire[i].end_us <= bench->now_us) {
            complete_wire(bench, &bench->wire[i]);
        }
    }
    for (i = 0U; i < BENCH_NODE_COUNT; ++i) {
        if (bench->node[i].boot_pending && bench->node[i].boot_us <= bench->now_us) {
            boot_node(bench, (bench_node_id_t)i);
        }
        if (bench->node[i].powered && bench->node[i].next_loop_us <= bench->now_us) {
            run_main_loop(bench, (bench_node_id_t)i);
        }
    }
    for (i = 0U; i < BENCH_WIRE_COUNT; ++i) {
        start_wire(bench, i);
    }
}

void bench_run_ms(virtual_bench_t *bench, uint32_t duration_ms)
{
    uint64_t target_us = bench->now_us + ((uint64_t)duration_ms * US_PER_MS);

    if (bench != g_bench) {
        bench_fail("only the bench initialized last can run");
    }
    /* Frames queued or nodes reconnected since the last call may start now */
    process_instant(bench);
    for (;;) {
        uint64_t next_us = next_event_us(bench);

        if (next_us > target_us) {
            break;
        }
        bench->now_us = next_us;
        process_instant(bench);
    }
    bench->now_us = target_us;
}

/* -------------------------------------------------------------------------- */
/* Bench control                                                              */
/* -------------------------------------------------------------------------- */

void bench_init(virtual_bench_t *bench, const bench_config_t *config)
{
    uint32_t i;

    memset(bench, 0, sizeof(*bench));
    g_bench = bench;
    for (i = 0U; i < BENCH_NODE_COUNT; ++i) {
        bench_node_t *node = &bench->node[i];

        node->config = config->node[i];
        node->connected = true;
        node->boot_pending = !node->config.absent;
        node->boot_us = (uint64_t)node->config.power_on_ms * US_PER_MS;
    }
}

void bench_set_connected(virtual_bench_t *bench, bench_node_id_t id, bool connected)
{
    if (bench->node[id].connected != connected) {
        leave_wire(bench, id);
        bench->node[id].connected = connected;
    }
}

void bench_power_off(virtual_bench_t *bench, bench_node_id_t id)
{
    leave_wire(bench, id);
    bench->node[id].powered = false;
    bench->node[id].boot_pending = false;
}

void bench_reboot(virtual_bench_t *bench, bench_node_id_t id, uint32_t off_ms)
{
    bench_power_off(bench, id);
    bench->node[id].boot_pending = true;
    bench->node[id].boot_us = bench->now_us + ((uint64_t)off_ms * US_PER_MS);
}

void bench_stall(virtual_bench_t *bench, bench_node_id_t id, uint32_t duration_ms)
{
    bench->node[id].next_loop_us =
        bench->now_us + ((uint64_t)duration_ms * US_PER_MS);
}

void bench_press_ecu_fault_button(virtual_bench_t *bench)
{
    ecu_simulator_trigger_next_fault(&bench->ecu,
                                     bench_node_tick_ms(bench, BENCH_ECU));
}

void bench_get_health(const virtual_bench_t *bench,
                      bench_node_id_t id,
                      can_bus_health_t *health)
{
    const bench_node_t *node = &bench->node[id];

    memset(health, 0, sizeof(*health));
    health->mode = CAN_OPERATING_NORMAL;
    health->synchronized = true;
    health->tec = node->tec;
    health->error_warning = node->tec >= TEC_WARNING;
    health->error_passive = node->tec >= TEC_PASSIVE;
    health->last_error_code = node->last_error_code;
    health->rx_queue_drops = can_ringbuf_drops(&node->rx_ring);
    health->tx_mailbox_drops = node->tx_mailbox_drops;
}

void bench_report_gateway_health(virtual_bench_t *bench)
{
    can_bus_health_t health;

    bench_get_health(bench, BENCH_GATEWAY, &health);
    gateway_logger_report_bus_health(&bench->gateway, &health);
}

void bench_clear_records(virtual_bench_t *bench)
{
    bench->trace_count = 0U;
    bench->uart_length = 0U;
    bench->uart[0] = '\0';
}
