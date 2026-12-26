#ifndef VIRTUAL_BENCH_H
#define VIRTUAL_BENCH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bxcan_driver.h"
#include "can_ringbuf.h"
#include "ecu_simulator.h"
#include "gateway_logger.h"

/*
 * Virtual two-node CAN bench: runs the real ECU and gateway application code
 * against a simulated 500 kbit/s bus in virtual time. Fully deterministic.
 * What is modelled and what is not: docs/virtual-bench.md.
 *
 * bxcan_transmit_std() is a global function, so only the bench that was
 * initialized last may be run.
 */

#define BENCH_BIT_TIME_US     2U     /* 500 kbit/s */
#define BENCH_LOOP_PERIOD_US  100U   /* One main-loop iteration per node */
#define BENCH_TX_MAILBOXES    3U
#define BENCH_MAX_FAULT_RULES 8U
#define BENCH_TRACE_CAPACITY  16384U
#define BENCH_UART_CAPACITY   (1024U * 1024U)

typedef enum {
    BENCH_ECU = 0,
    BENCH_GATEWAY,
    BENCH_NODE_COUNT
} bench_node_id_t;

typedef struct {
    bool absent;            /* Never powered */
    uint32_t power_on_ms;   /* Bench time at which the node boots */
    uint32_t first_tick_ms; /* Value of the node's own ms tick at boot */
    int32_t clock_ppm;      /* Positive: the node's clock runs fast */
} bench_node_config_t;

typedef struct {
    bench_node_config_t node[BENCH_NODE_COUNT];
} bench_config_t;

typedef enum {
    BENCH_FAULT_DROP = 0, /* Acknowledged on the bus, but no node receives it */
    BENCH_FAULT_CORRUPT,  /* Payload bits flipped, not seen by the CAN CRC-15 */
    BENCH_FAULT_DELAY     /* Held back in the mailbox before it may start */
} bench_fault_kind_t;

typedef struct {
    bench_fault_kind_t kind;
    uint16_t std_id;
    uint32_t remaining; /* Number of further frames affected; 0 = free slot */
    uint8_t byte_index; /* CORRUPT only */
    uint8_t xor_mask;   /* CORRUPT only */
    uint32_t delay_us;  /* DELAY only */
} bench_fault_rule_t;

typedef struct {
    uint16_t std_id;
    uint8_t dlc;
    uint8_t data[CAN_MAX_DLC];
    uint64_t queued_us;
    uint64_t not_before_us;
    uint8_t xor_mask[CAN_MAX_DLC];
    bool corrupted;
    bool dropped;
} bench_tx_frame_t;

/* One acknowledged frame, as a bus analyser would record it */
typedef struct {
    uint64_t queued_us;
    uint64_t start_us;
    uint64_t end_us;
    bench_node_id_t sender;
    uint16_t std_id;
    uint8_t dlc;
    uint8_t data[CAN_MAX_DLC]; /* After injected corruption */
    bool corrupted;
    bool dropped;
} bench_trace_t;

typedef struct {
    bench_node_config_t config;
    bool powered;
    bool boot_pending;
    bool connected;
    uint64_t boot_us;
    uint64_t next_loop_us;

    bench_tx_frame_t mailbox[BENCH_TX_MAILBOXES]; /* [0] is the oldest */
    uint32_t mailbox_count;
    can_ringbuf_t rx_ring;

    uint32_t tx_mailbox_drops;
    uint32_t ack_errors;
    uint8_t tec;
    can_lec_t last_error_code;
} bench_node_t;

/* A disconnected node is alone on its own stub and hears only itself */
typedef struct {
    bool busy;
    bench_node_id_t sender;
    uint32_t receivers; /* Bit mask of nodes that listen from start to end */
    uint64_t start_us;
    uint64_t end_us;
} bench_wire_t;

#define BENCH_WIRE_COUNT (1U + (uint32_t)BENCH_NODE_COUNT)

typedef struct {
    uint64_t now_us;
    bench_node_t node[BENCH_NODE_COUNT];
    bench_wire_t wire[BENCH_WIRE_COUNT]; /* [0] is the shared bus */
    bench_fault_rule_t rule[BENCH_MAX_FAULT_RULES];

    /* Real application state of both nodes */
    ecu_simulator_t ecu;
    gateway_logger_t gateway;
    uint32_t gateway_last_diag_tx_ms;
    uint32_t gateway_faulty_frames; /* Frames that would pulse the red LED */

    bench_trace_t trace[BENCH_TRACE_CAPACITY];
    uint32_t trace_count;
    char uart[BENCH_UART_CAPACITY]; /* Gateway log, NUL-terminated */
    size_t uart_length;
} virtual_bench_t;

/* All-zero config: both nodes boot at 0 ms with tick 0 and ideal clocks. */
void bench_init(virtual_bench_t *bench, const bench_config_t *config);
void bench_run_ms(virtual_bench_t *bench, uint32_t duration_ms);

uint32_t bench_now_ms(const virtual_bench_t *bench);
uint32_t bench_node_tick_ms(const virtual_bench_t *bench, bench_node_id_t id);

/* Unplugs CANH/CANL of one node. A frame on the wire is aborted and retried. */
void bench_set_connected(virtual_bench_t *bench, bench_node_id_t id, bool connected);

/* Power-cycles a node: RAM, mailboxes and tick restart from their boot values. */
void bench_reboot(virtual_bench_t *bench, bench_node_id_t id, uint32_t off_ms);
void bench_power_off(virtual_bench_t *bench, bench_node_id_t id);

/* Blocks a node's main loop; interrupts keep filling its RX ring. */
void bench_stall(virtual_bench_t *bench, bench_node_id_t id, uint32_t duration_ms);

/* Same call the ECU firmware makes when PB12 is touched to GND. */
void bench_press_ecu_fault_button(virtual_bench_t *bench);

/* The next count frames with this ID that are queued are affected. */
void bench_drop_next(virtual_bench_t *bench, uint16_t std_id, uint32_t count);
void bench_corrupt_next(virtual_bench_t *bench,
                        uint16_t std_id,
                        uint8_t byte_index,
                        uint8_t xor_mask,
                        uint32_t count);
void bench_delay_next(virtual_bench_t *bench,
                      uint16_t std_id,
                      uint32_t delay_us,
                      uint32_t count);

/* Queues a frame as if the node's application had sent it. */
bxcan_status_t bench_transmit(virtual_bench_t *bench,
                              bench_node_id_t id,
                              uint16_t std_id,
                              const uint8_t *data,
                              uint8_t dlc);

void bench_get_health(const virtual_bench_t *bench,
                      bench_node_id_t id,
                      can_bus_health_t *health);
/* Appends the BUS line of the gateway's 'status' command to the UART log. */
void bench_report_gateway_health(virtual_bench_t *bench);

void bench_clear_records(virtual_bench_t *bench);

/* Exact length on the wire including stuff bits and 3 interframe bits. */
uint32_t bench_frame_bits(uint16_t std_id, const uint8_t *data, uint8_t dlc);

#endif
