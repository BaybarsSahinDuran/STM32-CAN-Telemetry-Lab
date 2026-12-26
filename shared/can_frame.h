#ifndef CAN_FRAME_H
#define CAN_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_MAX_DLC 8U

typedef struct {
    uint32_t timestamp_ms;
    uint16_t std_id;
    uint8_t dlc;
    uint8_t data[CAN_MAX_DLC];
} can_frame_t;

/* Matches STM32 bxCAN CAN_ESR LEC[2:0] last error code encoding */
typedef enum {
    CAN_LEC_NONE          = 0U,
    CAN_LEC_STUFF         = 1U,
    CAN_LEC_FORM          = 2U,
    CAN_LEC_ACK           = 3U,
    CAN_LEC_BIT_RECESSIVE = 4U,
    CAN_LEC_BIT_DOMINANT  = 5U,
    CAN_LEC_CRC           = 6U,
    CAN_LEC_UNCHANGED     = 7U
} can_lec_t;

typedef enum {
    CAN_OPERATING_NORMAL          = 0U,
    CAN_OPERATING_LOOPBACK        = 1U,
    CAN_OPERATING_SILENT_LOOPBACK = 2U
} can_operating_mode_t;

typedef struct {
    can_operating_mode_t mode;
    uint8_t tec;
    uint8_t rec;
    can_lec_t last_error_code;
    bool error_warning;
    bool error_passive;
    bool bus_off;
    bool synchronized; /* false while waiting for an idle bus after (re)start */
    uint32_t bus_off_events;
    uint32_t rx_fifo_overruns;
    uint32_t rx_queue_drops;
    uint32_t tx_mailbox_drops;
} can_bus_health_t;

#endif
