/*
 * Prints frames made by the real C codec, with their physical values, as JSON
 * lines for tools/check_dbc.py. Signal names are the ones in dbc/telemetry.dbc;
 * ids, ranges, enum values and flag bits all come from the C headers.
 *
 * "in"  = values given to the encoder, "out" = values returned by the decoder.
 */
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "gateway_monitor.h"
#include "telemetry_protocol.h"

#define COUNT_OF(array)     (sizeof(array) / sizeof((array)[0]))
#define RANDOM_FRAMES       2000U
#define CORRUPT_FRAME_EVERY 16U
#define MAX_FLAG_BITS       8U

typedef const char *(*flag_name_fn)(uint32_t bit);

/* No default label: -Wswitch reports an enumerator that was added in C only. */
static const char *state_name(ecu_state_t state)
{
    switch (state) {
    case ECU_STATE_INIT:    return "INIT";
    case ECU_STATE_RUNNING: return "RUNNING";
    case ECU_STATE_DERATED: return "DERATED";
    case ECU_STATE_FAULT:   return "FAULT";
    }
    return NULL;
}

static const char *status_flag_name(uint32_t bit)
{
    switch ((ecu_status_flag_t)bit) {
    case ECU_STATUS_FLAG_NONE:          break;
    case ECU_STATUS_FLAG_OVERHEAT_WARN: return "OverheatWarning";
    case ECU_STATUS_FLAG_LOW_BATTERY:   return "LowBattery";
    case ECU_STATUS_FLAG_SENSOR_FAULT:  return "SensorFault";
    case ECU_STATUS_FLAG_CAN_TX_DROP:   return "CanTxDrop";
    }
    return NULL;
}

static const char *gateway_fault_name(uint32_t bit)
{
    switch ((gateway_fault_t)bit) {
    case GATEWAY_FAULT_NONE:           break;
    case GATEWAY_FAULT_TIMEOUT:        return "FaultTimeout";
    case GATEWAY_FAULT_CRC:            return "FaultCrc";
    case GATEWAY_FAULT_RANGE:          return "FaultRange";
    case GATEWAY_FAULT_COUNTER:        return "FaultCounter";
    case GATEWAY_FAULT_STATUS_TIMEOUT: return "FaultStatusTimeout";
    }
    return NULL;
}

static const char *result_name(telemetry_decode_result_t result)
{
    switch (result) {
    case TELEMETRY_OK:          return "OK";
    case TELEMETRY_ERROR_CRC:   return "CRC";
    case TELEMETRY_ERROR_RANGE: return "RANGE";
    }
    return "UNKNOWN";
}

/* ---------------------------------------------------------------- output -- */

static void print_flags(uint8_t flags, uint8_t valid_mask, flag_name_fn name_of,
                        const char *reserved_name)
{
    uint32_t reserved = 0U;
    uint32_t reserved_bits = 0U;
    uint32_t i;

    for (i = 0U; i < MAX_FLAG_BITS; ++i) {
        uint32_t bit = 1UL << i;
        uint32_t value = (flags & bit) ? 1U : 0U;

        if (valid_mask & bit) {
            const char *name = name_of(bit);
            printf("\"%s\":\"%u\",", name ? name : "UNNAMED_FLAG", (unsigned)value);
        } else {
            reserved |= value << reserved_bits;
            ++reserved_bits;
        }
    }
    printf("\"%s\":\"%u\",", reserved_name, (unsigned)reserved);
}

static void print_powertrain(const char *key, const telemetry_powertrain_t *v)
{
    printf(",\"%s\":{\"EngineSpeed\":\"%u\",\"VehicleSpeed\":\"%u.%u\","
           "\"CoolantTemp\":\"%d\",\"ThrottlePosition\":\"%u\","
           "\"PowertrainCounter\":\"%u\"}",
           key, (unsigned)v->rpm, (unsigned)(v->speed_deci_kph / 10U),
           (unsigned)(v->speed_deci_kph % 10U), (int)v->coolant_c,
           (unsigned)v->throttle_percent, (unsigned)v->rolling_counter);
}

static void print_status(const char *key, const telemetry_ecu_status_t *v)
{
    printf(",\"%s\":{\"EcuState\":\"%u\",", key, (unsigned)v->state);
    print_flags(v->status_flags, ECU_STATUS_FLAGS_VALID_MASK, status_flag_name,
                "StatusFlagsReserved");
    printf("\"BatteryVoltage\":\"%u\",\"Uptime\":\"%u\",\"StatusCounter\":\"%u\"}",
           (unsigned)v->battery_mv, (unsigned)v->uptime_sec,
           (unsigned)v->rolling_counter);
}

static void print_diag(const char *key, const telemetry_gateway_diagnostics_t *v)
{
    printf(",\"%s\":{", key);
    print_flags(v->active_fault_flags, GATEWAY_DIAG_FAULT_FLAGS_MASK,
                gateway_fault_name, "FaultFlagsReserved");
    printf("\"CrcErrorCount\":\"%u\",\"RangeErrorCount\":\"%u\","
           "\"CounterErrorCount\":\"%u\",\"RxFrameCount\":\"%u\","
           "\"DiagCounter\":\"%u\"}",
           (unsigned)v->crc_error_count, (unsigned)v->range_error_count,
           (unsigned)v->counter_error_count, (unsigned)v->rx_frame_count,
           (unsigned)v->rolling_counter);
}

static void print_frame_head(uint32_t id, const uint8_t frame[TELEMETRY_CAN_DLC],
                             telemetry_decode_result_t result)
{
    uint32_t i;

    printf("{\"type\":\"frame\",\"id\":%u,\"data\":\"", (unsigned)id);
    for (i = 0U; i < TELEMETRY_CAN_DLC; ++i) {
        printf("%02X", (unsigned)frame[i]);
    }
    printf("\",\"result\":\"%s\"", result_name(result));
}

/* Every CORRUPT_FRAME_EVERY-th frame is repeated with one flipped bit. */
static bool corrupt(uint8_t frame[TELEMETRY_CAN_DLC])
{
    static uint32_t frames;
    static uint32_t position;

    ++frames;
    if ((frames % CORRUPT_FRAME_EVERY) != 0U) {
        return false;
    }
    frame[(position / 8U) % TELEMETRY_CAN_DLC] ^= (uint8_t)(1U << (position % 8U));
    ++position;
    return true;
}

static void emit_powertrain(const telemetry_powertrain_t *in)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_powertrain_t out = {0};
    telemetry_decode_result_t result;

    telemetry_encode_powertrain(in, frame);
    result = telemetry_decode_powertrain(frame, &out);
    print_frame_head(TELEMETRY_CAN_ID_POWERTRAIN, frame, result);
    print_powertrain("in", in);
    print_powertrain("out", &out);
    printf("}\n");
    if (corrupt(frame)) {
        result = telemetry_decode_powertrain(frame, &out);
        print_frame_head(TELEMETRY_CAN_ID_POWERTRAIN, frame, result);
        printf("}\n");
    }
}

static void emit_status(const telemetry_ecu_status_t *in)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_ecu_status_t out = {0};
    telemetry_decode_result_t result;

    telemetry_encode_ecu_status(in, frame);
    result = telemetry_decode_ecu_status(frame, &out);
    print_frame_head(TELEMETRY_CAN_ID_ECU_STATUS, frame, result);
    print_status("in", in);
    print_status("out", &out);
    printf("}\n");
    if (corrupt(frame)) {
        result = telemetry_decode_ecu_status(frame, &out);
        print_frame_head(TELEMETRY_CAN_ID_ECU_STATUS, frame, result);
        printf("}\n");
    }
}

static void emit_diag(const telemetry_gateway_diagnostics_t *in)
{
    uint8_t frame[TELEMETRY_CAN_DLC];
    telemetry_gateway_diagnostics_t out = {0};
    telemetry_decode_result_t result;

    telemetry_encode_gateway_diagnostics(in, frame);
    result = telemetry_decode_gateway_diagnostics(frame, &out);
    print_frame_head(TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, result);
    print_diag("in", in);
    print_diag("out", &out);
    printf("}\n");
    if (corrupt(frame)) {
        result = telemetry_decode_gateway_diagnostics(frame, &out);
        print_frame_head(TELEMETRY_CAN_ID_GATEWAY_DIAG, frame, result);
        printf("}\n");
    }
}

/* -------------------------------------------------------------- metadata -- */

static void print_message(uint32_t id, const char *name, uint32_t cycle_ms,
                          uint32_t rx_timeout_ms)
{
    printf("{\"type\":\"message\",\"id\":%u,\"name\":\"%s\",\"dlc\":%u,"
           "\"cycle_ms\":%u,\"rx_timeout_ms\":%u}\n",
           (unsigned)id, name, (unsigned)TELEMETRY_CAN_DLC, (unsigned)cycle_ms,
           (unsigned)rx_timeout_ms);
}

static void print_range(uint32_t id, const char *signal, long min, long max,
                        uint32_t divisor, const char *unit)
{
    printf("{\"type\":\"range\",\"id\":%u,\"signal\":\"%s\",\"min\":%ld,"
           "\"max\":%ld,\"divisor\":%u,\"unit\":\"%s\"}\n",
           (unsigned)id, signal, min, max, (unsigned)divisor, unit);
}

static void print_flag_bits(uint32_t id, uint8_t valid_mask, flag_name_fn name_of)
{
    uint32_t i;

    for (i = 0U; i < MAX_FLAG_BITS; ++i) {
        uint32_t bit = 1UL << i;
        const char *name = name_of(bit);

        if ((valid_mask & bit) != 0U || name != NULL) {
            printf("{\"type\":\"flag\",\"id\":%u,\"signal\":\"%s\",\"bit\":%u,"
                   "\"valid\":%s}\n",
                   (unsigned)id, name ? name : "UNNAMED_FLAG", (unsigned)i,
                   (valid_mask & bit) ? "true" : "false");
        }
    }
}

static void print_metadata(void)
{
    static const uint8_t check_input[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint32_t value;

    print_message(TELEMETRY_CAN_ID_POWERTRAIN, "TELEMETRY_POWERTRAIN",
                  TELEMETRY_PERIOD_POWERTRAIN_MS, GATEWAY_TIMEOUT_MS);
    print_message(TELEMETRY_CAN_ID_ECU_STATUS, "ECU_STATUS",
                  TELEMETRY_PERIOD_ECU_STATUS_MS, GATEWAY_ECU_STATUS_TIMEOUT_MS);
    print_message(TELEMETRY_CAN_ID_GATEWAY_DIAG, "GATEWAY_DIAGNOSTICS",
                  TELEMETRY_PERIOD_GATEWAY_DIAG_MS, 0U);

    print_range(TELEMETRY_CAN_ID_POWERTRAIN, "EngineSpeed", 0,
                (long)TELEMETRY_RPM_MAX, 1U, "rpm");
    print_range(TELEMETRY_CAN_ID_POWERTRAIN, "VehicleSpeed", 0,
                (long)TELEMETRY_SPEED_DECI_KPH_MAX, 10U, "km/h");
    print_range(TELEMETRY_CAN_ID_POWERTRAIN, "CoolantTemp",
                TELEMETRY_COOLANT_MIN_C, TELEMETRY_COOLANT_MAX_C, 1U, "degC");
    print_range(TELEMETRY_CAN_ID_POWERTRAIN, "ThrottlePosition", 0,
                (long)TELEMETRY_THROTTLE_MAX, 1U, "%");
    print_range(TELEMETRY_CAN_ID_ECU_STATUS, "BatteryVoltage",
                (long)TELEMETRY_BATTERY_MV_MIN, (long)TELEMETRY_BATTERY_MV_MAX,
                1U, "mV");
    print_range(TELEMETRY_CAN_ID_ECU_STATUS, "Uptime", 0, UINT16_MAX, 1U, "s");

    for (value = 0U; value <= UINT8_MAX; ++value) {
        const char *name = state_name((ecu_state_t)value);
        if (name != NULL) {
            printf("{\"type\":\"enum\",\"id\":%u,\"signal\":\"EcuState\","
                   "\"value\":%u,\"name\":\"%s\"}\n",
                   (unsigned)TELEMETRY_CAN_ID_ECU_STATUS, (unsigned)value, name);
        }
    }
    print_flag_bits(TELEMETRY_CAN_ID_ECU_STATUS, ECU_STATUS_FLAGS_VALID_MASK,
                    status_flag_name);
    print_flag_bits(TELEMETRY_CAN_ID_GATEWAY_DIAG, GATEWAY_DIAG_FAULT_FLAGS_MASK,
                    gateway_fault_name);

    printf("{\"type\":\"crc_check\",\"value\":%u}\n",
           (unsigned)telemetry_crc8(check_input, (uint8_t)sizeof(check_input)));
}

/* --------------------------------------------------------------- vectors -- */

static const telemetry_powertrain_t base_pt = {2450U, 623U, 91, 38U, 42U};
static const telemetry_ecu_status_t base_st = {ECU_STATE_RUNNING, 0U, 13850U, 3600U, 7U};
static const telemetry_gateway_diagnostics_t base_gw = {0U, 3U, 2U, 1U, 4660U, 9U};

static void emit_golden(void)
{
    /* Must come out as the three GOLDEN frames in check_dbc.py */
    telemetry_ecu_status_t st = base_st;
    telemetry_gateway_diagnostics_t gw = base_gw;

    emit_powertrain(&base_pt);
    st.status_flags = 0x09U;
    emit_status(&st);
    gw.active_fault_flags = 0x1FU;
    emit_diag(&gw);
}

/* 16-bit values: limits of every signal, each power of two and its neighbours */
static size_t boundary_values(uint16_t values[64])
{
    static const uint32_t limits[] = {
        TELEMETRY_RPM_MAX, TELEMETRY_SPEED_DECI_KPH_MAX,
        TELEMETRY_BATTERY_MV_MIN, TELEMETRY_BATTERY_MV_MAX
    };
    size_t count = 0U;
    size_t i;

    values[count++] = 0U;
    for (i = 0U; i < 16U; ++i) {
        values[count++] = (uint16_t)(1UL << i);
        values[count++] = (uint16_t)((1UL << i) - 1U);
    }
    for (i = 0U; i < COUNT_OF(limits); ++i) {
        values[count++] = (uint16_t)(limits[i] - 1U);
        values[count++] = (uint16_t)limits[i];
        values[count++] = (uint16_t)(limits[i] + 1U);
    }
    values[count++] = UINT16_MAX;
    return count;
}

static void emit_sweeps(void)
{
    uint16_t words[64];
    size_t word_count = boundary_values(words);
    size_t i;
    uint32_t value;
    int32_t coolant;

    for (i = 0U; i < word_count; ++i) {
        telemetry_powertrain_t pt = base_pt;
        telemetry_ecu_status_t st = base_st;
        telemetry_gateway_diagnostics_t gw = base_gw;

        pt.rpm = words[i];
        emit_powertrain(&pt);
        pt = base_pt;
        pt.speed_deci_kph = words[i];
        emit_powertrain(&pt);
        st.battery_mv = words[i];
        emit_status(&st);
        st = base_st;
        st.uptime_sec = words[i];
        emit_status(&st);
        gw.rx_frame_count = words[i];
        emit_diag(&gw);
    }

    /* Every valid speed: 0.1 km/h is the only scale that is not an integer */
    for (value = 0U; value <= TELEMETRY_SPEED_DECI_KPH_MAX; ++value) {
        telemetry_powertrain_t pt = base_pt;
        pt.speed_deci_kph = (uint16_t)value;
        emit_powertrain(&pt);
    }

    /* Includes temperatures that do not fit in the byte on both sides */
    for (coolant = -TELEMETRY_COOLANT_OFFSET_C - 3;
         coolant <= 255 - TELEMETRY_COOLANT_OFFSET_C + 3; ++coolant) {
        telemetry_powertrain_t pt = base_pt;
        pt.coolant_c = (int16_t)coolant;
        emit_powertrain(&pt);
    }

    for (value = 0U; value <= UINT8_MAX; ++value) {
        uint8_t byte = (uint8_t)value;
        telemetry_powertrain_t pt = base_pt;
        telemetry_ecu_status_t st = base_st;
        telemetry_gateway_diagnostics_t gw = base_gw;

        pt.throttle_percent = byte;
        emit_powertrain(&pt);
        pt = base_pt;
        pt.rolling_counter = byte;
        emit_powertrain(&pt);

        st.state = (ecu_state_t)value;
        emit_status(&st);
        st = base_st;
        st.status_flags = byte;
        emit_status(&st);
        st = base_st;
        st.rolling_counter = byte;
        emit_status(&st);

        gw.active_fault_flags = byte;
        emit_diag(&gw);
        gw = base_gw;
        gw.crc_error_count = byte;
        emit_diag(&gw);
        gw = base_gw;
        gw.range_error_count = byte;
        emit_diag(&gw);
        gw = base_gw;
        gw.counter_error_count = byte;
        emit_diag(&gw);
        gw = base_gw;
        gw.rolling_counter = byte;
        emit_diag(&gw);
    }
}

static uint32_t next_random(void)
{
    static uint32_t state = 0x2545F491U;

    state ^= state << 13U;
    state ^= state >> 17U;
    state ^= state << 5U;
    return state;
}

static void emit_random(void)
{
    uint32_t i;

    for (i = 0U; i < RANDOM_FRAMES; ++i) {
        uint32_t a = next_random();
        uint32_t b = next_random();
        telemetry_powertrain_t pt;
        telemetry_ecu_status_t st;
        telemetry_gateway_diagnostics_t gw;

        pt.rpm = (uint16_t)a;
        pt.speed_deci_kph = (uint16_t)(a >> 16U);
        pt.coolant_c = (int16_t)((int32_t)(b & 0xFFU) - TELEMETRY_COOLANT_OFFSET_C);
        pt.throttle_percent = (uint8_t)(b >> 8U);
        pt.rolling_counter = (uint8_t)(b >> 16U);
        emit_powertrain(&pt);

        st.state = (ecu_state_t)(a & 0xFFU);
        st.status_flags = (uint8_t)(a >> 8U);
        st.battery_mv = (uint16_t)(a >> 16U);
        st.uptime_sec = (uint16_t)b;
        st.rolling_counter = (uint8_t)(b >> 16U);
        emit_status(&st);

        gw.active_fault_flags = (uint8_t)a;
        gw.crc_error_count = (uint8_t)(a >> 8U);
        gw.range_error_count = (uint8_t)(a >> 16U);
        gw.counter_error_count = (uint8_t)(a >> 24U);
        gw.rx_frame_count = (uint16_t)b;
        gw.rolling_counter = (uint8_t)(b >> 16U);
        emit_diag(&gw);
    }
}

int main(void)
{
    print_metadata();
    emit_golden();
    emit_sweeps();
    emit_random();
    return (fflush(stdout) == 0 && ferror(stdout) == 0) ? 0 : 1;
}
