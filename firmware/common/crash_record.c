#include "crash_record.h"

#define CRASH_RECORD_MAGIC 0xC4A5B0C5UL
#define CRASH_RECORD_WORDS (sizeof(crash_record_t) / sizeof(uint32_t))

#define EXC_RETURN_BASIC_FRAME 0x10UL /* 0: extended frame with FPU registers */
#define FRAME_BYTES_BASIC      0x20UL
#define FRAME_BYTES_EXTENDED   0x68UL
#define XPSR_STACK_ALIGNED     0x200UL /* One padding word above the frame */
#define XPSR_EXCEPTION_MASK    0x1FFUL

#define CFSR_MSTKERR   0x00000010UL
#define CFSR_MMARVALID 0x00000080UL
#define CFSR_STKERR    0x00001000UL
#define CFSR_BFARVALID 0x00008000UL
#define HFSR_VECTTBL   0x00000002UL

#define FLASH_FIRST 0x08000000UL
#define FLASH_LAST  0x080FFFFFUL

typedef struct {
    uint32_t mask;
    const char *text;
} fault_bit_t;

static const fault_bit_t CFSR_BITS[] = {
    {0x00000001UL, " IACCVIOL"},
    {0x00000002UL, " DACCVIOL"},
    {0x00000008UL, " MUNSTKERR"},
    {CFSR_MSTKERR, " MSTKERR"},
    {0x00000020UL, " MLSPERR"},
    {0x00000100UL, " IBUSERR"},
    {0x00000200UL, " PRECISERR"},
    {0x00000400UL, " IMPRECISERR"},
    {0x00000800UL, " UNSTKERR"},
    {CFSR_STKERR, " STKERR"},
    {0x00002000UL, " LSPERR"},
    {0x00010000UL, " UNDEFINSTR"},
    {0x00020000UL, " INVSTATE"},
    {0x00040000UL, " INVPC"},
    {0x00080000UL, " NOCP"},
    {0x01000000UL, " UNALIGNED"},
    {0x02000000UL, " DIVBYZERO"}
};

/*
 * A power reset clears every other flag, so any flag next to POR or BOR belongs
 * to a later reset that nobody cleared yet. PIN comes last because nearly every
 * reset source also pulls NRST low, and BOR is also set by a normal power-on.
 */
reset_cause_t reset_cause_decode(uint32_t rcc_csr, bool crash_record_valid)
{
    if (crash_record_valid && (rcc_csr & RESET_FLAG_SFT) != 0U) {
        return RESET_CAUSE_CRASH;
    }
    if ((rcc_csr & RESET_FLAG_IWDG) != 0U) {
        return RESET_CAUSE_WATCHDOG;
    }
    if ((rcc_csr & RESET_FLAG_WWDG) != 0U) {
        return RESET_CAUSE_WINDOW_WATCHDOG;
    }
    if ((rcc_csr & RESET_FLAG_LPWR) != 0U) {
        return RESET_CAUSE_LOW_POWER;
    }
    if ((rcc_csr & RESET_FLAG_SFT) != 0U) {
        return RESET_CAUSE_SOFTWARE;
    }
    if ((rcc_csr & RESET_FLAG_POR) != 0U) {
        return RESET_CAUSE_POWER_ON;
    }
    if ((rcc_csr & RESET_FLAG_BOR) != 0U) {
        return RESET_CAUSE_BROWNOUT;
    }
    if ((rcc_csr & RESET_FLAG_PIN) != 0U) {
        return RESET_CAUSE_PIN;
    }
    return RESET_CAUSE_UNKNOWN;
}

const char *reset_cause_name(reset_cause_t cause)
{
    switch (cause) {
    case RESET_CAUSE_CRASH:
        return "CRASH";
    case RESET_CAUSE_WATCHDOG:
        return "WATCHDOG";
    case RESET_CAUSE_WINDOW_WATCHDOG:
        return "WINDOW_WATCHDOG";
    case RESET_CAUSE_LOW_POWER:
        return "LOW_POWER";
    case RESET_CAUSE_SOFTWARE:
        return "SOFTWARE";
    case RESET_CAUSE_POWER_ON:
        return "POWER_ON";
    case RESET_CAUSE_BROWNOUT:
        return "BROWNOUT";
    case RESET_CAUSE_PIN:
        return "RESET_PIN";
    case RESET_CAUSE_UNKNOWN:
    default:
        return "UNKNOWN";
    }
}

bool crash_frame_readable(uint32_t frame_sp,
                          uint32_t ram_start,
                          uint32_t ram_end,
                          uint32_t cfsr)
{
    return (cfsr & (CFSR_MSTKERR | CFSR_STKERR)) == 0U &&
           (frame_sp & 3U) == 0U &&
           frame_sp >= ram_start &&
           frame_sp < ram_end &&
           (ram_end - frame_sp) >= FRAME_BYTES_BASIC;
}

void crash_record_set_frame(crash_record_t *record,
                            const uint32_t *frame,
                            uint32_t frame_sp,
                            uint32_t exc_return)
{
    uint32_t i;

    record->exc_return = exc_return;
    record->sp = frame_sp;
    record->frame_valid = (frame != NULL) ? 1U : 0U;
    for (i = 0U; i < CRASH_REG_COUNT; ++i) {
        record->regs[i] = (frame != NULL) ? frame[i] : 0U;
    }

    if (frame != NULL) {
        record->sp += ((exc_return & EXC_RETURN_BASIC_FRAME) != 0U)
                          ? FRAME_BYTES_BASIC
                          : FRAME_BYTES_EXTENDED;
        if ((record->regs[CRASH_REG_XPSR] & XPSR_STACK_ALIGNED) != 0U) {
            record->sp += 4U;
        }
    }
}

/* CRC-32 (IEEE 802.3), over every word except the checksum itself */
static uint32_t record_checksum(const crash_record_t *record)
{
    const uint32_t *word = (const uint32_t *)record;
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i;
    uint32_t bit;

    for (i = 0U; i < (CRASH_RECORD_WORDS - 1U); ++i) {
        crc ^= word[i];
        for (bit = 0U; bit < 32U; ++bit) {
            crc = (crc >> 1U) ^ (((crc & 1U) != 0U) ? 0xEDB88320UL : 0U);
        }
    }
    return ~crc;
}

void crash_record_seal(crash_record_t *record)
{
    record->magic = CRASH_RECORD_MAGIC;
    record->checksum = record_checksum(record);
}

bool crash_record_valid(const crash_record_t *record)
{
    return record->magic == CRASH_RECORD_MAGIC &&
           record->checksum == record_checksum(record);
}

void crash_print_hex32(crash_puts_fn puts_fn, uint32_t value)
{
    char text[11];
    uint32_t i;

    text[0] = '0';
    text[1] = 'x';
    for (i = 0U; i < 8U; ++i) {
        text[2U + i] = "0123456789ABCDEF"[(value >> (28U - (4U * i))) & 0xFU];
    }
    text[10] = '\0';
    puts_fn(text);
}

static void print_reg(crash_puts_fn puts_fn, const char *label, uint32_t value)
{
    puts_fn(label);
    crash_print_hex32(puts_fn, value);
}

static void print_u32(crash_puts_fn puts_fn, uint32_t value)
{
    char text[11];
    size_t pos = sizeof(text) - 1U;

    text[pos] = '\0';
    do {
        text[--pos] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    puts_fn(&text[pos]);
}

void crash_record_print(const crash_record_t *record,
                        const char *elf_name,
                        crash_puts_fn puts_fn)
{
    uint32_t exception = record->regs[CRASH_REG_XPSR] & XPSR_EXCEPTION_MASK;
    uint32_t lr = record->regs[CRASH_REG_LR];
    size_t i;

    puts_fn("CRASH   fault:");
    for (i = 0U; i < (sizeof(CFSR_BITS) / sizeof(CFSR_BITS[0])); ++i) {
        if ((record->cfsr & CFSR_BITS[i].mask) != 0U) {
            puts_fn(CFSR_BITS[i].text);
        }
    }
    if ((record->hfsr & HFSR_VECTTBL) != 0U) {
        puts_fn(" VECTTBL");
    }
    if ((record->cfsr & CFSR_MMARVALID) != 0U) {
        print_reg(puts_fn, " address=", record->mmfar);
    } else if ((record->cfsr & CFSR_BFARVALID) != 0U) {
        print_reg(puts_fn, " address=", record->bfar);
    }
    puts_fn(" uptime=");
    print_u32(puts_fn, record->uptime_ms);
    puts_fn(" ms\r\n");

    print_reg(puts_fn, "CRASH   cfsr=", record->cfsr);
    print_reg(puts_fn, " hfsr=", record->hfsr);
    print_reg(puts_fn, " mmfar=", record->mmfar);
    print_reg(puts_fn, " bfar=", record->bfar);
    print_reg(puts_fn, " exc_return=", record->exc_return);
    puts_fn("\r\n");

    if (record->frame_valid == 0U) {
        print_reg(puts_fn, "CRASH   stack pointer unusable, sp=", record->sp);
        puts_fn(", registers were not saved\r\n");
        return;
    }

    print_reg(puts_fn, "CRASH   pc=", record->regs[CRASH_REG_PC]);
    print_reg(puts_fn, " lr=", lr);
    print_reg(puts_fn, " sp=", record->sp);
    print_reg(puts_fn, " xpsr=", record->regs[CRASH_REG_XPSR]);
    if (exception == 0U) {
        puts_fn(" (main loop)\r\n");
    } else {
        puts_fn(" (exception ");
        print_u32(puts_fn, exception);
        puts_fn(")\r\n");
    }

    print_reg(puts_fn, "CRASH   r0=", record->regs[CRASH_REG_R0]);
    print_reg(puts_fn, " r1=", record->regs[CRASH_REG_R1]);
    print_reg(puts_fn, " r2=", record->regs[CRASH_REG_R2]);
    print_reg(puts_fn, " r3=", record->regs[CRASH_REG_R3]);
    print_reg(puts_fn, " r12=", record->regs[CRASH_REG_R12]);
    puts_fn("\r\n");

    puts_fn("CRASH   run: arm-none-eabi-addr2line -pfiae ");
    puts_fn(elf_name);
    print_reg(puts_fn, " ", record->regs[CRASH_REG_PC]);
    /* Bit 0 is the Thumb flag; step back into the call instruction */
    if (lr > (FLASH_FIRST + 2U) && lr <= FLASH_LAST) {
        print_reg(puts_fn, " ", (lr & ~1UL) - 2U);
    }
    puts_fn("\r\n");
}
