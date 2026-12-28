/*
 * uart_log.c - UART2 debug console, formatted logging, debug ring buffer,
 * UART2 'E'..'C' sanity command framing, and UART1/SSPI (0x2600..0x2603) helpers.
 *
 * Accounts for all 23 functions mapped to "uart_log" in tools/subsystem_map.json:
 *   - Core UART2/log: bank0:c8f2, c95c, c9cd, c9de, c9e8, ca02, cd55 (compiler
 *     fragment absorbed), eb64, f28c, common:0687.
 *   - ITE 0x2600..0x2603 (likely SSPI, misgrouped as UART1): bank0:eef8, ef91,
 *     efaf, effb, f009, f011, f019.
 *   - Misclassified non-UART functions preserved here with flags:
 *       bank2:86f4    (SMBus channel descriptor write via 0x262a table)
 *       common:0ed9   (KBC/GPIO GPDRF.4 clear helper)
 *       common:1a37   (main super-loop task dispatcher)
 *       common:1b93   (periodic 1ms/5ms task divider)
 *       common:1c5a   (periodic pre-tick hook)
 *       common:1c62   (periodic 5-tick HID timeout update)
 */

#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core serial & port SFR/SBIT definitions --- */
SBIT_AT(SBIT_RI,  0x98); /* SCON.0 */
SBIT_AT(SBIT_TI,  0x99); /* SCON.1 */

/* --- Relocated IRAM flags shared with main loop & timers (src/ec_globals.c) --- */
#define g_task_flag_18            g_pwr_flags
#define g_task_flag_19            g_pwr_init_mask_19
#define g_hid_repeat_active       g_hid_mod_bitmap

/* --- Misc XDATA scratch addresses referenced by misclassified main-loop code --- */
#define g_kbc_pending_byte        XDATA_REG(uint8_t, 0x0106)
#define g_hid_timeout_flag        XDATA_REG(uint8_t, 0x010a)
#define g_hid_timeout_cnt         XDATA_REG(uint8_t, 0x0118)
#define g_kbc_delay_cnt           XDATA_REG(uint8_t, 0x0120)

/* --- Subsystem constants --- */
#define UART_RING_SIZE            0xffU
#define UART_LSR_THRE             0x20U
#define UART_LSR_TEMT             0x40U
#define UART2_RX_FRAME_START      'E'
#define UART2_RX_FRAME_END        'C'
#define UART2_RX_LEN_MAX          8U
#define SANITY_CMD_BUF_LEN        7U

/* --- External subsystem declarations --- */
extern void gpio_poll_port_j_alw_pg(void) BANKED;
extern void os_host_cmd_handler(void) BANKED;
extern void sanity_cmd_handler(void) BANKED;
extern void kbc_periodic_poll(void) BANKED;
extern void hid_log_packet(void) BANKED;
extern uint8_t kbc_read_status_byte(void) BANKED;
extern void kbc_dispatch_pending_byte(uint8_t val);
extern void kbc_timer_tick_handler(void) BANKED;
extern void smfi_spi_flash_update_wait(void) BANKED;
extern void main_loop_hook_a033(void);
extern void main_loop_hook_a037(void);
extern void tick_pre_hook_9f61(void);
extern void smbus_poll_channel_advance(uint8_t arg) BANKED;
extern void tick_even_preamble_9fec(void);
extern void charger_budget_and_rate_update(void) BANKED;
extern void tick_phase4_handler(void);
extern void tick_phase6_handler(void);
extern void ec_state_flag_tick(void);
extern void tick_phase8_even_handler(void);
extern void tick_odd_handler_9f60(void);
extern void tick_outer_handler_a021(void);
extern void tick_outer_case2_a022(void);
extern void tick_outer_case4_a024(void);
extern void tick_hid_hook_9fea(void);
extern void fan_control_tick(void) BANKED;
extern void fan_rpm_poll_tick(void) BANKED;
extern void led_blink_update(void);

static __xdata uint8_t s_tick_minute_cnt = 0U; /* was IRAM 0x47 */

/* ==========================================================================
 * Lean non-recursive custom formatter (replaces SDCC vsprintf / __print_format)
 *
 * Call-graph verified: neither ec_log_printf() nor ec_format_str() is ever
 * reachable from any ISR or timer callback, so scratch state and the digit
 * buffer safely live in static __xdata to keep --stack-auto SSEG usage tiny.
 *
 * Supported specifiers (covering all 182 format strings across src/ C files):
 *   - Flags/width/precision: '0' zero-pad, decimal field width, '.N' precision
 *   - Length modifiers: Keil C51 'b' (8-bit via int vararg promotion), 'l' (32-bit)
 *   - Conversions: %d/%i, %u, %x/%X, %s, %c/%C, %f (%.1f..%.6f), %%
 *   - Unknown specifiers after '%' emit '%' literally and resume scanning.
 * ========================================================================== */
#define FMT_FLAG_ZERO             0x01U
#define FMT_FLAG_UPPER            0x02U
#define FMT_FLAG_PREC             0x04U
#define FMT_FLAG_NEG              0x08U

#define FMT_LEN_INT               0U
#define FMT_LEN_BYTE              1U
#define FMT_LEN_LONG              2U

static char *__xdata s_fmt_dst;
static const char *__xdata s_fmt_spec_start;
static const char *__xdata s_fmt_str;
static __xdata uint8_t s_fmt_pos;
static __xdata uint8_t s_fmt_lim;
static __xdata char s_fmt_digits[12];
static __xdata uint8_t s_fmt_width;
static __xdata uint8_t s_fmt_prec;
static __xdata uint8_t s_fmt_flags;
static __xdata uint8_t s_fmt_len_mod;
static __xdata uint8_t s_fmt_cnt;
static __xdata uint8_t s_fmt_pad;
static __xdata uint8_t s_fmt_fneg;
static __xdata uint8_t s_fmt_fprec;
static __xdata uint32_t s_fmt_uval;
static __xdata uint32_t s_fmt_q;
static __xdata float s_fmt_fval;
static __xdata uint32_t s_fmt_ipart;
static __xdata uint32_t s_fmt_fpart;
static __xdata uint32_t s_fmt_scale;

static const __code uint32_t s_fmt_pow10_tbl[7] = {
    1UL, 10UL, 100UL, 1000UL, 10000UL, 100000UL, 1000000UL
};

static void fmt_putc(char ch)
{
    if (s_fmt_pos < s_fmt_lim) {
        s_fmt_dst[s_fmt_pos] = ch;
        s_fmt_pos++;
    }
}

static void fmt_emit_uint(uint8_t base)
{
    uint8_t digit;
    uint8_t total;

    s_fmt_cnt = 0U;
    s_fmt_pad = 0U;

    if (s_fmt_uval == 0UL) {
        s_fmt_digits[s_fmt_cnt++] = '0';
    } else if (base == 16U) {
        while (s_fmt_uval != 0UL) {
            digit = (uint8_t)(s_fmt_uval & 0x0fUL);
            s_fmt_digits[s_fmt_cnt++] = (digit < 10U)
                ? (char)('0' + digit)
                : (char)(((s_fmt_flags & FMT_FLAG_UPPER) != 0U ? 'A' : 'a') + (digit - 10U));
            s_fmt_uval >>= 4;
        }
    } else {
        while (s_fmt_uval != 0UL) {
            s_fmt_q = s_fmt_uval / 10UL;
            /* Remainder is strictly 0..9, so mod-256 arithmetic is exact and uses MUL AB */
            digit = (uint8_t)((uint8_t)s_fmt_uval - (uint8_t)((uint8_t)s_fmt_q * 10U));
            s_fmt_digits[s_fmt_cnt++] = (char)('0' + digit);
            s_fmt_uval = s_fmt_q;
        }
    }

    total = (uint8_t)(s_fmt_cnt + (((s_fmt_flags & FMT_FLAG_NEG) != 0U) ? 1U : 0U));
    if (s_fmt_width > total) {
        s_fmt_pad = (uint8_t)(s_fmt_width - total);
    }

    if ((s_fmt_flags & FMT_FLAG_ZERO) != 0U) {
        if ((s_fmt_flags & FMT_FLAG_NEG) != 0U) {
            fmt_putc('-');
        }
        while (s_fmt_pad > 0U) {
            fmt_putc('0');
            s_fmt_pad--;
        }
    } else {
        while (s_fmt_pad > 0U) {
            fmt_putc(' ');
            s_fmt_pad--;
        }
        if ((s_fmt_flags & FMT_FLAG_NEG) != 0U) {
            fmt_putc('-');
        }
    }

    while (s_fmt_cnt > 0U) {
        s_fmt_cnt--;
        fmt_putc(s_fmt_digits[s_fmt_cnt]);
    }
}

static void fmt_emit_float(void)
{
    s_fmt_fprec = ((s_fmt_flags & FMT_FLAG_PREC) != 0U) ? s_fmt_prec : 6U;
    s_fmt_fneg = 0U;

    if (s_fmt_fprec > 6U) {
        s_fmt_fprec = 6U;
    }
    if (s_fmt_fval < 0.0f) {
        s_fmt_fneg = 1U;
        s_fmt_fval = -s_fmt_fval;
    }
    if (!(s_fmt_fval < 100000000.0f)) {
        fmt_putc('n');
        fmt_putc('a');
        fmt_putc('n');
        return;
    }

    s_fmt_scale = s_fmt_pow10_tbl[s_fmt_fprec];
    s_fmt_ipart = (uint32_t)s_fmt_fval;
    s_fmt_fval = s_fmt_fval - (float)s_fmt_ipart;
    s_fmt_fval = s_fmt_fval * (float)s_fmt_scale;
    s_fmt_fval = s_fmt_fval + 0.5f;
    s_fmt_fpart = (uint32_t)s_fmt_fval;
    if (s_fmt_fpart >= s_fmt_scale) {
        s_fmt_fpart -= s_fmt_scale;
        s_fmt_ipart++;
    }

    if (s_fmt_fneg != 0U) {
        fmt_putc('-');
    }
    s_fmt_uval = s_fmt_ipart;
    s_fmt_width = 0U;
    s_fmt_flags = 0U;
    fmt_emit_uint(10U);

    if (s_fmt_fprec > 0U) {
        fmt_putc('.');
        s_fmt_uval = s_fmt_fpart;
        s_fmt_width = s_fmt_fprec;
        s_fmt_flags = FMT_FLAG_ZERO;
        fmt_emit_uint(10U);
    }
}

/* --------------------------------------------------------------------------
 * ec_vformat
 * Compact, non-recursive formatter backing ec_printf_dispatch & ec_format_str.
 * Writes at most (max_len - 1) characters plus NUL terminator to dst.
 * -------------------------------------------------------------------------- */
int ec_vformat(char *dst, uint8_t max_len, const char *fmt, va_list ap)
{
    char ch;

    if (max_len == 0U) {
        return 0;
    }

    s_fmt_dst = dst;
    s_fmt_pos = 0U;
    s_fmt_lim = (uint8_t)(max_len - 1U);

    while ((ch = *fmt++) != '\0') {
        if (ch != '%') {
            fmt_putc(ch);
            continue;
        }

        s_fmt_spec_start = fmt;
        s_fmt_flags = 0U;
        s_fmt_width = 0U;
        s_fmt_prec = 0U;
        s_fmt_len_mod = FMT_LEN_INT;

        if (*fmt == '0') {
            s_fmt_flags |= FMT_FLAG_ZERO;
            fmt++;
        }
        while ((*fmt >= '0') && (*fmt <= '9')) {
            s_fmt_width = (uint8_t)(s_fmt_width * 10U + (uint8_t)(*fmt - '0'));
            fmt++;
        }
        if (*fmt == '.') {
            s_fmt_flags |= FMT_FLAG_PREC;
            fmt++;
            while ((*fmt >= '0') && (*fmt <= '9')) {
                s_fmt_prec = (uint8_t)(s_fmt_prec * 10U + (uint8_t)(*fmt - '0'));
                fmt++;
            }
        }
        if (*fmt == 'b') {
            s_fmt_len_mod = FMT_LEN_BYTE;
            fmt++;
        } else if (*fmt == 'l') {
            s_fmt_len_mod = FMT_LEN_LONG;
            fmt++;
        }

        ch = *fmt;
        if (ch == '\0') {
            fmt_putc('%');
            fmt = s_fmt_spec_start;
            continue;
        }
        fmt++;

        switch (ch) {
        case '%':
            fmt_putc('%');
            break;

        case 'c':
        case 'C':
            fmt_putc((char)va_arg(ap, int));
            break;

        case 's':
            s_fmt_str = va_arg(ap, const char *);
            if (s_fmt_str == (const char *)0) {
                s_fmt_str = "(null)";
            }
            while (*s_fmt_str != '\0') {
                fmt_putc(*s_fmt_str++);
            }
            break;

        case 'd':
        case 'i':
            if (s_fmt_len_mod == FMT_LEN_LONG) {
                int32_t sv32 = va_arg(ap, int32_t);
                if (sv32 < 0L) {
                    s_fmt_flags |= FMT_FLAG_NEG;
                    s_fmt_uval = (uint32_t)(0UL - (uint32_t)sv32);
                } else {
                    s_fmt_uval = (uint32_t)sv32;
                }
            } else if (s_fmt_len_mod == FMT_LEN_BYTE) {
                int8_t sv8 = (int8_t)(uint8_t)va_arg(ap, int);
                if (sv8 < 0) {
                    s_fmt_flags |= FMT_FLAG_NEG;
                    s_fmt_uval = (uint32_t)(uint8_t)(0U - (uint8_t)sv8);
                } else {
                    s_fmt_uval = (uint32_t)(uint8_t)sv8;
                }
            } else {
                int sv16 = va_arg(ap, int);
                if (sv16 < 0) {
                    s_fmt_flags |= FMT_FLAG_NEG;
                    s_fmt_uval = (uint32_t)(uint16_t)(0U - (uint16_t)sv16);
                } else {
                    s_fmt_uval = (uint32_t)(uint16_t)sv16;
                }
            }
            fmt_emit_uint(10U);
            break;

        case 'u':
        case 'x':
        case 'X':
            if (ch == 'X') {
                s_fmt_flags |= FMT_FLAG_UPPER;
            }
            if (s_fmt_len_mod == FMT_LEN_LONG) {
                s_fmt_uval = va_arg(ap, uint32_t);
            } else if (s_fmt_len_mod == FMT_LEN_BYTE) {
                s_fmt_uval = (uint32_t)(uint8_t)va_arg(ap, int);
            } else {
                s_fmt_uval = (uint32_t)va_arg(ap, unsigned int);
            }
            fmt_emit_uint((ch == 'u') ? 10U : 16U);
            break;

        case 'f':
            s_fmt_fval = va_arg(ap, float);
            fmt_emit_float();
            break;

        default:
            /* Preserve literal '%' for prose like "5% event" / "5%." / "%mV" */
            fmt_putc('%');
            fmt = s_fmt_spec_start;
            break;
        }
    }

    s_fmt_dst[s_fmt_pos] = '\0';
    return (int)s_fmt_pos;
}

/* --------------------------------------------------------------------------
 * ec_printf_dispatch
 * Original: common:7e24 (74B; Keil C51 runtime helper)
 * Backed by lean custom formatter ec_vformat().
 * -------------------------------------------------------------------------- */
int ec_printf_dispatch(char *out_buf, const char *fmt, va_list ap)
{
    return ec_vformat(out_buf, 0xffU, fmt, ap);
}

/* --------------------------------------------------------------------------
 * ec_format_str
 * Bounded string formatter replacing sprintf() (e.g. ec_main.c version tag).
 * -------------------------------------------------------------------------- */
int ec_format_str(char *dst, uint8_t max_len, const char *fmt, ...)
{
    va_list ap;
    int len;

    va_start(ap, fmt);
    len = ec_vformat(dst, max_len, fmt, ap);
    va_end(ap);
    return len;
}

/* --------------------------------------------------------------------------
 * ec_uart2_post_init
 * Original: bank2:8fff (90B)
 * Configures GPIO pin direction/open-drain/pull via descriptor table 0x63ec.
 * -------------------------------------------------------------------------- */
static const __code uint8_t s_gpio_desc_63ec_tbl[228] = {
    0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x01U, 0x11U, 0x08U, 0x01U, 0x11U, 0x0cU,
    0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x01U, 0x11U, 0x09U, 0x01U, 0x11U, 0x0dU,
    0x01U, 0x11U, 0x06U, 0x01U, 0x11U, 0x02U, 0x01U, 0x11U, 0x0aU, 0x01U, 0x11U, 0x0eU,
    0x01U, 0x11U, 0x07U, 0x01U, 0x11U, 0x03U, 0x01U, 0x11U, 0x0bU, 0x01U, 0x11U, 0x0fU,
    0x01U, 0x11U, 0x15U, 0x01U, 0x11U, 0x14U, 0x01U, 0x11U, 0x16U, 0x01U, 0x11U, 0x17U,
    0x01U, 0x11U, 0x19U, 0x01U, 0x11U, 0x18U, 0x01U, 0x11U, 0x1aU, 0x01U, 0x11U, 0x1bU,
    0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x01U, 0x11U, 0x1eU, 0x01U, 0x11U, 0x1fU,
    0x01U, 0x11U, 0x21U, 0x01U, 0x11U, 0x20U, 0x01U, 0x11U, 0x22U, 0x01U, 0x11U, 0x23U,
    0x01U, 0x11U, 0x25U, 0x01U, 0x11U, 0x24U, 0x01U, 0x11U, 0x26U, 0x01U, 0x11U, 0x27U,
    0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x01U, 0x11U, 0x2aU, 0x01U, 0x11U, 0x2bU,
    0x01U, 0x11U, 0x2dU, 0x01U, 0x11U, 0x2cU, 0x01U, 0x11U, 0x2eU, 0x01U, 0x11U, 0x2fU,
    0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x01U, 0x11U, 0x32U, 0x01U, 0x11U, 0x33U,
    0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x01U, 0x11U, 0x36U, 0x01U, 0x11U, 0x37U,
    0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x01U, 0x11U, 0x3aU, 0x01U, 0x11U, 0x3bU,
    0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x01U, 0x11U, 0x3eU, 0x01U, 0x11U, 0x3fU,
    0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x01U, 0x11U, 0x42U, 0x01U, 0x11U, 0x43U,
    0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x01U, 0x11U, 0x46U, 0x01U, 0x11U, 0x47U,
    0x01U, 0x11U, 0x49U, 0x01U, 0x11U, 0x48U, 0x01U, 0x11U, 0x4aU, 0x01U, 0x11U, 0x4bU,
    0x01U, 0x11U, 0x4dU, 0x01U, 0x11U, 0x4cU, 0x01U, 0x11U, 0x4eU, 0x01U, 0x11U, 0x4fU
};

#define GPIO_DESC_FLAG_9698        XDATA_REG(uint8_t, 0x9698)

static __xdata volatile uint8_t *gpio_desc_63ec_ptr(uint8_t port, uint8_t off)
{
    const __code uint8_t *entry = s_gpio_desc_63ec_tbl + (uint16_t)port * 12U + off;
    uint16_t addr = (uint16_t)(((uint16_t)entry[1] << 8) | entry[2]);
    return XDATA_ARR(uint8_t, addr);
}

void ec_uart2_post_init(uint8_t arg0, uint8_t arg1)
{
    uint8_t port;
    uint8_t bit;
    volatile __xdata uint8_t *reg;

    GPIO_DESC_FLAG_9698 = arg1;
    if (arg0 > 0x97U) {
        return;
    }

    port = (uint8_t)(arg0 >> 3);
    bit = (uint8_t)(1U << (arg0 & 0x07U));

    reg = gpio_desc_63ec_ptr(port, 6U);
    if ((arg1 & 0x80U) != 0U) {
        *reg |= bit;
    } else {
        *reg &= (uint8_t)~bit;
    }

    reg = gpio_desc_63ec_ptr(port, 9U);
    if ((arg1 & 0x01U) != 0U) {
        *reg |= bit;
    } else {
        *reg &= (uint8_t)~bit;
    }

    /* bank2:904e..9055: W1C clear pending ISR (off 3), then enable IRQ in IER (off 0) */
    *gpio_desc_63ec_ptr(port, 3U) = bit;
    reg = gpio_desc_63ec_ptr(port, 0U);
    *reg |= bit;
}

/* --------------------------------------------------------------------------
 * gpio_desc_clr_alt_and_out
 * Original: bank2:9059 (29B; absorbs LX51 tail helper bank2:90cb)
 * Clears `pin`'s bit in descriptor IER register (off 0) and writes the pin
 * bitmask to descriptor ISR register (off 3, W1C).
 * -------------------------------------------------------------------------- */
void gpio_desc_clr_alt_and_out(uint8_t pin)
{
    uint8_t port;
    uint8_t bit;
    volatile __xdata uint8_t *alt_reg;

    if (pin > 0x97U) {
        return;
    }
    port = (uint8_t)(pin >> 3);
    bit = (uint8_t)(1U << (pin & 0x07U));
    alt_reg = gpio_desc_63ec_ptr(port, 0U);
    *alt_reg &= (uint8_t)~bit;
    *gpio_desc_63ec_ptr(port, 3U) = bit;
}

/* --------------------------------------------------------------------------
 * gpio_desc_clr_alt
 * Original: bank2:908a (26B)
 * Clears `pin`'s bit in descriptor IER register (off 0).
 * -------------------------------------------------------------------------- */
void gpio_desc_clr_alt(uint8_t pin)
{
    uint8_t port;
    uint8_t bit;
    volatile __xdata uint8_t *alt_reg;

    if (pin > 0x97U) {
        return;
    }
    port = (uint8_t)(pin >> 3);
    bit = (uint8_t)(1U << (pin & 0x07U));
    alt_reg = gpio_desc_63ec_ptr(port, 0U);
    *alt_reg &= (uint8_t)~bit;
}

/* --------------------------------------------------------------------------
 * desc_63e5_clr_and_set
 * Original: bank2:8e9a (21B)
 * Clears bitmask CODE[0x63eb] in *CODE_PTR(0x63e5), then writes CODE[0x63eb]
 * to *CODE_PTR(0x63e8).
 * -------------------------------------------------------------------------- */
/* Verified descriptor bytes from ROM 0x63e5..0x63eb: 0x1121 (IER7), 0x1120 (ISR7), mask 0x04 */
void desc_63e5_clr_and_set(void)
{
    XDATA_REG(uint8_t, 0x1121U) &= (uint8_t)~0x04U;
    XDATA_REG(uint8_t, 0x1120U) = 0x04U;
}

/* --------------------------------------------------------------------------
 * main_loop_resume_hook
 * Original: bank0:9848 (7B)
 * Clears bit 7 of IRAM byte 0xb0 on main-loop resume flag.
 * -------------------------------------------------------------------------- */
void main_loop_resume_hook(void)
{
    g_iram_b0_flags &= (uint8_t)~0x80U;
}

/* --- Shared ROM format strings referenced by ec_main_loop_dispatch --- */
#define FMT_UART2_IRQ_TRIG        "Uart2 interrupt trigger.\n"
#define FMT_WU65_GPF5             "WU65 GPF5:%bd.\n"
#define FMT_NORMAL_DEBUG          "Normal debug info:%bd.\n"

/* --------------------------------------------------------------------------
 * uart_ring_push_byte
 * Original: BANK0::f28c (76 bytes)
 * Appends a single byte to the 255-byte XDATA trace ring buffer at 0x9000.
 * When g_uart_ring_idx wraps to 0xff, resets index to 0 and clears buffer.
 * -------------------------------------------------------------------------- */
void uart_ring_push_byte(uint8_t ch)
{
    uint8_t write_pos = g_uart_ring_idx;

    g_uart_ring_idx = (uint8_t)(write_pos + 1U);
    if (g_uart_ring_idx == UART_RING_SIZE) {
        uint8_t i;
        g_uart_ring_idx = 0U;
        for (i = 0U; i < UART_RING_SIZE; i++) {
            g_uart_ring_buf[i] = 0U;
        }
    }
    g_uart_ring_buf[write_pos] = ch;
}

/* --------------------------------------------------------------------------
 * uart_ring_append_packet
 * Original: BANK0::c8f2 (87 bytes)
 * Note: Compiler-outlined helper BANK0::cd55 (13 bytes, generic pointer
 * byte load) is absorbed into the payload[i] array indexing below.
 * -------------------------------------------------------------------------- */
void uart_ring_append_packet(uint8_t header, uint8_t trailer,
                             const uint8_t *payload, uint8_t len)
{
    g_uart_pkt_hdr = header;
    g_uart_pkt_trl = trailer;
    g_uart_pkt_len = len;
    g_uart_pkt_idx = 0U;

    uart_ring_push_byte(g_uart_pkt_hdr);
    if (payload != (const uint8_t *)0 && g_uart_pkt_len != 0U) {
        for (g_uart_pkt_idx = 0U; g_uart_pkt_idx < g_uart_pkt_len; g_uart_pkt_idx++) {
            uart_ring_push_byte(payload[g_uart_pkt_idx]);
        }
    }
    uart_ring_push_byte(g_uart_pkt_trl);
}

/* --------------------------------------------------------------------------
 * uart2_init
 * Original: BANK0::c95c (113 bytes)
 * Configures clock gating, GPIO/GCR pinmux, and 16550 UART2 at 0x2700.
 * -------------------------------------------------------------------------- */
void uart2_init(void)
{
    ITE_ECPM_CGCTRL2 = 0x00U;
    ITE_GPIO_GCR     = (uint8_t)((ITE_GPIO_GCR & 0xf0U) | 0x06U);
    ITE_GPIO_GCR5    = 0x0fU;
    ITE_GPIO_GCR7    = (uint8_t)((ITE_GPIO_GCR7 & 0xf0U) | 0x06U);
    ITE_GCTRL_SPCTRL1 = 0x1fU;
    ITE_GCTRL_SPCTRL2 = (uint8_t)(ITE_GCTRL_SPCTRL2 | 0x06U);
    ITE_GPIO_GPCRE6  = 0x00U;
    ITE_GPIO_GPCRC7  = 0x00U;

    ITE_UART2_LCR      = 0x80U; /* DLAB = 1 */
    ITE_UART2_PRESCALE = 0x02U;
    ITE_UART2_DLL      = 0x01U;
    ITE_UART2_DLM      = 0x80U;
    ITE_UART2_LCR      = 0x03U; /* 8N1, DLAB = 0 */
    ITE_UART2_MCR      = 0x08U; /* OUT2 interrupt enable */
    ITE_UART2_FCR      = 0xc7U; /* FIFO enable, clear RX/TX, 14-byte trig */
    ITE_UART2_IER      = 0x01U; /* RX data available IRQ enable */

    ec_uart2_post_init(0x26U, 0x81U);
}

/* --------------------------------------------------------------------------
 * uart2_tx_byte
 * Original: BANK0::c9cd (17 bytes)
 * Transmits one byte over UART2 and polls LSR until THRE or TEMT is set.
 * -------------------------------------------------------------------------- */
void uart2_tx_byte(uint8_t ch)
{
    ITE_UART2_THR = ch;
    while (((ITE_UART2_LSR & UART_LSR_THRE) == 0U) &&
           ((ITE_UART2_LSR & UART_LSR_TEMT) == 0U)) {
        /* busy wait for TX holding or shift register empty */
    }
}

/* --------------------------------------------------------------------------
 * uart2_tx_byte_if_enabled
 * Original: BANK0::c9de (10 bytes)
 * -------------------------------------------------------------------------- */
void uart2_tx_byte_if_enabled(uint8_t enable, uint8_t ch)
{
    if (enable != 0U) {
        uart2_tx_byte(ch);
    }
}

/* --------------------------------------------------------------------------
 * uart_tx_buf
 * Original: BANK0::c9e8 (26 bytes)
 * Sends len bytes from buf over UART2. Uses the same byte-read path as
 * the Keil compiler-outlined helper BANK0::cd55.
 * -------------------------------------------------------------------------- */
void uart_tx_buf(const uint8_t *buf, uint8_t len)
{
    uint8_t i;

    for (i = 0U; i < len; i++) {
        uart2_tx_byte(buf[i]);
    }
}

/* --------------------------------------------------------------------------
 * ec_log_printf
 * Original: BANK0::ca02 (86 bytes)
 * Formats into g_log_printf_buf (0x96e9) via ec_printf_dispatch and writes
 * the resulting bytes to UART2 when enable is non-zero.
 * -------------------------------------------------------------------------- */
void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    va_list ap;
    int len;

    if (enable == 0U) {
        return;
    }

    va_start(ap, fmt);
    len = ec_printf_dispatch((char *)g_log_printf_buf, fmt, ap);
    va_end(ap);

    if (len >= 0) {
        uart_tx_buf((const uint8_t *)g_log_printf_buf, (uint8_t)len);
    }
}

/* --------------------------------------------------------------------------
 * uart2_rx_cmd_parser
 * Original: BANK0::eb64 (90 bytes)
 * Stateful frame parser for UART2 sanity commands: 'E' + 7 bytes + 'C'.
 * On a valid terminator, sets bit 6 of g_pwr_init_mask_19 (0x19).
 * -------------------------------------------------------------------------- */
void uart2_rx_cmd_parser(void)
{
    uint8_t rx = ITE_UART2_RBR;

    if ((rx == UART2_RX_FRAME_START) && (g_uart2_rx_state == 0U)) {
        g_uart2_rx_state = 1U;
        return;
    }

    if ((g_uart2_rx_state >= 1U) && (g_uart2_rx_state < UART2_RX_LEN_MAX)) {
        g_sanity_cmd_buf[g_uart2_rx_state - 1U] = rx;
        g_uart2_rx_state++;
        return;
    }

    if (g_uart2_rx_state == UART2_RX_LEN_MAX) {
        if (rx == UART2_RX_FRAME_END) {
            g_pwr_init_mask_19 |= 0x40U;
        } else {
            /* VENDOR_BUGS #33 (bank0:eb8f..eb98): stock loops 7x writing 0 to
             * fixed 0x953c without indexing by i, leaving bytes [1..6] stale. */
            uint8_t i;
            for (i = 0U; i < SANITY_CMD_BUF_LEN; i++) {
                g_sanity_cmd_buf[0] = 0U;
            }
        }
    }

    g_uart2_rx_state = 0U;
}

/* --------------------------------------------------------------------------
 * sspi_uart1_set_pin_alt
 * Original: BANK0::f019 (10 bytes)
 * Note: 0x2600..0x2603 is likely the ITE SSPI block (misgrouped as UART1).
 * -------------------------------------------------------------------------- */
static void sspi_uart1_set_pin_alt(__xdata volatile uint8_t *gpcr_pin, uint8_t val)
{
    *gpcr_pin = val;
    ITE_GPIO_GPCRC3 = val;
    ITE_GPIO_GPCRC5 = val;
}

/* --------------------------------------------------------------------------
 * sspi_uart1_init
 * Original: BANK0::eef8 (97 bytes)
 * Configures GCR[5:4] and pinmux for the ITE 0x2600..0x2603 (SSPI/UART1) block.
 * -------------------------------------------------------------------------- */
void sspi_uart1_init(uint8_t mode, uint8_t alt_en)
{
    bool valid = true;

    if (mode == 0U) {
        ITE_GPIO_GCR = (uint8_t)(ITE_GPIO_GCR | 0x10U);
        ITE_GPIO_GPCRG2 = 0x00U;
    } else if (mode == 1U) {
        ITE_GPIO_GCR = (uint8_t)(ITE_GPIO_GCR | 0x20U);
        ITE_GPIO_GPCRG0 = 0x00U;
    } else if (mode == 2U) {
        ITE_GPIO_GCR = (uint8_t)(ITE_GPIO_GCR | 0x30U);
        ITE_GPIO_GPCRG2 = 0x00U;
        ITE_GPIO_GPCRG0 = 0x00U;
    } else {
        ITE_GPIO_GCR = (uint8_t)(ITE_GPIO_GCR & 0xcfU);
        valid = false;
    }

    if (valid) {
        if (alt_en == 1U) {
            ITE_GPIO_GCR = (uint8_t)(ITE_GPIO_GCR | 0x40U);
        }
        sspi_uart1_set_pin_alt(&ITE_GPIO_GPCRA6, 0x00U);
        ITE_UART1_2601 = (uint8_t)(ITE_UART1_2601 | 0x70U);
    }
}

/* --------------------------------------------------------------------------
 * sspi_uart1_init_default
 * Original: BANK0::ef91 (6 bytes)
 * -------------------------------------------------------------------------- */
void sspi_uart1_init_default(void)
{
    sspi_uart1_init(0U, 0U);
}

/* --------------------------------------------------------------------------
 * sspi_uart1_write_and_arm
 * Original: BANK0::effb (14 bytes)
 * -------------------------------------------------------------------------- */
static uint8_t sspi_uart1_write_and_arm(uint8_t data)
{
    ITE_UART1_2600 = data;
    ITE_UART1_2602 = (uint8_t)(ITE_UART1_2602 | 0x02U);
    return ITE_UART1_2602;
}

/* --------------------------------------------------------------------------
 * sspi_uart1_set_cs0_flag
 * Original: BANK0::f009 (8 bytes)
 * -------------------------------------------------------------------------- */
static void sspi_uart1_set_cs0_flag(void)
{
    ITE_UART1_2603 = (uint8_t)(ITE_UART1_2603 | 0x10U);
}

/* --------------------------------------------------------------------------
 * sspi_uart1_set_cs1_flag
 * Original: BANK0::f011 (8 bytes)
 * -------------------------------------------------------------------------- */
static void sspi_uart1_set_cs1_flag(void)
{
    ITE_UART1_2603 = (uint8_t)(ITE_UART1_2603 | 0x08U);
}

/* --------------------------------------------------------------------------
 * sspi_uart1_transfer_byte
 * Original: BANK0::efaf (43 bytes)
 * -------------------------------------------------------------------------- */
void sspi_uart1_transfer_byte(uint8_t byte0, uint8_t byte1, uint8_t cs_sel)
{
    uint8_t ctrl = sspi_uart1_write_and_arm(byte0);

    /* bank0:efb2..efb4: effb leaves DPTR=0x2602, so clear bit 2 of ITE_UART1_2602 */
    ITE_UART1_2602 = (uint8_t)(ctrl & 0xfbU);
    if (cs_sel == 0U) {
        sspi_uart1_set_cs0_flag();
        ITE_UART1_2600 = byte1;
        sspi_uart1_set_cs0_flag();
    } else if (cs_sel == 1U) {
        sspi_uart1_set_cs1_flag();
        ITE_UART1_2600 = byte1;
        sspi_uart1_set_cs1_flag();
    }
}

/* --------------------------------------------------------------------------
 * isr_uart0_clear_flags
 * Original: COMMON::0687 (11 bytes)
 * 8051 UART0 interrupt handler (vector 4): clears RI and TI flags.
 * -------------------------------------------------------------------------- */
void isr_uart0_clear_flags(void) INTERRUPT(4)
{
    if (SBIT_RI) {
        SBIT_RI = 0;
    }
    if (SBIT_TI) {
        SBIT_TI = 0;
    }
}

/* ==========================================================================
 * MISCLASSIFIED NON-UART FUNCTIONS (mapped to uart_log in subsystem_map.json)
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * smbus_write_chan_cmd_11  [MISCLASSIFIED: SMBus, not UART]
 * Original: BANK2::86f4 (23 bytes)
 * Looks up SMBus channel register pointer at g_smbus_chan_desc_tbl + ch*15
 * and writes 0x11; returns byte at offset +6 of the channel descriptor.
 * -------------------------------------------------------------------------- */
uint8_t smbus_write_chan_cmd_11(const uint8_t *chan_ptr)
{
    uint8_t ch = *chan_ptr;
    uint16_t off = (uint16_t)(ch * 15U);
    uint16_t reg_addr = (uint16_t)(((uint16_t)g_smbus_chan_desc_tbl[off] << 8) |
                                   g_smbus_chan_desc_tbl[off + 1U]);

    XDATA_REG(uint8_t, reg_addr) = 0x11U;
    return g_smbus_chan_desc_tbl[off + 6U];
}

/* --------------------------------------------------------------------------
 * gpio_gpf4_clear_after_read  [MISCLASSIFIED: KBC/GPIO, not UART]
 * Original: COMMON::0ed9 (12 bytes)
 * Calls common:1a15 (sets GPDRF.4 and writes 0 to 0x200b twice, returning
 * DPTR=0x200b, A=0), executes a 3rd 0-write to 0x200b, then clears GPDRF.4.
 * -------------------------------------------------------------------------- */
void gpio_gpf4_clear_after_read(void)
{
    ITE_GCTRL_BADDRSEL = kbc_read_status_byte();
    ITE_GPIO_GPDRF = (uint8_t)(ITE_GPIO_GPDRF & 0xefU);
}

/* --------------------------------------------------------------------------
 * periodic_pre_tick_hook  [MISCLASSIFIED: scheduler/timer, not UART]
 * Original: COMMON::1c5a (8 bytes)
 * -------------------------------------------------------------------------- */
void periodic_pre_tick_hook(void)
{
    tick_pre_hook_9f61();
    smbus_poll_channel_advance(g_tick_div10);
}

/* --------------------------------------------------------------------------
 * periodic_5tick_hid_timeout  [MISCLASSIFIED: HID/timer, not UART]
 * Original: COMMON::1c62 (44 bytes)
 * -------------------------------------------------------------------------- */
void periodic_5tick_hid_timeout(void)
{
    g_tmr_shared_bits_hi |= 0x01U; /* bit 0x38 */
    if ((g_hid_mode_flags & 0x10U) != 0U) {
        g_tmr_shared_bits |= 0x80U; /* bit 0x37 */
    }
    tick_hid_hook_9fea();
    if (g_hid_repeat_active != 0U && g_hid_timeout_cnt != 0U) {
        g_hid_timeout_cnt--;
        if (g_hid_timeout_cnt == 0U) {
            g_hid_timeout_flag = 0xffU;
            g_hid_repeat_active = 0U;
        }
    }
}

/* --------------------------------------------------------------------------
 * periodic_1ms_subtask  [MISCLASSIFIED: scheduler/timer, not UART]
 * Original: COMMON::1b93 (172 bytes)
 * Note: Includes compiler jump-table dispatch on g_tick_outer.
 * -------------------------------------------------------------------------- */
void periodic_1ms_subtask(uint8_t skip_sub)
{
    periodic_pre_tick_hook();
    g_tick_div10++;
    if (g_tick_div10 >= 10U) {
        g_tick_div10 = 0U;
    }

    if ((skip_sub == 1U) || ((g_tick_div10 % 5U) != 0U)) {
        return;
    }

    periodic_5tick_hid_timeout();
    g_tick_phase++;
    if ((g_tick_phase & 1U) != 0U) {
        tick_odd_handler_9f60();
        return;
    }

    tick_even_preamble_9fec();
    switch (g_tick_phase) {
    case 2U:
        charger_budget_and_rate_update();
        break;
    case 4U:
        tick_phase4_handler();
        break;
    case 6U:
        tick_phase6_handler();
        break;
    case 8U:
        g_tick_toggle++;
        if ((g_tick_toggle & 1U) != 0U) {
            ec_state_flag_tick();
        } else {
            tick_phase8_even_handler();
        }
        break;
    default:
        g_tick_phase = 0U;
        break;
    }

    if (g_tick_phase != 0U) {
        return;
    }

    g_tick_outer++;
    if ((g_tick_outer & 1U) != 0U) {
        tick_outer_handler_a021();
        return;
    }

    switch (g_tick_outer) {
    case 2U:
    case 12U:
        tick_outer_case2_a022();
        break;
    case 4U:
    case 14U:
        /* bank0:a023 — empty RET hook */
        break;
    case 6U:
    case 16U:
        tick_outer_case4_a024();
        break;
    case 8U:
        /* bank0:a025 -> fan_control_tick (bank0:cc8b) + led_blink_update (bank0:e972) */
        fan_control_tick();
        led_blink_update();
        break;
    case 10U:
        /* bank0:a02b -> fan_rpm_poll_tick (bank0:ccc1) */
        fan_rpm_poll_tick();
        break;
    case 18U:
        /* bank0:a02e — empty RET hook */
        break;
    default:
        /* common:1c49..1c59: wrap 1s outer counter and advance 60s minute counter */
        g_tick_outer = 0U;
        s_tick_minute_cnt++;
        if (s_tick_minute_cnt == 60U) {
            /* bank0:a02f — empty RET hook */
            s_tick_minute_cnt = 0U;
        }
        break;
    }
}

/* --------------------------------------------------------------------------
 * ec_main_loop_dispatch  [MISCLASSIFIED: main loop dispatcher, not UART2 ISR]
 * Original: COMMON::1a37 (288 bytes)
 * Polls shared event bitfields 0x26/0x27 and dispatches host, UART, power,
 * KBC, and HID tasks while any event flag remains pending.
 * -------------------------------------------------------------------------- */
void ec_main_loop_dispatch(void)
{
    while ((g_tmr_shared_bits != 0U) || (g_tmr_shared_bits_hi != 0U)) {
        if ((g_tmr_shared_bits_hi & 0x10U) != 0U) {
            g_tmr_shared_bits_hi &= (uint8_t)~0x10U; /* bit 0x3c */
        }
        if ((g_tmr_shared_bits_hi & 0x20U) != 0U) {
            g_tmr_shared_bits_hi &= (uint8_t)~0x20U; /* bit 0x3d */
        }

        gpio_poll_port_j_alw_pg();

        if ((g_pwr_irq_flags_a != 0U) || (g_pwr_irq_flags_b != 0U)) {
            os_host_cmd_handler();
        }

        if ((g_pwr_init_elapsed != 0UL) &&
            (g_host_evt_suppress_a != 1U) &&
            (g_host_evt_suppress_b != 1U)) {
            ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD | 0x08U);
        }

        if ((g_pwr_init_mask_19 & 0x04U) != 0U) {
            g_pwr_init_mask_19 &= (uint8_t)~0x04U;
            ec_log_printf(0U, (const char *)FMT_UART2_IRQ_TRIG);
        }
        if ((g_pwr_init_mask_19 & 0x40U) != 0U) {
            g_pwr_init_mask_19 &= (uint8_t)~0x40U;
            sanity_cmd_handler();
        }
        if ((g_pwr_init_mask_19 & 0x08U) != 0U) {
            g_pwr_init_mask_19 &= (uint8_t)~0x08U;
            g_log_printf_arg0 = (uint8_t)(((ITE_GPIO_GPDRF & 0x20U) != 0U) ? 1U : 0U);
            ec_log_printf(1U, (const char *)FMT_WU65_GPF5, g_log_printf_arg0);
        }
        if ((g_pwr_flags & 0x80U) != 0U) {
            g_pwr_flags &= (uint8_t)~0x80U;
            g_log_printf_arg0 = g_uart_debug_val;
            ec_log_printf(1U, (const char *)FMT_NORMAL_DEBUG, g_log_printf_arg0);
        }

        if ((g_tmr_shared_bits & 0x02U) != 0U) { /* bit 0x31 */
            g_tmr_shared_bits &= (uint8_t)~0x02U;
            main_loop_resume_hook();
            continue;
        }

        if ((g_tmr_shared_bits & 0x08U) != 0U) { /* bit 0x33 */
            g_tmr_shared_bits &= (uint8_t)~0x08U;
        }
        if ((g_tmr_shared_bits & 0x10U) != 0U) { /* bit 0x34 */
            g_tmr_shared_bits &= (uint8_t)~0x10U;
        }
        if ((g_tmr_shared_bits & 0x20U) != 0U) { /* bit 0x35 */
            g_tmr_shared_bits &= (uint8_t)~0x20U;
            periodic_1ms_subtask(0U);
        }
        if ((g_tmr_shared_bits & 0x80U) != 0U) { /* bit 0x37 */
            uint8_t val = g_uart_heartbeat_cnt;
            g_tmr_shared_bits &= (uint8_t)~0x80U;
            g_uart_heartbeat_cnt = (uint8_t)(val + 1U);
            uart_ring_push_byte(val);
            kbc_periodic_poll();
        }

        hid_log_packet();
        ITE_INTC_IER1 = (uint8_t)(ITE_INTC_IER1 | 0x06U);

        if (g_kbc_delay_cnt != 0U) {
            g_kbc_pending_byte = 0xecU;
            gpio_gpf4_clear_after_read();
        }
        kbc_dispatch_pending_byte(g_kbc_delay_cnt);

        if ((g_tmr_shared_bits_hi & 0x01U) != 0U) { /* bit 0x38 */
            g_tmr_shared_bits_hi &= (uint8_t)~0x01U;
            kbc_timer_tick_handler();
        }
        if ((g_tmr_shared_bits_hi & 0x40U) != 0U) { /* bit 0x3e */
            g_tmr_shared_bits_hi &= (uint8_t)~0x40U;
            smfi_spi_flash_update_wait();
        }
        if ((g_tmr_shared_bits_hi & 0x80U) != 0U) { /* bit 0x3f */
            g_tmr_shared_bits_hi &= (uint8_t)~0x80U;
            main_loop_hook_a033();
        }
        if (g_main_loop_flag_91ee != 0U) {
            g_main_loop_flag_91ee = 0U;
        }
        main_loop_hook_a037();
    }
}
