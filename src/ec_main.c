/*
 * ec_main.c — Reset startup, Keil ?C_INITSEG unpack, and main EC superloop
 *
 * Clean SDCC 4.6.0 (--model-large --std-c99) rewrite of the real firmware
 * entry point `ec_main_entry` (common:0070, 555B across 3 non-contiguous
 * ranges: 0x0070..0x00e4, 0x00ed..0x0131, 0x0200..0x0370).
 *
 * Ghidra artifacts corrected directly against asm/nonmatchings/common/0070_ec_main_entry.s:
 *   - Dropped bogus param_1/param_2 arguments (reset vector takes no params).
 *   - Replaced `cVar4 == '3'` register artifact with the actual return check
 *     against the 0x33 warm flash-boot signature at g_flash_boot_sig (0x0045).
 *   - Resolved every LCALL/LJMP/stub_B* target to its canonical C function.
 *
 * Also covers small boot-only helpers called exclusively from ec_main_entry:
 *   - common:06bf (intc_ier3_enable_bit0, 8B)
 *   - common:06c7 (intc_ier3_enable_bit1, 8B)
 *   - common:072a (boot_irq_enable_072a, 12B)
 *   - common:1d30 (ec_ver_fmt_setup_1d30, 16B)
 *   - common:2988 (early_pin_init_wrap_2988, 4B)
 *   - common:2a0a (early_pin_init_2a0a, 10B)
 *   - bank0:9000  (boot_check_flash_sig, 13B)
 *   - bank0:a03b  (boot_loop_poll_ready, 3B)
 *   - bank0:c801  (early_boot_nop_hook_c801, 9B)
 *   - bank0:c81e  (early_boot_clear_c81e, range 2; calls c801 -> b216 -> a94b)
 *   - bank0:d2f0  (power_reason_clear_counters, 14B)
 */

#include <stdio.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core SFR / SBIT definitions used during reset/startup --- */
SFR_AT(SFR_SP,             0x81);
SFR_AT(SFR_PCON,           0x87);
SFR_AT(SFR_WDT_KEY_F7,     0xf7);

SBIT_AT(SBIT_P1_0,         0x90);
SBIT_AT(SBIT_P1_1,         0x91);
SBIT_AT(SBIT_P1_2,         0x92);

#define IRAM_BYTE(addr)           (*(__idata volatile uint8_t *)(addr))
#define IRAM_EARLY_SLOT_08        IRAM_BYTE(0x08)
#define IRAM_SLEEP_GUARD_26       IRAM_BYTE(0x26)
#define IRAM_SLEEP_GUARD_27       IRAM_BYTE(0x27)

#define XDATA_BOOT_CLEAR_BASE     0x8000U
#define XDATA_BOOT_CLEAR_LEN      0x1800U /* 6144 bytes: 0x8000..0x97ff */
#define C_INITSEG_TABLE_ADDR      0x0736U

/* --- ROM format strings and build IDs patched into g_ec_version_str --- */
#define FMT_EC_VER_HEX6           CODE_ARR(char, 0x1cbe)
#define FMT_EC_BOOT_BANNER        CODE_ARR(char, 0x1cc2)
#define STR_EC_BOOT_TAG_A         CODE_ARR(char, 0x1cd9)
#define STR_EC_BOOT_TAG_B         CODE_ARR(char, 0x1ce5)
#define EC_BUILD_ID_HI            0x007e90edUL
#define EC_BUILD_ID_LO            0x004de22cUL

/* --- Canonical external declarations across EC modules --- */
extern void disable_global_irqs(void);                                /* common:06b5 (ec_misc.c) */
extern void enable_global_irqs(void);                                 /* common:06bc (ec_misc.c) */
extern void ec_timers01_init(void);                                   /* common:27c1 (ec_misc.c) */
extern void ec_early_init(void);                                      /* common:28cf (ec_misc.c) */
extern void ec_ram_zero_init(void);                                   /* common:28e1 (ec_misc.c) */
extern uint8_t ec_any_flag_active(void);                              /* bank0:be39  (ec_misc.c) */

extern void boot_pre_ram_init_hook(void);                             /* bank0:c749  (ec_stubs.c) */
extern void boot_post_ram_init_hook(void);                            /* bank0:c74a  (ec_stubs.c) */
extern void boot_irq_post_hook_ec70(void);                            /* bank0:ec70  (ec_stubs.c) */

extern void ite_intc_init(void);                                      /* common:06cf (intc_gctrl.c) */
extern void gctrl_save_and_clear_rsts(void);                          /* bank0:a91f  (intc_gctrl.c) */

extern void power_early_clear_state(void);                            /* bank0:b216  (power.c) */
extern void power_early_hw_init(void);                                /* bank0:c74b  (power.c) */
extern uint32_t ec_backup_get_power_off_reason(void);                 /* bank1:c2cc  (power.c) */
extern void check_power_on_reason(void);                              /* bank0:d34f  (power.c) */

extern void ec_main_loop_dispatch(void);                              /* common:1a37 (uart_log.c) */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);      /* bank0:ca02  (uart_log.c) */

extern void ext_flash_find_mem_cfg(void) BANKED;                             /* bank1:b246  (flash_smfi.c) */
extern void ext_flash_update_board_id(uint8_t cur_id,
                                      uint8_t flash_id,
                                      uint8_t method) BANKED;                /* bank1:b293  (flash_smfi.c) */

extern uint8_t ioexp_check_present(void) BANKED;                             /* bank1:ae91  (gpio.c) */
extern void pca9535_init_defaults(void) BANKED;                              /* bank1:ae2d  (gpio.c) */
extern uint8_t pca9535_read_board_id(void) BANKED;                           /* bank1:aec5  (gpio.c) */
extern void gpio_enable_port_c_outputs(void) BANKED;                         /* bank1:cf6e  (gpio.c) */

extern void rSCM3218_reg(void) BANKED;                                       /* bank1:bee1  (battery.c) */

extern void pd_init_port(uint8_t port_addr) BANKED;                          /* bank1:9d35  (pd.c) */
extern void pd_read_ic_status_and_ver(uint8_t port_addr,
                                      uint8_t port_idx) BANKED;              /* bank1:9c8d  (pd.c) */

/* --- Interrupt service routine prototypes (generate IVT at 0x0000..0x002D) --- */
extern void isr_timer0(void) INTERRUPT(1) USING_BANK(2);              /* common:0598 (timers.c) */
extern void isr_ext1_intc(void) INTERRUPT(2) USING_BANK(2);           /* common:05f6 (intc_gctrl.c) */
extern void isr_timer1(void) INTERRUPT(3) USING_BANK(2);              /* common:065f (timers.c) */
extern void isr_uart0_clear_flags(void) INTERRUPT(4);                 /* common:0687 (uart_log.c) */
extern void isr_timer2(void) INTERRUPT(5) USING_BANK(2);              /* common:0692 (timers.c) */

/* --------------------------------------------------------------------------
 * early_pin_init_2a0a
 * Original: common:2a0a (10B; also wrapped by common:2988)
 * Initializes early debug/status slot IRAM[0x08] and P1.0..P1.2 outputs.
 * -------------------------------------------------------------------------- */
static void early_pin_init_2a0a(void)
{
    IRAM_EARLY_SLOT_08 = 0x0aU;
    SBIT_P1_0 = 1;
    SBIT_P1_1 = 0;
    SBIT_P1_2 = 0;
}

/* --------------------------------------------------------------------------
 * boot_check_flash_sig
 * Original: bank0:9000 (13B)
 * Returns 0x33 if warm flash-boot signature is latched at XDATA 0x0045.
 * -------------------------------------------------------------------------- */
static uint8_t boot_check_flash_sig(void)
{
    return (g_flash_boot_sig == 0x33U) ? 0x33U : 0x00U;
}

/* --------------------------------------------------------------------------
 * early_boot_clear_c81e
 * Original: bank0:c81e (range 2: 6B) -> c801 (9B) -> b216 (40B) -> a94b (27B)
 * Executes the warm-boot 8-NOP settle hook, clears early boot state bytes,
 * and initializes g_early_boot_flags[0..5] = 1 via power_early_clear_state().
 * -------------------------------------------------------------------------- */
static void early_boot_clear_c81e(void)
{
    NOP(); NOP(); NOP(); NOP();
    NOP(); NOP(); NOP(); NOP();
    power_early_clear_state();
}

/* --------------------------------------------------------------------------
 * boot_irq_enable_072a
 * Original: common:072a (12B)
 * Calls enable_global_irqs (06bc), sets IER3.0 (06bf) & IER3.1 (06c7),
 * and tail-calls empty RET hook bank0:ec70.
 * -------------------------------------------------------------------------- */
static void boot_irq_enable_072a(void)
{
    enable_global_irqs();
    ITE_INTC_IER3 |= 0x01U;
    ITE_INTC_IER3 |= 0x02U;
    boot_irq_post_hook_ec70();
}

/* --------------------------------------------------------------------------
 * power_reason_clear_counters
 * Original: bank0:d2f0 (14B)
 * Clears the two 16-bit boot countdown/reason words at 0x9248 and 0x924b.
 * -------------------------------------------------------------------------- */
static void power_reason_clear_counters(void)
{
    g_tmr0_countdown_a = 0U;
    g_tmr0_countdown_b = 0U;
}

/* --------------------------------------------------------------------------
 * boot_loop_poll_ready
 * Original: bank0:a03b (3B)
 * Always returns 0xff to allow the main superloop tick to dispatch.
 * -------------------------------------------------------------------------- */
static uint8_t boot_loop_poll_ready(void)
{
    return 0xffU;
}

/* --------------------------------------------------------------------------
 * keil_c_initseg_unpack
 * Original: common:00b5..00e4 & common:00ed..0130
 * Interprets the Keil C51 ?C_INITSEG record stream rooted at CODE 0x0736:
 *   mode 0x00: IDATA copy  (1-byte addr, N data bytes)
 *   mode 0x40: PDATA copy  (1-byte addr, N data bytes)
 *   mode 0x80: XDATA copy  (2-byte BE addr, N data bytes)
 *   mode 0xc0: BIT init    (N bytes: bit[7]=val, bits[6:3]=byte-0x20, bits[2:0]=bit)
 * Length uses 6 bits normally, or 13 bits when header bit 5 (0x20) is set.
 * -------------------------------------------------------------------------- */
static void keil_c_initseg_unpack(const __code uint8_t *tbl)
{
    const __code uint8_t *p = tbl;

    for (;;) {
        uint8_t hdr = *p++;
        uint8_t mode;
        uint16_t count;
        uint16_t i;

        if (hdr == 0U) {
            break;
        }

        if ((hdr & 0x20U) != 0U) {
            count = (uint16_t)(((uint16_t)(hdr & 0x1fU) << 8) | *p++);
        } else {
            count = (uint16_t)(hdr & 0x3fU);
            if (count == 0U) {
                count = 256U;
            }
        }

        mode = (uint8_t)(hdr & 0xc0U);
        if (mode == 0x00U || mode == 0x40U) {
            uint8_t dst = *p++;
            for (i = 0U; i < count; i++) {
                uint8_t val = *p++;
                if (mode == 0x00U) {
                    IRAM_BYTE((uint8_t)(dst + i)) = val;
                } else {
                    XDATA_REG(uint8_t, (uint16_t)((uint8_t)(dst + i))) = val;
                }
            }
        } else if (mode == 0xc0U) {
            for (i = 0U; i < count; i++) {
                uint8_t rec = *p++;
                uint8_t byte_addr = (uint8_t)(0x20U | ((rec >> 3) & 0x0fU));
                uint8_t mask = (uint8_t)(1U << (rec & 0x07U));
                if ((rec & 0x80U) != 0U) {
                    IRAM_BYTE(byte_addr) |= mask;
                } else {
                    IRAM_BYTE(byte_addr) &= (uint8_t)~mask;
                }
            }
        } else {
            uint16_t xdst = (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
            p += 2;
            for (i = 0U; i < count; i++) {
                XDATA_REG(uint8_t, (uint16_t)(xdst + i)) = *p++;
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * ec_main_entry
 * Original: common:0070 (555B across 3 ranges: 0070, 00ed, 0200)
 * Full reset startup, ?C_INITSEG unpack, board-ID/PD init, and superloop.
 * -------------------------------------------------------------------------- */
void ec_main_entry(void)
{
    uint16_t i;
    uint8_t iram_idx;

    /* --- Range 1 (0x0070..0x00b1): RAM clear & early SMFI/GCTRL setup --- */
    for (iram_idx = 0xffU; iram_idx != 0U; iram_idx--) {
        IRAM_BYTE(iram_idx) = 0U;
    }

    for (i = 0U; i < XDATA_BOOT_CLEAR_LEN; i++) {
        XDATA_REG(uint8_t, (uint16_t)(XDATA_BOOT_CLEAR_BASE + i)) = 0U;
    }

    SFR_SP = 0xc0U;
    ITE_SMFI_FPCFG = 0x3fU;
    ITE_SMFI_1005 |= 0x80U;

    early_pin_init_2a0a();
    boot_pre_ram_init_hook();
    ec_ram_zero_init();
    boot_post_ram_init_hook();

    g_gctrl_rsts_saved = ITE_GCTRL_RSTS;
    gctrl_save_and_clear_rsts();

    /* --- Range 2 (0x00ed..0x0130, 0x00b2..0x00e3): Keil ?C_INITSEG unpack --- */
    keil_c_initseg_unpack(CODE_ARR(uint8_t, C_INITSEG_TABLE_ADDR));

    /* --- Range 3 (0x0200..0x0370): Firmware entry & main superloop --- */
    disable_global_irqs();
    SFR_SP = 0xc0U;
    early_pin_init_2a0a();
    gctrl_save_and_clear_rsts();

    if (boot_check_flash_sig() == 0x33U) {
        ITE_SMFI_FBCFG &= (uint8_t)~0x80U;
        NOP(); SFR_WDT_KEY_F7 = 0x01U;
        NOP(); SFR_WDT_KEY_F7 = 0x01U;
        NOP(); SFR_WDT_KEY_F7 = 0x01U;
        NOP(); SFR_WDT_KEY_F7 = 0x01U;
        NOP(); NOP();
        g_flash_boot_sig = 0U;
        early_boot_clear_c81e();
        ec_timers01_init();
        boot_irq_enable_072a();
    } else {
        ec_early_init();
        power_early_hw_init();
        ite_intc_init();
    }

    /* Format 12-hex-digit build suffix into g_ec_version_str ("EC V1.13-...") */
    (void)sprintf(&g_ec_version_str[9],  FMT_EC_VER_HEX6, EC_BUILD_ID_HI);
    (void)sprintf(&g_ec_version_str[15], FMT_EC_VER_HEX6, EC_BUILD_ID_LO);
    ec_log_printf(1U, FMT_EC_BOOT_BANNER,
                  STR_EC_BOOT_TAG_A, STR_EC_BOOT_TAG_B, g_ec_version_str);

    ext_flash_find_mem_cfg();
    g_board_id_checked = ioexp_check_present();
    g_board_id_checked = 1U;

    g_board_id_dbg_flash   = g_board_id_in_flash;
    g_board_id_dbg_mem_cfg = g_mem_cfg_found;
    g_board_id_dbg_checked = g_board_id_checked;
    g_board_id_upd_marker  = 0U;
    g_board_id_encoded     = 0U;

    if (g_mem_cfg_found == 1U && g_board_id_checked == 1U) {
        pca9535_init_defaults();
        (void)pca9535_read_board_id();
        if (g_board_id_cur != g_board_id_in_flash) {
            ext_flash_update_board_id(g_board_id_cur,
                                      g_board_id_in_flash,
                                      g_board_id_method);
            g_board_id_dbg_stage  = 0x0dU;
            g_board_id_upd_flag   = 0x05U;
            g_board_id_upd_marker = 0xaaU;
            ITE_SMFI_FLHCTRL3 |= 0x01U;
        }
    }

    (void)ec_backup_get_power_off_reason();
    power_reason_clear_counters();
    check_power_on_reason();
    gpio_enable_port_c_outputs();
    rSCM3218_reg();

    if ((ITE_SMFI_FLHCTRL3 & 0x80U) != 0U) {
        ITE_SMFI_FLHCTRL3 |= 0x80U;
    }
    ITE_SMFI_FLHCTRL3 |= 0x01U;

    pd_init_port(0xceU);
    pd_init_port(0xd0U);
    pd_read_ic_status_and_ver(0xceU, 0U);
    g_pd_fw_ver_p2 = 0U;

    for (;;) {
        if (boot_loop_poll_ready() != 0xffU) {
            continue;
        }
        ec_main_loop_dispatch();
        boot_irq_enable_072a();
        NOP(); NOP(); NOP(); NOP();
        if (IRAM_SLEEP_GUARD_26 == 0U &&
            IRAM_SLEEP_GUARD_27 == 0U &&
            ec_any_flag_active() == 0U) {
            SFR_PCON = 0x01U;
        }
    }
}

void main(void)
{
    ec_main_entry();
}
