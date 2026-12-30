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

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core SFR / SBIT definitions used during reset/startup --- */
SFR_AT(SFR_PCON,           0x87);
SFR_AT(SFR_WDT_KEY_F7,     0xf7);

SBIT_AT(SBIT_P1_0,         0x90);
SBIT_AT(SBIT_P1_1,         0x91);
SBIT_AT(SBIT_P1_2,         0x92);
SBIT_AT(SBIT_EA,           0xaf);

/* Bank shadow byte defined in src/ite_bank.asm (DSEG, GSINIT -> 0x01) */
extern volatile __data uint8_t g_ite_cur_bank;

#define XDATA_BOOT_CLEAR_BASE     0x8000U
#define XDATA_BOOT_CLEAR_LEN      0x1800U /* 6144 bytes: 0x8000..0x97ff */

/* --- ROM format strings and build IDs patched into g_ec_version_str --- */
#define FMT_EC_VER_HEX6           "%lx"
#define FMT_EC_BOOT_BANNER        "Build at: %s, %s, %s.\n"
#define STR_EC_BOOT_TAG_A         "Sep 15 2025"
#define STR_EC_BOOT_TAG_B         "16:19:35"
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
extern int ec_format_str(char *dst, uint8_t max_len,
                         const char *fmt, ...);                       /* (uart_log.c) */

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
 * __sdcc_external_startup
 * Invoked by SDCC CRT0 in GSINIT2 (after SP setup, before XINIT/RAMCLEAR/
 * XRAMCLEAR). Disables global IRQs, enables IT5570E SMFI/XRAM early config,
 * and initializes P1[2:0] = 0b001 (BANK0). Returns 0 so SDCC runs normal
 * XINIT/RAMCLEAR/XRAMCLEAR/GSINIT (which re-initializes g_ite_cur_bank = 1).
 * -------------------------------------------------------------------------- */
unsigned char __sdcc_external_startup(void)
{
    SBIT_EA = 0;
    ITE_SMFI_FPCFG = 0x3fU;
    ITE_SMFI_1005 |= 0x80U;
    SBIT_P1_0 = 1;
    SBIT_P1_1 = 0;
    SBIT_P1_2 = 0;
    g_ite_cur_bank = 0x01U;
    return 0U;
}

/* --------------------------------------------------------------------------
 * early_pin_init_2a0a
 * Original: common:2a0a (10B; also wrapped by common:2988)
 * Initializes early debug/status slot IRAM[0x08], P1.0..P1.2 outputs,
 * and the ite_bank.asm software bank shadow (also synced on warm boot).
 * -------------------------------------------------------------------------- */
static void early_pin_init_2a0a(void)
{
    g_iram_early_slot_08 = 0x0aU;
    SBIT_P1_0 = 1;
    SBIT_P1_1 = 0;
    SBIT_P1_2 = 0;
    g_ite_cur_bank = 0x01U;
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
 * ec_init_xdata_defaults
 * Verified C replacement for Keil ?C_INITSEG (ec_fw.bin 0x0736..0x09e1:
 * 81 XDATA-only entries, 57 zero-filled + 24 non-zero; 0 IDATA/PDATA/BIT).
 * Runs after XDATA 0x8000..0x97FF zero-clear so only non-zero blocks need
 * copying into XDATA.
 * -------------------------------------------------------------------------- */
static const __code uint8_t s_init_ec_version_str[22] =
    "EC V1.13-0123456789AB";

static const __code uint8_t s_init_pwr_reason_names[48] = {
    'A', 'C', 0,   0,   0,   0,   0, 0,
    'D', 'C', 0,   0,   0,   0,   0, 0,
    'A', 'C', '_', 'L', 'I', 'D', 0, 0,
    'D', 'C', '_', 'L', 'I', 'D', 0, 0,
    'A', 'C', '_', 'D', 'C', 0,   0, 0,
    'u', 'n', 'k', 'n', 'o', 'w', 0, 0
};

static const __code uint8_t s_init_fan_temp_hi[7] = {
    0x00U, 0x28U, 0x32U, 0x3cU, 0x41U, 0x48U, 0xc8U
};

static const __code uint8_t s_init_fan_temp_lo[7] = {
    0x00U, 0x19U, 0x2eU, 0x38U, 0x3eU, 0x43U, 0xc8U
};

static const __code uint8_t s_init_tstate_tbl[21] = {
    0x00U, 0x00U, 0x00U,
    0x01U, 0x00U, 0x00U,
    0x02U, 0x28U, 0x16U,
    0x03U, 0x3cU, 0x1dU,
    0x04U, 0x50U, 0x23U,
    0x05U, 0x5aU, 0x26U,
    0x06U, 0x64U, 0x29U
};

static const __code uint8_t s_init_fan_mode_names[60] = {
    'm', 'a', 'n', 'u', 'a', 'l', 0,   0,   0,   0,   0,   0,
    'a', 'u', 't', 'o', 0,   0,   0,   0,   0,   0,   0,   0,
    'm', 'u', 't', 'e', 0,   0,   0,   0,   0,   0,   0,   0,
    'n', 'o', 'r', 'm', 'a', 'l', 0,   0,   0,   0,   0,   0,
    'p', 'e', 'r', 'f', 'o', 'r', 'm', 'a', 'n', 'c', 'e', 0
};

static const __code uint8_t s_init_gpio_port_letters[11] = {
    'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'M'
};

static const __code uint8_t s_init_os_wgpio_allowlist[7] = {
    0x13U, 0x16U, 0x23U, 0x24U, 0x48U, 0x4aU, 0x55U
};

static const __code uint8_t s_init_pmic_tbl_95ab[92] = {
    0x00U, 0x0fU, 0x0fU, 0x0eU, 0x01U, 0x66U, 0x66U, 0x66U,
    0x02U, 0x00U, 0x00U, 0xc0U, 0x03U, 0x00U, 0x00U, 0x08U,
    0x04U, 0x50U, 0x50U, 0x50U, 0x05U, 0x34U, 0x34U, 0x34U,
    0x0aU, 0xc0U, 0x00U, 0xc0U, 0x0bU, 0x3cU, 0x00U, 0x3cU,
    0x0cU, 0x00U, 0x00U, 0x00U, 0x0dU, 0x25U, 0x25U, 0x25U,
    0x0eU, 0x00U, 0x00U, 0x00U, 0x0fU, 0x65U, 0x65U, 0x65U,
    0x20U, 0x04U, 0x04U, 0x04U, 0x24U, 0x00U, 0x00U, 0x00U,
    0x25U, 0x65U, 0x65U, 0x65U, 0x30U, 0x11U, 0x11U, 0x11U,
    0x31U, 0x02U, 0x02U, 0x02U, 0x32U, 0x17U, 0x17U, 0x17U,
    0x33U, 0x02U, 0x02U, 0x02U, 0x36U, 0x62U, 0x62U, 0x62U,
    0x37U, 0xdaU, 0xdeU, 0xdaU, 0x38U, 0x2cU, 0x2cU, 0x2cU,
    0x39U, 0x81U, 0x81U, 0x81U
};

static void xdata_copy_from_code(uint16_t dst, const __code uint8_t *src, uint8_t len)
{
    uint8_t i;

    for (i = 0U; i < len; i++) {
        XDATA_REG(uint8_t, (uint16_t)(dst + i)) = src[i];
    }
}

static void ec_init_xdata_defaults(void)
{
    xdata_copy_from_code(0x9109U, s_init_ec_version_str,    22U);
    XDATA_REG(uint8_t, 0x9241U) = 0x05U; /* g_pwr_state_prev */
    xdata_copy_from_code(0x924dU, s_init_pwr_reason_names,  48U);
    XDATA_REG(uint8_t, 0x9322U) = 0x64U; /* g_ec_cmd_param_931e[4] */
    XDATA_REG(uint8_t, 0x9323U) = 0x01U; /* g_ec_cmd_ctrl_9323 */
    XDATA_REG(uint8_t, 0x93a6U) = 0x01U; /* g_fan_mode_prev */
    XDATA_REG(uint8_t, 0x93a7U) = 0x01U; /* g_fan_mode_curr */
    xdata_copy_from_code(0x93c0U, s_init_fan_temp_hi,        7U);
    xdata_copy_from_code(0x93c7U, s_init_fan_temp_lo,        7U);
    xdata_copy_from_code(0x93ceU, s_init_tstate_tbl,        21U);
    xdata_copy_from_code(0x93e4U, s_init_fan_mode_names,    60U);
    XDATA_REG(uint8_t, 0x9420U) = 0xffU; /* g_led_state_curr */
    XDATA_REG(uint8_t, 0x9421U) = 0xffU; /* g_led_state_prev */
    g_pd_pdo_curr_raw     = 0x002cU; /* 0x950c..0x950d (Keil BE: 00 2c) */
    g_pd_pdo_min_volt_raw = 0x0091U; /* 0x950e..0x950f (Keil BE: 00 91) */
    g_pd_pdo_max_volt_raw = 0x0011U; /* 0x9510..0x9511 (Keil BE: 00 11) */
    g_pd_pdo_type_tmp     = 0x37U;   /* 0x9512 */
    xdata_copy_from_code(0x9531U, s_init_gpio_port_letters, 11U);
    XDATA_REG(uint8_t, 0x9559U) = 0xffU; /* g_board_id_in_flash */
    XDATA_REG(uint8_t, 0x955aU) = 0xffU; /* g_board_id_method */
    g_ext_flash_hdr_addr        = 0x00100000UL; /* 0x955d..0x9560 (Keil BE: 00 10 00 00) */
    XDATA_REG(uint8_t, 0x9565U) = 0x3fU;
    XDATA_REG(uint8_t, 0x9566U) = 0x06U; /* g_pca9535_port1_cfg */
    XDATA_REG(uint8_t, 0x9567U) = 0xffU; /* g_bat_rsoc_prev */
    g_pvt_temp_cached           = 0x1900U; /* 0x9590..0x9591: 25.0 deg C Q8.8 (Keil BE: 19 00) */
    xdata_copy_from_code(0x9595U, s_init_os_wgpio_allowlist, 7U);
    xdata_copy_from_code(0x95abU, s_init_pmic_tbl_95ab,     92U);
}

/* --------------------------------------------------------------------------
 * ec_warm_boot_entry
 * Original: common:0200..0370 (Range 3 of ec_main_entry)
 * Warm-boot re-entry point targeted by flash_boot_jump_entry() after SPI
 * flash updates (preserving g_flash_boot_sig == 0x33 at XDATA 0x0045) and
 * also entered at the end of cold reset in ec_main_entry().
 *
 * Banking safety: lives in unbanked COMMON; immediately disables global IRQs
 * and sets P1[2:0] = 0b001 (BANK0) via early_pin_init_2a0a() before any
 * __sdcc_banked_call occurs.
 * -------------------------------------------------------------------------- */
void ec_warm_boot_entry(void)
{
    disable_global_irqs();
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
    (void)ec_format_str(&g_ec_version_str[9],  7U, FMT_EC_VER_HEX6, EC_BUILD_ID_HI);
    (void)ec_format_str(&g_ec_version_str[15], 7U, FMT_EC_VER_HEX6, EC_BUILD_ID_LO);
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
        if (g_tmr_shared_bits == 0U &&
            g_tmr_shared_bits_hi == 0U &&
            ec_any_flag_active() == 0U) {
            SFR_PCON = 0x01U;
        }
    }
}

/* --------------------------------------------------------------------------
 * ec_main_entry
 * Original: common:0070 (Ranges 1 & 2: 0070..00e4, 00ed..0131 -> ec_warm_boot_entry)
 * Full reset startup, XDATA default init, then enters ec_warm_boot_entry().
 * Note: SDCC crt0 initializes SP, DSEG, BSEG, and XSEG (0x8A00..0x8DFF,
 * XISEG == 0 B) before main(), so we never wipe IRAM or overwrite SP.
 * The 0x8000..0x97FF zero loop below re-zeroes XSEG cleanly (no non-zero
 * XSEG state exists before this loop) and is bypassed on warm boot.
 * -------------------------------------------------------------------------- */
void ec_main_entry(void)
{
    uint16_t i;

    /* --- Range 1 (0x0070..0x00b1): XDATA clear & early SMFI/GCTRL setup --- */
    for (i = 0U; i < XDATA_BOOT_CLEAR_LEN; i++) {
        XDATA_REG(uint8_t, (uint16_t)(XDATA_BOOT_CLEAR_BASE + i)) = 0U;
    }

    ITE_SMFI_FPCFG = 0x3fU;
    ITE_SMFI_1005 |= 0x80U;

    early_pin_init_2a0a();
    boot_pre_ram_init_hook();
    ec_ram_zero_init();
    boot_post_ram_init_hook();

    g_gctrl_rsts_saved = ITE_GCTRL_RSTS;
    gctrl_save_and_clear_rsts();

    /* --- Range 2 (0x00ed..0x0130): Verified XDATA defaults (replaces ?C_INITSEG) --- */
    ec_init_xdata_defaults();

    /* --- Range 3 (0x0200..0x0370): Warm/cold boot entry & main superloop --- */
    ec_warm_boot_entry();
}

void main(void)
{
    ec_main_entry();
}
