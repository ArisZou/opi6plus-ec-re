/*
 * power.c - Power sequencing, boot initialization, S0/STR/SD/G3 transitions,
 * backup flash register sync, EC reset, and status LED update logic.
 *
 * Accounts for 64 of 65 entries grouped under "power" in tools/subsystem_map.json:
 *   - Core routines rewritten below (including Keil C51 outlined fragments
 *     absorbed back into their parent functions).
 *   - COMMON::73d3 is MISCLASSIFIED under "power"; it is the Keil C51 runtime
 *     helper for generic-pointer byte addition (*ptr += val) and belongs in
 *     keil_runtime.c.
 *   - BANK0::d774 is a 6-byte trampoline into the Keil C51 runtime helper for
 *     generic-pointer 16-bit stores (COMMON::755e), absorbed inline below.
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void disable_global_irqs(void);
extern void enable_global_irqs(void);
extern void timer1_delay_ms(uint16_t ms);
extern void busy_wait_nop_loops(uint16_t loops);

extern void ite_wuc_enable_pin(uint8_t pin_idx, uint8_t edge_mode, uint8_t intc_en) BANKED;
extern void smbus_slave_ab_init(uint8_t sub_a, uint8_t sub_b, uint8_t addr_a1, uint8_t addr_a2, uint8_t addr_b1, uint8_t addr_b2) BANKED;
extern void uart2_init(void);
extern void ite_adc_init(void) BANKED;
extern void fan0_pwm_init(void) BANKED;
extern void fan1_pwm_init(void) BANKED;
extern void fan_control_update(void) BANKED;
extern void gpio_config_gcr_mux_cbc9(void) BANKED;
extern void charger_sc8886_init(void) BANKED;
extern void bat_poll_status_and_protect(void) BANKED;
extern void bat_refresh_static_info(void) BANKED;
extern uint8_t bat_read_rsoc(void) BANKED;
extern uint8_t rPMIC15475_byte(uint8_t reg, uint8_t *out_val) BANKED;
extern uint8_t rPMIC25475_byte(uint8_t reg, uint8_t *out_val) BANKED;
extern void charge_mode_periodic(void) BANKED;
extern void timer2_hw_stop(void);
extern void ite_etwd_watchdog_init(uint32_t timeout_ms);
extern void smfi_set_mode_flag(uint8_t mode) BANKED;
extern uint8_t flash_backup_read_byte(uint8_t bank, uint8_t mid, uint8_t low);
extern void flash_backup_write_byte(uint8_t bank, uint8_t mid, uint8_t low, uint8_t val);
extern uint8_t flash_backup_erase_sector(uint8_t bank, uint8_t mid, uint8_t low);
extern void early_boot_state_init(void);
extern void OS_WGPIO(uint8_t pin_id, uint8_t value) BANKED;
extern void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) BANKED;

/* Cross-bank power sequence step targets (BANK1 gpio.c, BANK2 pmic.c & battery.c) */
extern uint8_t gpio_stage_check_alw_pg_a4(void) BANKED;
extern uint8_t gpio_stage_board_id_check_a5(void) BANKED;
extern uint8_t gpio_stage_mark_a7(void) BANKED;
extern uint8_t gpio_stage_check_slp3_slp5_a8(void) BANKED;
extern uint8_t gpio_stage_check_s0_pg_ad(void) BANKED;
extern uint8_t gpio_stage_mark_b0(void) BANKED;
extern uint8_t gpio_stage_check_alw_pg_d4(void) BANKED;
extern uint8_t gpio_stage_board_id_check_d6(void) BANKED;
extern uint8_t gpio_stage_pulse_seq_d7(void) BANKED;
extern uint8_t gpio_stage_check_slp3_slp5_d8(void) BANKED;
extern uint8_t gpio_stage_assert_j7_d0_d9(void) BANKED;
extern uint8_t gpio_stage_check_s0_pg_dc(void) BANKED;
extern uint8_t enter_charge_mode(void) BANKED;
extern uint8_t pmic_set_stage_ab(void) BANKED;
extern uint8_t pmic_update_sku_enter_s0(void) BANKED;
extern uint8_t pmic_update_sku_exit_s0(void) BANKED;
extern uint8_t pmic_enable_rails_ok_d13a(void) BANKED;

/* --- Forward declarations (within power.c) --- */
void cix_function_init(void);
void led_blink_update(void);
void power_set_fw_version_bytes(void);

/* --- Subsystem constants --- */
#define INIT_GPIO_TBL_LEN          107U  /* 0x6b */
#define INIT_SYS_TBL_LEN           36U   /* 0x24 */
#define INIT_SMB_A_TBL_LEN         38U   /* 0x26 */
#define INIT_SMB_B_TBL_LEN         18U   /* 0x12 */

#define PWR_SEQ_AC_COUNT           14U   /* 0x54 / 6 */
#define PWR_SEQ_DC_COUNT           13U   /* 0x4e / 6 */
#define PWR_SEQ_G3_TO_S0_COUNT     11U   /* 0x42 / 6 */

#define PWR_SEQ_POLL_DIV           50U   /* 0x32 */
#define PWR_SEQ_HOLD_MAX           0xa8c0U

#define GPDRB_AC_IN_N              0x01U /* 0 = AC present */
#define GPDRB_DC_IN_N              0x04U /* 0 = DC present */
#define GPDRB_PWR_BTN_N            0x08U /* 0 = power button pressed */
#define GPDRB_SELF_SHDN_N          0x10U
#define GPDRH_DRAM_PWR_OK          0x40U
#define GPDRH_RAIL_EN_BIT5         0x20U
#define GPDRH_SLP_STATE_BIT7       0x80U
#define GPDRH_S0_LED_GATE          0x10U
#define GPDRH_SHUTDOWN_BIT3        0x08U
#define GPDRD_RAIL_EN_BIT7         0x80U
#define GPDRD_SHUTDOWN_BIT0        0x01U
#define GPDRJ_SHUTDOWN_BIT7        0x80U
#define GPDRJ_DC_CHK_BIT4          0x10U
#define GPDRA_PWR_LED_BIT1         0x02U
#define GPDRA_CHG_LED_BIT3         0x08U

#define PWR_FLAG_BOOT_DONE         0x01U
#define PWR_FLAG_G3_RESUME_REQ     0x02U
#define PWR_FLAG_STR_ACTIVE        0x04U

#define PWR_INIT_FLAG_AC           0x01U
#define PWR_INIT_FLAG_DC           0x02U

#define BACKUP_FLASH_ADDR_HI       0x01U
#define BACKUP_FLASH_ADDR_MID      0xfcU
#define BACKUP_FLASH_ADDR_BASE     0xfbU
#define BACKUP_BYTES_LEN           5U

/* --------------------------------------------------------------------------
 * apply_reg_init_table
 * Helper for BANK0::9f69 (with 9fb0), BANK0::c76b, BANK0::c78a, BANK0::c7a9
 * (with c824 and c83a).
 * -------------------------------------------------------------------------- */
static const __code reg_init_entry_t g_init_gpio_tbl[107] = {
    { 0x16U, 0x00U, 0x06U },
    { 0x16U, 0xf1U, 0x00U },
    { 0x16U, 0x01U, 0x00U },
    { 0x16U, 0x02U, 0x10U },
    { 0x16U, 0x03U, 0x28U },
    { 0x16U, 0x04U, 0x00U },
    { 0x16U, 0x05U, 0x04U },
    { 0x16U, 0x06U, 0x00U },
    { 0x16U, 0x07U, 0x00U },
    { 0x16U, 0x08U, 0x28U },
    { 0x16U, 0x09U, 0x40U },
    { 0x16U, 0x0aU, 0x04U },
    { 0x16U, 0x0dU, 0x00U },
    { 0x16U, 0x71U, 0x00U },
    { 0x16U, 0x72U, 0x00U },
    { 0x16U, 0x74U, 0x00U },
    { 0x16U, 0x75U, 0x08U },
    { 0x16U, 0x76U, 0x00U },
    { 0x16U, 0x78U, 0x00U },
    { 0x16U, 0x7aU, 0x00U },
    { 0x16U, 0x10U, 0x00U },
    { 0x16U, 0x11U, 0x40U },
    { 0x16U, 0x12U, 0x00U },
    { 0x16U, 0x13U, 0x40U },
    { 0x16U, 0x14U, 0x00U },
    { 0x16U, 0x15U, 0x00U },
    { 0x16U, 0x16U, 0x84U },
    { 0x16U, 0x17U, 0x40U },
    { 0x16U, 0x18U, 0x80U },
    { 0x16U, 0x19U, 0x80U },
    { 0x16U, 0x1aU, 0x80U },
    { 0x16U, 0x1bU, 0x80U },
    { 0x16U, 0x1cU, 0x40U },
    { 0x16U, 0x1dU, 0x84U },
    { 0x16U, 0x1eU, 0x40U },
    { 0x16U, 0x1fU, 0x80U },
    { 0x16U, 0x20U, 0x40U },
    { 0x16U, 0x21U, 0x00U },
    { 0x16U, 0x22U, 0x00U },
    { 0x16U, 0x23U, 0x40U },
    { 0x16U, 0x24U, 0x80U },
    { 0x16U, 0x25U, 0x40U },
    { 0x16U, 0x26U, 0x40U },
    { 0x16U, 0x27U, 0x00U },
    { 0x16U, 0x28U, 0x40U },
    { 0x16U, 0x29U, 0x84U },
    { 0x16U, 0x2aU, 0x40U },
    { 0x16U, 0x2bU, 0x40U },
    { 0x16U, 0x2cU, 0x84U },
    { 0x16U, 0x2dU, 0x80U },
    { 0x16U, 0x2eU, 0x00U },
    { 0x16U, 0x2fU, 0x40U },
    { 0x16U, 0x30U, 0x00U },
    { 0x16U, 0x31U, 0x80U },
    { 0x16U, 0x32U, 0x40U },
    { 0x16U, 0x33U, 0x40U },
    { 0x16U, 0x34U, 0x40U },
    { 0x16U, 0x35U, 0x40U },
    { 0x16U, 0x36U, 0x00U },
    { 0x16U, 0x37U, 0x00U },
    { 0x16U, 0x38U, 0x80U },
    { 0x16U, 0x39U, 0x80U },
    { 0x16U, 0x3aU, 0x00U },
    { 0x16U, 0x3bU, 0x00U },
    { 0x16U, 0x3cU, 0x40U },
    { 0x16U, 0x3dU, 0x84U },
    { 0x16U, 0x3eU, 0x00U },
    { 0x16U, 0x3fU, 0x00U },
    { 0x16U, 0x40U, 0x40U },
    { 0x16U, 0x41U, 0x80U },
    { 0x16U, 0x42U, 0x80U },
    { 0x16U, 0x43U, 0x80U },
    { 0x16U, 0x44U, 0x80U },
    { 0x16U, 0x45U, 0x80U },
    { 0x16U, 0x46U, 0x80U },
    { 0x16U, 0x47U, 0x80U },
    { 0x16U, 0x48U, 0x84U },
    { 0x16U, 0x49U, 0x40U },
    { 0x16U, 0x4aU, 0x84U },
    { 0x16U, 0x4bU, 0x40U },
    { 0x16U, 0x4cU, 0x80U },
    { 0x16U, 0x4dU, 0x40U },
    { 0x16U, 0x4eU, 0x80U },
    { 0x16U, 0x4fU, 0x84U },
    { 0x16U, 0x50U, 0x00U },
    { 0x16U, 0x51U, 0x00U },
    { 0x16U, 0x52U, 0x00U },
    { 0x16U, 0x53U, 0x00U },
    { 0x16U, 0x54U, 0x00U },
    { 0x16U, 0x55U, 0x00U },
    { 0x16U, 0x56U, 0x40U },
    { 0x16U, 0x57U, 0x40U },
    { 0x16U, 0x58U, 0x80U },
    { 0x16U, 0x59U, 0x80U },
    { 0x16U, 0x5aU, 0x40U },
    { 0x16U, 0x5bU, 0x80U },
    { 0x16U, 0x5cU, 0x40U },
    { 0x16U, 0x5dU, 0x40U },
    { 0x16U, 0x5eU, 0x40U },
    { 0x16U, 0x5fU, 0x40U },
    { 0x16U, 0xa0U, 0x40U },
    { 0x16U, 0xa1U, 0x40U },
    { 0x16U, 0xa2U, 0x80U },
    { 0x16U, 0xa3U, 0x84U },
    { 0x16U, 0xa4U, 0x40U },
    { 0x16U, 0xa5U, 0x40U },
    { 0x16U, 0xa6U, 0x84U }
};

static const __code reg_init_entry_t g_init_sys_tbl[36] = {
    { 0x10U, 0x07U, 0x1fU },
    { 0x20U, 0x0dU, 0x43U },
    { 0x20U, 0x0aU, 0x02U },
    { 0x14U, 0x08U, 0x4eU },
    { 0x14U, 0x0aU, 0x00U },
    { 0x20U, 0x06U, 0x84U },
    { 0x13U, 0x02U, 0x00U },
    { 0x13U, 0x00U, 0x48U },
    { 0x15U, 0x06U, 0x41U },
    { 0x15U, 0x16U, 0x41U },
    { 0x17U, 0x00U, 0x11U },
    { 0x17U, 0x01U, 0x11U },
    { 0x17U, 0x02U, 0x11U },
    { 0x1dU, 0x02U, 0x05U },
    { 0x1dU, 0x05U, 0x04U },
    { 0x19U, 0x00U, 0x08U },
    { 0x19U, 0x00U, 0x80U },
    { 0x19U, 0x01U, 0x00U },
    { 0x19U, 0x05U, 0x80U },
    { 0x19U, 0x01U, 0x20U },
    { 0x19U, 0x02U, 0x15U },
    { 0x1aU, 0x01U, 0x00U },
    { 0x18U, 0x23U, 0x00U },
    { 0x18U, 0x01U, 0xc8U },
    { 0x18U, 0x27U, 0xe3U },
    { 0x18U, 0x28U, 0x00U },
    { 0x18U, 0x2bU, 0x01U },
    { 0x18U, 0x2cU, 0x00U },
    { 0x18U, 0x2dU, 0xe3U },
    { 0x18U, 0x2eU, 0x00U },
    { 0x18U, 0x0bU, 0x8aU },
    { 0x18U, 0x0cU, 0x50U },
    { 0x18U, 0x0dU, 0xc0U },
    { 0x18U, 0x23U, 0x02U },
    { 0x18U, 0x04U, 0x00U },
    { 0x18U, 0x05U, 0x00U }
};

static const __code reg_init_entry_t g_init_smb_a_tbl[38] = {
    { 0x1cU, 0x22U, 0x00U },
    { 0x1cU, 0x23U, 0x25U },
    { 0x1cU, 0x24U, 0x03U },
    { 0x1cU, 0x25U, 0x29U },
    { 0x1cU, 0x26U, 0xfaU },
    { 0x1cU, 0x27U, 0xb8U },
    { 0x1cU, 0x28U, 0x01U },
    { 0x1cU, 0x33U, 0x00U },
    { 0x1cU, 0x10U, 0x01U },
    { 0x1cU, 0x01U, 0x03U },
    { 0x1cU, 0x01U, 0x01U },
    { 0x1cU, 0x00U, 0xffU },
    { 0x1cU, 0x40U, 0x10U },
    { 0x1cU, 0x21U, 0x01U },
    { 0x1cU, 0x12U, 0x03U },
    { 0x1cU, 0x12U, 0x01U },
    { 0x1cU, 0x11U, 0xffU },
    { 0x1cU, 0x41U, 0x10U },
    { 0x1cU, 0x32U, 0x01U },
    { 0x1cU, 0x2aU, 0x03U },
    { 0x1cU, 0x2aU, 0x01U },
    { 0x1cU, 0x29U, 0xffU },
    { 0x1cU, 0x42U, 0x10U },
    { 0x1cU, 0x3eU, 0x01U },
    { 0x1cU, 0x36U, 0x03U },
    { 0x1cU, 0x36U, 0x01U },
    { 0x1cU, 0x35U, 0xffU },
    { 0x1cU, 0x43U, 0x10U },
    { 0x1cU, 0xaaU, 0x01U },
    { 0x1cU, 0xa1U, 0x03U },
    { 0x1cU, 0xa1U, 0x01U },
    { 0x1cU, 0xa0U, 0xffU },
    { 0x1cU, 0xabU, 0x10U },
    { 0x1cU, 0xbaU, 0x01U },
    { 0x1cU, 0xb1U, 0x03U },
    { 0x1cU, 0xb1U, 0x01U },
    { 0x1cU, 0xb0U, 0xffU },
    { 0x1cU, 0xbbU, 0x10U }
};

static const __code reg_init_entry_t g_init_smb_b_tbl[18] = {
    { 0x1cU, 0x10U, 0x21U },
    { 0x1cU, 0x0cU, 0x0fU },
    { 0x1cU, 0x08U, 0x3aU },
    { 0x1cU, 0x3fU, 0xf6U },
    { 0x1cU, 0x01U, 0x02U },
    { 0x1cU, 0x01U, 0x00U },
    { 0x1cU, 0x00U, 0xffU },
    { 0x1cU, 0x0bU, 0xffU },
    { 0x1cU, 0x40U, 0x13U },
    { 0x1cU, 0x21U, 0x21U },
    { 0x1cU, 0x1dU, 0x0fU },
    { 0x1cU, 0x19U, 0x3aU },
    { 0x1cU, 0x44U, 0xf6U },
    { 0x1cU, 0x12U, 0x02U },
    { 0x1cU, 0x12U, 0x00U },
    { 0x1cU, 0x11U, 0xffU },
    { 0x1cU, 0x1cU, 0xffU },
    { 0x1cU, 0x41U, 0x13U }
};

static void apply_reg_init_table(const __code reg_init_entry_t *table, uint8_t count)
{
    uint8_t idx;
    uint16_t addr;

    for (idx = 0U; idx < count; idx++) {
        addr = ((uint16_t)table[idx].addr_hi << 8) | table[idx].addr_lo;
        XDATA_REG(uint8_t, addr) = table[idx].value;
    }
}

/* --------------------------------------------------------------------------
 * power_gpio_init_table
 * Original: BANK0::9f69 (31 bytes; absorbs BANK0::9fb0, 10 bytes)
 * -------------------------------------------------------------------------- */
void power_gpio_init_table(void)
{
    apply_reg_init_table(g_init_gpio_tbl, INIT_GPIO_TBL_LEN);
}

/* --------------------------------------------------------------------------
 * power_sys_regs_init_table
 * Original: BANK0::c76b (31 bytes; absorbs BANK0::c824, c83a)
 * -------------------------------------------------------------------------- */
void power_sys_regs_init_table(void)
{
    apply_reg_init_table(g_init_sys_tbl, INIT_SYS_TBL_LEN);
}

/* --------------------------------------------------------------------------
 * power_smbus_regs_init_a
 * Original: BANK0::c78a (31 bytes; absorbs BANK0::c824, c83a)
 * -------------------------------------------------------------------------- */
void power_smbus_regs_init_a(void)
{
    apply_reg_init_table(g_init_smb_a_tbl, INIT_SMB_A_TBL_LEN);
}

/* --------------------------------------------------------------------------
 * power_smbus_regs_init_b
 * Original: BANK0::c7a9 (31 bytes; absorbs BANK0::c824, c83a)
 * -------------------------------------------------------------------------- */
void power_smbus_regs_init_b(void)
{
    apply_reg_init_table(g_init_smb_b_tbl, INIT_SMB_B_TBL_LEN);
}

/* --------------------------------------------------------------------------
 * power_early_clear_state
 * Original: BANK0::b216 (40 bytes)
 * -------------------------------------------------------------------------- */
void power_early_clear_state(void)
{
    g_boot_zero_block_a = 0U;
    g_boot_zero_block_b[0] = 0U;
    g_boot_zero_block_b[1] = 0U;
    g_boot_zero_block_b[2] = 0U;
    g_boot_zero_block_d[0] = 0U;
    g_boot_zero_block_d[1] = 0U;
    g_boot_zero_block_d[2] = 0U;
    g_boot_zero_block_c[0] = 0U;
    g_boot_zero_block_c[1] = 0U;
    early_boot_state_init();
}

/* --------------------------------------------------------------------------
 * power_set_fw_version_bytes
 * Original: BANK0::c8d5 (19 bytes)
 * -------------------------------------------------------------------------- */
void power_set_fw_version_bytes(void)
{
    g_ec_fw_ver_major = 1U;
    g_ec_fw_ver_minor = 13U;
    g_ec_fw_ver_patch = 5U;
}

/* --------------------------------------------------------------------------
 * power_early_hw_init
 * Original: BANK0::c74b (33 bytes, 2 ranges ending at 0xcc0b)
 * -------------------------------------------------------------------------- */
void power_early_hw_init(void)
{
    power_gpio_init_table();
    power_sys_regs_init_table();
    power_smbus_regs_init_a();
    power_early_clear_state();
    (void)g_boot_mode_flag;
    power_set_fw_version_bytes();
    g_sys_power_state = PWR_STATE_G3PP;
    cix_function_init();
}

/* --------------------------------------------------------------------------
 * power_wuc_pins_init
 * Original: BANK0::cb29 (100 bytes)
 * Absorbs Keil C51 outlined fragments:
 *   BANK0::cb8d, cb99, cba5, cbb1, cbbd (12 bytes each)
 * -------------------------------------------------------------------------- */
void power_wuc_pins_init(void)
{
    static const __code uint8_t wuc_pins[20] = {
        0x3bU, 0x4cU, 0x4dU, 0x3cU, 0x4fU,
        0x50U, 0x3dU, 0x0aU, 0x55U, 0x0bU,
        0x09U, 0x58U, 0x2dU, 0x28U, 0x2aU,
        0x40U, 0x42U, 0x36U, 0x6bU, 0x6eU
    };
    uint8_t idx;

    for (idx = 0U; idx < 20U; idx++) {
        ite_wuc_enable_pin(wuc_pins[idx], 1U, 1U);
    }
}

/* --------------------------------------------------------------------------
 * power_runtime_vars_init
 * Original: BANK0::e489 (72 bytes)
 * -------------------------------------------------------------------------- */
void power_runtime_vars_init(void)
{
    static const __code char init_tag[11] = {
        'S', 'C', '8', '8', '8', '6', '\0', 'P', 'D', '\0', '\0'
    };
    uint8_t idx;

    g_pwr_init_state = 0U;
    g_pwr_init_elapsed = 0UL;
    for (idx = 0U; idx < 11U; idx++) {
        g_charger_ic_name[idx] = init_tag[idx];
    }
    g_fan_target_rpm = 0UL;
    g_fan_measured_rpm_u32 = 0UL;
}

/* --------------------------------------------------------------------------
 * cix_function_init
 * Original: BANK0::cc0c (127 bytes)
 * -------------------------------------------------------------------------- */
void cix_function_init(void)
{
    uint8_t pmic1_ver;
    uint8_t pmic2_ver;

    power_runtime_vars_init();

    g_pwr_init_mask_1a = 0U;
    g_pwr_wake_mask = 0U;
    g_pwr_init_mask_19 = 0U;
    g_sys_event_flags = 0U;
    g_pwr_init_mask_1d = 0U;
    g_pwr_init_mask_1e = 0U;
    g_btn_event_flags = 0U;
    g_pwr_irq_flags_a = 0U;
    g_pwr_irq_flags_b = 0U;
    g_pwr_flags = 0U;

    g_ec_version_tag[0] = '0';
    g_ec_version_tag[1] = '.';
    g_ec_version_tag[2] = '1';

    uart2_init();
    smbus_slave_ab_init(0U, 1U, 0x3aU, 0x76U, 0x3aU, 0x76U);
    ITE_GPIO_GPCRB3 = 0x80U; /* bank1:c89d: configure GPB3 (PWR_BTN_N) input */
    ite_adc_init();
    fan0_pwm_init();
    fan1_pwm_init();
    power_wuc_pins_init();
    gpio_config_gcr_mux_cbc9();
    charger_sc8886_init();
    bat_poll_status_and_protect();
    bat_refresh_static_info();
    (void)rPMIC15475_byte(0x52U, &pmic1_ver);
    (void)rPMIC25475_byte(0x52U, &pmic2_ver);
    ec_log_printf(1U, "Cix function init.\n");
}

/* --------------------------------------------------------------------------
 * ec_self_shutdown_hold
 * Original: BANK0::d458 (4 bytes; absorbs BANK0::d6fa, 14 bytes)
 * Releases board power-hold latch via GPB4.
 * -------------------------------------------------------------------------- */
void ec_self_shutdown_hold(void)
{
    ITE_GPIO_GPCRB4 = 0x40U;
    ITE_GPIO_GPDRB &= (uint8_t)~GPDRB_SELF_SHDN_N;
}

/* --------------------------------------------------------------------------
 * power_seq_step_a1 / a2 / d1 / d2 / d3
 * Originals:
 *   BANK0::cd62 (9B), BANK0::cd6b (9B),
 *   BANK0::cfc2 (9B), BANK0::cfcb (9B), BANK0::cfd4 (9B)
 * Absorbs outlined helpers:
 *   BANK0::d680 (7B), d6cb (7B), d6f3 (7B), d7a8 (8B), d7b0 (8B), d7b8 (8B)
 * -------------------------------------------------------------------------- */
uint8_t power_seq_step_a1(void)
{
    ITE_GPIO_GPDRH &= (uint8_t)~GPDRH_RAIL_EN_BIT5;
    g_pwr_seq_stage = 0xa1U;
    return 1U;
}

uint8_t power_seq_step_a2(void)
{
    ITE_GPIO_GPDRD |= GPDRD_RAIL_EN_BIT7;
    g_pwr_seq_stage = 0xa2U;
    return 1U;
}

/* Original: BANK0::cd74 (9 bytes) */
uint8_t power_seq_step_a3(void)
{
    ITE_GPIO_GPDRH |= GPDRH_RAIL_EN_BIT5;
    g_pwr_seq_stage = 0xa3U;
    return 1U;
}

/* Original: BANK0::ce89 (9 bytes; absorbs d753, d695) */
uint8_t power_seq_step_a9(void)
{
    ITE_GPIO_GPDRJ |= GPDRJ_SHUTDOWN_BIT7;
    ITE_GPIO_GPDRD |= GPDRD_SHUTDOWN_BIT0;
    g_pwr_seq_stage = 0xa9U;
    return 1U;
}

/* Original: BANK0::ce92 (6 bytes) */
uint8_t power_seq_step_aa(void)
{
    g_pwr_seq_stage = 0xaaU;
    return 1U;
}

uint8_t power_seq_step_d1(void)
{
    ITE_GPIO_GPDRH &= (uint8_t)~GPDRH_RAIL_EN_BIT5;
    g_pwr_seq_stage = 0xd1U;
    return 1U;
}

uint8_t power_seq_step_d2(void)
{
    ITE_GPIO_GPDRD |= GPDRD_RAIL_EN_BIT7;
    g_pwr_seq_stage = 0xd2U;
    return 1U;
}

uint8_t power_seq_step_d3(void)
{
    ITE_GPIO_GPDRH |= GPDRH_RAIL_EN_BIT5;
    g_pwr_seq_stage = 0xd3U;
    return 1U;
}

/* Original: BANK0::cff3 (6 bytes) */
uint8_t power_seq_step_d5(void)
{
    g_pwr_seq_stage = 0xd5U;
    return 1U;
}

/* --------------------------------------------------------------------------
 * dc_power_on_check
 * Original: BANK0::cf5b (103 bytes)
 * -------------------------------------------------------------------------- */
uint8_t dc_power_on_check(void)
{
    if (g_backup_auto_pwr_on == 1U) {
        ITE_GPIO_GPDRJ |= GPDRJ_DC_CHK_BIT4;
        busy_wait_nop_loops(100U);
        ITE_GPIO_GPDRJ &= (uint8_t)~GPDRJ_DC_CHK_BIT4;
        g_pwr_seq_stage = 0x30U;
        return 1U;
    }

    if ((ITE_GPIO_GPDRB & GPDRB_PWR_BTN_N) == 0U) {
        timer2_hw_stop();
        busy_wait_nop_loops(200U);
        if ((ITE_GPIO_GPDRB & GPDRB_PWR_BTN_N) != 0U) {
            return 0U;
        }
        while ((ITE_GPIO_GPDRB & GPDRB_PWR_BTN_N) == 0U) {
        }
        g_pwr_seq_stage = 0xd0U;
        return 1U;
    }

    g_pwr_seq_stage = 0x40U;
    ec_log_printf(1U, "Power on by DC and no longer power key press, ec self shutdown...\n");
    ec_self_shutdown_hold();
    NOP(); NOP(); NOP(); NOP();
    return 0U;
}

/* --------------------------------------------------------------------------
 * check_dram_pwr_ok
 * Original: BANK0::d063 (35 bytes)
 * -------------------------------------------------------------------------- */
uint8_t check_dram_pwr_ok(void)
{
    uint8_t ok = ((ITE_GPIO_GPDRH & GPDRH_DRAM_PWR_OK) != 0U) ? 1U : 0U;

    ec_log_printf(1U, "DRAM_PWR_OK:%bd.\n", ok);
    g_pwr_seq_stage = 0xdaU;
    return 1U;
}

/* --------------------------------------------------------------------------
 * Decoded power sequence tables (was ROM 0x3f43, 0x3fc7, 0x4015)
 * Uses step-ID enums + switch dispatch so SDCC emits __sdcc_banked_call
 * automatically for BANK1 (gpio.c) and BANK2 (pmic.c / battery.c) targets.
 * -------------------------------------------------------------------------- */
static const __code pwr_seq_entry_t g_pwr_seq_ac_tbl[PWR_SEQ_AC_COUNT] = {
    { PWR_STEP_A1,            40U, 1U },
    { PWR_STEP_A2,             0U, 1U },
    { PWR_STEP_A3,             0U, 1U },
    { PWR_STEP_ALW_PG_A4,     20U, 1U },
    { PWR_STEP_BOARD_ID_A5,    0U, 1U },
    { PWR_STEP_ENTER_CHARGE,  20U, 1U },
    { PWR_STEP_MARK_A7,        0U, 1U },
    { PWR_STEP_SLP_A8,        20U, 1U },
    { PWR_STEP_A9,            10U, 1U },
    { PWR_STEP_AA,             0U, 1U },
    { PWR_STEP_PMIC_AB,        0U, 1U },
    { PWR_STEP_PMIC_ENTER_S0, 20U, 1U },
    { PWR_STEP_S0_PG_AD,       0U, 1U },
    { PWR_STEP_MARK_B0,        0U, 1U }
};

static const __code pwr_seq_entry_t g_pwr_seq_dc_tbl[PWR_SEQ_DC_COUNT] = {
    { PWR_STEP_DC_ON_CHECK,    0U, 1U },
    { PWR_STEP_D1,            40U, 1U },
    { PWR_STEP_D2,             0U, 1U },
    { PWR_STEP_D3,             0U, 1U },
    { PWR_STEP_ALW_PG_D4,     20U, 1U },
    { PWR_STEP_D5,             0U, 1U },
    { PWR_STEP_BOARD_ID_D6,   20U, 1U },
    { PWR_STEP_PULSE_D7,       0U, 1U },
    { PWR_STEP_SLP_D8,        20U, 1U },
    { PWR_STEP_ASSERT_D9,     10U, 1U },
    { PWR_STEP_DRAM_PWR_OK,    0U, 1U },
    { PWR_STEP_PMIC_EXIT_S0,  20U, 1U },
    { PWR_STEP_S0_PG_DC,       0U, 1U }
};

static const __code pwr_seq_entry_t g_pwr_seq_g3_to_s0_tbl[PWR_SEQ_G3_TO_S0_COUNT] = {
    { PWR_STEP_D2,             0U, 1U },
    { PWR_STEP_D3,             0U, 1U },
    { PWR_STEP_ALW_PG_D4,     20U, 1U },
    { PWR_STEP_D5,             0U, 1U },
    { PWR_STEP_BOARD_ID_D6,   20U, 1U },
    { PWR_STEP_PULSE_D7,       0U, 1U },
    { PWR_STEP_SLP_D8,        20U, 0U },
    { PWR_STEP_ASSERT_D9,     10U, 1U },
    { PWR_STEP_DRAM_PWR_OK,    0U, 1U },
    { PWR_STEP_PMIC_RAILS_OK,  0U, 1U },
    { PWR_STEP_S0_PG_DC,       0U, 1U }
};

/* --------------------------------------------------------------------------
 * pwr_seq_call_step
 * Switch-dispatches a power sequence step ID to its live C handler.
 * -------------------------------------------------------------------------- */
static uint8_t pwr_seq_call_step(const __code pwr_seq_entry_t *entry)
{
    switch ((pwr_seq_step_id_t)entry->step_id) {
    case PWR_STEP_A1:            return power_seq_step_a1();
    case PWR_STEP_A2:            return power_seq_step_a2();
    case PWR_STEP_A3:            return power_seq_step_a3();
    case PWR_STEP_ALW_PG_A4:     return gpio_stage_check_alw_pg_a4();
    case PWR_STEP_BOARD_ID_A5:   return gpio_stage_board_id_check_a5();
    case PWR_STEP_ENTER_CHARGE:  return enter_charge_mode();
    case PWR_STEP_MARK_A7:       return gpio_stage_mark_a7();
    case PWR_STEP_SLP_A8:        return gpio_stage_check_slp3_slp5_a8();
    case PWR_STEP_A9:            return power_seq_step_a9();
    case PWR_STEP_AA:            return power_seq_step_aa();
    case PWR_STEP_PMIC_AB:       return pmic_set_stage_ab();
    case PWR_STEP_PMIC_ENTER_S0: return pmic_update_sku_enter_s0();
    case PWR_STEP_S0_PG_AD:      return gpio_stage_check_s0_pg_ad();
    case PWR_STEP_MARK_B0:       return gpio_stage_mark_b0();
    case PWR_STEP_DC_ON_CHECK:   return dc_power_on_check();
    case PWR_STEP_D1:            return power_seq_step_d1();
    case PWR_STEP_D2:            return power_seq_step_d2();
    case PWR_STEP_D3:            return power_seq_step_d3();
    case PWR_STEP_ALW_PG_D4:     return gpio_stage_check_alw_pg_d4();
    case PWR_STEP_D5:            return power_seq_step_d5();
    case PWR_STEP_BOARD_ID_D6:   return gpio_stage_board_id_check_d6();
    case PWR_STEP_PULSE_D7:      return gpio_stage_pulse_seq_d7();
    case PWR_STEP_SLP_D8:        return gpio_stage_check_slp3_slp5_d8();
    case PWR_STEP_ASSERT_D9:     return gpio_stage_assert_j7_d0_d9();
    case PWR_STEP_DRAM_PWR_OK:   return check_dram_pwr_ok();
    case PWR_STEP_PMIC_EXIT_S0:  return pmic_update_sku_exit_s0();
    case PWR_STEP_PMIC_RAILS_OK: return pmic_enable_rails_ok_d13a();
    case PWR_STEP_S0_PG_DC:      return gpio_stage_check_s0_pg_dc();
    default:                     return 1U;
    }
}

/* --------------------------------------------------------------------------
 * power_seq_sx_to_s0
 * Original: BANK0::d140 (387 bytes)
 * Absorbs Keil C51 outlined fragments:
 *   BANK0::d69c, d6a5, d6a8, d727, d731, d770, d774, d77a, d795, d7d2
 * -------------------------------------------------------------------------- */
void power_seq_sx_to_s0(const __code pwr_seq_entry_t *table, uint8_t step_count, const char *label)
{
    uint8_t step = 0U;

    g_tmr0_countdown_a = 0U;
    while (step < step_count) {
        if (table[step].is_check == 0U) {
            if (g_tmr0_countdown_a == 0U) {
                g_tmr0_countdown_a = table[step].delay_ms;
                (void)pwr_seq_call_step(&table[step]);
                ec_log_printf(1U, "%s Sx->S0 :%bd\n", label, step);
                step++;
            }
        } else if (g_tmr0_countdown_a == 0U) {
            if (pwr_seq_call_step(&table[step]) == 1U) {
                ec_log_printf(1U, "%s Sx->S0 Check :%bd\n", label, step);
                g_tmr0_countdown_a = table[step].delay_ms;
                step++;
            }
        }

        if (g_charge_tick_flag != 1U) {
            continue;
        }
        g_charge_tick_flag = 0U;
        charge_mode_periodic();

        g_pwr_seq_poll_cnt++;
        if (g_pwr_seq_poll_cnt >= PWR_SEQ_POLL_DIV) {
            g_pwr_seq_poll_cnt = 0U;
            led_blink_update();
            g_pwr_seq_hold_cnt++;
            if (g_pwr_seq_hold_cnt >= PWR_SEQ_HOLD_MAX) {
                g_pwr_seq_hold_cnt = PWR_SEQ_HOLD_MAX;
            }
        }

        g_pwr_seq_hold_copy = g_pwr_seq_hold_cnt;
        if (g_pwr_seq_hold_cnt >= PWR_SEQ_HOLD_MAX) {
            g_charger_timeout_reg = 0xe109U;
            g_charger_mode_reg = 0U;
        }

        if (((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) != 0U) ||
            ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) != 0U)) {
            g_pwr_seq_hold_cnt = 0U;
        }
    }
}

/* --------------------------------------------------------------------------
 * log_ac_dc_status
 * Original: BANK0::d2fe (81 bytes; absorbs BANK0::d7a2)
 * -------------------------------------------------------------------------- */
uint8_t log_ac_dc_status(void)
{
    const char *ac_str = ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) ? "in" : "out";
    const char *dc_str = ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) == 0U) ? "in" : "out";

    ec_log_printf(1U, "AC %s, DC:%s\n", ac_str, dc_str);

    if ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) {
        return PWR_REASON_AC;
    }
    if ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) == 0U) {
        return PWR_REASON_DC;
    }
    return PWR_REASON_UNKNOWN;
}

/* --------------------------------------------------------------------------
 * check_power_on_reason
 * Original: BANK0::d34f (223 bytes; absorbs BANK0::d725, d7c0)
 * -------------------------------------------------------------------------- */
void check_power_on_reason(void)
{
    uint8_t reason = log_ac_dc_status();

    ec_log_printf(1U, "Power on reason %s.\n", g_pwr_reason_names[reason]);

    if (reason == PWR_REASON_DC) {
        while (((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) != 0U) &&
               (bat_read_rsoc() < 5U)) {
            if ((ITE_GPIO_GPDRA & GPDRA_CHG_LED_BIT3) != 0U) {
                ITE_GPIO_GPDRA &= (uint8_t)~GPDRA_CHG_LED_BIT3;
            } else {
                ITE_GPIO_GPDRA |= GPDRA_CHG_LED_BIT3;
            }
            timer1_delay_ms(500U);
            ec_log_printf(1U, "DC only mode, power on soc:%bd less than 5%.\n", bat_read_rsoc());
        }
    }

    if (reason == PWR_REASON_AC) {
        power_seq_sx_to_s0(g_pwr_seq_ac_tbl, PWR_SEQ_AC_COUNT, "AC");
    } else if (reason == PWR_REASON_DC) {
        power_seq_sx_to_s0(g_pwr_seq_dc_tbl, PWR_SEQ_DC_COUNT, "DC");
    }

    g_sys_power_state = PWR_STATE_S0;
    g_pwr_flags |= PWR_FLAG_BOOT_DONE;
    g_pwr_wake_mask &= (uint8_t)~0x0fU;

    if ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) == 0U) {
        g_pwr_init_flags |= PWR_INIT_FLAG_DC;
    }
    if ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) {
        g_ac_present_flag = 1U;
        g_pwr_init_flags |= PWR_INIT_FLAG_AC;
    }
}

/* --------------------------------------------------------------------------
 * OS_Shutdown
 * Original: BANK0::d42e (42 bytes)
 * -------------------------------------------------------------------------- */
void OS_Shutdown(void)
{
    ITE_GPIO_GPDRH &= (uint8_t)~GPDRH_SHUTDOWN_BIT3;
    ITE_GPIO_GPDRD &= (uint8_t)~GPDRD_SHUTDOWN_BIT0;
    ITE_GPIO_GPDRJ &= (uint8_t)~GPDRJ_SHUTDOWN_BIT7;
    ec_log_printf(1U, "OS_Shutdown...\n");
    ec_self_shutdown_hold();
    g_sys_power_state = PWR_STATE_G3PP;
}

/* --------------------------------------------------------------------------
 * OS_Suspend
 * Original: BANK0::d45c (53 bytes; absorbs BANK0::d65a, d7a2)
 * -------------------------------------------------------------------------- */
void OS_Suspend(uint8_t prev_state)
{
    OS_WGPIO(0xcdU, 0U);
    OS_WGPIO(0xd6U, 0U);
    pwm_set_duty_pct(0U, 0U);
    if (g_sys_power_state == PWR_STATE_SD) {
        g_pwr_flags &= (uint8_t)~PWR_FLAG_STR_ACTIVE;
    }
    ec_log_printf(1U, "OS suspend from %s to %s.\n",
                  g_pwr_state_names[prev_state],
                  g_pwr_state_names[g_sys_power_state]);
}

/* --------------------------------------------------------------------------
 * OS_Resume
 * Original: BANK0::d491 (86 bytes; absorbs BANK0::d65a, d7a2)
 * -------------------------------------------------------------------------- */
void OS_Resume(uint8_t prev_state)
{
    if ((prev_state == PWR_STATE_STR) && ((g_pwr_flags & PWR_FLAG_STR_ACTIVE) != 0U)) {
        pwm_set_duty_pct(0U, 100U);
    }

    if ((prev_state == PWR_STATE_STR) || (prev_state == PWR_STATE_SD)) {
        if ((g_fan_mode_curr == FAN_MODE_AUTO) || (g_fan_mode_curr == FAN_MODE_NORMAL)) {
            g_tstate_curr = 0U;
            fan_control_update();
        }
        OS_WGPIO(0xcdU, 1U);
        OS_WGPIO(0xd6U, 1U);
    }

    ec_log_printf(1U, "OS resume from %s to %s.\n",
                  g_pwr_state_names[prev_state],
                  g_pwr_state_names[g_sys_power_state]);
}

/* --------------------------------------------------------------------------
 * ec_power_state_handler
 * Original: BANK0::d4e7 (363 bytes; absorbs BANK0::d65b, d727, d7c0)
 * -------------------------------------------------------------------------- */
void ec_power_state_handler(void)
{
    uint8_t prev_state;
    uint8_t ac_present;

    switch ((sys_power_state_t)g_sys_power_state) {
    case PWR_STATE_SD:
        ac_present = ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) ? 1U : 0U;
        if ((ac_present == 0U) &&
            ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) == 0U) &&
            ((ITE_GPIO_GPDRH & GPDRH_SLP_STATE_BIT7) != 0U)) {
            g_ac_remove_cnt++;
            if (g_ac_remove_cnt >= 2U) {
                g_ac_remove_cnt = 0U;
                ITE_GPIO_GPDRH &= (uint8_t)~GPDRH_RAIL_EN_BIT5;
                ITE_GPIO_GPDRD &= (uint8_t)~GPDRD_RAIL_EN_BIT7;
                g_sys_power_state = PWR_STATE_G3;
            }
        } else {
            g_ac_remove_cnt = 0U;
        }
        break;

    case PWR_STATE_G3:
        ac_present = ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) ? 1U : 0U;
        if ((ac_present == 0U) && ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) == 0U)) {
            g_dc_shutdown_cnt++;
            if (g_dc_shutdown_cnt >= 30U) {
                g_dc_shutdown_cnt = 0U;
                ec_log_printf(1U, "EC self shutdown...\n");
                ec_self_shutdown_hold();
                g_sys_power_state = PWR_STATE_G3PP;
                g_pwr_btn_release_flag = 0U;
            }
        } else {
            g_dc_shutdown_cnt = 0U;
        }

        if ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) {
            ITE_GPIO_GPDRH |= GPDRH_RAIL_EN_BIT5;
            ITE_GPIO_GPDRD |= GPDRD_RAIL_EN_BIT7;
            g_sys_power_state = PWR_STATE_SD;
            g_dc_shutdown_cnt = 0U;
            ec_log_printf(1U, "EC resume from G3 to S0...\n");
        }

        if ((g_pwr_flags & PWR_FLAG_G3_RESUME_REQ) != 0U) {
            g_pwr_flags &= (uint8_t)~PWR_FLAG_G3_RESUME_REQ;
            power_seq_sx_to_s0(g_pwr_seq_g3_to_s0_tbl, PWR_SEQ_G3_TO_S0_COUNT, "G3->S0");
            g_sys_power_state = PWR_STATE_S0;
            g_dc_shutdown_cnt = 0U;
        }
        break;

    case PWR_STATE_G3PP:
        ac_present = ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) ? 1U : 0U;
        if ((ac_present == 0U) && ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) == 0U)) {
            ec_log_printf(1U, "EC self shutdown again...\n");
            ec_self_shutdown_hold();
        }
        break;

    default:
        break;
    }

    prev_state = g_pwr_state_prev;
    if (prev_state != g_sys_power_state) {
        ec_log_printf(1U, "Power state from %s to %s.\n",
                      g_pwr_state_names[prev_state],
                      g_pwr_state_names[g_sys_power_state]);
        if ((g_sys_power_state == PWR_STATE_S0) && (prev_state <= PWR_STATE_G3)) {
            OS_Resume(prev_state);
        }
        if (((g_sys_power_state == PWR_STATE_STR) || (g_sys_power_state == PWR_STATE_SD)) &&
            (prev_state == PWR_STATE_S0)) {
            OS_Suspend(prev_state);
        }
        g_pwr_state_prev = g_sys_power_state;
    }
}

/* --------------------------------------------------------------------------
 * led_blink_update
 * Original: BANK0::e972 (164 bytes)
 * -------------------------------------------------------------------------- */
void led_blink_update(void)
{
    uint8_t led_on = 0U;

    if ((ITE_GPIO_GPDRB & GPDRB_DC_IN_N) != 0U) {
        led_on = 1U;
    } else if ((ITE_GPIO_GPDRB & GPDRB_AC_IN_N) == 0U) {
        /* SMBus word at 0x8528 is already LE on SDCC (bit 6 = DISCHARGING). */
        if (((g_bat_soc_cache & 0x0040U) == 0U) &&
            ((ITE_GPIO_GPDRA & GPDRA_CHG_LED_BIT3) != 0U)) {
            led_on = 1U;
        }
    }

    if (led_on != 0U) {
        ITE_GPIO_GPDRA &= (uint8_t)~GPDRA_CHG_LED_BIT3;
    } else {
        ITE_GPIO_GPDRA |= GPDRA_CHG_LED_BIT3;
    }

    if ((g_sys_power_state == PWR_STATE_S0) && ((ITE_GPIO_GPDRH & GPDRH_S0_LED_GATE) != 0U)) {
        g_led_state_curr = 1U;
        if ((ITE_GPIO_GPDRA & GPDRA_PWR_LED_BIT1) != 0U) {
            ITE_GPIO_GPDRA &= (uint8_t)~GPDRA_PWR_LED_BIT1;
        } else {
            ITE_GPIO_GPDRA |= GPDRA_PWR_LED_BIT1;
        }
    } else if (g_sys_power_state == PWR_STATE_STR) {
        g_led_state_curr = 0U;
        ITE_GPIO_GPDRA |= GPDRA_PWR_LED_BIT1;
    } else {
        g_led_state_curr = 2U;
        ITE_GPIO_GPDRA &= (uint8_t)~GPDRA_PWR_LED_BIT1;
    }

    if (g_led_state_curr != g_led_state_prev) {
        ec_log_printf(1U, "Blink led state from %bd to %bd.\n",
                      g_led_state_prev, g_led_state_curr);
        g_led_state_prev = g_led_state_curr;
    }
}

/* --------------------------------------------------------------------------
 * ec_reset
 * Original: BANK1::ab69 (27 bytes; absorbs BANK1::abb5, 16 bytes)
 * -------------------------------------------------------------------------- */
void ec_reset(void)
{
    uint16_t delay_sec;
    uint32_t delay_ms_val;

    ec_log_printf(1U, "Reset EC...\n");
    /* UART2 sanity packet bytes [2..3] at 0x953e..0x953f are big-endian;
     * match stock 16-bit C_IMUL zero-extended to uint32_t. */
    delay_sec = ((uint16_t)g_sanity_cmd_buf[2] << 8) | g_sanity_cmd_buf[3];
    delay_ms_val = (uint32_t)(uint16_t)(delay_sec * 1000U);
    ite_etwd_watchdog_init(delay_ms_val);
}

/* --------------------------------------------------------------------------
 * ec_read_backup_regs
 * Original: BANK1::c202 (76 bytes; absorbs BANK1::c30d, 8 bytes)
 * Backup flash 0x01fcfb = AutoPwrOnFlg, 0x01fcfc..0x01fcff = POffR (BE).
 * -------------------------------------------------------------------------- */
void ec_read_backup_regs(void)
{
    uint8_t b0;
    uint8_t b1;
    uint8_t b2;
    uint8_t b3;

    g_backup_auto_pwr_on = flash_backup_read_byte(BACKUP_FLASH_ADDR_HI,
                                                  BACKUP_FLASH_ADDR_MID,
                                                  (uint8_t)(BACKUP_FLASH_ADDR_BASE + 0U));
    b0 = flash_backup_read_byte(BACKUP_FLASH_ADDR_HI,
                                BACKUP_FLASH_ADDR_MID,
                                (uint8_t)(BACKUP_FLASH_ADDR_BASE + 1U));
    b1 = flash_backup_read_byte(BACKUP_FLASH_ADDR_HI,
                                BACKUP_FLASH_ADDR_MID,
                                (uint8_t)(BACKUP_FLASH_ADDR_BASE + 2U));
    b2 = flash_backup_read_byte(BACKUP_FLASH_ADDR_HI,
                                BACKUP_FLASH_ADDR_MID,
                                (uint8_t)(BACKUP_FLASH_ADDR_BASE + 3U));
    b3 = flash_backup_read_byte(BACKUP_FLASH_ADDR_HI,
                                BACKUP_FLASH_ADDR_MID,
                                (uint8_t)(BACKUP_FLASH_ADDR_BASE + 4U));
    g_backup_pwr_off_reason = ((uint32_t)b0 << 24) |
                              ((uint32_t)b1 << 16) |
                              ((uint32_t)b2 << 8)  |
                              (uint32_t)b3;

    ec_log_printf(1U, "EC r_backup AutoPwrOnFlg: %bx, POffR:%lx.\n",
                  g_backup_auto_pwr_on, g_backup_pwr_off_reason);
}

/* --------------------------------------------------------------------------
 * ec_write_backup_reg
 * Original: BANK1::c24e (77 bytes; absorbs BANK1::c30d, 8 bytes)
 * Writes AutoPwrOnFlg (0x01fcfb) and big-endian POffR (0x01fcfc..0x01fcff).
 * -------------------------------------------------------------------------- */
void ec_write_backup_reg(void)
{
    uint8_t idx;
    uint8_t low_addr;
    uint8_t val;

    for (idx = 0U; idx < BACKUP_BYTES_LEN; idx++) {
        low_addr = (uint8_t)(BACKUP_FLASH_ADDR_BASE + idx);
        if (idx == 0U) {
            val = g_backup_auto_pwr_on;
        } else {
            val = (uint8_t)(g_backup_pwr_off_reason >> (uint8_t)((4U - idx) * 8U));
        }
        flash_backup_write_byte(BACKUP_FLASH_ADDR_HI,
                                BACKUP_FLASH_ADDR_MID,
                                low_addr,
                                val);
        ec_log_printf(1U, "EC w_backup addr 0x01FC%bx, val:0x%bx.\n",
                      low_addr, val);
    }
}

/* --------------------------------------------------------------------------
 * ec_backup_regs_sync
 * Original: BANK1::c29b (49 bytes)
 * -------------------------------------------------------------------------- */
void ec_backup_regs_sync(uint32_t power_off_reason)
{
    disable_global_irqs();
    smfi_set_mode_flag(0U);
    ec_read_backup_regs();
    flash_backup_erase_sector(BACKUP_FLASH_ADDR_HI, BACKUP_FLASH_ADDR_MID, 0x00U);
    g_backup_pwr_off_reason = power_off_reason;
    ec_write_backup_reg();
    smfi_set_mode_flag(1U);
    enable_global_irqs();
}

/* --------------------------------------------------------------------------
 * ec_backup_get_power_off_reason
 * Original: BANK1::c2cc (21 bytes)
 * -------------------------------------------------------------------------- */
uint32_t ec_backup_get_power_off_reason(void)
{
    ec_read_backup_regs();
    g_backup_pwr_off_cached = g_backup_pwr_off_reason;
    return g_backup_pwr_off_cached;
}

/* --------------------------------------------------------------------------
 * ec_backup_set_auto_pwr_on
 * Original: BANK1::c2e1 (44 bytes)
 * -------------------------------------------------------------------------- */
void ec_backup_set_auto_pwr_on(uint8_t enable)
{
    disable_global_irqs();
    smfi_set_mode_flag(0U);
    ec_read_backup_regs();
    flash_backup_erase_sector(BACKUP_FLASH_ADDR_HI, BACKUP_FLASH_ADDR_MID, 0x00U);
    g_backup_auto_pwr_on = enable;
    ec_write_backup_reg();
    smfi_set_mode_flag(1U);
    enable_global_irqs();
}
