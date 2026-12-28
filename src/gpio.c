/*
 * gpio.c - IT5570E GPIO pin dump, port edge polling, OS_RGPIO/OS_WGPIO host
 * interface, PCA9535 I2C IO expander driver, and power/flash-stage GPIO
 * helpers.
 *
 * Accounts for all 176 functions mapped to "gpio" in tools/subsystem_map.json:
 *   - Core GPIO & pin dump (bank1):
 *       bank1:a5a7 (gpio_dump_gpcr) + outlined helpers a91b, a920, a921, a926,
 *       a927, a92f, a94a, a952, a958, a965, a970, a977, a988, a98f, a99d, a9b9.
 *   - Port edge pollers & OS GPIO API (bank1):
 *       bank1:c8a4, ca18, cb8b, cc17, cd07, cecc, cf47, cf6e, cf8b, cfb8, d0ac
 *       + outlined fragments/helpers cb81, cebc, cec4, d205, d20e, d210, d219,
 *       d221, d223, d22c, d235, d243, d24e, d250, d257, d265, d274, d278, d27e,
 *       d288, d28f, d29a, d2ab, d2ba, d2c8, d2cf, d2db, d2e6, d2ed, d354, d358,
 *       d35f, abd7, abe3.
 *   - PCA9535 I2C IO expander driver (bank1):
 *       bank1:ac0c, ac48, ac8f, ad6f, ae2d, ae7e, ae91, aec5
 *       + outlined helpers adf7, ae0d, ae23, b344, b346, b349, b351, b39f, b3b0,
 *       b3d7, b3d8.
 *   - Board/power/altfunc GPIO helpers (bank0):
 *       bank0:984f, 9fba, cbc9, cd7d, cd93, ce66, ce6c, cf10, cf26, cf3c, cf4f,
 *       cfdd, cff9, d02a, d03d, d05a, d0f8, d10e, d124, d687, d68e, d6b5, d71e,
 *       d74c, d753, d762, d788.
 *   - Misclassified KBC/HID/PS2 init helpers (bank0):
 *       bank0:8e8d (empty ret), 987c, 98a5, 98ab, 98ce, 9d85, a1f8.
 *   - Misclassified SC8886 charger & PD power-budget helpers (bank0):
 *       bank0:9fed, a236, a25e, a68b, a7e5, a840, a850, a869, a870, a871, a87a,
 *       a89a, a8ac, a8b9, a8d2, a8da, a8f4, a90b, a915.
 *   - Misclassified SMBus multi-channel reset, quick-cmd & poll state machine:
 *       common:1d40, 1d4e, 232c, 2694, 2732, 2740, 274d, 276a;
 *       bank0:9fdf, b018 + 32 outlined descriptor fragments be70, be73, be79,
 *       be84, be90, be92, be9c, bea7, bebc, bee4, bf6d, bf70, bf99, bfb9, bfe4,
 *       bfe5, bfe9, bff1, bffb, c011, c01a, c023, c02c, c07a, c082, c08a, c0d0,
 *       c0d7, c0e9, c0ee, c1a9, c1ca.
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 SFR/SBIT & internal RAM definitions --- */
SFR_AT(SFR_TH1,   0x8d);
SFR_AT(SFR_TL1,   0x8b);
SBIT_AT(SBIT_TR1, 0x8e); /* TCON.6 */
SBIT_AT(SBIT_TF1, 0x8f); /* TCON.7 */
SBIT_AT(SBIT_ET1, 0xab); /* IE.3 */

/* --- Relocated IRAM aliases (defined in src/ec_globals.c) --- */
#define g_kbc_flag_49             g_kbs_scan_state
#define g_kbc_flag_4a             g_kbc_fifo_idx
#define g_kbc_flag_4c             g_kbs_row_active
#define g_kbc_flag_4d             g_kbs_row_col_curr
#define g_kbc_flag_4e             g_kbs_row_col_last
#define g_kbc_flag_4f             g_kbs_ext_row_col_curr
#define g_kbc_flag_53             g_kbs_ext_scan_state
#define g_kbc_flag_54             g_kbs_last_code
#define g_kbc_ctrl_byte_2d        g_intc_override_byte /* bit 1 = 8051 bit 0x69 */
#define g_gpio_evt_1a             g_pwr_init_mask_1a
#define g_gpio_evt_1b             g_pwr_wake_mask
#define g_gpio_evt_1c             g_sys_event_flags
#define g_gpio_evt_1d             g_pwr_init_mask_1d
#define g_gpio_evt_1e             g_pwr_init_mask_1e
#define g_gpio_evt_1f             g_btn_event_flags
#define g_pd_active_flags_18      g_pwr_flags

/* --- Shared Keil overlay arg slot used before I2C transfer helpers --- */
#define g_i2c_xfer_hdr_byte       XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_data_hi        XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_data_lo        XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pad            XDATA_REG(uint8_t, 0x96c3)
#define g_i2c_rd_cmd              XDATA_REG(uint8_t, 0x96b8)
#define g_i2c_rd_buf_hi           XDATA_REG(uint8_t, 0x96b9)
#define g_i2c_rd_buf_lo           XDATA_REG(uint8_t, 0x96ba)
#define g_smb_async_d0_96a3       XDATA_REG(uint8_t, 0x96a3)
#define g_smb_async_d1_96a4       XDATA_REG(uint8_t, 0x96a4)
#define g_i2c_xfer_val_slot       XDATA_REG(uint8_t, 0x96aa)
#define g_i2c_rx_scratch          XDATA_REG(uint8_t, 0x9698)
#define g_smbus_spin_scratch      XDATA_REG(uint8_t, 0x96cc)

/* --- Constants --- */
#define PCA9535_I2C_CH            5U
#define PCA9535_I2C_ADDR          0x48U
#define CHARGER_I2C_CH            4U
#define CHARGER_I2C_ADDR_W        0x16U
#define CHARGER_I2C_ADDR_R        0x12U
#define SMBUS_CH_COUNT            6U
#define SMBUS_POLL_LIMIT          0x32U
#define GPIO_PIN_MAX_BANK         0x50U
#define GPIO_PIN_PORT_M_END       0x57U
#define GPIO_PIN_IOEXP_BASE       0xc8U
#define GPIO_PIN_IOEXP0_END       0xcfU
#define GPIO_PIN_IOEXP1_BASE      0xd0U
#define GPIO_PIN_IOEXP1_END       0xd7U
#define CHG_HOLD_COUNT_MAX        0xa8c0U

/* --- ROM format strings (COMMON 0x5628..0x62c2) --- */
#define FMT_GPCR_NA               "GPCR%C%bd:%bx %s %s %s\t\tval:%bd\t\tNA.\n"
#define STR_OUTPUT                "OUTPUT"
#define STR_PU                    "PU"
#define STR_SPACE2                "  "
#define STR_PD                    "PD"
#define FMT_GPCR_OT               "GPCR%C%bd:%bx %s %s %s\t\tval:%bd\t\t%s.\n"
#define STR_OD                    "OD"
#define STR_PUSHPULL              "PushPull"
#define FMT_GPCR_VAL              "GPCR%C%bd:%bx %s %s %s\t\tval:%bd.\n"
#define STR_INPUT                 "INPUT "
#define FMT_GPCR_ALT              "GPCR%C%bd:%bx %s %s %s.\n"
#define STR_ALT                   "ALT   "
#define STR_CRLF                  "\r\n"
#define FMT_PCA_WRITE_FAIL        "CixPCA9535Write fail(%bx)\n"
#define FMT_PCA_READ_FAIL         "CixPCA9535Read fail(%bx)\n"
#define FMT_PCA_IN0               "PCA9535_INPUT_PORT0_REG:%bx\n"
#define FMT_PCA_IN1               "PCA9535_INPUT_PORT1_REG:%bx\n"
#define FMT_PCA_OUT0              "PCA9535_OUTPUT_PORT0_REG:%bx\n"
#define FMT_PCA_OUT1              "PCA9535_OUTPUT_PORT1_REG:%bx\n"
#define FMT_PCA_INV0              "PCA9535_INVERSION_PORT0_REG:%bx\n"
#define FMT_PCA_INV1              "PCA9535_INVERSION_PORT1_REG:%bx\n"
#define FMT_PCA_CFG0              "PCA9535_CONFIG_PORT0_REG:%bx\n"
#define FMT_PCA_CFG1              "PCA9535_CONFIG_PORT1_REG:%bx\n"
#define FMT_IOEXP_MISSING         "IoExp is not exist.\n"
#define FMT_PCA_ID                "ID form PCA9535 is 0x%04x (0x%bx-0x%bx).\n"
#define FMT_PD1_INT               "GPDRA:%bx INT_PD1 int pin level:%bd.\n"
#define FMT_PD1_CABLE             "Port1 usb cable %s. \n"
#define STR_ATTACHED              "attached"
#define STR_UNATTACHED            "unattached"
#define FMT_PD2_CABLE             "Port2 usb cable %s. \n"
#define FMT_PD2_INT               "GPDRA:%bx INT_PD2:%bd.\n"
#define FMT_PWR_KEY               "Power key %s.\n"
#define STR_PRESS                 "press"
#define STR_RELEASE               "release"
#define FMT_ADAPTER_PLUG          "Adapter plug %s.\n"
#define STR_IN                    "in"
#define STR_OUT                   "out"
#define FMT_BAT_PLUG              "Battery plug %s.\n"
#define FMT_SOC_SLP5              "GPDRB:%bx SOC_SLP5:%bd.\n"
#define FMT_LID                   "GPDRC:%bx Lid %s.\n"
#define STR_OPEN                  "open"
#define FMT_ALS                   "GPDRC:%bx ALS %s.\n"
#define STR_TRIGGER               "trigger"
#define FMT_WIFI_SW               "GPDRC:%bx WIFI_RADIO_SW_L %bd.\n"
#define FMT_DEPOP_MUTE            "GPDRC:%bx DEPOP_MUTE %s.\n"
#define FMT_PROCHOT               "GPDRD:%bx, Prochot Level:%bd, ProchotStatus:%02x.\n"
#define FMT_PLT_RST               "GPDRD:%bx, PLT_RST:%bd.\n"
#define FMT_WARM_REBOOT           "dut warm reboot.\n"
#define FMT_SOC_PWR_OK            "GPDRD:%bx, SOC_PWR_OK:%bd.\n"
#define FMT_S3_P_OFF              "s3 p_off.\n"
#define FMT_S5_P_OFF              "s5 p_off.\n"
#define FMT_S3_N_OFF              "s3 n_off.\n"
#define FMT_S5_N_OFF              "s5 n_off.\n"
#define FMT_SOC_SLP3              "GPDRH:%bx SOC_SLP3:%bd.\n"
#define FMT_THERMTRIP_SHUTDOWN    "EC trigger shutdown by input thermtrip low.\n"
#define FMT_THERMTRIP_INT         "GPDRH:%bx THERMTRIP_INT %s.\n"
#define FMT_SYS_S0_PG             "GPDRH:%bx, SYS_S0_PG:%bd.\n"
#define FMT_SYS_S3_PG             "GPDRH:%bx, SYS_S3_PG:%bd.\n"
#define FMT_DOCK_PLUG             "DOCK plug %s.\n"
#define FMT_SYS_ALW_PG            "GPDRJ:%bx SYS_ALW_PG %bd.\n"
#define FMT_WWAN_SW               "GPDRJ:%bx WWAN_RADIO_SW_L %bd.\n"
#define FMT_GPDRB_DBG             "GPDRB:%bx %bx.\n"
#define FMT_OS_RGPIO_PIN          "OS_RGPIO Px:%bd BITx:0x%bx.\n"
#define FMT_OS_RGPIO_VAL          "OS_RGPIO gpio_num:0x%bx level:%bd.\n"
#define FMT_OS_WGPIO_VAL          "OS_WGPIO gpio_num:0x%bx level:%bd.\n"
#define FMT_OS_WGPIO_INVALID      "OS_WGPIO invaild gpio_num:%bd.\n"
#define FMT_OS_WGPIO_PIN          "OS_WGPIO Px:%bd BITx:0x%bx.\n"

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t addr) BANKED;
extern uint8_t i2c_master_write_read(uint8_t ch, uint8_t addr_r, uint8_t addr_w) BANKED;
extern uint8_t i2c_bus_wait_ready(uint8_t ch, uint8_t timeout_mode) BANKED;
extern void acpi_int_event_set(uint32_t event_mask) BANKED;
extern void led_blink_update(void);
extern void bat_poll_status_and_protect(void) BANKED;
extern uint8_t pd_trigger_interrupt_slave(void) BANKED;
extern uint8_t pd_get_port1_attached(void) BANKED;
extern uint8_t pd_get_port2_attached(void) BANKED;
extern void pd_parse_src_pdo(uint8_t reg_addr) BANKED;
extern void delay_ms_busy(uint16_t ms);
extern void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) BANKED;
extern void ec_backup_regs_sync(uint32_t power_off_reason);
extern void smfi_spi_bus_select_ext(void) BANKED;
extern void ext_flash_update_board_id(uint8_t cur_id, uint8_t flash_id, uint8_t method) BANKED;
extern void kbs_clear_kso_idle(void);
extern void kbs_clear_kso_and_enable_irq(void);
extern void kbc_scan_post_clear(void);
extern void kbc_clear_buf_e0(void);
extern uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr) BANKED;

/* --- BANK1 pure-data ROM tables (charger init & WUC descriptors) --- */
static const __code charger_init_step_t s_chg_sec_init_tbl[15] = {
    { 0x0cU, 0xfeU, 0x85U, 0x92U },
    { 0x0cU, 0xffU, 0x85U, 0x94U },
    { 0x8cU, 0x12U, 0x83U, 0x80U },
    { 0x8cU, 0x15U, 0x83U, 0x90U },
    { 0x8cU, 0x3fU, 0x83U, 0x8cU },
    { 0x8cU, 0x14U, 0x83U, 0x8eU },
    { 0x0cU, 0xfeU, 0x85U, 0x92U },
    { 0x0cU, 0xffU, 0x85U, 0x94U },
    { 0x8cU, 0x3bU, 0x83U, 0x82U },
    { 0x8cU, 0x38U, 0x83U, 0x84U },
    { 0x8cU, 0x37U, 0x83U, 0x86U },
    { 0x8cU, 0x3cU, 0x83U, 0x88U },
    { 0x8cU, 0x3dU, 0x83U, 0x8aU },
    { 0x0cU, 0x3aU, 0x85U, 0x96U },
    { 0x0cU, 0x39U, 0x85U, 0x98U }
};

static const __code charger_init_step_t s_chg_sec_poll_tbl[9] = {
    { 0x8cU, 0x12U, 0x83U, 0x80U },
    { 0x8cU, 0x15U, 0x83U, 0x90U },
    { 0x8cU, 0x3fU, 0x83U, 0x8cU },
    { 0x8cU, 0x14U, 0x83U, 0x8eU },
    { 0x0cU, 0x12U, 0x85U, 0x9aU },
    { 0x0cU, 0x3fU, 0x85U, 0x9cU },
    { 0x0cU, 0x14U, 0x85U, 0x9eU },
    { 0x0cU, 0x15U, 0x85U, 0xa0U },
    { 0x0cU, 0x3aU, 0x85U, 0x96U }
};

static const __code charger_init_step_t g_charger_init_a_tbl[24] = {
    { 0x0cU, 0x0dU, 0x85U, 0x0eU },
    { 0x0cU, 0x00U, 0x85U, 0x00U },
    { 0x0cU, 0x08U, 0x85U, 0x04U },
    { 0x0cU, 0x03U, 0x85U, 0x02U },
    { 0x0cU, 0x09U, 0x85U, 0x06U },
    { 0x0cU, 0x0aU, 0x85U, 0x08U },
    { 0x0cU, 0x0bU, 0x85U, 0x0aU },
    { 0x0cU, 0x0cU, 0x85U, 0x0cU },
    { 0x0cU, 0x0eU, 0x85U, 0x10U },
    { 0x0cU, 0x0fU, 0x85U, 0x12U },
    { 0x0cU, 0x10U, 0x85U, 0x14U },
    { 0x0cU, 0x14U, 0x85U, 0x16U },
    { 0x0cU, 0x15U, 0x85U, 0x18U },
    { 0x0cU, 0x16U, 0x85U, 0x28U },
    { 0x0cU, 0x17U, 0x85U, 0x1cU },
    { 0x0cU, 0x18U, 0x85U, 0x1eU },
    { 0x0cU, 0x19U, 0x85U, 0x20U },
    { 0x0cU, 0x1aU, 0x85U, 0x22U },
    { 0x0cU, 0x1bU, 0x85U, 0x24U },
    { 0x0cU, 0x1cU, 0x85U, 0x26U },
    { 0x14U, 0x20U, 0x85U, 0x2aU },
    { 0x14U, 0x21U, 0x85U, 0x39U },
    { 0x14U, 0x22U, 0x85U, 0x47U },
    { 0x14U, 0x23U, 0x85U, 0x4dU }
};

static const __code charger_init_step_t g_charger_init_b_tbl[10] = {
    { 0x0cU, 0x14U, 0x85U, 0x16U },
    { 0x0cU, 0x15U, 0x85U, 0x18U },
    { 0x0cU, 0x08U, 0x85U, 0x04U },
    { 0x0cU, 0x09U, 0x85U, 0x06U },
    { 0x0cU, 0x0aU, 0x85U, 0x08U },
    { 0x0cU, 0x0bU, 0x85U, 0x0aU },
    { 0x0cU, 0x0dU, 0x85U, 0x0eU },
    { 0x0cU, 0x0fU, 0x85U, 0x12U },
    { 0x0cU, 0x10U, 0x85U, 0x14U },
    { 0x0cU, 0x16U, 0x85U, 0x28U }
};

static const __code uint8_t s_wuc_desc_tbl[2016] = {
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x01U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x01U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x02U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x02U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x04U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x03U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x08U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x04U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x10U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x05U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x20U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x06U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x40U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x07U,
    0x01U, 0x1bU, 0x00U, 0x01U, 0x1bU, 0x04U, 0x01U, 0x1bU, 0x08U, 0x80U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x08U,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x02U, 0x09U,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x07U, 0x01U, 0x11U, 0x03U, 0x80U, 0x0aU,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x06U, 0x01U, 0x11U, 0x02U, 0x20U, 0x0bU,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x40U, 0x0cU,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x06U, 0x01U, 0x11U, 0x02U, 0x02U, 0x0dU,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x40U, 0x0eU,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x10U, 0x0fU,
    0x01U, 0x1bU, 0x01U, 0x01U, 0x1bU, 0x05U, 0x00U, 0xffU, 0xffU, 0x80U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x10U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x01U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x11U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x02U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x12U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x04U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x13U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x08U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x14U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x10U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x15U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x20U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x16U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x40U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x17U,
    0x01U, 0x1bU, 0x02U, 0x01U, 0x1bU, 0x06U, 0x01U, 0x1bU, 0x0aU, 0x80U, 0x01U, 0x11U, 0x05U, 0x01U, 0x11U, 0x01U, 0x20U, 0x18U,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x01U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x19U,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x02U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x1aU,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x04U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x1bU,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x08U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x1cU,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x10U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x1dU,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x20U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x1eU,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x40U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x1fU,
    0x01U, 0x1bU, 0x03U, 0x01U, 0x1bU, 0x07U, 0x01U, 0x1bU, 0x0bU, 0x80U, 0x01U, 0x11U, 0x04U, 0x01U, 0x11U, 0x00U, 0x20U, 0x20U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x01U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x21U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x02U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x22U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x04U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x23U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x08U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x24U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x10U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x25U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x20U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x26U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x40U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x27U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x80U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x28U,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x01U, 0x29U,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x02U, 0x2aU,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x04U, 0x2bU,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x08U, 0x2cU,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x10U, 0x2dU,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x20U, 0x2eU,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x40U, 0x2fU,
    0x01U, 0x1bU, 0x10U, 0x01U, 0x1bU, 0x11U, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x1dU, 0x01U, 0x11U, 0x1cU, 0x80U, 0x30U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x01U, 0x31U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x02U, 0x32U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x04U, 0x33U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x08U, 0x34U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x10U, 0x35U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x20U, 0x36U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x40U, 0x37U,
    0x01U, 0x1bU, 0x14U, 0x01U, 0x1bU, 0x15U, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x29U, 0x01U, 0x11U, 0x28U, 0x80U, 0x38U,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x01U, 0x39U,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x02U, 0x3aU,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x04U, 0x3bU,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x08U, 0x3cU,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x10U, 0x3dU,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x20U, 0x3eU,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x40U, 0x3fU,
    0x01U, 0x1bU, 0x18U, 0x01U, 0x1bU, 0x19U, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x31U, 0x01U, 0x11U, 0x30U, 0x80U, 0x40U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x2dU, 0x01U, 0x11U, 0x2cU, 0x20U, 0x41U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x2dU, 0x01U, 0x11U, 0x2cU, 0x40U, 0x42U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x2dU, 0x01U, 0x11U, 0x2cU, 0x80U, 0x43U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x01U, 0x44U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x02U, 0x45U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x04U, 0x46U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x08U, 0x47U,
    0x01U, 0x1bU, 0x1cU, 0x01U, 0x1bU, 0x1dU, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x10U, 0x48U,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x20U, 0x49U,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x40U, 0x4aU,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x35U, 0x01U, 0x11U, 0x34U, 0x80U, 0x4bU,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x01U, 0x4cU,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x02U, 0x4dU,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x04U, 0x4eU,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x08U, 0x4fU,
    0x01U, 0x1bU, 0x20U, 0x01U, 0x1bU, 0x21U, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x10U, 0x50U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x20U, 0x51U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x40U, 0x52U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x39U, 0x01U, 0x11U, 0x38U, 0x80U, 0x53U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x01U, 0x54U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x02U, 0x55U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x04U, 0x56U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x08U, 0x57U,
    0x01U, 0x1bU, 0x24U, 0x01U, 0x1bU, 0x25U, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x10U, 0x58U,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x20U, 0x59U,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x40U, 0x5aU,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x3dU, 0x01U, 0x11U, 0x3cU, 0x80U, 0x5bU,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x01U, 0x5cU,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x02U, 0x5dU,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x04U, 0x5eU,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x08U, 0x5fU,
    0x01U, 0x1bU, 0x28U, 0x01U, 0x1bU, 0x29U, 0x00U, 0xffU, 0xffU, 0x80U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x10U, 0x60U,
    0x01U, 0x1bU, 0x2cU, 0x01U, 0x1bU, 0x2dU, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x20U, 0x61U,
    0x01U, 0x1bU, 0x2cU, 0x01U, 0x1bU, 0x2dU, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x40U, 0x62U,
    0x01U, 0x1bU, 0x2cU, 0x01U, 0x1bU, 0x2dU, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x41U, 0x01U, 0x11U, 0x40U, 0x80U, 0x63U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x08U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x64U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x10U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x65U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x20U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x66U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x40U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x67U,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x80U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x68U,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x01U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x01U, 0x69U,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x02U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x02U, 0x6aU,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x04U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x04U, 0x6bU,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x08U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x08U, 0x6cU,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x10U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x10U, 0x6dU,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x20U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x20U, 0x6eU,
    0x01U, 0x1bU, 0x30U, 0x01U, 0x1bU, 0x31U, 0x00U, 0xffU, 0xffU, 0x40U, 0x01U, 0x11U, 0x45U, 0x01U, 0x11U, 0x44U, 0x40U, 0x6fU,
    0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x80U, 0x00U, 0xffU, 0xffU, 0x00U, 0xffU, 0xffU, 0x00U, 0x00U
};

#define WUC_SCRATCH_FLAG           XDATA_REG(uint8_t, 0x9698)
#define WUC_SCRATCH_MASK           XDATA_REG(uint8_t, 0x9699)

static __xdata volatile uint8_t *wuc_desc_ptr(uint8_t wuc_id, uint8_t off)
{
    const __code uint8_t *entry = s_wuc_desc_tbl + (uint16_t)wuc_id * 18U + off;
    uint16_t addr = (uint16_t)(((uint16_t)entry[1] << 8) | entry[2]);
    return XDATA_ARR(uint8_t, addr);
}

/* --------------------------------------------------------------------------
 * ite_wuc_enable_pin
 * Original: bank2:90fa (143B)
 * Configures edge sensitivity, clears pending status, and enables WUC/INTC.
 * -------------------------------------------------------------------------- */
void ite_wuc_enable_pin(uint8_t wuc_id, uint8_t edge_mode, uint8_t intc_en) BANKED
{
    const __code uint8_t *entry = s_wuc_desc_tbl + (uint16_t)wuc_id * 18U;
    uint8_t pin_mask = entry[9];
    uint8_t ier_mask = entry[16];
    volatile __xdata uint8_t *wuemr = wuc_desc_ptr(wuc_id, 0U);
    volatile __xdata uint8_t *wuesr = wuc_desc_ptr(wuc_id, 3U);

    WUC_SCRATCH_FLAG = intc_en;
    WUC_SCRATCH_MASK = ier_mask;

    if (edge_mode == 1U) {
        *wuemr |= pin_mask;
    } else {
        *wuemr &= (uint8_t)~pin_mask;
    }

    *wuesr = pin_mask;

    if (!((entry[6] == 0x00U) && (entry[7] == 0xffU) && (entry[8] == 0xffU))) {
        volatile __xdata uint8_t *wubemr = wuc_desc_ptr(wuc_id, 6U);
        if (intc_en == 0U) {
            *wubemr |= pin_mask;
        } else {
            *wubemr &= (uint8_t)~pin_mask;
        }
    }

    *wuc_desc_ptr(wuc_id, 13U) = ier_mask;
    *wuc_desc_ptr(wuc_id, 10U) |= ier_mask;
}

/* --------------------------------------------------------------------------
 * ite_wuc_write_reg_and_ier
 * Original: bank2:91a2 (21B)
 * Writes `val` to a WUC descriptor register offset and writes `ier_mask` to
 * the corresponding INTC IER register (WUC_DESC_BASE + wuc_id*18 + 13).
 * -------------------------------------------------------------------------- */
void ite_wuc_write_reg_and_ier(uint8_t wuc_id, uint8_t reg_off,
                               uint8_t val, uint8_t ier_mask)
{
    *wuc_desc_ptr(wuc_id, reg_off) = val;
    *wuc_desc_ptr(wuc_id, 13U) = ier_mask;
}

/* --------------------------------------------------------------------------
 * charger_post_step_a8e8
 * Original: bank0:a8e8 (12B)
 * Clears charger scratch bytes 0x8312..0x8314.
 * -------------------------------------------------------------------------- */
void charger_post_step_a8e8(void) BANKED
{
    XDATA_REG(uint8_t, 0x8312) = 0U;
    XDATA_REG(uint8_t, 0x8313) = 0U;
    XDATA_REG(uint8_t, 0x8314) = 0U;
}

/* --------------------------------------------------------------------------
 * charger_pre_step_a900
 * Original: bank0:a900 (11B)
 * Seeds SC8886 option register 0x8580..0x8581 to 0xe108.
 * -------------------------------------------------------------------------- */
void charger_pre_step_a900(void) BANKED
{
    g_charger_timeout_reg = 0xe108U;
}

/* --------------------------------------------------------------------------
 * pwr_seq_step_d73c / pwr_seq_step_d744
 * Originals: bank0:d73c (8B), bank0:d744 (8B)
 * Sets / clears bit 4 of GPIO port J (0x160a) during power sequence pulse D7.
 * -------------------------------------------------------------------------- */
void pwr_seq_step_d73c(void)
{
    ITE_GPIO_GPDRJ |= 0x10U;
}

void pwr_seq_step_d744(void)
{
    ITE_GPIO_GPDRJ &= (uint8_t)~0x10U;
}

static uint16_t be_addr_u16(uint8_t hi, uint8_t lo)
{
    return (uint16_t)(((uint16_t)hi << 8) | lo);
}

/* --------------------------------------------------------------------------
 * charger_secondary_poll
 * Original: bank0:a3dc (149B)
 * Polls secondary charger status/current registers over I2C channel 4.
 * -------------------------------------------------------------------------- */
void charger_secondary_poll(void)
{
    uint8_t state = XDATA_REG(uint8_t, 0x8480);
    uint8_t cnt;
    const __code charger_init_step_t *step;

    if ((state & 0x01U) == 0U) {
        g_charger_mode_reg = 0U;
        cnt = XDATA_REG(uint8_t, 0x8481);
        if (cnt >= 15U) {
            cnt = 0U;
            XDATA_REG(uint8_t, 0x8481) = 0U;
            XDATA_REG(uint8_t, 0x8480) = (uint8_t)(state | 0x01U);
            if (XDATA_REG(uint16_t, 0x8594) == 0U) {
                XDATA_REG(uint8_t, 0x8480) = 0U;
                return;
            }
        }
        step = &s_chg_sec_init_tbl[cnt];
    } else {
        cnt = XDATA_REG(uint8_t, 0x8481);
        if (cnt >= 9U) {
            cnt = 0U;
            XDATA_REG(uint8_t, 0x8481) = 0U;
            XDATA_REG(uint8_t, 0x8480) = (uint8_t)(state | 0x02U);
        }
        step = &s_chg_sec_poll_tbl[cnt];
    }

    g_chg_cmd_byte      = step->reg_cmd;
    g_chg_cmd_sub       = step->sub_idx;
    g_chg_cmd_word      = be_addr_u16(step->dst_hi, step->dst_lo);
    g_i2c_xfer_hdr_byte = step->sub_idx;
    g_i2c_xfer_data_hi  = step->dst_hi;
    g_i2c_xfer_data_lo  = step->dst_lo;
    g_i2c_xfer_pad      = 0U;

    (void)i2c_master_cmd_xfer(CHARGER_I2C_CH, step->reg_cmd, CHARGER_I2C_ADDR_R);
    XDATA_REG(uint8_t, 0x8481) = (uint8_t)(cnt + 1U);
}

extern void smba_slave_irq_handler(void) BANKED;
extern void smbb_slave_irq_handler(void) BANKED;
extern void smbc_slave_irq_handler(void) BANKED;
extern void smbd_slave_irq_handler(void) BANKED;
extern void smbe_slave_irq_handler(void) BANKED;
extern void smbf_slave_irq_handler(void) BANKED;
extern void smbus_async_send_byte_tail(uint8_t ch, uint8_t addr) BANKED;
extern void smbus_async_send_byte(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;
extern void smbus_async_write_byte(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;
extern void smbus_async_write_byte_data(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;
extern void smbus_async_read_byte(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;
extern void smbus_async_read_word_data(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;
extern void smbus_async_read_block(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;
extern void smbus_async_write_block(uint8_t ch, uint8_t addr, uint8_t cmd) BANKED;

static void smbus_dispatch_ch_cb(uint8_t cb_id)
{
    switch ((smbus_ch_cb_id_t)cb_id) {
    case SMBUS_CH_CB_A: smba_slave_irq_handler(); break;
    case SMBUS_CH_CB_B: smbb_slave_irq_handler(); break;
    case SMBUS_CH_CB_C: smbc_slave_irq_handler(); break;
    case SMBUS_CH_CB_D: smbd_slave_irq_handler(); break;
    case SMBUS_CH_CB_E: smbe_slave_irq_handler(); break;
    case SMBUS_CH_CB_F: smbf_slave_irq_handler(); break;
    default:            break;
    }
}

uint16_t swap_u16_bytes(uint16_t val) BANKED
{
    return (uint16_t)(((val & 0x00ffU) << 8) | ((val >> 8) & 0x00ffU));
}

/* ==========================================================================
 * PART 1: Core GPIO Inspection & Pin Dump (bank1:a5a7..a9b9)
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * gpio_dump_gpcr
 * Original: BANK1::a5a7 (548 bytes)
 * Note: Absorbs 16 tiny outlined helpers: bank1:a91b, a920, a921, a926, a927,
 * a92f, a94a, a952, a958, a965, a970, a977, a988, a98f, a99d, a9b9.
 * -------------------------------------------------------------------------- */
void gpio_dump_gpcr(uint16_t gpcr_addr, char port_letter)
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static __xdata uint8_t pin;
    static __xdata uint8_t gpcr;
    static __xdata uint8_t mode;
    static const char __code * __xdata pull_up;
    static const char __code * __xdata pull_down;
    static __xdata uint8_t level;
    static __xdata uint8_t gpot;
    static const char __code * __xdata od_str;

    for (pin = 0U; pin < 8U; pin++) {
        gpcr = XDATA_REG(uint8_t, gpcr_addr + pin);
        mode = (uint8_t)(gpcr & 0xc0U);
        pull_up   = ((gpcr & 0x04U) != 0U) ? STR_PU : STR_SPACE2;
        pull_down = ((gpcr & 0x02U) != 0U) ? STR_PD : STR_SPACE2;
        level = ((XDATA_REG(uint8_t, (uint16_t)(0x15c0U + (uint8_t)port_letter)) & (uint8_t)(1U << pin)) != 0U) ? 1U : 0U;

        if (mode == 0x40U) {
            if (port_letter == 'C' || port_letter == 'G' ||
                port_letter == 'I' || port_letter == 'M') {
                ec_log_printf(1U, FMT_GPCR_NA, port_letter, pin, gpcr,
                              STR_OUTPUT, pull_up, pull_down, level);
            } else {
                gpot = XDATA_REG(uint8_t, (uint16_t)(ITE_GPIO_GPOT_CHAR_BASE + (uint8_t)port_letter));
                od_str = ((gpot & (uint8_t)(1U << pin)) != 0U) ? STR_OD : STR_PUSHPULL;
                ec_log_printf(1U, FMT_GPCR_OT, port_letter, pin, gpcr,
                              STR_OUTPUT, pull_up, pull_down, level, od_str);
            }
        } else if (mode == 0x80U) {
            ec_log_printf(1U, FMT_GPCR_VAL, port_letter, pin, gpcr,
                          STR_INPUT, pull_up, pull_down, level);
        } else if (mode == 0x00U) {
            ec_log_printf(1U, FMT_GPCR_ALT, port_letter, pin, gpcr,
                          STR_ALT, pull_up, pull_down);
        }
    }
    ec_log_printf(1U, STR_CRLF);
}

/* ==========================================================================
 * PART 2: PCA9535 I2C IO Expander Driver (bank1:ac0c..aec5)
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * pca9535_write_reg
 * Original: BANK1::ac0c (60 bytes)
 * Note: Absorbs outlined fragments bank1:b349, b3d7.
 * -------------------------------------------------------------------------- */
uint8_t pca9535_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t ok;

    g_i2c_xfer_val_slot = value;
    g_i2c_xfer_hdr_byte = reg;
    g_i2c_xfer_data_hi  = (uint8_t)((uint16_t)&g_i2c_xfer_val_slot >> 8);
    g_i2c_xfer_data_lo  = (uint8_t)((uint16_t)&g_i2c_xfer_val_slot & 0xffU);
    g_i2c_xfer_pad      = 0U;
    ok = i2c_master_cmd_xfer(PCA9535_I2C_CH, 0x88U, PCA9535_I2C_ADDR);
    if (ok != 1U) {
        ec_log_printf(1U, FMT_PCA_WRITE_FAIL, reg);
    }
    return ok;
}

/* --------------------------------------------------------------------------
 * pca9535_read_reg
 * Original: BANK1::ac48 (71 bytes)
 * Note: Absorbs outlined fragments bank1:b349, b3d7.
 * -------------------------------------------------------------------------- */
uint8_t pca9535_read_reg(uint8_t reg, uint8_t __xdata *out_val)
{
    uint8_t ok;

    g_i2c_xfer_hdr_byte = reg;
    g_i2c_xfer_data_hi  = (uint8_t)((uint16_t)out_val >> 8);
    g_i2c_xfer_data_lo  = (uint8_t)((uint16_t)out_val & 0xffU);
    g_i2c_xfer_pad      = 0U;
    ok = i2c_master_cmd_xfer(PCA9535_I2C_CH, 0x08U, PCA9535_I2C_ADDR);
    if (ok != 1U) {
        ec_log_printf(1U, FMT_PCA_READ_FAIL, reg);
    }
    return ok;
}

/* --------------------------------------------------------------------------
 * pca9535_write_pin
 * Original: BANK1::ac8f (111 bytes)
 * Note: Absorbs outlined fragments bank1:abd7, b351, b39f.
 * -------------------------------------------------------------------------- */
uint8_t pca9535_write_pin(uint8_t port, uint8_t pin, uint8_t value)
{
    uint8_t reg = (port == 0U) ? 0x02U : 0x03U;
    static __xdata uint8_t cur;
    cur = 0U;

    g_pca9535_op_args[0] = port;
    g_pca9535_op_args[1] = pin;
    g_pca9535_op_args[2] = value;
    g_pca9535_op_args[3] = reg;
    pca9535_read_reg(reg, &cur);

    if (port != 0U) {
        pin = (uint8_t)(pin - 8U);
    }
    if (value == 0U) {
        cur = (uint8_t)(cur & (uint8_t)(~(uint8_t)(1U << pin)));
    } else {
        cur = (uint8_t)(cur | (uint8_t)(1U << pin));
    }
    g_pca9535_op_args[4] = cur;
    return pca9535_write_reg(reg, cur);
}

/* --------------------------------------------------------------------------
 * pca9535_dump_all_regs
 * Original: BANK1::ad6f (136 bytes)
 * Note: Absorbs outlined helpers bank1:adf7, ae0d, ae23, b344, b346, b3b0.
 * -------------------------------------------------------------------------- */
void pca9535_dump_all_regs(void)
{
    g_pca9535_dump_byte = 0U;
    pca9535_read_reg(0U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_IN0, g_pca9535_dump_byte);
    pca9535_read_reg(1U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_IN1, g_pca9535_dump_byte);
    pca9535_read_reg(2U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_OUT0, g_pca9535_dump_byte);
    pca9535_read_reg(3U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_OUT1, g_pca9535_dump_byte);
    pca9535_read_reg(4U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_INV0, g_pca9535_dump_byte);
    pca9535_read_reg(5U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_INV1, g_pca9535_dump_byte);
    pca9535_read_reg(6U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_CFG0, g_pca9535_dump_byte);
    pca9535_read_reg(7U, &g_pca9535_dump_byte);
    ec_log_printf(1U, FMT_PCA_CFG1, g_pca9535_dump_byte);
}

/* --------------------------------------------------------------------------
 * pca9535_init_defaults
 * Original: BANK1::ae2d (81 bytes)
 * Note: Absorbs outlined helper bank1:ae7e (writes 0xff to reg 6 and reg 7).
 * -------------------------------------------------------------------------- */
void pca9535_init_defaults(void) BANKED
{
    static __xdata uint8_t dummy[2];

    dummy[0] = 0U;
    dummy[1] = 0U;
    pca9535_read_reg(0U, &dummy[0]);
    pca9535_read_reg(1U, &dummy[1]);
    pca9535_write_reg(6U, 0xffU);
    pca9535_write_reg(7U, 0xffU);
    pca9535_write_reg(3U, g_pca9535_port1_cfg);
}

/* --------------------------------------------------------------------------
 * ioexp_check_present
 * Original: BANK1::ae91 (52 bytes)
 * Note: Absorbs outlined fragment bank1:b3d8.
 * -------------------------------------------------------------------------- */
uint8_t ioexp_check_present(void) BANKED
{
    uint8_t ok;

    g_i2c_rx_scratch    = 0U;
    g_i2c_xfer_hdr_byte = 0x00U;
    g_i2c_xfer_data_hi  = (uint8_t)((uint16_t)&g_i2c_rx_scratch >> 8);
    g_i2c_xfer_data_lo  = (uint8_t)((uint16_t)&g_i2c_rx_scratch & 0xffU);
    g_i2c_xfer_pad      = 0U;
    ok = i2c_master_cmd_xfer(PCA9535_I2C_CH, 0x08U, PCA9535_I2C_ADDR);
    if (ok != 1U) {
        ec_log_printf(1U, FMT_IOEXP_MISSING);
    }
    return ok;
}

/* --------------------------------------------------------------------------
 * pca9535_read_board_id
 * Original: BANK1::aec5 (153 bytes)
 * Reads PCA9535 inputs and encodes GPDRJ[1:0]/GPDRF[1:0] board-ID straps.
 * -------------------------------------------------------------------------- */
uint8_t pca9535_read_board_id(void) BANKED
{
    static __xdata uint8_t port0_val;
    static __xdata uint8_t port1_val;
    uint8_t raw_straps;
    uint8_t encoded;
    port0_val = 0U;
    port1_val = 0U;

    pca9535_read_reg(0U, &port0_val);
    pca9535_read_reg(1U, &port1_val);

    raw_straps = (uint8_t)(((ITE_GPIO_GPDRJ & 0x03U) << 2) | (ITE_GPIO_GPDRF & 0x03U));
    g_board_id_straps = raw_straps;

    encoded = (uint8_t)((raw_straps & 0x07U) << 3);
    encoded = (uint8_t)(encoded | ((raw_straps & 0x08U) << 4));
    encoded = (uint8_t)(encoded | 0x04U);

    g_board_id_encoded      = encoded;
    g_ec_cmd_status_9557[0] = 0U;
    g_board_id_cur          = encoded;
    ec_log_printf(1U, FMT_PCA_ID, (uint16_t)encoded, 0U, encoded);
    return (uint8_t)(encoded & 0x3fU);
}

/* ==========================================================================
 * PART 3: GPIO Port Edge Polling & OS_RGPIO / OS_WGPIO (bank1:c8a4..d35f)
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * gpio_poll_port_a_pd_int
 * Original: BANK1::c8a4 (289 bytes)
 * Note: Absorbs outlined fragments bank1:d219, d22c, d235, d243.
 * -------------------------------------------------------------------------- */
void gpio_poll_port_a_pd_int(void)
{
    if ((g_gpio_evt_1a & 0x01U) != 0U) {
        g_gpio_evt_1a = (uint8_t)(g_gpio_evt_1a & 0xfeU);
        ec_log_printf(1U, FMT_PD1_INT, ITE_GPIO_GPDRA,
                      ((ITE_GPIO_GPDRA & 0x40U) != 0U) ? 1U : 0U);
        if ((ITE_GPIO_GPDRA & 0x40U) == 0U) {
            uint8_t port_id = pd_trigger_interrupt_slave();
            if (port_id == 1U) {
                uint8_t attached = pd_get_port1_attached();
                ec_log_printf(1U, FMT_PD1_CABLE, (attached != 0U) ? STR_ATTACHED : STR_UNATTACHED);
                if (attached == 1U) {
                    pd_parse_src_pdo(0xceU);
                } else {
                    g_pd_p1_extra_94fe = 0U;
                    g_pd_p1_extra_94fc = 0U;
                    g_pd_pwr_budget_p1 = 0U;
                    g_pd_p1_volt_mv    = 0U;
                    g_pd_p1_curr_ma    = 0U;
                }
            }
            if (port_id == 2U) {
                uint8_t attached = pd_get_port2_attached();
                ec_log_printf(1U, FMT_PD2_CABLE, (attached != 0U) ? STR_ATTACHED : STR_UNATTACHED);
                if (attached == 1U) {
                    pd_parse_src_pdo(0xd0U);
                } else {
                    g_pd_p1_extra_94fe = 0U;
                    g_pd_p1_extra_94fc = 0U;
                    g_pd_pwr_budget_p2 = 0U;
                    g_pd_p2_volt_mv    = 0U;
                    g_pd_p2_curr_ma    = 0U;
                }
            }
        }
    }

    if ((g_gpio_evt_1a & 0x02U) != 0U) {
        g_gpio_evt_1a = (uint8_t)(g_gpio_evt_1a & 0xfdU);
        ec_log_printf(1U, FMT_PD2_INT, ITE_GPIO_GPDRA,
                      ((ITE_GPIO_GPDRA & 0x80U) != 0U) ? 1U : 0U);
        if ((ITE_GPIO_GPDRA & 0x80U) == 0U) {
            uint8_t port_id = pd_trigger_interrupt_slave();
            if (port_id == 1U) {
                uint8_t attached = pd_get_port1_attached();
                ec_log_printf(1U, FMT_PD1_CABLE, (attached != 0U) ? STR_ATTACHED : STR_UNATTACHED);
                if (attached == 1U) {
                    pd_parse_src_pdo(0xceU);
                } else {
                    g_pd_p1_extra_94fe = 0U;
                    g_pd_p1_extra_94fc = 0U;
                }
            }
            if (port_id == 2U) {
                uint8_t attached = pd_get_port2_attached();
                ec_log_printf(1U, FMT_PD2_CABLE, (attached != 0U) ? STR_ATTACHED : STR_UNATTACHED);
                if (attached == 1U) {
                    pd_parse_src_pdo(0xd0U);
                } else {
                    g_pd_p1_extra_94fe = 0U;
                    g_pd_p1_extra_94fc = 0U;
                }
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * gpio_poll_port_b_pwr_key
 * Original: BANK1::ca18 (361 bytes)
 * Note: Absorbs outlined fragments bank1:cb81, d219, d22c, d24e, d250, d28f,
 * d2e6, d35f.
 * -------------------------------------------------------------------------- */
void gpio_poll_port_b_pwr_key(void)
{
    if ((g_gpio_evt_1c & 0x08U) != 0U) {
        g_gpio_evt_1c = (uint8_t)(g_gpio_evt_1c & 0xf7U);
        if (g_sys_power_state == PWR_STATE_S0 || g_sys_power_state == PWR_STATE_STR) {
            if (g_ec_cmd_ctrl_9363 == 0U) {
                if ((ITE_GPIO_GPDRB & 0x08U) != 0U) {
                    acpi_int_event_set(0x02U);
                }
            } else if (g_ec_cmd_ctrl_9363 == 1U) {
                acpi_int_event_set(((ITE_GPIO_GPDRB & 0x08U) != 0U) ? 0x02U : 0x40U);
            }
        }
        ec_log_printf(1U, FMT_PWR_KEY,
                      ((ITE_GPIO_GPDRB & 0x08U) == 0U) ? STR_PRESS : STR_RELEASE);
    }

    if ((g_gpio_evt_1c & 0x01U) != 0U) {
        g_gpio_evt_1c = (uint8_t)(g_gpio_evt_1c & 0xfeU);
        if ((ITE_GPIO_GPDRB & 0x01U) == 0U) {
            g_ac_present_flag = 1U;
            g_pwr_init_flags  = (uint8_t)(g_pwr_init_flags | 0x01U);
            acpi_int_event_set(0x04U);
        } else {
            g_ac_present_flag = 0U;
            g_pwr_init_flags  = (uint8_t)(g_pwr_init_flags & 0xfeU);
            acpi_int_event_set(0x08U);
        }
        ec_log_printf(1U, FMT_ADAPTER_PLUG,
                      ((ITE_GPIO_GPDRB & 0x01U) == 0U) ? STR_IN : STR_OUT);
        if ((ITE_GPIO_GPDRB & 0x05U) == 0U) {
            if (g_bat_rsoc_raw <= 0x5fU) {
                g_pwr_init_flags = (uint8_t)((g_pwr_init_flags | 0x08U) & 0xfbU);
            }
        } else if ((ITE_GPIO_GPDRB & 0x01U) != 0U) {
            g_pwr_init_flags = (uint8_t)((g_pwr_init_flags | 0x04U) & 0xf7U);
        }
        led_blink_update();
        bat_poll_status_and_protect();
    }

    if ((g_gpio_evt_1c & 0x04U) != 0U) {
        g_gpio_evt_1c = (uint8_t)(g_gpio_evt_1c & 0xfbU);
        acpi_int_event_set(0x10U);
        ec_log_printf(1U, FMT_BAT_PLUG,
                      ((ITE_GPIO_GPDRB & 0x04U) == 0U) ? STR_IN : STR_OUT);
        if ((ITE_GPIO_GPDRB & 0x04U) == 0U) {
            g_pwr_init_flags = (uint8_t)(g_pwr_init_flags | 0x02U);
        } else {
            g_pwr_init_flags = (uint8_t)(g_pwr_init_flags & 0xfdU);
        }
        g_pwr_btn_clear_9570 = 0U;
    }

    if ((g_gpio_evt_1c & 0x20U) != 0U) {
        g_gpio_evt_1c = (uint8_t)(g_gpio_evt_1c & 0xdfU);
        if ((ITE_GPIO_GPDRB & 0x20U) != 0U && g_sys_power_state == PWR_STATE_STR) {
            g_sys_power_state = PWR_STATE_SD;
        }
        ec_log_printf(1U, FMT_SOC_SLP5, ITE_GPIO_GPDRB,
                      ((ITE_GPIO_GPDRB & 0x20U) != 0U) ? 1U : 0U);
    }
}

/* --------------------------------------------------------------------------
 * gpio_poll_port_c_lid_als
 * Original: BANK1::cb8b (140 bytes)
 * Note: Absorbs outlined fragments bank1:d205, d219, d274, d278, d2c8.
 * -------------------------------------------------------------------------- */
void gpio_poll_port_c_lid_als(void)
{
    if ((g_gpio_evt_1d & 0x01U) != 0U) {
        g_gpio_evt_1d = (uint8_t)(g_gpio_evt_1d & 0xfeU);
        acpi_int_event_set(0x0100U);
        ec_log_printf(1U, FMT_LID, ITE_GPIO_GPDRC, STR_OPEN);
    }
    if ((g_gpio_evt_1d & 0x02U) != 0U) {
        g_gpio_evt_1d = (uint8_t)(g_gpio_evt_1d & 0xfdU);
        if (g_sys_power_state == PWR_STATE_S0) {
            acpi_int_event_set(0x1000U);
        }
        ec_log_printf(1U, FMT_ALS, ITE_GPIO_GPDRC, STR_TRIGGER);
    }
    if ((g_gpio_evt_1d & 0x10U) != 0U) {
        g_gpio_evt_1d = (uint8_t)(g_gpio_evt_1d & 0xefU);
        acpi_int_event_set(0x0200U);
        ec_log_printf(1U, FMT_WIFI_SW, ITE_GPIO_GPDRC,
                      ((ITE_GPIO_GPDRC & 0x10U) != 0U) ? 1U : 0U);
    }
    if ((g_gpio_evt_1d & 0x40U) != 0U) {
        g_gpio_evt_1d = (uint8_t)(g_gpio_evt_1d & 0xbfU);
        ec_log_printf(1U, FMT_DEPOP_MUTE, ITE_GPIO_GPDRC, STR_TRIGGER);
    }
}

/* --------------------------------------------------------------------------
 * gpio_poll_port_d_prochot_rst
 * Original: BANK1::cc17 (240 bytes)
 * Note: Absorbs outlined fragments bank1:d219, d221, d223, d24e, d354, d358.
 * -------------------------------------------------------------------------- */
void gpio_poll_port_d_prochot_rst(void)
{
    if ((g_gpio_evt_1e & 0x20U) != 0U) {
        g_gpio_evt_1e = (uint8_t)(g_gpio_evt_1e & 0xdfU);
        g_prochot_status = 0U;
        ec_log_printf(1U, FMT_PROCHOT, ITE_GPIO_GPDRD,
                      ((ITE_GPIO_GPDRD & 0x20U) != 0U) ? 1U : 0U,
                      g_prochot_status);
    }

    if ((g_gpio_evt_1e & 0x02U) != 0U) {
        g_gpio_evt_1e = (uint8_t)(g_gpio_evt_1e & 0xfdU);
        if ((ITE_GPIO_GPDRD & 0x02U) != 0U) {
            ec_log_printf(1U, FMT_PLT_RST, ITE_GPIO_GPDRD, 0U);
            if (g_sys_power_state != PWR_STATE_STR) {
                delay_ms_busy(1000U);
                if ((ITE_GPIO_GPDRB & 0x20U) == 0U && (ITE_GPIO_GPDRH & 0x01U) == 0U) {
                    ec_log_printf(1U, FMT_WARM_REBOOT);
                    pwm_set_duty_pct(0U, 0U);
                    g_pd_active_flags_18 = (uint8_t)(g_pd_active_flags_18 & 0xfbU);
                }
            }
        }
    }

    if ((g_gpio_evt_1e & 0x10U) != 0U) {
        g_gpio_evt_1e = (uint8_t)(g_gpio_evt_1e & 0xefU);
        ec_log_printf(1U, FMT_SOC_PWR_OK, ITE_GPIO_GPDRD,
                      ((ITE_GPIO_GPDRD & 0x10U) == 0U) ? 1U : 0U);
        if ((ITE_GPIO_GPDRB & 0x20U) == 0U && (ITE_GPIO_GPDRH & 0x01U) == 0U &&
            (ITE_GPIO_GPDRD & 0x10U) != 0U) {
            ec_backup_regs_sync(0x10UL);
        }
    }
}

/* --------------------------------------------------------------------------
 * gpio_poll_port_h_slp_pg
 * Original: BANK1::cd07 (437 bytes)
 * Note: Absorbs outlined fragments bank1:cebc, cec4, d20e, d210, d219, d250,
 * d274, d2cf.
 * -------------------------------------------------------------------------- */
void gpio_poll_port_h_slp_pg(void)
{
    if ((g_gpio_evt_1f & 0x01U) != 0U) {
        g_gpio_evt_1f = (uint8_t)(g_gpio_evt_1f & 0xfeU);
        if ((ITE_GPIO_GPDRH & 0x10U) != 0U || g_sys_power_state <= PWR_STATE_SD) {
            if (g_sys_power_state == PWR_STATE_S0 && (ITE_GPIO_GPDRH & 0x01U) == 0U &&
                (g_gpio_evt_1b & 0x02U) != 0U) {
                ec_log_printf(1U, FMT_S3_P_OFF);
                ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD & 0xfeU);
                if ((ITE_GPIO_GPDRB & 0x20U) == 0U && (g_gpio_evt_1b & 0x08U) != 0U) {
                    ec_log_printf(1U, FMT_S5_P_OFF);
                    ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ & 0x7fU);
                }
                delay_ms_busy(0x1973U);
            }
            g_gpio_evt_1b = (uint8_t)(g_gpio_evt_1b & 0xf0U);

            if ((ITE_GPIO_GPDRH & 0x01U) == 0U) {
                if ((ITE_GPIO_GPDRB & 0x20U) == 0U) {
                    ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ | 0x80U);
                }
                ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD | 0x01U);
                if ((ITE_GPIO_GPDRB & 0x20U) == 0U && (ITE_GPIO_GPDRH & 0x01U) == 0U) {
                    ITE_GPIO_GPDRH = (uint8_t)(ITE_GPIO_GPDRH | 0x08U);
                    g_sys_power_state = PWR_STATE_S0;
                }
            } else {
                ec_log_printf(1U, FMT_S3_N_OFF);
                ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD & 0xfeU);
                if ((ITE_GPIO_GPDRB & 0x20U) != 0U) {
                    ec_log_printf(1U, FMT_S5_N_OFF);
                    ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ & 0x7fU);
                }
                ITE_GPIO_GPDRH = (uint8_t)(ITE_GPIO_GPDRH & 0xf7U);
                if ((ITE_GPIO_GPDRB & 0x20U) == 0U) {
                    g_sys_power_state = PWR_STATE_STR;
                } else {
                    g_sys_power_state = PWR_STATE_SD;
                }
            }
        }
        ec_log_printf(1U, FMT_SOC_SLP3, ITE_GPIO_GPDRH,
                      ((ITE_GPIO_GPDRH & 0x01U) != 0U) ? 1U : 0U);
    }

    if ((g_gpio_evt_1f & 0x04U) != 0U) {
        g_gpio_evt_1f = (uint8_t)(g_gpio_evt_1f & 0xfbU);
        if ((ITE_GPIO_GPDRH & 0x04U) != 0U) {
            ec_log_printf(1U, FMT_THERMTRIP_SHUTDOWN);
            ec_backup_regs_sync(0x01UL);
        }
        ec_log_printf(1U, FMT_THERMTRIP_INT, ITE_GPIO_GPDRH, STR_TRIGGER);
    }

    if ((g_gpio_evt_1f & 0x10U) != 0U) {
        g_gpio_evt_1f = (uint8_t)(g_gpio_evt_1f & 0xefU);
        ec_log_printf(1U, FMT_SYS_S0_PG, ITE_GPIO_GPDRH,
                      ((ITE_GPIO_GPDRH & 0x10U) != 0U) ? 1U : 0U);
        if ((ITE_GPIO_GPDRB & 0x20U) == 0U && (ITE_GPIO_GPDRH & 0x01U) == 0U &&
            (ITE_GPIO_GPDRH & 0x10U) == 0U) {
            ec_backup_regs_sync(0x04UL);
        }
    }

    if ((g_gpio_evt_1f & 0x40U) != 0U) {
        g_gpio_evt_1f = (uint8_t)(g_gpio_evt_1f & 0xbfU);
        ec_log_printf(1U, FMT_SYS_S3_PG, ITE_GPIO_GPDRH,
                      ((ITE_GPIO_GPDRH & 0x40U) != 0U) ? 1U : 0U);
        if ((ITE_GPIO_GPDRB & 0x20U) == 0U && (ITE_GPIO_GPDRH & 0x01U) == 0U &&
            (ITE_GPIO_GPDRH & 0x40U) == 0U) {
            ec_backup_regs_sync(0x08UL);
        }
    }
}

/* --------------------------------------------------------------------------
 * gpio_poll_dock_plug
 * Original: BANK1::cecc (51 bytes)
 * -------------------------------------------------------------------------- */
void gpio_poll_dock_plug(void)
{
    if ((g_gpio_evt_1a & 0x08U) != 0U) {
        g_gpio_evt_1a = (uint8_t)(g_gpio_evt_1a & 0xf7U);
        acpi_int_event_set(0x0400U);
        ec_log_printf(1U, FMT_DOCK_PLUG,
                      ((ITE_GPIO_GPDRI & 0x40U) == 0U) ? STR_IN : STR_OUT);
    }
}

/* --------------------------------------------------------------------------
 * gpio_poll_port_j_alw_pg
 * Original: BANK1::cf47 (111 bytes, tail at BANK1::ceff)
 * Top-level GPIO edge event dispatcher called from main super-loop.
 * Note: Absorbs outlined fragment bank1:d2ab.
 * -------------------------------------------------------------------------- */
void gpio_poll_port_j_alw_pg(void) BANKED
{
    gpio_poll_port_a_pd_int();
    if ((g_gpio_evt_1f & 0x03U) == 0x03U) {
        gpio_poll_port_b_pwr_key();
        gpio_poll_port_h_slp_pg();
    } else {
        gpio_poll_port_h_slp_pg();
        gpio_poll_port_b_pwr_key();
    }
    gpio_poll_port_c_lid_als();
    gpio_poll_port_d_prochot_rst();
    gpio_poll_dock_plug();

    if ((g_gpio_evt_1a & 0x10U) != 0U) {
        g_gpio_evt_1a = (uint8_t)(g_gpio_evt_1a & 0xefU);
        ec_log_printf(1U, FMT_SYS_ALW_PG, ITE_GPIO_GPDRJ,
                      ((ITE_GPIO_GPDRJ & 0x08U) != 0U) ? 1U : 0U);
    }
    if ((g_gpio_evt_1a & 0x04U) != 0U) {
        g_gpio_evt_1a = (uint8_t)(g_gpio_evt_1a & 0xfbU);
        acpi_int_event_set(0x0800U);
        ec_log_printf(1U, FMT_WWAN_SW, ITE_GPIO_GPDRJ,
                      ((ITE_GPIO_GPDRJ & 0x40U) != 0U) ? 1U : 0U);
    }
}

/* --------------------------------------------------------------------------
 * OS_RGPIO
 * Original: BANK1::cfb8 (244 bytes)
 * Note: Absorbs outlined fragments bank1:d265, d288, d29a, d2ba, d2db.
 * -------------------------------------------------------------------------- */
uint8_t OS_RGPIO(uint8_t pin_id)
{
    uint8_t level = 0U;

    if (pin_id < GPIO_PIN_IOEXP_BASE) {
        uint8_t port = (uint8_t)(pin_id >> 3);
        uint8_t bit  = (uint8_t)(pin_id & 0x07U);
        ec_log_printf(1U, FMT_OS_RGPIO_PIN, port, bit);

        if (pin_id < GPIO_PIN_MAX_BANK) {
            uint8_t val = XDATA_REG(uint8_t, (uint16_t)(ITE_GPIO_GPDR_BASE + port));
            level = ((val & (uint8_t)(1U << bit)) != 0U) ? 1U : 0U;
        } else if (pin_id <= GPIO_PIN_PORT_M_END) {
            level = ((ITE_GPIO_GPDRM & (uint8_t)(1U << bit)) != 0U) ? 1U : 0U;
        }
    }
    /* Stock bank1:abe3 (0xc8..0xd7) omits PCA9535 read and always returns 0. */

    ec_log_printf(1U, FMT_OS_RGPIO_VAL, pin_id, level);
    return level;
}

/* --------------------------------------------------------------------------
 * OS_WGPIO
 * Original: BANK1::d0ac (345 bytes)
 * Note: Absorbs outlined fragments bank1:d257, d265, d27e, d29a, d2db, d2ed.
 * -------------------------------------------------------------------------- */
void OS_WGPIO(uint8_t pin_id, uint8_t value) BANKED
{
    uint8_t i;
    uint8_t allowed = 0U;

    ec_log_printf(1U, FMT_OS_WGPIO_VAL, pin_id, value);
    for (i = 0U; i < 7U; i++) {
        if (pin_id == g_os_wgpio_allowlist[i]) {
            allowed = 1U;
            break;
        }
    }
    if (allowed != 1U && pin_id < GPIO_PIN_IOEXP_BASE) {
        ec_log_printf(1U, FMT_OS_WGPIO_INVALID, pin_id);
        return;
    }

    if (pin_id < GPIO_PIN_IOEXP_BASE) {
        uint8_t port = (uint8_t)(pin_id >> 3);
        uint8_t bit  = (uint8_t)(pin_id & 0x07U);
        uint8_t mask = (uint8_t)(1U << bit);
        ec_log_printf(1U, FMT_OS_WGPIO_PIN, port, bit);

        if (pin_id < GPIO_PIN_MAX_BANK) {
            uint16_t addr = (uint16_t)(ITE_GPIO_GPDR_BASE + port);
            if (value == 0U) {
                XDATA_REG(uint8_t, addr) = (uint8_t)(XDATA_REG(uint8_t, addr) & (uint8_t)(~mask));
            } else if (value == 1U) {
                XDATA_REG(uint8_t, addr) = (uint8_t)(XDATA_REG(uint8_t, addr) | mask);
            }
        } else if (pin_id <= GPIO_PIN_PORT_M_END) {
            if (value == 0U) {
                ITE_GPIO_GPDRM = (uint8_t)(ITE_GPIO_GPDRM & (uint8_t)(~mask));
            } else if (value == 1U) {
                ITE_GPIO_GPDRM = (uint8_t)(ITE_GPIO_GPDRM | mask);
            }
        }
    }
    /* Stock bank1:abd7 (0xc8..0xd7) is a no-op stub with no I2C traffic. */
}

/* --------------------------------------------------------------------------
 * gpio_enable_port_c_outputs
 * Original: BANK1::cf6e (29 bytes)
 * -------------------------------------------------------------------------- */
void gpio_enable_port_c_outputs(void) BANKED
{
    ITE_GPIO_GPDRC = (uint8_t)(ITE_GPIO_GPDRC | 0x40U);
    OS_WGPIO(0xcdU, 1U);
    OS_WGPIO(0xd6U, 1U);
    ITE_GPIO_GPDRC = (uint8_t)(ITE_GPIO_GPDRC | 0x01U);
}

/* --------------------------------------------------------------------------
 * gpio_log_gpdrb_toggle
 * Original: BANK1::cf8b (45 bytes)
 * -------------------------------------------------------------------------- */
void gpio_log_gpdrb_toggle(void)
{
    g_gpdrb_log_cnt++;
    if ((g_gpdrb_log_cnt & 0x03U) == 1U) {
        ITE_GPIO_GPDRM = (uint8_t)(ITE_GPIO_GPDRM & 0xfdU);
    } else {
        ITE_GPIO_GPDRM = (uint8_t)(ITE_GPIO_GPDRM | 0x02U);
    }
    ec_log_printf(1U, FMT_GPDRB_DBG, ITE_GPIO_GPDRB, ITE_GCTRL_2060);
}

/* ==========================================================================
 * PART 4: Board / Power / Alt-Func GPIO Helpers (bank0:984f, 9fba, cbc9..d788)
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * gpio_check_gpcrc_alt_pu
 * Original: BANK0::984f (45 bytes)
 * -------------------------------------------------------------------------- */
void gpio_check_gpcrc_alt_pu(void)
{
    g_boot_mode_flag = 0U;
    if ((ITE_GPIO_GPCRC3 & 0xfbU) == 0U) {
        g_boot_mode_flag++;
    }
    if ((ITE_GPIO_GPCRC5 & 0xfbU) == 0U) {
        g_boot_mode_flag++;
    }
    if (g_boot_mode_flag != 0U) {
        g_kbc_ctrl_byte_2d = (uint8_t)(g_kbc_ctrl_byte_2d | 0x02U);
    } else {
        g_kbc_ctrl_byte_2d = (uint8_t)(g_kbc_ctrl_byte_2d & 0xfdU);
    }
}

/* --------------------------------------------------------------------------
 * gpio_update_gpc0_from_slp3
 * Original: BANK0::9fba (37 bytes)
 * -------------------------------------------------------------------------- */
void gpio_update_gpc0_from_slp3(void)
{
    if (g_sys_power_state == PWR_STATE_S0 && (ITE_GPIO_GPDRH & 0x10U) != 0U) {
        ITE_GPIO_GPDRC = (uint8_t)(ITE_GPIO_GPDRC | 0x01U);
    } else if (g_sys_power_state != PWR_STATE_STR) {
        ITE_GPIO_GPDRC = (uint8_t)(ITE_GPIO_GPDRC & 0xfeU);
    }
}

/* --------------------------------------------------------------------------
 * gpio_config_gcr_mux_cbc9
 * Original: BANK0::cbc9 (41 bytes)
 * -------------------------------------------------------------------------- */
void gpio_config_gcr_mux_cbc9(void) BANKED
{
    ITE_GPIO_GCR_16e5 = (uint8_t)(ITE_GPIO_GCR_16e5 & 0xfbU);
    ITE_GPIO_GCR_16e5 = (uint8_t)(ITE_GPIO_GCR_16e5 & 0xfdU);
    ITE_GPIO_GCR_16e4 = (uint8_t)(ITE_GPIO_GCR_16e4 & 0xdfU);
    ITE_GPIO_GCR_16e4 = (uint8_t)(ITE_GPIO_GCR_16e4 & 0xefU);
    ITE_GPIO_GCR14    = (uint8_t)(ITE_GPIO_GCR14 | 0x20U);
    ITE_GPIO_GCR14    = (uint8_t)(ITE_GPIO_GCR14 | 0x10U);
    ITE_GPIO_GCR_16e6 = (uint8_t)(ITE_GPIO_GCR_16e6 & 0x9fU);
}

static uint8_t pwr_stage_ok(uint8_t stage)
{
    g_pwr_seq_stage = stage;
    return 1U;
}

static uint8_t pwr_stage_wait(uint8_t stage)
{
    g_pwr_seq_stage = stage;
    return 0U;
}

/* Power-sequence GPIO stage checks (BANK0::cd7d..d788) */
uint8_t gpio_stage_check_alw_pg_a4(void) BANKED /* Original: BANK0::cd7d (22 bytes) */
{
    return ((ITE_GPIO_GPDRJ & 0x08U) != 0U) ? pwr_stage_ok(0xa4U) : pwr_stage_wait(0x14U);
}

static uint8_t board_id_mismatch(void) /* Original: BANK0::d762 (14 bytes) */
{
    return (g_board_id_cur != g_board_id_in_flash) ? 1U : 0U;
}

uint8_t gpio_stage_board_id_check_a5(void) BANKED /* Original: BANK0::cd93 (73 bytes) */
{
    if (g_mem_cfg_found == 1U && g_board_id_checked == 0U) {
        g_board_id_checked = 1U;
        pca9535_init_defaults();
        pca9535_read_board_id();
        if (board_id_mismatch() != 0U) {
            g_pwr_seq_stage = 0x15U;
            NOP();
            ext_flash_update_board_id(g_board_id_cur, g_board_id_in_flash, g_board_id_method);
            g_board_id_dbg_stage = 0xbdU;
            g_board_id_upd_flag  = 0x0aU;
        }
        g_pwr_seq_stage = 0x25U;
    }
    smfi_spi_bus_select_ext();
    return pwr_stage_ok(0xa5U);
}

uint8_t gpio_stage_mark_a7(void) BANKED /* Original: BANK0::ce66 (6 bytes) */
{
    return pwr_stage_ok(0xa7U);
}

uint8_t gpio_stage_check_slp3_slp5_a8(void) BANKED /* Original: BANK0::ce6c (29 bytes) */
{
    if ((ITE_GPIO_GPDRH & 0x01U) == 0U && (ITE_GPIO_GPDRB & 0x20U) == 0U) {
        return pwr_stage_ok(0xa8U);
    }
    return pwr_stage_wait(0x18U);
}

uint8_t gpio_stage_check_s0_pg_ad(void) BANKED /* Original: BANK0::cf10 (22 bytes) */
{
    return ((ITE_GPIO_GPDRH & 0x10U) != 0U) ? pwr_stage_ok(0xadU) : pwr_stage_wait(0x1dU);
}

uint8_t gpio_stage_check_pwr_ok_ae(void) /* Original: BANK0::cf26 (22 bytes) */
{
    return ((ITE_GPIO_GPDRD & 0x10U) == 0U) ? pwr_stage_ok(0xaeU) : pwr_stage_wait(0x1eU);
}

uint8_t gpio_stage_pulse_gpdrb6_af(void) /* Original: BANK0::cf3c (19 bytes) */
{
    ITE_GPIO_GPDRB = (uint8_t)(ITE_GPIO_GPDRB | 0x40U);
    NOP();
    NOP();
    ITE_GPIO_GPDRB = (uint8_t)(ITE_GPIO_GPDRB & 0xbfU);
    return pwr_stage_ok(0xafU);
}

uint8_t gpio_stage_mark_b0(void) BANKED /* Original: BANK0::cf4f (6 bytes) */
{
    return pwr_stage_ok(0xb0U);
}

uint8_t gpio_stage_check_alw_pg_d4(void) BANKED /* Original: BANK0::cfdd (22 bytes) */
{
    return ((ITE_GPIO_GPDRJ & 0x08U) != 0U) ? pwr_stage_ok(0xd4U) : pwr_stage_wait(0x34U);
}

uint8_t gpio_stage_board_id_check_d6(void) BANKED /* Original: BANK0::cff9 (49 bytes) */
{
    if (g_mem_cfg_found == 1U && g_board_id_checked == 0U) {
        g_board_id_checked = 1U;
        pca9535_init_defaults();
        pca9535_read_board_id();
        if (board_id_mismatch() != 0U) {
            NOP();
            ext_flash_update_board_id(g_board_id_cur, g_board_id_in_flash, g_board_id_method);
        }
    }
    smfi_spi_bus_select_ext();
    return pwr_stage_ok(0xd6U);
}

uint8_t gpio_stage_pulse_seq_d7(void) BANKED /* Original: BANK0::d02a (19 bytes) */
{
    pwr_seq_step_d73c();
    delay_ms_busy(200U);
    pwr_seq_step_d744();
    return pwr_stage_ok(0xd7U);
}

uint8_t gpio_stage_check_slp3_slp5_d8(void) BANKED /* Original: BANK0::d03d (29 bytes) */
{
    if ((ITE_GPIO_GPDRH & 0x01U) == 0U && (ITE_GPIO_GPDRB & 0x20U) == 0U) {
        return pwr_stage_ok(0xd8U);
    }
    return pwr_stage_wait(0x38U);
}

uint8_t gpio_stage_assert_j7_d0_d9(void) BANKED /* Original: BANK0::d05a (9 bytes); absorbs d753 */
{
    ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ | 0x80U);
    ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD | 0x01U);
    return pwr_stage_ok(0xd9U);
}

uint8_t gpio_stage_check_s0_pg_dc(void) BANKED /* Original: BANK0::d0f8 (22 bytes) */
{
    return ((ITE_GPIO_GPDRH & 0x10U) != 0U) ? pwr_stage_ok(0xdcU) : pwr_stage_wait(0x3cU);
}

uint8_t gpio_stage_check_pwr_ok_dd(void) /* Original: BANK0::d10e (22 bytes) */
{
    return ((ITE_GPIO_GPDRD & 0x10U) == 0U) ? pwr_stage_ok(0xddU) : pwr_stage_wait(0x3dU);
}

uint8_t gpio_stage_pulse_gpdrb6_de(void) /* Original: BANK0::d124 (22 bytes) */
{
    ITE_GPIO_GPDRB = (uint8_t)(ITE_GPIO_GPDRB | 0x40U);
    NOP();
    NOP();
    ITE_GPIO_GPDRB = (uint8_t)(ITE_GPIO_GPDRB & 0xbfU);
    return pwr_stage_ok(0xdeU);
}

/* ==========================================================================
 * PART 5: [MISCLASSIFIED] KBC/HID/PS2 Init Helpers
 *   bank0:8e8d, 987c, 98a5, 98ab, 98ce, 9d85, a1f8
 * ========================================================================== */

void kbc_noop_8e8d(void) /* Original: BANK0::8e8d (1 byte) */
{
}

void kbc_clear_state_0026(void) /* Original: BANK0::98a5 (6 bytes) */
{
    g_kbc_state_0026 = 0U;
}

void kbc_clear_iram_and_xram(void) /* Original: BANK0::98ab (35 bytes) */
{
    uint8_t i;

    for (i = 0U; i < 0x13U; i++) {
        g_kbs_matrix_all_rows[i] = 0U;
    }
    for (i = 0U; i < 0x10U; i++) {
        g_kbc_clear_buf_a[i] = 0U;
    }
    g_kbc_flag_4a = 0U;
    g_kbc_flag_4e = 0U;
    g_kbc_flag_4c = (uint8_t)(g_kbc_flag_4c & 0x80U);
}

void kbc_init_reload_regs(void) /* Original: BANK0::98ce (16 bytes) */
{
    g_kbc_flag_4e         = 0U;
    g_kbc_timer_reload_hi = 0x3cU;
    g_kbc_timer_reload_lo = 0x03U;
}

void kbc_clear_aux_flags(void) /* Original: BANK0::9d85 (8 bytes) */
{
    g_kbc_flag_4f = 0U;
    g_kbc_flag_53 = 0U;
    g_kbc_flag_54 = 0U;
}

void kbc_init_masks_a1f8(void) /* Original: BANK0::a1f8 (21 bytes) */
{
    uint16_t std_addr = (uint16_t)g_kbs_std_keymap;
    uint16_t ext_addr = (uint16_t)g_kbs_ext_keymap;

    g_kbc_mask_0027[0] = (uint8_t)(std_addr >> 8);
    g_kbc_mask_0027[1] = (uint8_t)(std_addr & 0xffU);
    g_kbc_mask_0029[0] = (uint8_t)(ext_addr >> 8);
    g_kbc_mask_0029[1] = (uint8_t)(ext_addr & 0xffU);
}

void kbc_subsystem_init_987c(void) BANKED /* Original: BANK0::987c (51 bytes; range 2 at 0x9e36) */
{
    gpio_check_gpcrc_alt_pu();
    kbs_clear_kso_idle();
    kbc_init_masks_a1f8();
    kbc_clear_state_0026();
    g_kbc_flag_4d = 0U;
    g_kbc_flag_49 = 0U;
    kbc_clear_aux_flags();
    kbc_noop_8e8d();
    kbc_clear_iram_and_xram();
    kbc_init_reload_regs();
    kbs_clear_kso_and_enable_irq();
    kbc_scan_post_clear();
    kbc_clear_buf_e0();
    /* Range 2 (bank0:9e36..9e3f): reset debounce coordinates/timer */
    g_kbs_db_row   = 0xffU;
    g_kbs_db_col   = 0xffU;
    g_kbs_db_timer = 0U;
}

/* ==========================================================================
 * PART 6: [MISCLASSIFIED] SC8886 Charger & PD Power-Budget Management
 *   bank0:9fed, a236, a25e, a68b, a7e5, a840..a915
 * ========================================================================== */

static void charger_reset_init_state(void) /* Original: BANK0::a915 (10 bytes) */
{
    g_chg_init_flags = 0U;
    g_chg_init_step  = 0U;
}

static void charger_stage_i2c_payload(void) /* Original: BANK0::a87a (32 bytes) */
{
    g_i2c_xfer_hdr_byte = g_chg_cmd_sub;
    g_i2c_xfer_data_hi  = (uint8_t)(g_chg_cmd_word >> 8);
    g_i2c_xfer_data_lo  = (uint8_t)(g_chg_cmd_word & 0xffU);
    g_i2c_xfer_pad      = 0U;
}

/* --------------------------------------------------------------------------
 * charger_mirror_opt_regs
 * Original: BANK0::a25e (172 bytes); absorbs bank0:a236 (byte-swap helper).
 * -------------------------------------------------------------------------- */
void charger_mirror_opt_regs(void)
{
    uint8_t i;

    for (i = 0U; i < 9U; i++) {
        g_chg_shadow_regs[i] = g_chg_opt_regs[i];
    }
}

/* --------------------------------------------------------------------------
 * charger_sc8886_step_machine
 * Original: BANK0::a68b (346 bytes)
 * Note: Absorbs outlined fragments bank0:a869, a870, a871, a8b9, a8d2, a915.
 * -------------------------------------------------------------------------- */
void charger_sc8886_step_machine(void)
{
    uint8_t i;

    if ((ITE_GPIO_GPDRB & 0x04U) != 0U) {
        charger_reset_init_state();
        /* Stock ASM (bank0:a698..a711) clears 0x8500..0x8519 and 0x851c..0x8529,
         * explicitly skipping 0x851a..0x851b (index 13). */
        for (i = 0U; i < 21U; i++) {
            if (i != 13U) {
                g_chg_reg_base_w[i] = 0U;
            }
        }
        return;
    }

    if ((g_chg_init_flags & 0x01U) == 0U) {
        if (g_chg_init_step >= 0x18U) {
            if (g_chg_reg_word_8520 == 0U || g_chg_reg_word_8514 == 0U) {
                charger_reset_init_state();
                return;
            }
            g_chg_init_step  = 0U;
            g_chg_init_flags = (uint8_t)(g_chg_init_flags | 0x01U);
            return;
        }
        g_chg_cmd_byte = g_charger_init_a_tbl[g_chg_init_step].reg_cmd;
        g_chg_cmd_sub  = g_charger_init_a_tbl[g_chg_init_step].sub_idx;
        g_chg_cmd_word = be_addr_u16(g_charger_init_a_tbl[g_chg_init_step].dst_hi,
                                     g_charger_init_a_tbl[g_chg_init_step].dst_lo);
    } else {
        if (g_chg_init_step >= 0x0aU) {
            g_chg_init_step  = 0U;
            g_chg_init_flags = (uint8_t)(g_chg_init_flags | 0x02U);
        }
        g_chg_cmd_byte = g_charger_init_b_tbl[g_chg_init_step].reg_cmd;
        g_chg_cmd_sub  = g_charger_init_b_tbl[g_chg_init_step].sub_idx;
        g_chg_cmd_word = be_addr_u16(g_charger_init_b_tbl[g_chg_init_step].dst_hi,
                                     g_charger_init_b_tbl[g_chg_init_step].dst_lo);
    }

    if (g_chg_cmd_byte == 0x0cU || g_chg_cmd_byte == 0x8cU) {
        charger_stage_i2c_payload();
        i2c_master_cmd_xfer(CHARGER_I2C_CH, g_chg_cmd_byte, CHARGER_I2C_ADDR_W);
    }
    if (g_chg_cmd_byte == 0x14U) {
        g_i2c_rd_cmd    = g_chg_cmd_sub;
        g_i2c_rd_buf_hi = (uint8_t)(g_chg_cmd_word >> 8);
        g_i2c_rd_buf_lo = (uint8_t)(g_chg_cmd_word & 0xffU);
        i2c_master_write_read(CHARGER_I2C_CH, 0x14U, CHARGER_I2C_ADDR_W);
    }
    g_chg_init_step++;
}

static void charger_inhibit_a89a(void) /* Original: BANK0::a89a..a8ab */
{
    g_charger_timeout_reg = 0xe109U;
    g_charger_mode_reg    = 0x0000U;
}

/* --------------------------------------------------------------------------
 * charger_budget_and_rate_update
 * Original: BANK0::9fed (550 bytes); absorbs bank0:a7e5, a840, a850, a89a,
 * a8ac, a8da, a8f4, a90b.
 * -------------------------------------------------------------------------- */
void charger_budget_and_rate_update(void) BANKED
{
    charger_sc8886_step_machine();
    charger_mirror_opt_regs();
    charger_secondary_poll();

    if ((ITE_GPIO_GPDRB & 0x01U) == 0U) {
        if (g_pd_pwr_budget_a != 0U) {
            g_chg_input_limit_reg = g_pd_pwr_budget_a;
        }
        if (g_pd_pwr_budget_p1 != 0U) {
            g_chg_input_limit_reg = g_pd_pwr_budget_p1;
        }
        if (g_pd_pwr_budget_p2 != 0U) {
            g_chg_input_limit_reg = g_pd_pwr_budget_p2;
        }
        if (g_pd_pwr_budget_sel != 0U) {
            g_chg_input_limit_reg = g_pd_pwr_budget_sel;
            if (g_pd_pwr_budget_p1 != 0U && g_pd_pwr_budget_p2 == 0U) {
                g_pd_pwr_budget_sel   = g_pd_pwr_budget_p1;
                g_chg_input_limit_reg = g_pd_pwr_budget_p1;
            }
            if (g_pd_pwr_budget_p1 == 0U && g_pd_pwr_budget_p2 != 0U) {
                g_pd_pwr_budget_sel   = g_pd_pwr_budget_p2;
                g_chg_input_limit_reg = g_pd_pwr_budget_p2;
            }
        }
    }

    if ((ITE_GPIO_GPDRB & 0x04U) == 0U) {
        uint16_t raw = g_chg_reg_word_8504;
        if (raw > 0x0aaaU) {
            g_chg_target_pct = (uint8_t)((uint16_t)(raw - 0x0aaaU) / 10U);
        } else {
            g_chg_target_pct = 0U;
        }
        if ((g_chg_rate_override & 0x80U) != 0U) {
            g_chg_target_pct = (uint8_t)(g_chg_rate_override & 0x7fU);
        }

        g_chg_max_volt_reg = (g_chg_reg_word_8518 != 0U) ? g_chg_reg_word_8518 : 0x3390U;
        g_charger_mode_reg = 0x0bb8U;

        if (g_chg_target_pct <= 0x04U || g_chg_target_pct >= 0x3dU) {
            g_charger_mode_reg = 0x0000U;
            g_chg_max_volt_reg = 0x3390U;
        } else if (g_chg_target_pct <= 0x0fU || g_chg_target_pct >= 0x2eU) {
            g_charger_mode_reg = 0x035cU;
            g_chg_max_volt_reg = 0x3390U;
        } else if (g_chg_target_pct >= 0x10U && g_chg_target_pct <= 0x2dU) {
            g_charger_mode_reg = 0x10ccU;
            g_chg_max_volt_reg = 0x3390U;
        }

        if (g_chg_reg_word_8520 == 0U) {
            g_charger_mode_reg = 0x035cU;
            g_chg_max_volt_reg = 0x3390U;
        }
        if (g_chg_mode_override != 0U) {
            g_charger_mode_reg = g_chg_mode_override;
        }
    }

    if ((ITE_GPIO_GPDRB & 0x05U) != 0U) {
        charger_inhibit_a89a();
    } else {
        charger_pre_step_a900();
        if ((g_bat_soc_cache & 0x0020U) != 0U) {
            charger_inhibit_a89a();
        }
        if ((ITE_GPIO_GPDRB & 0x05U) == 0U &&
            (g_bat_soc_cache & 0x0040U) == 0U) {
            g_chg_idle_tick_div++;
            if (g_chg_idle_tick_div >= 0x14U) {
                g_chg_idle_tick_div = 0U;
                g_pwr_seq_hold_copy++;
                if (g_pwr_seq_hold_copy >= CHG_HOLD_COUNT_MAX) {
                    g_pwr_seq_hold_copy = CHG_HOLD_COUNT_MAX;
                    g_chg_idle_tick_div = 0x14U;
                }
            }
        }
        if (g_pwr_seq_hold_copy >= CHG_HOLD_COUNT_MAX) {
            charger_inhibit_a89a();
        }
    }

    if ((ITE_GPIO_GPDRB & 0x05U) != 0U) {
        charger_post_step_a8e8();
    }
}

/* ==========================================================================
 * PART 7: [MISCLASSIFIED] SMBus Multi-Channel Reset, Quick Cmd & State Machine
 *   common:1d40, 1d4e, 232c, 2694, 2732, 2740, 274d, 276a;
 *   bank0:9fdf, b018 + 32 outlined descriptor fragments be70..c1ca.
 * ========================================================================== */

static void smbus_short_delay(void) /* Original: COMMON::1d40 (14 bytes) */
{
    uint8_t i;

    for (i = 0U; i < 0xc8U; i++) {
        g_smbus_spin_scratch++;
    }
}

/* --------------------------------------------------------------------------
 * smbus_channel_reset
 * Original: COMMON::1d4e (382 bytes)
 * Note: Absorbs outlined fragments common:2694, 2732, 2740, 274d, 276a.
 * -------------------------------------------------------------------------- */
void smbus_channel_reset(uint8_t ch) BANKED
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static const __code smbus_chan_reg_desc_t * __xdata rdesc;
    static const __code smbus_ctl_desc_t * __xdata cdesc;
    static const __code smbus_state_desc_t * __xdata sdesc;
    static __xdata uint16_t addr;

    if (ch >= SMBUS_CH_COUNT) {
        return;
    }

    rdesc = &g_smbus_chan_reg_tbl[ch];
    cdesc = &g_smbus_ctl_tbl[ch];
    sdesc = &g_smbus_state_desc_tbl[ch];

    /* Pulse HOCTL.KILL (bit 1 of g_smbus_ctl_tbl[ch].hoctl) */
    addr = be_addr_u16(cdesc->hoctl_hi, cdesc->hoctl_lo);
    XDATA_REG(uint8_t, addr) = (uint8_t)(XDATA_REG(uint8_t, addr) | 0x02U);
    XDATA_REG(uint8_t, addr) = (uint8_t)(XDATA_REG(uint8_t, addr) & 0xfdU);

    addr = be_addr_u16(rdesc->hosta_hi, rdesc->hosta_lo);
    XDATA_REG(uint8_t, addr) = 0xfeU;
    /* Switch SCL/SDA GPCRs to GPIO output (0x40), drive high via GPDR, then restore ALT (0x00) */
    addr = be_addr_u16(rdesc->gpcra_hi, rdesc->gpcra_lo);
    XDATA_REG(uint8_t, addr) = 0x40U;
    addr = be_addr_u16(rdesc->gpcrb_hi, rdesc->gpcrb_lo);
    XDATA_REG(uint8_t, addr) = 0x40U;
    smbus_short_delay();

    addr = be_addr_u16(rdesc->gpdr_hi, rdesc->gpdr_lo);
    XDATA_REG(uint8_t, addr) = (uint8_t)(XDATA_REG(uint8_t, addr) | rdesc->pin_mask);
    smbus_short_delay();

    addr = be_addr_u16(rdesc->gpcra_hi, rdesc->gpcra_lo);
    XDATA_REG(uint8_t, addr) = 0x00U;
    addr = be_addr_u16(rdesc->gpcrb_hi, rdesc->gpcrb_lo);
    XDATA_REG(uint8_t, addr) = 0x00U;

    if (ch == 3U) {
        ITE_GPIO_GCR1 = (uint8_t)(ITE_GPIO_GCR1 | 0x20U);
    } else if (ch == 4U) {
        ITE_GPIO_GCR14 = (uint8_t)(ITE_GPIO_GCR14 | 0x10U);
    } else if (ch == 5U) {
        ITE_GPIO_GCR14 = (uint8_t)(ITE_GPIO_GCR14 | 0x20U);
    }

    addr = be_addr_u16(rdesc->hctl2_hi, rdesc->hctl2_lo);
    XDATA_REG(uint8_t, addr) = 0x02U;
    addr = be_addr_u16(rdesc->srst_hi, rdesc->srst_lo);
    XDATA_REG(uint8_t, addr) = 0x03U;
    smbus_short_delay();
    XDATA_REG(uint8_t, addr) = 0x07U;
    addr = be_addr_u16(rdesc->hctl2_hi, rdesc->hctl2_lo);
    XDATA_REG(uint8_t, addr) = 0x01U;

    addr = be_addr_u16(sdesc->active_hi, sdesc->active_lo);
    XDATA_REG(uint8_t, addr) = 0x00U;

    addr = be_addr_u16(cdesc->ier_hi, cdesc->ier_lo);
    XDATA_REG(uint8_t, addr) = (uint8_t)(XDATA_REG(uint8_t, addr) & (uint8_t)(~cdesc->irq_mask));
    addr = be_addr_u16(cdesc->isr_hi, cdesc->isr_lo);
    XDATA_REG(uint8_t, addr) = cdesc->irq_mask;

    addr = be_addr_u16(sdesc->busy_hi, sdesc->busy_lo);
    XDATA_REG(uint8_t, addr) = 0x00U;

    if (g_boot_zero_block_c[0] == 0xffU) {
        g_boot_zero_block_a = 0U;
        if (ch < 3U) {
            g_boot_zero_block_b[ch] = 0U;
        } else {
            g_boot_zero_block_d[ch - 3U] = 0U;
        }
        g_boot_zero_block_c[1] = 0U;
        g_boot_zero_block_c[0] = 0x44U;
    }
}

/* --------------------------------------------------------------------------
 * smbus_quick_cmd
 * Original: COMMON::232c (192 bytes)
 * -------------------------------------------------------------------------- */
uint8_t smbus_quick_cmd(uint8_t ch, uint8_t slave_addr, uint8_t cmd)
{
    uint16_t hosta_addr;
    uint16_t addr;
    uint8_t  err_flag;

    g_smb_quick_ch   = ch;
    g_smb_quick_addr = slave_addr;
    g_smb_quick_cmd  = cmd;

    if (i2c_bus_wait_ready(ch, 1U) == 0U) {
        g_smb_quick_err = 0U;
        return 0U;
    }

    g_smb_quick_err = 0U;
    addr = be_addr_u16(g_smbus_ctl_tbl[ch].hosaddr_hi, g_smbus_ctl_tbl[ch].hosaddr_lo);
    XDATA_REG(uint8_t, addr) = slave_addr;
    addr = be_addr_u16(g_smbus_ctl_tbl[ch].hocmd_hi, g_smbus_ctl_tbl[ch].hocmd_lo);
    XDATA_REG(uint8_t, addr) = cmd;
    hosta_addr = be_addr_u16(g_smbus_ctl_tbl[ch].hosta_hi, g_smbus_ctl_tbl[ch].hosta_lo);
    XDATA_REG(uint8_t, hosta_addr) = 0xfeU;
    addr = be_addr_u16(g_smbus_ctl_tbl[ch].hoctl_hi, g_smbus_ctl_tbl[ch].hoctl_lo);
    XDATA_REG(uint8_t, addr) = 0x44U;

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    SFR_TH1 = 0xb2U;
    SFR_TL1 = 0x19U;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;

    while (!SBIT_TF1) {
        g_smb_quick_sts = XDATA_REG(uint8_t, hosta_addr);
        if ((g_smb_quick_sts & 0x7eU) != 0U) {
            SBIT_TR1 = 0;
            SBIT_TF1 = 0;
            SBIT_ET1 = 1;
            break;
        }
    }

    if (SBIT_TF1) {
        SBIT_TR1 = 0;
        SBIT_TF1 = 0;
        SBIT_ET1 = 1;
        smbus_channel_reset(ch);
        err_flag = 0xeeU;
    } else if ((g_smb_quick_sts & 0x7cU) != 0U) {
        if ((g_smb_quick_sts & 0x18U) != 0U) {
            smbus_channel_reset(ch);
        }
        err_flag = 0xeeU;
    } else {
        err_flag = 0x00U;
    }

    g_smb_quick_err = (err_flag == 0xeeU) ? 0U : 1U;
    XDATA_REG(uint8_t, hosta_addr) = 0xfeU;
    return g_smb_quick_err;
}

static const __code uint16_t s_smb_blk_ptr_addr[6] = {
    0x0050U, 0x0052U, 0x0054U, 0x00a5U, 0x00a7U, 0x00a9U
};

static void smbus_poll_clear_and_err_cb(uint8_t ch, uint8_t idx)
{
    const __code smbus_poll_desc_t *pdesc = &g_smbus_poll_desc_tbl[ch + idx];
    uint16_t st_addr = be_addr_u16(pdesc->buf_hi, pdesc->buf_lo);

    XDATA_REG(uint8_t, st_addr) = (uint8_t)(XDATA_REG(uint8_t, st_addr) & (uint8_t)(~pdesc->len));
    if (pdesc->err_cb_id == SMBUS_POLL_CB_OK) {
        g_boot_zero_block_c[0] = 0x33U;
        g_boot_zero_block_a    = 0U;
    } else if (pdesc->err_cb_id == SMBUS_POLL_CB_ERR) {
        g_boot_zero_block_c[0] = 0x44U;
        g_boot_zero_block_a    = 0U;
    }
}

/* --------------------------------------------------------------------------
 * smbus_poll_channel_advance
 * Original: BANK0::9fdf (1324 bytes, core at a9af..b002 + b003..b017)
 * Round-robin SMBus periodic polling state machine for channels 0..5.
 * Note: Absorbs 32 outlined descriptor fragments bank0:be70..c1ca.
 * -------------------------------------------------------------------------- */
void smbus_poll_channel_advance(uint8_t arg) BANKED
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static __xdata uint8_t  ch;
    static __xdata uint8_t  idx;
    static __xdata uint16_t ptr_idx;
    static __xdata uint16_t ptr_timeout;
    static __xdata uint16_t ptr_blk_len;
    static __xdata uint16_t ptr_active;
    static __xdata uint16_t ptr_count;
    static __xdata uint16_t addr;
    static __xdata uint16_t eff_buf;
    static __xdata uint8_t  proto;
    static __xdata uint8_t  slave_addr;
    static __xdata uint8_t  eff_addr;
    static __xdata uint8_t  eff_cmd;
    static __xdata uint8_t  eff_len;
    static const __code smbus_poll_desc_t * __xdata pdesc;
    static const __code smbus_state_desc_t * __xdata sdesc;
    static const __code smbus_ctl_desc_t * __xdata cdesc;

    (void)arg;
    gpio_update_gpc0_from_slp3();

    g_smb_poll_chan++;
    if (g_smb_poll_chan >= SMBUS_CH_COUNT) {
        g_smb_poll_chan = 0U;
    }
    ch = g_smb_poll_chan;

    sdesc       = &g_smbus_state_desc_tbl[ch];
    cdesc       = &g_smbus_ctl_tbl[ch];
    ptr_idx     = be_addr_u16(sdesc->poll_idx_hi, sdesc->poll_idx_lo);
    ptr_timeout = be_addr_u16(sdesc->state_hi,    sdesc->state_lo);
    ptr_blk_len = be_addr_u16(sdesc->flag_hi,     sdesc->flag_lo);
    ptr_active  = be_addr_u16(sdesc->active_hi,   sdesc->active_lo);
    ptr_count   = be_addr_u16(sdesc->count_hi,    sdesc->count_lo);
    idx         = XDATA_REG(uint8_t, ptr_idx);

    if (XDATA_REG(uint8_t, ptr_active) != 0U) {
        XDATA_REG(uint8_t, ptr_timeout)++;
        if (XDATA_REG(uint8_t, ptr_timeout) > SMBUS_POLL_LIMIT) {
            smbus_channel_reset(ch);
            smbus_poll_clear_and_err_cb(ch, idx);
            XDATA_REG(uint8_t, ptr_active) = 0U;
            idx++;
            if (idx >= XDATA_REG(uint8_t, ptr_count)) {
                idx = 0U;
            }
        }
        XDATA_REG(uint8_t, ptr_idx) = idx;
        return;
    }

    XDATA_REG(uint8_t, ptr_timeout) = 0U;
    pdesc = &g_smbus_poll_desc_tbl[ch + idx];
    addr  = be_addr_u16(pdesc->buf_hi, pdesc->buf_lo);
    if ((XDATA_REG(uint8_t, addr) & pdesc->len) == 0U) {
        idx++;
        if (idx >= XDATA_REG(uint8_t, ptr_count)) {
            idx = 0U;
        }
        XDATA_REG(uint8_t, ptr_idx) = idx;
        return;
    }

    XDATA_REG(uint8_t, ptr_active) = 1U;
    addr = be_addr_u16(cdesc->hoctl_hi, cdesc->hoctl_lo);
    XDATA_REG(uint8_t, addr) = 0x00U;
    addr = be_addr_u16(cdesc->hosta_hi, cdesc->hosta_lo);
    XDATA_REG(uint8_t, addr) = 0xfeU;

    proto      = pdesc->flags;
    slave_addr = pdesc->mask;
    if (slave_addr == 0x01U) {
        eff_addr = g_boot_zero_block_a;
        eff_cmd  = XDATA_REG(uint8_t, 0x0057);
        eff_len  = XDATA_REG(uint8_t, 0x0058);
        eff_buf  = 0x005cU;
    } else {
        eff_addr = slave_addr;
        eff_cmd  = pdesc->cmd;
        eff_len  = pdesc->status_bit;
        eff_buf  = be_addr_u16(pdesc->target_hi, pdesc->target_lo);
    }

    if (proto == 0x08U) {
        addr = s_smb_blk_ptr_addr[ch];
        XDATA_REG(uint8_t, addr) = (uint8_t)(eff_buf >> 8);
        XDATA_REG(uint8_t, (uint16_t)(addr + 1U)) = (uint8_t)(eff_buf & 0xffU);
        addr = be_addr_u16(cdesc->hobdb_hi, cdesc->hobdb_lo);
        XDATA_REG(uint8_t, addr) = XDATA_REG(uint8_t, eff_buf);
    }

    switch (proto) {
    case 0x00U:
        break;
    case 0x01U:
        smbus_async_send_byte(ch, eff_addr, eff_cmd);
        break;
    case 0x02U:
        smbus_async_send_byte_tail(ch, eff_addr);
        break;
    case 0x03U:
        smbus_async_write_byte(ch, eff_addr, eff_cmd);
        break;
    case 0x04U:
        g_smb_async_d0_96a3 = XDATA_REG(uint8_t, eff_buf);
        smbus_async_write_byte_data(ch, eff_addr, eff_cmd);
        break;
    case 0x05U:
        smbus_async_read_byte(ch, eff_addr, eff_cmd);
        break;
    case 0x06U:
        g_smb_async_d0_96a3 = XDATA_REG(uint8_t, eff_buf);
        g_smb_async_d1_96a4 = XDATA_REG(uint8_t, (uint16_t)(eff_buf + 1U));
        smbus_async_read_word_data(ch, eff_addr, eff_cmd);
        break;
    case 0x07U:
        XDATA_REG(uint8_t, ptr_blk_len) = 0U;
        if (slave_addr == 0x01U) {
            XDATA_REG(uint8_t, 0x0058) = 0U;
        }
        smbus_async_read_block(ch, eff_addr, eff_cmd);
        break;
    case 0x08U:
        XDATA_REG(uint8_t, ptr_blk_len) = eff_len;
        g_smb_async_d0_96a3 = eff_len;
        smbus_async_write_block(ch, eff_addr, eff_cmd);
        break;
    default:
        XDATA_REG(uint8_t, ptr_active) = 0U;
        break;
    }
}

/* --------------------------------------------------------------------------
 * smbus_irq_poll_channel
 * Original: BANK0::b018 (510 bytes)
 * Polls completion of an active SMBus channel transaction with Timer 1 guard.
 * -------------------------------------------------------------------------- */
void smbus_irq_poll_channel(uint8_t ch) BANKED
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static __xdata uint16_t ptr_idx;
    static __xdata uint16_t ptr_active;
    static __xdata uint16_t ptr_count;
    static __xdata uint16_t ptr_busy;
    static __xdata uint16_t ier_addr;
    static __xdata uint16_t isr_addr;
    static __xdata uint8_t  mask;
    static __xdata uint8_t  idx;

    if (ch >= SMBUS_CH_COUNT) {
        return;
    }

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    SFR_TH1 = 0xa6U;
    SFR_TL1 = 0x29U;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;

    ptr_idx    = be_addr_u16(g_smbus_state_desc_tbl[ch].poll_idx_hi, g_smbus_state_desc_tbl[ch].poll_idx_lo);
    ptr_busy   = be_addr_u16(g_smbus_state_desc_tbl[ch].busy_hi,     g_smbus_state_desc_tbl[ch].busy_lo);
    ptr_active = be_addr_u16(g_smbus_state_desc_tbl[ch].active_hi,   g_smbus_state_desc_tbl[ch].active_lo);
    ptr_count  = be_addr_u16(g_smbus_state_desc_tbl[ch].count_hi,    g_smbus_state_desc_tbl[ch].count_lo);
    ier_addr   = be_addr_u16(g_smbus_ctl_tbl[ch].ier_hi, g_smbus_ctl_tbl[ch].ier_lo);
    isr_addr   = be_addr_u16(g_smbus_ctl_tbl[ch].isr_hi, g_smbus_ctl_tbl[ch].isr_lo);
    mask       = g_smbus_ctl_tbl[ch].irq_mask;
    idx        = XDATA_REG(uint8_t, ptr_idx);

    while (XDATA_REG(uint8_t, ptr_active) != 0U) {
        if (XDATA_REG(uint8_t, ptr_busy) == 1U ||
            ((XDATA_REG(uint8_t, ier_addr) & mask) != 0U &&
             (XDATA_REG(uint8_t, isr_addr) & mask) != 0U)) {
            XDATA_REG(uint8_t, ier_addr) = (uint8_t)(XDATA_REG(uint8_t, ier_addr) & (uint8_t)(~mask));
            XDATA_REG(uint8_t, isr_addr) = mask;
            XDATA_REG(uint8_t, ptr_busy) = 0U;
            smbus_dispatch_ch_cb(g_smbus_state_desc_tbl[ch].cb_id);
            continue;
        }
        if (SBIT_TF1) {
            smbus_channel_reset(ch);
            smbus_poll_clear_and_err_cb(ch, idx);
            XDATA_REG(uint8_t, ptr_active) = 0U;
            idx++;
            if (idx >= XDATA_REG(uint8_t, ptr_count)) {
                idx = 0U;
            }
            XDATA_REG(uint8_t, ptr_idx) = idx;
            break;
        }
    }

    SBIT_TR1 = 0;
    SBIT_TF1 = 0;
    SBIT_ET1 = 1;
}
