/*
 * pmic.c - Renesas/RT5475 PMIC register access, version checking, configuration
 * update/dump routines, SKU table selection, CSU power-monitor telemetry, and
 * boot-time PMIC rail enablement.
 *
 * Accounts for all 101 entries mapped to "pmic" in tools/subsystem_map.json:
 *   - Bank 0 wrappers & boot helpers (8 entries):
 *       bank0:ce98 (pmic_set_stage_ab), bank0:ce9e (pmic_update_sku_enter_s0),
 *       bank0:cf55 (pmic_enable_rails_ok_cf55),
 *       bank0:d086 (pmic_update_sku_exit_s0),
 *       bank0:d13a (pmic_enable_rails_ok_d13a), bank0:d6ae (pmic_set_stage),
 *       bank0:d6bc (pmic_enable_en_gpios), bank0:d6d2 (pmic_update_fail_log).
 *   - Renesas I2C byte helpers (bank1):
 *       bank1:8001 (rRenByte), bank1:804f (wRenByte).
 *   - PMIC1/2/3 RT5475 byte & RMW helpers (bank1):
 *       bank1:8586 (wPMIC15475_byte), bank1:85b7 (rPMIC15475_byte),
 *       bank1:85f6 (wPMIC25475_byte), bank1:8629 (rPMIC25475_byte),
 *       bank1:8669 (wPMIC35475_byte), bank1:869e (rPMIC35475_byte),
 *       bank1:86e0 (pmic2_rmw_bits),  bank1:874e (pmic1_rmw_bits),
 *       bank1:9095 (wPMIC1_byte),     bank1:90da (wPMIC2_byte),
 *       bank1:9120 (wPMIC3_byte).
 *   - PMIC table compare, version check, update, dump & rail config (bank1):
 *       bank1:87bc (pmic_compare_table_log), bank1:8860 (CheckPMICVersion),
 *       bank1:895b (update_i2c2_acpi_pmic2), bank1:8a13 (update_i2c1_hid_pmic1),
 *       bank1:8ae2 (update_i2c3_csu_pmic3),
 *       bank1:8bbf (dump_i2c2_acpi_pmic2_regs),
 *       bank1:8c54 (dump_i2c1_hid_pmic1_regs),
 *       bank1:8cf7 (dump_i2c3_csu_pmic3_regs),
 *       bank1:8d94 (pmic2_set_rail_volt), bank1:8df5 (pmic2_set_rail_en),
 *       bank1:8ed3/8efc (pmic3_b0_config), bank1:8f0b (pmic12_write_cfg_regs),
 *       bank1:8fcf (check_board_id_sku).
 *   - CSU power-monitor telemetry (bank1):
 *       bank1:c5ee (wCsuPM), bank1:c671 (rCsuPM), bank1:c791 (wPM_reg).
 *   - Outlined / fall-through Keil C51 compiler fragments absorbed above (64):
 *       bank1:850e, 8538, 8c3a, 8c4a, 8cdd, 8ced, 8d7a, 8d8a, 8fbf, 8fc7,
 *       9166, 9171, 9174, 917d, 9180, 9185, 918a, 918e, 9195, 91a4, 91b0,
 *       91bf, 91c0, 91c7, 91c9, 91ca, 91d8, 91da, 91e2, 91eb, 91f4, 91fe,
 *       9206, 920d, 9215, 9216, 9226, 9236, 9239, 9241, 9248, 9253, 925e,
 *       9269, 9274, 9276, 927e, 9281, 9288, 9290, 92a0, 92b2, 92ba, 92c2,
 *       92ca, 92d5, 92e9, 92f3, c845, c851, c852, c862, c870, c887.
 *     (37 rewritten C functions + 64 absorbed fragments = 101 total entries.)
 *
 * Cross-file notes:
 *   - src/power.c: declares extern rPMIC15475_byte, rPMIC25475_byte (matches).
 *   - src/fan_thermal.c: declares extern rCsuPM(uint16_t *), wPM_reg(uint8_t)
 *     (both match).
 *   - src/smbus_i2c.c: declares extern rRenByte(uint8_t, uint8_t, uint8_t)
 *     with 3 args; actual bank1:8001 disassembly takes 4 args (slave_idx,
 *     sub_addr, reg, uint8_t *out_val) as confirmed by caller bank1:809b.
 *   - src/kbc_hid.c: references bank2:895b (kbc_backlight_set), distinct from
 *     bank1:895b (update_i2c2_acpi_pmic2) defined here.
 *   - src/smbus_i2c.c: already defines charger_sc8886_init (bank0:a30a).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Constants --- */
#define PMIC_CFG_ENTRY_COUNT      37U
#define PMIC_DUMP_HEAD_COUNT      5U
#define PMIC_VERSION_IDX          35U   /* byte offset 0x47 (reg 0x51) */
#define PMIC_COMMIT_REG           0x43U
#define PMIC_COMMIT_VAL           0xd0U
#define PMIC_VER_REG_51           0x51U
#define PMIC_VER_REG_52           0x52U
#define PMIC_I2C_ADDR_8BIT        0xc0U
#define PMIC_I2C_CH_1             0U
#define PMIC_I2C_CH_2             1U
#define PMIC_I2C_CH_3             2U
#define REN_I2C_CH                5U
#define CSU_PM_I2C_CH             2U
#define CSU_PM_SLAVE_ADDR         0x08U
#define I2C_MODE_READ_BYTE        0x08U
#define I2C_MODE_WRITE_BYTE       0x88U
#define PMIC_WRITE_MAX_RETRIES    3U
#define CSU_PM_REG_BASE           0x0010U
#define CSU_PM_TEMP_CH_COUNT      6U

/* --- Shared Keil overlay slots for core SMBus/I2C engines --- */
#define g_i2c_xfer_cmd            XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_buf_hi         XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_buf_lo         XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pec_en         XDATA_REG(uint8_t, 0x96c3)
extern __xdata uint8_t  g_smb_ext_addr_96b1;
extern __xdata uint16_t g_smb_ext_len_96b2;
extern __xdata uint16_t g_smb_ext_buf_96b4;
extern __xdata uint16_t g_smb_ext_len_96ba;
extern __xdata uint16_t g_smb_ext_buf_96bc;
extern __xdata uint8_t  g_smb_ext_pec_96be;

/* --- ROM format strings --- */
#define FMT_PMIC_UPD_FAIL_FLG     "PMIC update fail, flg:%bd,%bd,%bd.\n"
#define FMT_REN_READ_FAIL         "rRenByte fail(%bx)\n"
#define FMT_REN_WRITE_FAIL        "wRenByte fail(%bx)\n"
#define FMT_PMIC1_WR_FAIL         "wPMIC15475_byte fail(%bx)\n"
#define FMT_PMIC1_RD_FAIL         "rPMIC15475_byte fail(%bx)\n"
#define FMT_PMIC2_WR_FAIL         "wPMIC25475_byte fail(%bx)\n"
#define FMT_PMIC2_RD_FAIL         "rPMIC25475_byte fail(%bx)\n"
#define FMT_PMIC3_WR_FAIL         "wPMIC35475_byte fail(%bx)\n"
#define FMT_PMIC3_RD_FAIL         "rPMIC35475_byte fail(%bx)\n"
#define FMT_PMIC_TBL_DIFF         "%bd: %bx,%bx -- %bx,%bx\n"
#define FMT_PMIC1_VER_I2C_FAIL    "pI2C1_HID_PMIC1 CheckPMICVersion i2c fail(%bd)\n"
#define FMT_PMIC1_VER_MISMATCH    "PMIC1 version not match, target:0x%bx != current:0x%bx.\n"
#define FMT_PMIC1_VER_MATCH       "PMIC1 version is match, target:0x%bx == current:0x%bx.\n"
#define FMT_PMIC2_VER_I2C_FAIL    "pI2C2_ACPI_PMIC2 CheckPMICVersion i2c fail(%bd)\n"
#define FMT_PMIC2_VER_MISMATCH    "PMIC2 version not match, target:0x%bx != current:0x%bx.\n"
#define FMT_PMIC2_VER_MATCH       "PMIC2 version is match, target:0x%bx == current:0x%bx.\n"
#define FMT_PMIC3_VER_I2C_FAIL    "pI2C3_CSU_PMIC3 CheckPMICVersion i2c fail(%bd)\n"
#define FMT_PMIC3_VER_MISMATCH    "PMIC3 version not match, target:0x%bx != current:0x%bx.\n"
#define FMT_PMIC3_VER_MATCH       "PMIC3 version is match, target:0x%bx == current:0x%bx.\n"
#define FMT_PMIC2_CHK_FAIL        "PMIC2 i2c check fail(%bd)\n"
#define FMT_PMIC2_UPD_FAIL        "pI2C2_ACPI_PMIC2 update fail, Reg[0x%bx]:0x%bx != 0x%bx.\n"
#define FMT_PMIC2_UPD_OK          "pI2C2_ACPI_PMIC2 update success...\n"
#define FMT_PMIC1_CHK_FAIL        "PMIC1 i2c check fail(%bd)\n"
#define FMT_PMIC1_UPD_FAIL        "pI2C1_HID_PMIC1 update fail, Reg[0x%bx]:0x%bx != 0x%bx.\n"
#define FMT_PMIC1_UPD_OK          "pI2C1_HID_PMIC1 update success...\n"
#define FMT_PMIC3_CHK_FAIL        "PMIC3 i2c check fail(%bd)\n"
#define FMT_PMIC3_UPD_FAIL        "pI2C3_CSU_PMIC3 update fail, Reg[0x%bx]:0x%bx != 0x%bx.\n"
#define FMT_PMIC3_UPD_OK          "pI2C3_CSU_PMIC3 update success...\n"
#define FMT_PMIC2_DUMP_FAIL       "I2C2_ACPI_PMIC2RegsDump fail(%bd)\n"
#define FMT_PMIC2_DUMP_REG        "I2C2_ACPI_PMIC2 Reg[0x%bx] = 0x%bx\n"
#define FMT_PMIC1_DUMP_FAIL       "I2C1_HID_PMIC1RegsDump fail(%bd)\n"
#define FMT_PMIC1_DUMP_REG        "I2C1_HID_PMIC1 Reg[0x%bx] = 0x%bx\n"
#define FMT_PMIC3_DUMP_FAIL       "I2C3_CSU_PMIC3RegsDump fail(%bd)\n"
#define FMT_PMIC3_DUMP_REG        "I2C3_CSU_PMIC3 Reg[0x%bx] = 0x%bx\n"
#define FMT_PMIC3_B0_CFG_ERR      "PMIC3_B0 PMIC5475Config i2c error(i:%bd).\n"
#define FMT_BOARD_ID_SKU          "ID_SKU is %04x.\n"
#define FMT_BOARD_ID_SKU_BAD      "BoardID.ID.ID_SKU value is not right.\n"
#define FMT_PMIC1_RETRY_FAIL      "wPMIC1_byte fail(%bx)\n"
#define FMT_PMIC2_RETRY_FAIL      "wPMIC2_byte fail(%bx)\n"
#define FMT_PMIC3_RETRY_FAIL      "wPMIC3_byte fail(%bx)\n"
#define FMT_CSU_PM_WR_FAIL        "wCsuPM addr:0x%04x fail!\n"
#define FMT_CSU_PM_RD_FAIL        "rCsuPM fail!\n"
#define FMT_CSU_PM_RD_DATA        "rCsuPM data:0x%04x\n"
#define FMT_CSU_PM_WR_REG         "wPM reg[%bd]:%bd.%bd(%.3f).\n"

static const __code uint8_t g_pmic_dump_head_regs[5] = {
    0x05U, 0x06U, 0x07U, 0x08U, 0x09U
};

static const __code pmic_cfg_entry_t g_pmic_reg_map_tbl[37] = {
    { 0x10U, 0x00U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x77U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x00U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x77U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x20U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x90U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x00U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x77U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t g_pmic2_cfg_sku0_tbl[37] = {
    { 0x10U, 0x80U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x77U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x00U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x77U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x00U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x77U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x00U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x77U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t g_pmic3_cfg_sku0_tbl[37] = {
    { 0x10U, 0x80U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x77U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x00U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x77U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x90U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x77U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x10U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x77U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t g_pmic1_cfg_sku56_tbl[37] = {
    { 0x10U, 0x90U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x77U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x10U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x77U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x50U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x90U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x50U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x90U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t g_pmic2_cfg_sku46_tbl[37] = {
    { 0x10U, 0x00U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x77U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x00U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x77U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x20U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x90U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x00U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x77U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t g_pmic1_cfg_sku4_tbl[37] = {
    { 0x10U, 0x10U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x77U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x00U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x77U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x50U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x90U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x50U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x90U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t g_pmic1_cfg_sku0_tbl[37] = {
    { 0x10U, 0x00U }, { 0x11U, 0x00U }, { 0x12U, 0xf9U }, { 0x13U, 0x01U },
    { 0x14U, 0x90U }, { 0x15U, 0x00U }, { 0x16U, 0x00U }, { 0x17U, 0x20U },
    { 0x18U, 0x00U }, { 0x19U, 0x00U }, { 0x1aU, 0xfdU }, { 0x1bU, 0x01U },
    { 0x1cU, 0x90U }, { 0x1dU, 0x00U }, { 0x1eU, 0x00U }, { 0x20U, 0x80U },
    { 0x21U, 0x00U }, { 0x22U, 0xfbU }, { 0x23U, 0x01U }, { 0x24U, 0x90U },
    { 0x25U, 0x00U }, { 0x26U, 0x00U }, { 0x27U, 0x32U }, { 0x28U, 0x00U },
    { 0x29U, 0x00U }, { 0x2aU, 0xffU }, { 0x2bU, 0x01U }, { 0x2cU, 0x90U },
    { 0x2dU, 0x00U }, { 0x2eU, 0x00U }, { 0x40U, 0xfcU }, { 0x41U, 0x60U },
    { 0x42U, 0x48U }, { 0x44U, 0x00U }, { 0x45U, 0x7fU }, { 0x51U, 0x00U },
    { 0x43U, 0xd0U }
};

/* --- External declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr) BANKED;
extern uint8_t ite_smbus_ext_xfer(uint8_t ch, uint8_t slave_addr) BANKED;
extern uint8_t ite_smbus_ext_helper(uint8_t ch) BANKED;
extern void power_smbus_regs_init_b(void);          /* bank0:c7a9 (in power.c) */
extern void greenpak_update(void) BANKED;                  /* bank1:8494 (greenpak module) */
extern void timer1_delay_ms(uint16_t ms);           /* common:2809 */
extern void busy_wait_nop_loops(uint16_t loops);    /* bank0:c949 */

/* --- Forward declarations --- */
uint8_t check_board_id_sku(void);

/* --- Internal staging helpers --- */
static __xdata uint8_t g_pmic_wr_byte_tmp;
static __xdata uint8_t g_pmic_rd_byte_tmp;
static __xdata uint8_t g_csu_pm_tx_buf[4];
static __xdata uint8_t g_csu_pm_rx_buf[2];

static void stage_i2c_byte_xfer(uint8_t reg, __xdata uint8_t *buf)
{
    uint16_t addr = (uint16_t)buf;

    g_i2c_xfer_cmd = reg;
    g_i2c_xfer_buf_hi = (uint8_t)(addr >> 8);
    g_i2c_xfer_buf_lo = (uint8_t)(addr & 0xffU);
    g_i2c_xfer_pec_en = 0U;
}

static uint8_t ren_build_slave_addr8(uint8_t slave_idx, uint8_t sub_addr)
{
    uint8_t addr7 = (uint8_t)(((slave_idx << 3) & 0xf8U) | sub_addr);
    return (uint8_t)(addr7 << 1);
}

static uint8_t pmic_read_reg_raw(uint8_t ch, uint8_t reg, uint8_t *out_val)
{
    uint8_t status;

    g_pmic_rd_byte_tmp = 0U;
    stage_i2c_byte_xfer(reg, &g_pmic_rd_byte_tmp);
    status = i2c_master_cmd_xfer(ch, I2C_MODE_READ_BYTE, PMIC_I2C_ADDR_8BIT);
    if (status != 0U) {
        *out_val = g_pmic_rd_byte_tmp;
    }
    return status;
}

static uint8_t pmic_write_reg_raw(uint8_t ch, uint8_t reg, uint8_t val)
{
    g_pmic_wr_byte_tmp = val;
    stage_i2c_byte_xfer(reg, &g_pmic_wr_byte_tmp);
    return i2c_master_cmd_xfer(ch, I2C_MODE_WRITE_BYTE, PMIC_I2C_ADDR_8BIT);
}

static void toggle_gpdr_bit(uint8_t mask)
{
    if ((ITE_GPIO_GPDRM & mask) != 0U) {
        ITE_GPIO_GPDRM &= (uint8_t)~mask;
    } else {
        ITE_GPIO_GPDRM |= mask;
    }
}

/* ==========================================================================
 * PART 1: Boot-time PMIC stage, GPIO enable & SKU update wrappers (bank0)
 * ========================================================================== */

/* bank0:d6ae (7B) */
uint8_t pmic_set_stage(uint8_t stage)
{
    g_pwr_seq_stage = stage;
    return 1U;
}

/* bank0:ce98 (6B) */
uint8_t pmic_set_stage_ab(void) BANKED
{
    return pmic_set_stage(0xabU);
}

/* bank0:d6bc (15B) */
void pmic_enable_en_gpios(void)
{
    ITE_GPIO_GPDRE |= 0x20U;
    ITE_GPIO_GPDRH |= 0x08U;
}

/* bank0:cf55 (6B) */
uint8_t pmic_enable_rails_ok_cf55(void)
{
    pmic_enable_en_gpios();
    return 1U;
}

/* bank0:d13a (6B) */
uint8_t pmic_enable_rails_ok_d13a(void) BANKED
{
    pmic_enable_en_gpios();
    return 1U;
}

/* bank0:d6d2 (33B) */
void pmic_update_fail_log(void)
{
    ec_log_printf(1U, FMT_PMIC_UPD_FAIL_FLG,
                  g_pmic1_upd_flag, g_pmic2_upd_flag, g_pmic3_upd_flag);
}

static void pmic_blink_fail_forever(void)
{
    for (;;) {
        if (g_pmic1_upd_flag == 1U) {
            toggle_gpdr_bit(0x01U);
        }
        if (g_pmic2_upd_flag == 1U) {
            toggle_gpdr_bit(0x02U);
        }
        if (g_pmic3_upd_flag == 1U) {
            toggle_gpdr_bit(0x10U);
        }
        timer1_delay_ms(100U);
    }
}

/* bank0:ce9e (114B) */
uint8_t pmic_update_sku_enter_s0(void) BANKED
{
    greenpak_update();
    if (check_board_id_sku() != 0U) {
        pmic_update_fail_log();
        pmic_blink_fail_forever();
    }
    pmic_enable_en_gpios();
    return pmic_set_stage(0xacU);
}

/* bank0:d086 (114B) */
uint8_t pmic_update_sku_exit_s0(void) BANKED
{
    greenpak_update();
    if (check_board_id_sku() != 0U) {
        pmic_update_fail_log();
        pmic_blink_fail_forever();
    }
    pmic_enable_en_gpios();
    return pmic_set_stage(0xdbU);
}

/* ==========================================================================
 * PART 2: Renesas I2C byte helpers (bank1:8001, 804f)
 * ========================================================================== */

/* bank1:8001 (78B); absorbs bank1:850e, 8538 */
uint8_t rRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t *out_val) BANKED
{
    uint8_t slave_addr8 = ren_build_slave_addr8(slave_idx, sub_addr);
    uint8_t status;

    g_pmic_rd_byte_tmp = 0U;
    stage_i2c_byte_xfer(reg, &g_pmic_rd_byte_tmp);
    status = i2c_master_cmd_xfer(REN_I2C_CH, I2C_MODE_READ_BYTE, slave_addr8);
    if (status != 0U) {
        *out_val = g_pmic_rd_byte_tmp;
    } else {
        ec_log_printf(1U, FMT_REN_READ_FAIL, slave_addr8);
    }
    return status;
}

/* bank1:804f (76B); absorbs bank1:850e, 8538 */
uint8_t wRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t val) BANKED
{
    uint8_t slave_addr8 = ren_build_slave_addr8(slave_idx, sub_addr);

    g_ren_wr_reg = reg;
    g_ren_wr_val = val;
    g_ren_wr_err_code = slave_addr8;
    stage_i2c_byte_xfer(reg, &g_ren_wr_val);
    g_ren_wr_status = i2c_master_cmd_xfer(REN_I2C_CH, I2C_MODE_WRITE_BYTE, slave_addr8);
    if (g_ren_wr_status == 0U) {
        if (g_ren_wr_reg != 0xe3U) {
            ec_log_printf(1U, FMT_REN_WRITE_FAIL, g_ren_wr_err_code);
            return g_ren_wr_status;
        }
    }
    return 1U;
}

/* ==========================================================================
 * PART 3: RT5475 PMIC1/2/3 byte access & RMW helpers (bank1:8586..8793)
 * ========================================================================== */

/* bank1:8586 (49B); absorbs bank1:91bf, 91c0, 91d8, 91e2 */
uint8_t wPMIC15475_byte(uint8_t reg, uint8_t val)
{
    uint8_t status = pmic_write_reg_raw(PMIC_I2C_CH_1, reg, val);
    if (status != 1U) {
        ec_log_printf(1U, FMT_PMIC1_WR_FAIL, reg);
    }
    return status;
}

/* bank1:85b7 (63B); absorbs bank1:91b0, 91eb, 9274 */
uint8_t rPMIC15475_byte(uint8_t reg, uint8_t *out_val) BANKED
{
    uint8_t status = pmic_read_reg_raw(PMIC_I2C_CH_1, reg, out_val);
    if ((status != 1U) && (reg != PMIC_VER_REG_52)) {
        ec_log_printf(1U, FMT_PMIC1_RD_FAIL, reg);
    }
    return status;
}

/* bank1:85f6 (51B); absorbs bank1:91c0, 91d8, 91e2 */
uint8_t wPMIC25475_byte(uint8_t reg, uint8_t val)
{
    uint8_t status = pmic_write_reg_raw(PMIC_I2C_CH_2, reg, val);
    if (status != 1U) {
        ec_log_printf(1U, FMT_PMIC2_WR_FAIL, reg);
    }
    return status;
}

/* bank1:8629 (64B); absorbs bank1:91b0, 91eb, 9274 */
uint8_t rPMIC25475_byte(uint8_t reg, uint8_t *out_val) BANKED
{
    uint8_t status = pmic_read_reg_raw(PMIC_I2C_CH_2, reg, out_val);
    if ((status != 1U) && (reg != PMIC_VER_REG_52)) {
        ec_log_printf(1U, FMT_PMIC2_RD_FAIL, reg);
    }
    return status;
}

/* bank1:8669 (53B); absorbs bank1:91c0, 91da, 91e2 */
uint8_t wPMIC35475_byte(uint8_t reg, uint8_t val)
{
    uint8_t status = pmic_write_reg_raw(PMIC_I2C_CH_3, reg, val);
    if (status != 1U) {
        ec_log_printf(1U, FMT_PMIC3_WR_FAIL, reg);
    }
    return status;
}

/* bank1:869e (66B); absorbs bank1:91b0, 91eb, 9276 */
uint8_t rPMIC35475_byte(uint8_t reg, uint8_t *out_val)
{
    uint8_t status = pmic_read_reg_raw(PMIC_I2C_CH_3, reg, out_val);
    if ((status != 1U) && (reg != PMIC_VER_REG_52)) {
        ec_log_printf(1U, FMT_PMIC3_RD_FAIL, reg);
    }
    return status;
}

/* bank1:86e0 (70B); absorbs bank1:92d5 */
uint8_t pmic2_rmw_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t cur = 0U;
    uint8_t shift = g_pmic2_rmw_shift;
    uint8_t next;

    rPMIC25475_byte(reg, &cur);
    next = (uint8_t)((cur & (uint8_t)~(mask << shift)) | ((val & mask) << shift));
    return wPMIC25475_byte(reg, next);
}

/* bank1:874e (70B); absorbs bank1:92d5 */
uint8_t pmic1_rmw_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t cur = 0U;
    uint8_t shift = g_pmic1_rmw_shift;
    uint8_t next;

    rPMIC15475_byte(reg, &cur);
    next = (uint8_t)((cur & (uint8_t)~(mask << shift)) | ((val & mask) << shift));
    return wPMIC15475_byte(reg, next);
}

/* ==========================================================================
 * PART 4: PMIC table compare, version check, verify/update & dump (bank1)
 * ========================================================================== */

/* bank1:87bc (164B); absorbs bank1:9171, 9174, 918e, 9236, 927e, 92ca */
void pmic_compare_table_log(pmic_cfg_entry_t *dst_tbl,
                            const pmic_cfg_entry_t *src_tbl,
                            uint8_t count)
{
    uint8_t i;

    for (i = 0U; i < count; i++) {
        dst_tbl[i].reg = src_tbl[i].reg;
        dst_tbl[i].val = src_tbl[i].val;
        ec_log_printf(1U, FMT_PMIC_TBL_DIFF,
                      i, dst_tbl[i].reg, dst_tbl[i].val,
                      src_tbl[i].reg, src_tbl[i].val);
    }
}

/* bank1:8860 (251B); absorbs bank1:9195, 91a4, 9215, 9216, 9241 */
uint8_t CheckPMICVersion(const __code pmic_cfg_entry_t *cfg_tbl, uint8_t pmic_idx)
{
    uint8_t cur_ver = 0U;
    uint8_t target_ver = cfg_tbl[PMIC_VERSION_IDX].val;
    uint8_t ok;

    if (pmic_idx == 0U) {
        rPMIC15475_byte(PMIC_VER_REG_52, &cur_ver);
        ok = rPMIC15475_byte(PMIC_VER_REG_51, &cur_ver);
        if (ok == 0U) {
            ec_log_printf(1U, FMT_PMIC1_VER_I2C_FAIL, 0U);
            return 1U;
        }
        g_ec_cmd_state_9383[0] = cur_ver;
        if (cur_ver != target_ver) {
            ec_log_printf(1U, FMT_PMIC1_VER_MISMATCH, target_ver, cur_ver);
            return 1U;
        }
        ec_log_printf(1U, FMT_PMIC1_VER_MATCH, target_ver, cur_ver);
    } else if (pmic_idx == 1U) {
        rPMIC25475_byte(PMIC_VER_REG_52, &cur_ver);
        ok = rPMIC25475_byte(PMIC_VER_REG_51, &cur_ver);
        if (ok == 0U) {
            ec_log_printf(1U, FMT_PMIC2_VER_I2C_FAIL, 0U);
            return 1U;
        }
        g_ec_cmd_state_9383[1] = cur_ver;
        if (cur_ver != target_ver) {
            ec_log_printf(1U, FMT_PMIC2_VER_MISMATCH, target_ver, cur_ver);
            return 1U;
        }
        ec_log_printf(1U, FMT_PMIC2_VER_MATCH, target_ver, cur_ver);
    } else if (pmic_idx == 2U) {
        rPMIC35475_byte(PMIC_VER_REG_52, &cur_ver);
        ok = rPMIC35475_byte(PMIC_VER_REG_51, &cur_ver);
        if (ok == 0U) {
            ec_log_printf(1U, FMT_PMIC3_VER_I2C_FAIL, 0U);
            return 1U;
        }
        g_ec_cmd_state_9383[2] = cur_ver;
        if (cur_ver != target_ver) {
            ec_log_printf(1U, FMT_PMIC3_VER_MISMATCH, target_ver, cur_ver);
            return 1U;
        }
        ec_log_printf(1U, FMT_PMIC3_VER_MATCH, target_ver, cur_ver);
    }
    return 0U;
}

/* bank1:895b (184B); absorbs bank1:9171, 9174, 917d, 91f4, 9239, 9248, 92a0, 92b2 */
uint8_t update_i2c2_acpi_pmic2(const __code pmic_cfg_entry_t *cfg_tbl)
{
    uint8_t i;
    uint8_t val = 0U;

    rPMIC25475_byte(PMIC_VER_REG_52, &val);
    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        uint8_t reg = cfg_tbl[i].reg;
        uint8_t exp = cfg_tbl[i].val;

        if (rPMIC25475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC2_CHK_FAIL, i);
            return 1U;
        }
        if (reg == PMIC_COMMIT_REG) {
            if ((exp & 0xbfU) != (val & 0xbfU)) {
                ec_log_printf(1U, FMT_PMIC2_UPD_FAIL, reg, exp, val);
                return 1U;
            }
        } else if (exp != val) {
            ec_log_printf(1U, FMT_PMIC2_UPD_FAIL, reg, exp, val);
            return 1U;
        }
    }
    ITE_GPIO_GPDRM |= 0x02U;
    ec_log_printf(1U, FMT_PMIC2_UPD_OK);
    return 0U;
}

/* bank1:8a13 (207B); absorbs bank1:9171, 9174, 9180, 9185, 91fe, 9239, 9253, 9281, 9288, 92a0, 92b2 */
uint8_t update_i2c1_hid_pmic1(const __code pmic_cfg_entry_t *cfg_tbl)
{
    uint8_t i;
    uint8_t val = 0U;

    rPMIC15475_byte(PMIC_VER_REG_52, &val);
    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        uint8_t reg = cfg_tbl[i].reg;
        uint8_t exp = cfg_tbl[i].val;

        if (rPMIC15475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC1_CHK_FAIL, i);
            return 1U;
        }
        if (reg == PMIC_COMMIT_REG) {
            if ((exp & 0xbfU) != (val & 0xbfU)) {
                ec_log_printf(1U, FMT_PMIC1_UPD_FAIL, reg, exp, val);
                return 1U;
            }
        } else if (exp != val) {
            ec_log_printf(1U, FMT_PMIC1_UPD_FAIL, reg, exp, val);
            return 1U;
        }
    }
    ITE_GPIO_GPDRM |= 0x01U;
    ec_log_printf(1U, FMT_PMIC1_UPD_OK);
    return 0U;
}

/* bank1:8ae2 (221B); absorbs bank1:9171, 9174, 9185, 91fe, 9239, 925e, 9281, 9288 */
uint8_t update_i2c3_csu_pmic3(const __code pmic_cfg_entry_t *cfg_tbl)
{
    uint8_t i;
    uint8_t val = 0U;

    rPMIC35475_byte(PMIC_VER_REG_52, &val);
    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        uint8_t reg = cfg_tbl[i].reg;
        uint8_t exp = cfg_tbl[i].val;

        if (rPMIC35475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC3_CHK_FAIL, i);
            return 1U;
        }
        if (reg == PMIC_COMMIT_REG) {
            if ((exp & 0xbfU) != (val & 0xbfU)) {
                ec_log_printf(1U, FMT_PMIC3_UPD_FAIL, reg, exp, val);
                return 1U;
            }
        } else if (exp != val) {
            ec_log_printf(1U, FMT_PMIC3_UPD_FAIL, reg, exp, val);
            return 1U;
        }
    }
    ITE_GPIO_GPDRM |= 0x10U;
    ec_log_printf(1U, FMT_PMIC3_UPD_OK);
    return 0U;
}

/* bank1:8bbf (123B); absorbs bank1:8c3a, 8c4a, 91c7, 91ca, 91da, 9206, 92ba */
void dump_i2c2_acpi_pmic2_regs(void)
{
    uint8_t i;
    uint8_t val = 0U;

    rPMIC25475_byte(PMIC_VER_REG_52, &val);
    for (i = 0U; i < PMIC_DUMP_HEAD_COUNT; i++) {
        uint8_t reg = g_pmic_dump_head_regs[i];
        if (rPMIC25475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC2_DUMP_FAIL, i);
            return;
        }
        ec_log_printf(1U, FMT_PMIC2_DUMP_REG, reg, val);
    }
    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        uint8_t reg = g_pmic_reg_map_tbl[i].reg;
        if (rPMIC25475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC2_DUMP_FAIL, i);
            return;
        }
        ec_log_printf(1U, FMT_PMIC2_DUMP_REG, reg, val);
    }
}

/* bank1:8c54 (137B); absorbs bank1:8cdd, 8ced, 91c7, 91ca, 91da, 920d, 92ba */
void dump_i2c1_hid_pmic1_regs(void)
{
    uint8_t i;
    uint8_t val = 0U;

    rPMIC15475_byte(PMIC_VER_REG_52, &val);
    for (i = 0U; i < PMIC_DUMP_HEAD_COUNT; i++) {
        uint8_t reg = g_pmic_dump_head_regs[i];
        if (rPMIC15475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC1_DUMP_FAIL, i);
            return;
        }
        ec_log_printf(1U, FMT_PMIC1_DUMP_REG, reg, val);
    }
    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        uint8_t reg = g_pmic_reg_map_tbl[i].reg;
        if (rPMIC15475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC1_DUMP_FAIL, i);
            return;
        }
        ec_log_printf(1U, FMT_PMIC1_DUMP_REG, reg, val);
    }
}

/* bank1:8cf7 (131B); absorbs bank1:8d7a, 8d8a, 91c9, 91ca, 91da, 920d, 92e9 */
void dump_i2c3_csu_pmic3_regs(void)
{
    uint8_t i;
    uint8_t val = 0U;

    rPMIC35475_byte(PMIC_VER_REG_52, &val);
    for (i = 0U; i < PMIC_DUMP_HEAD_COUNT; i++) {
        uint8_t reg = g_pmic_dump_head_regs[i];
        if (rPMIC35475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC3_DUMP_FAIL, i);
            return;
        }
        ec_log_printf(1U, FMT_PMIC3_DUMP_REG, reg, val);
    }
    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        uint8_t reg = g_pmic_reg_map_tbl[i].reg;
        if (rPMIC35475_byte(reg, &val) == 0U) {
            ec_log_printf(1U, FMT_PMIC3_DUMP_FAIL, i);
            return;
        }
        ec_log_printf(1U, FMT_PMIC3_DUMP_REG, reg, val);
    }
}

/* ==========================================================================
 * PART 5: PMIC rail config, SKU check & retry writers (bank1:8d94..9165)
 * ========================================================================== */

/* bank1:8d94 (97B) */
void pmic2_set_rail_volt(uint8_t rail_idx, uint16_t voltage_mv)
{
    uint8_t base = (uint8_t)(rail_idx * 8U);
    uint16_t code = (uint16_t)(voltage_mv >> 1);

    g_pmic2_rmw_shift = 0U;
    pmic2_rmw_bits((uint8_t)(base + 0x13U), 0x03U, (uint8_t)(code >> 8));
    g_pmic2_rmw_shift = 0U;
    pmic2_rmw_bits((uint8_t)(base + 0x14U), 0xffU, (uint8_t)(code & 0xffU));
}

/* bank1:8df5 (25B) */
void pmic2_set_rail_en(uint8_t rail_idx, uint8_t enable)
{
    uint8_t reg = (uint8_t)(rail_idx * 8U + 0x12U);

    g_pmic2_rmw_shift = 6U;
    pmic2_rmw_bits(reg, 0x01U, enable);
}

/* bank1:8ed3..8f0a (56B); absorbs bank1:9166, 918a, 91da, 9269, 92c2 */
uint8_t pmic3_b0_config(const __code pmic_cfg_entry_t *cfg_tbl)
{
    uint8_t i;

    for (i = 0U; i < PMIC_CFG_ENTRY_COUNT; i++) {
        if (wPMIC35475_byte(cfg_tbl[i].reg, cfg_tbl[i].val) == 0U) {
            ec_log_printf(1U, FMT_PMIC3_B0_CFG_ERR, i);
            return 1U;
        }
    }
    wPMIC35475_byte(PMIC_COMMIT_REG, PMIC_COMMIT_VAL);
    return 0U;
}

/* bank1:8f0b (180B); absorbs bank1:8fbf, 8fc7 */
void pmic12_write_cfg_regs(void)
{
    wPMIC15475_byte(0x42U, 0xa5U);
    wPMIC15475_byte(0x40U, 0xfcU);
    wPMIC15475_byte(0x10U, 0x38U);
    wPMIC15475_byte(0x12U, 0xe9U);
    wPMIC15475_byte(0x13U, 0x01U);
    wPMIC15475_byte(0x14U, 0x90U);
    wPMIC15475_byte(0x1aU, 0xebU);
    wPMIC15475_byte(0x1bU, 0x01U);
    wPMIC15475_byte(0x1cU, 0x90U);
    wPMIC15475_byte(0x23U, 0x01U);
    wPMIC15475_byte(0x24U, 0x90U);
    wPMIC15475_byte(0x2aU, 0xffU);
    wPMIC15475_byte(0x2bU, 0x01U);
    wPMIC15475_byte(0x2cU, 0x90U);

    wPMIC25475_byte(0x42U, 0xa5U);
    wPMIC25475_byte(0x40U, 0xf4U);
    wPMIC25475_byte(0x10U, 0x38U);
    wPMIC25475_byte(0x12U, 0xe9U);
    wPMIC25475_byte(0x13U, 0x01U);
    wPMIC25475_byte(0x14U, 0x90U);
    wPMIC25475_byte(0x1aU, 0xebU);
    wPMIC25475_byte(0x1bU, 0x01U);
    wPMIC25475_byte(0x1cU, 0x90U);
    wPMIC25475_byte(0x23U, 0x01U);
    wPMIC25475_byte(0x24U, 0x90U);
    wPMIC25475_byte(0x2aU, 0xffU);
    wPMIC25475_byte(0x2bU, 0x01U);
    wPMIC25475_byte(0x2cU, 0x90U);
}

/* bank1:8fcf (198B); absorbs bank1:9290 */
uint8_t check_board_id_sku(void)
{
    uint8_t sku = (uint8_t)(g_board_id_cur & 0x07U);
    const __code pmic_cfg_entry_t *pmic1_tbl = (const __code pmic_cfg_entry_t *)0;
    const __code pmic_cfg_entry_t *pmic2_tbl = (const __code pmic_cfg_entry_t *)0;
    const __code pmic_cfg_entry_t *pmic3_tbl = (const __code pmic_cfg_entry_t *)0;

    ec_log_printf(1U, FMT_BOARD_ID_SKU, (uint16_t)sku);

    if (sku <= 3U) {
        pmic1_tbl = g_pmic1_cfg_sku0_tbl;
        pmic2_tbl = g_pmic2_cfg_sku0_tbl;
        pmic3_tbl = g_pmic3_cfg_sku0_tbl;
    } else if (sku == 4U) {
        pmic1_tbl = g_pmic1_cfg_sku4_tbl;
        pmic2_tbl = g_pmic2_cfg_sku46_tbl;
        /* pmic3_tbl intentionally remains NULL in original bank1:9042 */
    } else if ((sku == 5U) || (sku == 6U)) {
        pmic1_tbl = g_pmic1_cfg_sku56_tbl;
        pmic2_tbl = g_pmic2_cfg_sku46_tbl;
        /* pmic3_tbl intentionally remains NULL in original bank1:904b */
    } else if (sku == 7U) {
        /* All three tables intentionally remain NULL in original bank1:901f */
    } else {
        ec_log_printf(1U, FMT_BOARD_ID_SKU_BAD);
        return 1U;
    }

    CheckPMICVersion(pmic1_tbl, 0U);
    CheckPMICVersion(pmic2_tbl, 1U);
    CheckPMICVersion(pmic3_tbl, 2U);
    power_smbus_regs_init_b();

    /* Note: original bank1:9089 returns (err != 0), where err is never set. */
    return 0U;
}

/* bank1:9095 (69B); absorbs bank1:91c0, 91da, 9226, 92f3 */
uint8_t wPMIC1_byte(uint8_t reg, uint8_t val)
{
    uint8_t retries = 0U;
    uint8_t status;

    for (;;) {
        status = pmic_write_reg_raw(PMIC_I2C_CH_1, reg, val);
        if (status == 1U) {
            return 1U;
        }
        if (retries >= PMIC_WRITE_MAX_RETRIES) {
            ec_log_printf(1U, FMT_PMIC1_RETRY_FAIL, reg);
            return status;
        }
        retries++;
    }
}

/* bank1:90da (70B); absorbs bank1:91c0, 91da, 9226, 92f3 */
uint8_t wPMIC2_byte(uint8_t reg, uint8_t val)
{
    uint8_t retries = 0U;
    uint8_t status;

    for (;;) {
        status = pmic_write_reg_raw(PMIC_I2C_CH_2, reg, val);
        if (status == 1U) {
            return 1U;
        }
        if (retries >= PMIC_WRITE_MAX_RETRIES) {
            ec_log_printf(1U, FMT_PMIC2_RETRY_FAIL, reg);
            return status;
        }
        retries++;
    }
}

/* bank1:9120 (70B); absorbs bank1:91c0, 91da, 9226, 92f3 */
uint8_t wPMIC3_byte(uint8_t reg, uint8_t val)
{
    uint8_t retries = 0U;
    uint8_t status;

    for (;;) {
        status = pmic_write_reg_raw(PMIC_I2C_CH_3, reg, val);
        if (status == 1U) {
            return 1U;
        }
        if (retries >= PMIC_WRITE_MAX_RETRIES) {
            ec_log_printf(1U, FMT_PMIC3_RETRY_FAIL, reg);
            return status;
        }
        retries++;
    }
}

/* ==========================================================================
 * PART 6: CSU power-monitor I2C telemetry (bank1:c5ee, c671, c791)
 * ========================================================================== */

/* bank1:c5ee (131B); absorbs bank1:c862 (and references bank1:c896 helper args) */
uint8_t wCsuPM(uint16_t addr, uint16_t val)
{
    uint8_t status;

    g_csu_pm_tx_buf[0] = (uint8_t)(addr >> 8);
    g_csu_pm_tx_buf[1] = (uint8_t)(addr & 0xffU);
    g_csu_pm_tx_buf[2] = (uint8_t)(val >> 8);
    g_csu_pm_tx_buf[3] = (uint8_t)(val & 0xffU);

    g_smb_ext_addr_96b1 = CSU_PM_SLAVE_ADDR;
    g_smb_ext_len_96b2 = 4U;
    g_smb_ext_buf_96b4 = (uint16_t)&g_csu_pm_tx_buf[0];

    status = ite_smbus_ext_helper(CSU_PM_I2C_CH);
    if (status != 1U) {
        ec_log_printf(1U, FMT_CSU_PM_WR_FAIL, addr);
    }
    return status;
}

/* bank1:c671 (126B); absorbs bank1:c862 */
uint8_t rCsuPM(uint16_t *out_value)
{
    uint8_t status;
    uint16_t sample;

    g_csu_pm_rx_buf[0] = 0U;
    g_csu_pm_rx_buf[1] = 0U;

    g_smb_ext_len_96ba = 2U;
    g_smb_ext_buf_96bc = (uint16_t)&g_csu_pm_rx_buf[0];
    g_smb_ext_pec_96be = 0U;

    status = ite_smbus_ext_xfer(CSU_PM_I2C_CH, CSU_PM_SLAVE_ADDR);
    sample = (uint16_t)(((uint16_t)g_csu_pm_rx_buf[0] << 8) | g_csu_pm_rx_buf[1]);
    *out_value = sample;

    if (status != 1U) {
        ec_log_printf(1U, FMT_CSU_PM_RD_FAIL);
    } else {
        ec_log_printf(1U, FMT_CSU_PM_RD_DATA, sample);
    }
    return status;
}

/* bank1:c791 (180B); absorbs bank1:c845, c851, c852, c870, c887 */
void wPM_reg(uint8_t reg_addr)
{
    uint8_t i;

    if (reg_addr < CSU_PM_TEMP_CH_COUNT) {
        float temp_f = g_temp_sensor_filtered[reg_addr];
        uint8_t int_part = (uint8_t)temp_f;
        uint8_t frac_part = (uint8_t)((temp_f - (float)int_part) * 10.0f);
        uint16_t encoded = (uint16_t)(((uint16_t)int_part << 8) | frac_part);

        wCsuPM((uint16_t)(CSU_PM_REG_BASE + reg_addr), encoded);
        return;
    }

    if (reg_addr == CSU_PM_TEMP_CH_COUNT) {
        for (i = 0U; i < CSU_PM_TEMP_CH_COUNT; i++) {
            float temp_f = g_temp_sensor_filtered[i];
            uint8_t int_part = (uint8_t)temp_f;
            uint8_t frac_part = (uint8_t)((temp_f - (float)int_part) * 10.0f);
            uint16_t encoded = (uint16_t)(((uint16_t)int_part << 8) | frac_part);

            wCsuPM((uint16_t)(CSU_PM_REG_BASE + i), encoded);
            busy_wait_nop_loops(1000U);
            ec_log_printf(1U, FMT_CSU_PM_WR_REG,
                          (uint8_t)(CSU_PM_REG_BASE + i),
                          int_part, frac_part, temp_f);
        }
    }
}
