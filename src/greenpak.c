/*
 * greenpak.c — Renesas/Dialog GreenPAK (SLG46826/SLG46824) NVM & I2C driver
 *
 * Rewritten cleanly for SDCC 4.6.0 (--model-large --std-c99) from
 * Orange Pi 6 Plus EC firmware (ITE IT5570E, ec_fw.bin).
 *
 * Original functions covered:
 *   - bank1:8128 (greenpak_verify_regs, 175B)
 *   - bank1:81d7 (rGreenPakChip, 221B)
 *   - bank1:82b4 (greenpak_erase_nvm, 104B)
 *   - bank1:831c (wGreenPakChip, 232B)
 *   - bank1:8404 (greenpak_is_need_update_fw, 93B)
 *   - bank1:8461 (greenpak_get_version, 51B)
 *   - bank1:8494 (greenpak_update, 80B)
 *   - common:27df (greenpak_delay_ticks, 42B; absorbs common:285e, common:06bc)
 *
 * Absorbed LX51/Keil outlined fragments in bank1:
 *   84e4, 84f2, 84f3, 850e, 8510, 8511, 8518, 852e, 8530, 8538,
 *   8548, 8549, 854f, 855b, 8567
 *
 * Cross-file references:
 *   - src/smbus_i2c.c: extern void rGreenPakChip(uint8_t addr, uint8_t ch);
 *   - src/pmic.c:      extern void greenpak_update(void);
 *   - Calls rRenByte/wRenByte (src/pmic.c) and i2c_check_slave_addr (src/smbus_i2c.c).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core timer SFR/SBIT definitions --- */
SFR_AT(SFR_TL1,            0x8b);
SFR_AT(SFR_TH1,            0x8d);
SBIT_AT(SBIT_TR1,          0x8e); /* TCON.6 */
SBIT_AT(SBIT_TF1,          0x8f); /* TCON.7 */
SBIT_AT(SBIT_ET1,          0xab); /* IE.3 */

/* --- GreenPAK NVM geometry & I2C constants --- */
#define GREENPAK_I2C_CH           5U
#define GREENPAK_NVM_PAGES        0x0fU     /* 15 NVM pages (0x80..0x8e) */
#define GREENPAK_PAGE_BYTES       0x10U     /* 16 bytes per read page */
#define GREENPAK_WRITE_BYTES      0x11U     /* 1 address byte + 16 data bytes */
#define GREENPAK_VERIFY_LEN       0xf0U     /* 240 bytes verified */
#define GREENPAK_ERASE_REG        0xe3U
#define GREENPAK_CFG_VER_OFFSET   0xd8U     /* Version byte inside config blob */
#define GREENPAK_SLAVE_BASE_MASK  0xf0U
#define GREENPAK_PAGE_BASE_MASK   0xf8U
#define GREENPAK_CTRL_BASE_ADDR   0x01U

/* --- Local XDATA scratch buffers matching original overlay addresses --- */
#define g_gp_dump_buf             ((__xdata uint8_t *)0x9462)
#define g_gp_tx_buf               ((__xdata uint8_t *)0x9451)
#define g_gp_ver_byte             XDATA_REG(uint8_t, 0x946d)
#define g_gp_erase_val            XDATA_REG(uint8_t, 0x942b)
#define g_gp_delay_cnt            XDATA_REG(uint8_t, 0x9124)
#define g_gp_cfg_ver_cache        XDATA_REG(uint8_t, 0x9386)
extern __xdata uint16_t g_smb_ext_buf_96b4;
extern __xdata uint16_t g_smb_ext_buf_96af;
#define g_gp_i2c_tx_ptr           g_smb_ext_buf_96b4
#define g_gp_i2c_rx_ptr           g_smb_ext_buf_96af

/* --- Format strings in CODE space (matching original bank1/common literals) --- */
#define FMT_GP_VERIFY_MISMATCH    "Index:%bx, current:%bx != target:%bx \n"
#define FMT_GP_READ_HEADER        "Read regs value form IC:\n"
#define FMT_GP_DUMP_BYTE          " %bx "
#define FMT_GP_DUMP_NL            "\n"
#define FMT_GP_READ_ERR           "rGreenPakChip %bx fail.\n"
#define FMT_GP_ERASE_FAIL         "Erase page:%bx fail.\n"
#define FMT_GP_ERASE_OK           "Erase NVM 15 pages done.\n"
#define FMT_GP_WRITE_START        "Write regs value form vendor table:\n"
#define FMT_GP_WRITE_ERR          "wGreenPakChip %bx fail.\n"
#define FMT_GP_VER_COMPARE        "Current IC version is %bx, target is %bx\n"
#define FMT_GP_VER_READ_FAIL      "ISNeedUpdateFW access i2c fail.\n"
#define FMT_GP_VER_LOG            "Greenpak IC version is %bx\n"
#define FMT_GP_NO_CHIP            "Not find the related address, terminate GreenPak update...\n"
static const __code uint8_t g_gp_default_cfg[272] = {
    0x00U, 0x9dU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x10U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x20U, 0x38U, 0x3eU, 0xdaU, 0xf9U,
    0x69U, 0xe7U, 0x20U, 0xbbU, 0x9dU, 0xbfU, 0x76U, 0x7eU, 0xd3U, 0xf9U, 0x6aU, 0xe7U, 0x03U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x30U, 0x00U, 0x00U, 0x00U, 0x00U, 0x80U, 0xa2U, 0xe9U, 0xcfU, 0xfeU, 0xaaU, 0xbaU, 0xfeU,
    0xebU, 0xefU, 0xfeU, 0x00U, 0x40U, 0x00U, 0x00U, 0xedU, 0x0fU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x50U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x60U, 0x00U, 0x30U, 0x00U, 0x00U, 0x80U, 0x80U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x80U, 0x80U, 0x00U, 0x00U, 0x00U, 0x00U, 0x70U, 0x30U, 0x30U, 0x08U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x80U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x14U, 0x22U,
    0x30U, 0x0cU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x90U, 0x0eU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xa0U, 0x00U, 0x00U, 0x00U, 0x20U, 0x00U,
    0x01U, 0x00U, 0x2cU, 0x00U, 0x04U, 0x3fU, 0xa0U, 0x00U, 0x24U, 0x04U, 0x3fU, 0xb0U, 0x2cU, 0x00U, 0x24U, 0x3fU,
    0xa0U, 0x00U, 0x24U, 0x04U, 0x3fU, 0x2cU, 0x00U, 0x25U, 0x2fU, 0xa0U, 0x00U, 0x24U, 0xc0U, 0x04U, 0x7fU, 0x1aU,
    0x00U, 0x24U, 0x00U, 0x3fU, 0x00U, 0x00U, 0x00U, 0x01U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0xd0U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xe0U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xf0U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xa5U
};

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void disable_global_irqs(void);
extern void enable_global_irqs(void);
extern uint8_t rRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t *out_val) BANKED;
extern uint8_t wRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t val) BANKED;
extern uint16_t i2c_check_slave_addr(void);
extern uint8_t smbus_block_write_ch(uint8_t ch, uint8_t addr, uint8_t len);
extern uint8_t smbus_block_read_ch(uint8_t ch, uint8_t addr, uint8_t reg, uint8_t len);

/* --------------------------------------------------------------------------
 * greenpak_delay_ticks
 * Original: common:27df (42B; absorbs common:285e, common:06bc)
 * Delays for `ticks` Timer1 overflow intervals while Timer1 IRQ is masked.
 * -------------------------------------------------------------------------- */
void greenpak_delay_ticks(uint8_t ticks)
{
    g_gp_delay_cnt = ticks;
    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    disable_global_irqs();

    while (g_gp_delay_cnt != 0U) {
        SFR_TH1 = 0xfdU;
        SFR_TL1 = 0x00U;
        SBIT_TF1 = 0;
        SBIT_TR1 = 1;
        while (!SBIT_TF1) {
        }
        SBIT_TR1 = 0;
        SBIT_TF1 = 0;
        g_gp_delay_cnt--;
    }

    enable_global_irqs();
    SBIT_ET1 = 1;
}

/* --------------------------------------------------------------------------
 * greenpak_verify_regs
 * Original: bank1:8128 (175B; absorbs bank1:8548, bank1:8567)
 * Compares 240 live register bytes against expected image `expected`.
 * Returns 1 if all bytes match, 0 on first mismatch.
 * -------------------------------------------------------------------------- */
uint8_t greenpak_verify_regs(uint8_t slave_idx, uint8_t sub_addr,
                             const __code uint8_t *expected)
{
    uint16_t offset;
    uint8_t actual = 0U;

    for (offset = 0U; offset < GREENPAK_VERIFY_LEN; offset++) {
        uint8_t target;

        (void)rRenByte(slave_idx, sub_addr, (uint8_t)offset, &actual);
        target = expected[offset + (offset >> 4) + 1U];
        if (actual != target) {
            ec_log_printf(1U, FMT_GP_VERIFY_MISMATCH, (uint8_t)offset, actual, target);
            return 0U;
        }
    }
    return 1U;
}

/* --------------------------------------------------------------------------
 * rGreenPakChip
 * Original: bank1:81d7 (221B; absorbs bank1:84e4, 84f2, 8510, 852e, 8549,
 *                     bank1:855b, 857c)
 * Reads and logs 16 pages x 16 bytes from a GreenPAK chip over SMBus ch 5.
 * -------------------------------------------------------------------------- */
void rGreenPakChip(uint8_t addr, uint8_t ch)
{
    uint16_t page;
    uint16_t i;
    uint8_t slave_addr;
    uint8_t status;

    for (i = 0U; i < 2U; i++) {
        g_gp_dump_buf[i] = 0U;
    }

    ec_log_printf(1U, FMT_GP_READ_HEADER);
    for (page = 0U; page < GREENPAK_PAGE_BYTES; page++) {
        slave_addr = (uint8_t)(((addr << 4) & GREENPAK_SLAVE_BASE_MASK) | (ch << 1));
        g_gp_i2c_rx_ptr = (uint16_t)g_gp_dump_buf;
        status = smbus_block_read_ch(GREENPAK_I2C_CH, slave_addr,
                                     (uint8_t)(page << 4), GREENPAK_PAGE_BYTES);
        if (status == 1U) {
            for (i = 0U; i < GREENPAK_PAGE_BYTES; i++) {
                ec_log_printf(1U, FMT_GP_DUMP_BYTE, g_gp_dump_buf[i]);
            }
            ec_log_printf(1U, FMT_GP_DUMP_NL);
        } else {
            ec_log_printf(1U, FMT_GP_READ_ERR, (uint8_t)(page << 4));
            return;
        }
    }
}

/* --------------------------------------------------------------------------
 * greenpak_erase_nvm
 * Original: bank1:82b4 (104B; absorbs bank1:8511)
 * Erases all 15 NVM pages (0x80..0x8e) via erase control register 0xe3.
 * Returns 1 on success, 0 on write failure.
 * -------------------------------------------------------------------------- */
uint8_t greenpak_erase_nvm(uint8_t slave_idx)
{
    uint8_t page;
    uint8_t status;

    for (page = 0U; page < GREENPAK_NVM_PAGES; page++) {
        g_gp_erase_val = (uint8_t)(0x80U + page);
        status = wRenByte(slave_idx, 0U, GREENPAK_ERASE_REG, g_gp_erase_val);
        greenpak_delay_ticks(0x32U);
        if (status == 0U) {
            ec_log_printf(1U, FMT_GP_ERASE_FAIL, (uint8_t)(0x80U + page));
            return 0U;
        }
    }

    ec_log_printf(1U, FMT_GP_ERASE_OK);
    return 1U;
}

/* --------------------------------------------------------------------------
 * wGreenPakChip
 * Original: bank1:831c (232B; absorbs bank1:852e, 8530, 8567, 857c)
 * Programs 15 NVM pages (17 bytes each) from `image` into the GreenPAK chip.
 * -------------------------------------------------------------------------- */
void wGreenPakChip(uint8_t addr, uint8_t ch, const __code uint8_t *image)
{
    uint8_t page;
    uint8_t i;
    uint8_t slave_addr;
    uint8_t status;

    ec_log_printf(1U, FMT_GP_WRITE_START);
    for (page = 0U; page < GREENPAK_NVM_PAGES; page++) {
        for (i = 0U; i < GREENPAK_WRITE_BYTES; i++) {
            g_gp_tx_buf[i] = image[(uint16_t)page * GREENPAK_WRITE_BYTES + i];
        }
        slave_addr = (uint8_t)(((addr << 4) & GREENPAK_SLAVE_BASE_MASK) | (ch << 1));
        g_gp_i2c_tx_ptr = (uint16_t)g_gp_tx_buf;
        status = smbus_block_write_ch(GREENPAK_I2C_CH, slave_addr,
                                      GREENPAK_WRITE_BYTES);
        greenpak_delay_ticks(0x1eU);
        if (status == 1U) {
            for (i = 0U; i < GREENPAK_WRITE_BYTES; i++) {
                ec_log_printf(1U, FMT_GP_DUMP_BYTE, g_gp_tx_buf[i]);
            }
            ec_log_printf(1U, FMT_GP_DUMP_NL);
        } else {
            ec_log_printf(1U, FMT_GP_WRITE_ERR, g_gp_tx_buf[0]);
            return;
        }
    }
}

/* --------------------------------------------------------------------------
 * greenpak_is_need_update_fw
 * Original: bank1:8404 (93B; absorbs bank1:84f2, 8518, 854f)
 * Compares live chip version byte against expected config byte at offset 0xd8.
 * Returns 1 if update is needed, 0 otherwise.
 * -------------------------------------------------------------------------- */
uint8_t greenpak_is_need_update_fw(uint8_t addr, uint8_t ch,
                                   const __code uint8_t *cfg_blob)
{
    uint8_t slave_addr = (uint8_t)((ch << 1) | ((addr << 4) & GREENPAK_SLAVE_BASE_MASK));
    uint8_t status;

    g_gp_i2c_rx_ptr = (uint16_t)g_gp_dump_buf;
    status = smbus_block_read_ch(GREENPAK_I2C_CH, slave_addr, 0xc0U, GREENPAK_PAGE_BYTES);
    if (status == 1U) {
        uint8_t expected_ver = cfg_blob[GREENPAK_CFG_VER_OFFSET];
        ec_log_printf(1U, FMT_GP_VER_COMPARE, g_gp_ver_byte, expected_ver);
        return (g_gp_ver_byte != expected_ver) ? 1U : 0U;
    }

    ec_log_printf(1U, FMT_GP_VER_READ_FAIL);
    return 0U;
}

/* --------------------------------------------------------------------------
 * greenpak_get_version
 * Original: bank1:8461 (51B; absorbs bank1:84f3, 8518, 8530)
 * Reads version byte from GreenPAK config block 0xc0.
 * Returns version byte on success, 0 on read failure.
 * -------------------------------------------------------------------------- */
uint8_t greenpak_get_version(uint8_t addr, uint8_t ch)
{
    uint8_t slave_addr = (uint8_t)((ch << 1) | ((addr << 4) & GREENPAK_SLAVE_BASE_MASK));
    uint8_t status;

    g_gp_i2c_rx_ptr = (uint16_t)g_gp_dump_buf;
    status = smbus_block_read_ch(GREENPAK_I2C_CH, slave_addr, 0xc0U, GREENPAK_PAGE_BYTES);
    if (status == 1U) {
        ec_log_printf(1U, FMT_GP_VER_LOG, g_gp_ver_byte);
        return g_gp_ver_byte;
    }
    return 0U;
}

/* --------------------------------------------------------------------------
 * greenpak_update
 * Original: bank1:8494 (80B)
 * Probes GreenPAK slave address and caches its firmware version byte.
 * -------------------------------------------------------------------------- */
void greenpak_update(void) BANKED
{
    uint16_t probe_addr = i2c_check_slave_addr();

    if (probe_addr == 0x0100U) {
        ec_log_printf(1U, FMT_GP_NO_CHIP);
        return;
    }

    g_gp_cfg_ver_cache = greenpak_get_version((uint8_t)(probe_addr & 0xffU), 2U);
}
