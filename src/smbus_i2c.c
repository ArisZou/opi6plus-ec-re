/*
 * smbus_i2c.c - IT5570E SMBus/I2C master transfer engines, PEC CRC-8, bus
 * idle/busy helpers, async multi-channel SMBus transaction & completion
 * handlers, SMBus slave ISR state machines, and HID-over-I2C slave protocol.
 *
 * Accounts for all 182 functions mapped to "smbus_i2c" in tools/subsystem_map.json:
 *   - Core I2C/SMBus master drivers (common):
 *       1ecc, 208e, 21bb, 23ec, 24be (PEC CRC-8), 24f5, 250d, 252b
 *       + 28 outlined descriptor/timer fragments (common:2682..278f).
 *   - Extended SMBus master helpers (bank2):
 *       8248, 83bf, 84c8 + 32 outlined fragments (bank2:870b..87dd).
 *   - Async SMBus A..F starters & completion handlers (bank0):
 *       a966, b259, b284, b2db, b32f, b38e, b3e5, b455, b4ac,
 *       b50c, b668, b7f8, b988, bb1b, bcac
 *       + 51 outlined fragments (bank0:be6e..c1f7).
 *   - SMBus slave ISR setup, dispatch & callbacks (bank2 + bank0 + common):
 *       bank2:932b, 9373, 939b, 9410, 943d, 946a, 949a, 9537, 9551, 95ee,
 *             9608, 96a5 (+ fragments 96bf, 96d9, 96e4, 96ed, 96fe, 970c, 9714);
 *       bank0:e1bd, e208;
 *       common:0ed8, 0ee5, 11ad, 11e8 (+ fragments 19dc, 19fa, 1a04, 1a0b, 1a23, 1a2d).
 *   - I2C ch5 byte/read helpers (bank1):
 *       bf15, bf32 (+ fragments c178, c179).
 *   - Keil runtime / zero-init stubs flagged (NOT dropped):
 *       bank2:922c, 9241, 9256 (C_LSTKXDATA zero-init for slave TX/RX ptrs).
 *   - Misclassified functions preserved here with flags:
 *       bank0:a30a (+ outlined a828, a82b, a8a2, a8a4, a8ca): SC8886 charger init
 *       bank0:d7dc: host command request/response buffer clear
 *       bank1:809b (+ 84e4, 8572): GreenPAK / Renesas I2C slave probe
 *
 * Cross-file duplicates avoided (already defined elsewhere):
 *   - src/gpio.c: smbus_channel_reset (common:1d4e), smbus_quick_cmd (common:232c),
 *     smbus_poll_channel_advance (bank0:9fdf), smbus_irq_poll_channel (bank0:b018).
 *   - src/uart_log.c: smbus_write_chan_cmd_11 (bank2:86f4).
 *   - src/power.c: declares extern void charger_sc8886_init(void) (defined below).
 *   - src/gpio.c: declares extern i2c_master_cmd_xfer, i2c_master_write_read,
 *     i2c_bus_wait_ready (all defined below).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 SFR/SBIT & internal RAM --- */
SFR_AT(SFR_TH1,   0x8d);
SFR_AT(SFR_TL1,   0x8b);
SBIT_AT(SBIT_TR1, 0x8e); /* TCON.6 */
SBIT_AT(SBIT_TF1, 0x8f); /* TCON.7 */
SBIT_AT(SBIT_ET1, 0xab); /* IE.3 */

/* --- Relocated SMBus slave IRAM variables declared in include/ec_globals.h --- */

/* --- Shared Keil overlay arg pools (matching existing callers in gpio.c/etc.) --- */
#define g_i2c_xfer_cmd            XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_buf_hi         XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_buf_lo         XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pec_en         XDATA_REG(uint8_t, 0x96c3)
#define g_i2c_wr_cmd              XDATA_REG(uint8_t, 0x96b8)
#define g_i2c_wr_buf_hi           XDATA_REG(uint8_t, 0x96b9)
#define g_i2c_wr_buf_lo           XDATA_REG(uint8_t, 0x96ba)
#define g_i2c_wr_len              XDATA_REG(uint8_t, 0x96bb)
#define g_i2c_wr_pec_or_cnt       XDATA_REG(uint8_t, 0x96bc)
/* --- Non-overlapping SDCC-allocated SMBus extended transfer parameters --- */
__xdata uint8_t  g_smb_ext_addr_96b1;
__xdata uint16_t g_smb_ext_len_96b2;
__xdata uint16_t g_smb_ext_buf_96b4;
__xdata uint8_t  g_smb_ext_pec_96b5;
__xdata uint16_t g_smb_ext_len_96ad;
__xdata uint16_t g_smb_ext_buf_96af;
__xdata uint8_t  g_smb_ext_pec_96be;
__xdata uint16_t g_smb_ext_len_96ba;
__xdata uint16_t g_smb_ext_buf_96bc;
#define g_smb_async_cmd_96a2      XDATA_REG(uint8_t, 0x96a2)
#define g_smb_async_d0_96a3       XDATA_REG(uint8_t, 0x96a3)
#define g_smb_async_d1_96a4       XDATA_REG(uint8_t, 0x96a4)
#define g_smb_probe_out           XDATA_REG(uint8_t, 0x96aa)
#define g_smb_probe_idx           XDATA_REG(uint8_t, 0x96ab)
#define g_smb_probe_status        XDATA_REG(uint8_t, 0x96ac)
#define g_smb_ab_addr_a2_969b     XDATA_REG(uint8_t, 0x969b)
#define g_smb_ab_addr_b1_969c     XDATA_REG(uint8_t, 0x969c)
#define g_smb_ab_addr_b2_969d     XDATA_REG(uint8_t, 0x969d)

/* --- Slave offset & callback state block (typed SDCC pointers; no raw casts) --- */
typedef void (*smbus_cb_fn_t)(void);
#define g_smba_rx_off             XDATA_REG(uint32_t, 0x965b)
#define g_smbb_rx_off             XDATA_REG(uint32_t, 0x965f)
#define g_smbe_rx_off             XDATA_REG(uint32_t, 0x9663)
#define g_smba_tx_off             XDATA_REG(uint32_t, 0x9667)
#define g_smbb_tx_off             XDATA_REG(uint32_t, 0x966b)
#define g_smbe_tx_off             XDATA_REG(uint32_t, 0x966f)
static __xdata uint8_t *__xdata g_smba_rx_buf_ptr;
static __xdata uint8_t *__xdata g_smbb_rx_buf_ptr;
static __xdata uint8_t *__xdata g_smbe_rx_buf_ptr;
static __xdata uint8_t *__xdata g_smba_tx_buf_ptr;
static __xdata uint8_t *__xdata g_smbb_tx_buf_ptr;
static __xdata uint8_t *__xdata g_smbe_tx_buf_ptr;
static __xdata smbus_cb_fn_t g_smba_stop_cb_wr_fn;
static __xdata smbus_cb_fn_t g_smbb_stop_cb_wr_fn;
static __xdata smbus_cb_fn_t g_smbe_stop_cb_wr_fn;
static __xdata smbus_cb_fn_t g_smba_stop_cb_rd_fn;
static __xdata smbus_cb_fn_t g_smbb_stop_cb_rd_fn;
static __xdata smbus_cb_fn_t g_smbe_stop_cb_rd_fn;
static __xdata smbus_cb_fn_t g_smba_err_cb_fn;
static __xdata smbus_cb_fn_t g_smbb_err_cb_fn;
static __xdata smbus_cb_fn_t g_smbe_err_cb_fn;

/* --- ROM format strings --- */
#define FMT_SLAVE_PROBE           "Slave (8bit)address:0x%bx = 0x%bx, %s.\n"
#define STR_PROBE_GOOD            "good"
#define STR_PROBE_BAD             "bad"
#define FMT_SLAVE_MISMATCH        "Slave address:0x%bx is not match.\n"

static const __code uint8_t g_hid_desc_rpt_20[30] = {
    0x1eU, 0x00U, 0x00U, 0x01U, 0x8aU, 0x00U, 0x21U, 0x00U, 0x24U, 0x00U, 0x0fU, 0x00U, 0x25U, 0x00U, 0x40U,
    0x00U, 0x22U, 0x00U, 0x23U, 0x00U, 0x8dU, 0x04U, 0x87U, 0x89U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
};

static const __code uint8_t g_hid_desc_rpt_21[138] = {
    0x05U, 0x01U, 0x09U, 0x06U, 0xa1U, 0x01U, 0x85U, 0x32U, 0x05U, 0x07U, 0x19U, 0xe0U, 0x29U, 0xe7U, 0x15U, 0x00U,
    0x25U, 0x01U, 0x75U, 0x01U, 0x95U, 0x08U, 0x81U, 0x02U, 0x95U, 0x01U, 0x75U, 0x08U, 0x81U, 0x03U, 0x95U, 0x05U,
    0x75U, 0x01U, 0x05U, 0x08U, 0x19U, 0x01U, 0x29U, 0x05U, 0x91U, 0x02U, 0x95U, 0x01U, 0x75U, 0x03U, 0x91U, 0x03U,
    0x95U, 0x06U, 0x75U, 0x08U, 0x15U, 0x00U, 0x25U, 0x65U, 0x05U, 0x07U, 0x19U, 0x00U, 0x29U, 0xddU, 0x81U, 0x00U,
    0xc0U, 0x05U, 0x0cU, 0x09U, 0x01U, 0xa1U, 0x01U, 0x85U, 0x33U, 0x19U, 0x00U, 0x2aU, 0x3cU, 0x02U, 0x15U, 0x00U,
    0x26U, 0x3cU, 0x02U, 0x75U, 0x10U, 0x95U, 0x01U, 0x81U, 0x00U, 0xc0U, 0x05U, 0x01U, 0x09U, 0x0cU, 0xa1U, 0x01U,
    0x85U, 0x34U, 0x15U, 0x00U, 0x25U, 0x01U, 0x09U, 0xc6U, 0x95U, 0x01U, 0x75U, 0x01U, 0x81U, 0x06U, 0x75U, 0x07U,
    0x81U, 0x03U, 0xc0U, 0x05U, 0x01U, 0x09U, 0x80U, 0xa1U, 0x01U, 0x85U, 0x35U, 0x19U, 0x81U, 0x29U, 0x83U, 0x15U,
    0x00U, 0x25U, 0x01U, 0x95U, 0x08U, 0x75U, 0x01U, 0x81U, 0x02U, 0xc0U
};

/* --- Constants --- */
#define SMBUS_CH_COUNT            6U
#define SMBUS_TIMER1_TH_RELOAD    0xb2U
#define SMBUS_TIMER1_TL_RELOAD    0x19U
#define SMBUS_HOCTL_START         0x40U
#define SMBUS_HOCTL_PEC_EN        0x80U
#define SMBUS_HOCTL_KILL          0x02U
#define SMBUS_HOCTL_LAST_BYTE     0x20U
#define SMBUS_HOSTA_BUSY          0x01U
#define SMBUS_HOSTA_INTR          0x02U
#define SMBUS_HOSTA_ERR_MASK      0x7cU
#define SMBUS_HOSTA_TIMEOUT_MASK  0x18U
#define SMBUS_HOSTA_CLR_ALL       0xfeU
#define SMBUS_SLSTA_ACTIVE        0x02U
#define SMBUS_SLSTA_NACK          0x04U
#define SMBUS_SLSTA_DIR_READ      0x08U
#define SMBUS_SLSTA_MATCH         0x10U
#define SMBUS_SLSTA_STOP          0x20U
#define SMBUS_MAX_BLOCK_LEN       0x20U
#define SMBUS_SLAVE_RX_MAX        0x4bU

/* --- Function pointer type for SMBus callbacks --- */
typedef void (*smbus_pkt_cb_fn_t)(uint8_t status);

/* --- External declarations (functions residing in other modules) --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void smbus_channel_reset(uint8_t ch) BANKED;                  /* common:1d4e (in gpio.c) */
extern void smbus_irq_poll_channel(uint8_t ch) BANKED;             /* bank0:b018 (in gpio.c) */
extern uint8_t smbus_write_chan_cmd_11(const uint8_t *chan);  /* bank2:86f4 (in uart_log.c) */
extern void ec_cmd_rx_byte(uint8_t idx, uint8_t byte_val) BANKED;     /* bank0:e072 (in host_cmd.c) */
extern uint8_t ec_cmd_read_resp_byte(uint8_t idx) BANKED;            /* bank0:e186 (in host_cmd.c) */
extern void charger_pre_step_a900(void) BANKED;                      /* bank0:a900 (in gpio.c) */
extern void charger_post_step_a8e8(void) BANKED;                     /* bank0:a8e8 (in gpio.c) */
extern void charger_secondary_poll(void);                     /* bank0:a3dc (in gpio.c) */
extern uint8_t rRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t *out_val) BANKED; /* bank1:8001 */
extern void rGreenPakChip(uint8_t addr, uint8_t ch);          /* bank1:81d7 */
extern uint8_t ec_mode_get_05_c36c(uint8_t slot);             /* bank0:c36c (in ec_misc.c) */
uint8_t ite_smbus_ext_helper(uint8_t ch) BANKED;
uint8_t ite_smbus_ext_poll(uint8_t ch, uint8_t slave_addr);

/* --- Additional SMBus slave/HID/debug XDATA state --- */
#define g_smb_slave_mode_916d     XDATA_REG(uint8_t, 0x916d)
#define g_smb_slave_tbl_0d        XDATA_ARR(uint8_t, 0x916a)
#define g_smb_slave_tbl_07        XDATA_ARR(uint8_t, 0x916e)
#define g_smb_slave_tbl_08        XDATA_ARR(uint8_t, 0x917a)
#define g_smb_slave_tbl_0b        XDATA_ARR(uint8_t, 0x9186)
#define g_hid_i2c_feat_reg        XDATA_REG(uint8_t, 0x160d)
#define g_smb_rx_len_dbg          XDATA_REG(uint8_t, 0x9146)

static __xdata uint8_t g_smb_blk_wr_reg;

/*
 * smbus_log_rx_len
 * Original: bank0:a92f (6B)
 * Records last SMBus master block-read length at XDATA 0x9146.
 */
void smbus_log_rx_len(uint8_t len)
{
    g_smb_rx_len_dbg = len;
}

/*
 * hid_i2c_feat_9f90 / 9f98 / 9fa0 / 9fa8
 * Originals: bank0:9f90, 9f98, 9fa0, 9fa8 (8B each)
 * Clear/set bits 4 and 1 of ITE register 0x160d for HID-over-I2C feature cmd.
 */
void hid_i2c_feat_9f90(void) { g_hid_i2c_feat_reg &= (uint8_t)~0x10U; }
void hid_i2c_feat_9f98(void) { g_hid_i2c_feat_reg |= 0x10U; }
void hid_i2c_feat_9fa0(void) { g_hid_i2c_feat_reg &= (uint8_t)~0x02U; }
void hid_i2c_feat_9fa8(void) { g_hid_i2c_feat_reg |= 0x02U; }

/*
 * smba_slave_tx_lookup
 * Original: bank0:c1fe (92B)
 * Returns response byte for SMBus slave A read index based on active mode.
 */
uint8_t smba_slave_tx_lookup(uint8_t idx)
{
    switch (g_smb_slave_mode_916d) {
    case 0x0dU: return g_smb_slave_tbl_0d[idx];
    case 0x05U: return ec_mode_get_05_c36c(idx);
    case 0x07U: return g_smb_slave_tbl_07[idx];
    case 0x08U: return g_smb_slave_tbl_08[idx];
    case 0x0bU: return g_smb_slave_tbl_0b[idx];
    default:    return 0U;
    }
}

/*
 * smbus_block_write_ch
 * Typed wrapper around ite_smbus_ext_helper (bank2:83bf) for GreenPAK writes.
 */
uint8_t smbus_block_write_ch(uint8_t ch, uint8_t addr, uint8_t len)
{
    g_smb_ext_addr_96b1 = addr;
    g_smb_ext_len_96b2 = (uint16_t)len;
    g_smb_ext_pec_96b5 = 0U;
    return ite_smbus_ext_helper(ch);
}

/*
 * smbus_block_read_ch
 * Typed wrapper around ite_smbus_ext_poll (bank2:84c8) for GreenPAK reads.
 */
uint8_t smbus_block_read_ch(uint8_t ch, uint8_t addr, uint8_t reg, uint8_t len)
{
    uint16_t rx_buf = g_smb_ext_buf_96af;

    g_smb_blk_wr_reg = reg;
    g_smb_ext_buf_96af = (uint16_t)&g_smb_blk_wr_reg;
    g_smb_ext_len_96ad = 1U;
    g_smb_ext_buf_96b4 = rx_buf;
    g_smb_ext_len_96b2 = (uint16_t)len;
    g_smb_ext_pec_96b5 = 0U;
    return ite_smbus_ext_poll(ch, addr);
}

/*
 * smbus_csu_write_cmd
 * Typed wrapper around ite_smbus_ext_helper (bank2:83bf) for CSU writes.
 * Accepts any generic pointer (stack/XDATA/CODE) and stages into XDATA.
 */
static __xdata uint8_t g_smb_csu_wr_stage[16];

uint8_t smbus_csu_write_cmd(uint8_t channel, uint8_t addr, const uint8_t *buf, uint16_t len) BANKED
{
    uint16_t copy_len = (len > sizeof(g_smb_csu_wr_stage)) ? sizeof(g_smb_csu_wr_stage) : len;
    uint16_t i;

    for (i = 0U; i < copy_len; i++) {
        g_smb_csu_wr_stage[i] = buf[i];
    }
    g_smb_ext_addr_96b1 = addr;
    g_smb_ext_buf_96b4 = (uint16_t)&g_smb_csu_wr_stage[0];
    g_smb_ext_len_96b2 = copy_len;
    g_smb_ext_pec_96b5 = 0U;
    return ite_smbus_ext_helper(channel);
}

/* --- Inline MMIO register pointer helpers from ROM descriptor tables --- */
static __xdata volatile uint8_t *reg_ptr_u8(uint8_t hi, uint8_t lo)
{
    return (__xdata volatile uint8_t *)(((uint16_t)hi << 8) | lo);
}

static uint16_t read_u16_be(uint8_t hi, uint8_t lo)
{
    return (uint16_t)(((uint16_t)hi << 8) | lo);
}

static void smbus_timer1_arm(void)
{
    SFR_TH1 = SMBUS_TIMER1_TH_RELOAD;
    SFR_TL1 = SMBUS_TIMER1_TL_RELOAD;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;
}

static void smbus_timer1_stop(void)
{
    SBIT_TR1 = 0;
    SBIT_TF1 = 0;
    SBIT_ET1 = 1;
}

/* ==========================================================================
 * PART 1: SMBus PEC CRC-8 & Bus State / Arbitration Helpers
 * ========================================================================== */

/*
 * smbus_pec_update
 * Original: COMMON::24be (55 bytes)
 * Updates g_smb_pec_acc with SMBus CRC-8 polynomial x^8 + x^2 + x + 1 (0x07).
 */
void smbus_pec_update(uint8_t data)
{
    uint8_t t;

    g_smb_pec_acc ^= data;
    t = g_smb_pec_acc;
    if ((t & 0x80U) != 0U) {
        t = (uint8_t)(t << 1);
        g_smb_pec_acc ^= 0x09U;
        g_smb_pec_acc ^= t;
    } else {
        t = (uint8_t)(t << 1);
        g_smb_pec_acc ^= t;
    }

    if ((t & 0x80U) != 0U) {
        t = (uint8_t)(t << 1);
        g_smb_pec_acc ^= 0x07U;
        g_smb_pec_acc ^= t;
    } else {
        t = (uint8_t)(t << 1);
        g_smb_pec_acc ^= t;
    }
}

/*
 * smbus_is_bus_busy
 * Original: COMMON::24f5 (24 bytes)
 * Returns 1 if the channel's SCL/SDA pin state bits are not both high (0x03).
 * Absorbs outlined fragment common:274e.
 */
uint8_t smbus_is_bus_busy(uint8_t ch)
{
    const __code smbus_chan_reg_desc_t *desc = &g_smbus_chan_reg_tbl[ch];
    uint8_t state = (uint8_t)(*reg_ptr_u8(desc->srst_hi, desc->srst_lo) & 0x03U);
    return (uint8_t)((state == 0x03U) ? 0U : 1U);
}

/*
 * smbus_check_pin_idle
 * Original: COMMON::250d (30 bytes)
 * Returns 1 if both SMBus clock/data GPCR registers are configured cleanly.
 * Absorbs outlined fragments common:2734, 2741.
 */
uint8_t smbus_check_pin_idle(uint8_t ch)
{
    const __code smbus_chan_reg_desc_t *desc = &g_smbus_chan_reg_tbl[ch];
    if ((*reg_ptr_u8(desc->gpcra_hi, desc->gpcra_lo) & 0xfbU) != 0U) {
        return 0U;
    }
    if ((*reg_ptr_u8(desc->gpcrb_hi, desc->gpcrb_lo) & 0xfbU) != 0U) {
        return 0U;
    }
    return 1U;
}

/*
 * i2c_bus_wait_ready
 * Original: COMMON::252b (120 bytes)
 * Externally declared in src/gpio.c.
 * Absorbs outlined fragments common:2692, 26ae, 278f.
 */
uint8_t i2c_bus_wait_ready(uint8_t ch, uint8_t issue_quick_cmd) BANKED
{
    const __code smbus_chan_reg_desc_t *desc;
    uint8_t retries;

    if (ch >= SMBUS_CH_COUNT) {
        return 0U;
    }
    if (smbus_check_pin_idle(ch) == 0U) {
        return 0U;
    }
    if (issue_quick_cmd == 1U) {
        smbus_irq_poll_channel(ch);
    }

    desc = &g_smbus_chan_reg_tbl[ch];
    if (smbus_is_bus_busy(ch) == 1U) {
        volatile __xdata uint8_t *err_cnt = reg_ptr_u8(desc->flags, desc->chan_id);
        retries = *err_cnt;
        *err_cnt = (uint8_t)(retries + 1U);
        if (retries > g_smb_bus_err_limit) {
            smbus_channel_reset(ch);
        }
        return 0U;
    }

    *reg_ptr_u8(desc->flags, desc->chan_id) = 0U;
    return 1U;
}

/* ==========================================================================
 * PART 2: Core I2C/SMBus Master Transfer Engines (common:1ecc..24bd)
 * ========================================================================== */

/*
 * i2c_master_cmd_xfer
 * Original: COMMON::1ecc (450 bytes)
 * Externally declared in src/gpio.c. Uses overlay slots g_i2c_xfer_cmd,
 * g_i2c_xfer_buf_hi/lo, and g_i2c_xfer_pec_en.
 * Absorbs outlined fragments common:2682, 2687, 269f, 26bf, 26cb, 26ce,
 * 26da, 26db, 26e7, 26ee, 26fc, 2717, 2727, 275a, 2777, 2783.
 */
uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr) BANKED
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static const __code smbus_ctl_desc_t * __xdata desc;
    static __xdata uint8_t * __xdata buf;
    static volatile __xdata uint8_t * __xdata hoctl;
    static volatile __xdata uint8_t * __xdata hosaddr;
    static volatile __xdata uint8_t * __xdata hocmd;
    static volatile __xdata uint8_t * __xdata hosta;
    static volatile __xdata uint8_t * __xdata d0reg;
    static volatile __xdata uint8_t * __xdata d1reg;
    static volatile __xdata uint8_t * __xdata pecerc;
    static __xdata uint8_t is_write;
    static __xdata uint8_t proto;
    static __xdata uint8_t pec;
    static __xdata uint8_t status;
    static __xdata uint8_t err_flag;

    desc = &g_smbus_ctl_tbl[ch];
    buf = (__xdata uint8_t *)read_u16_be(g_i2c_xfer_buf_hi, g_i2c_xfer_buf_lo);
    hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    hocmd = reg_ptr_u8(desc->hocmd_hi, desc->hocmd_lo);
    hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    d0reg = reg_ptr_u8(desc->d0reg_hi, desc->d0reg_lo);
    d1reg = reg_ptr_u8(desc->d1reg_hi, desc->d1reg_lo);
    pecerc = reg_ptr_u8(desc->hoctl2_hi, desc->hoctl2_lo);
    is_write = (uint8_t)((mode & 0x80U) != 0U ? 1U : 0U);
    proto = (uint8_t)(mode & 0x7fU);
    pec = g_i2c_xfer_pec_en;
    status = 0U;
    err_flag = 0xeeU;

    if (i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    g_smb_pec_acc = 0U;

    if (is_write != 0U) {
        if (pec != 0U) {
            smbus_pec_update(slave_addr);
        }
        *hosaddr = slave_addr;

        if (pec != 0U) {
            smbus_pec_update(g_i2c_xfer_cmd);
        }
        *hocmd = g_i2c_xfer_cmd;

        if (pec != 0U) {
            smbus_pec_update(buf[0]);
        }
        *d0reg = buf[0];

        if (proto == 0x0cU) {
            if (pec != 0U) {
                smbus_pec_update(buf[1]);
            }
            *d1reg = buf[1];
        }
    } else {
        *hosaddr = (uint8_t)(slave_addr | 0x01U);
        *hocmd = g_i2c_xfer_cmd;
    }

    *hosta = SMBUS_HOSTA_CLR_ALL;

    if (pec != 0U) {
        *pecerc = g_smb_pec_acc;
        *hoctl = (uint8_t)(proto | SMBUS_HOCTL_START | SMBUS_HOCTL_PEC_EN);
    } else {
        *hoctl = (uint8_t)(proto | SMBUS_HOCTL_START);
    }

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & 0x7eU) != 0U) {
            smbus_timer1_stop();
            break;
        }
    }

    if (SBIT_TF1) {
        smbus_timer1_stop();
        smbus_channel_reset(ch);
        err_flag = 0xeeU;
    } else if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
        if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
            smbus_channel_reset(ch);
        }
        err_flag = 0xeeU;
    } else {
        err_flag = 0U;
    }

    if (err_flag == 0xeeU) {
        *hosta = SMBUS_HOSTA_CLR_ALL;
        return 0U;
    }

    if ((*hosaddr & 0x01U) != 0U) {
        buf[0] = *d0reg;
        if (proto == 0x0cU) {
            buf[1] = *d1reg;
        }
    }

    *hosta = SMBUS_HOSTA_CLR_ALL;
    return 1U;
}

/*
 * i2c_master_write_read
 * Original: COMMON::208e (301 bytes)
 * Externally declared in src/gpio.c. Reads SMBus block into g_i2c_wr_buf_hi/lo.
 * Absorbs outlined fragments common:26a3, 26bb, 26f0, 270b.
 */
uint8_t i2c_master_write_read(uint8_t ch, uint8_t proto, uint8_t slave_addr) BANKED
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    __xdata uint8_t *buf = (__xdata uint8_t *)read_u16_be(g_i2c_wr_buf_hi, g_i2c_wr_buf_lo);
    volatile __xdata uint8_t *hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    volatile __xdata uint8_t *hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    volatile __xdata uint8_t *hocmd = reg_ptr_u8(desc->hocmd_hi, desc->hocmd_lo);
    volatile __xdata uint8_t *hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    volatile __xdata uint8_t *d0reg = reg_ptr_u8(desc->d0reg_hi, desc->d0reg_lo);
    volatile __xdata uint8_t *hobdb = reg_ptr_u8(desc->hobdb_hi, desc->hobdb_lo);
    uint8_t rem = 0U;
    uint8_t status;
    uint8_t ok = 0U;

    if (i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    *hosaddr = (uint8_t)(slave_addr | 0x01U);
    *hocmd = g_i2c_wr_cmd;
    *hosta = SMBUS_HOSTA_CLR_ALL;
    *hoctl = (uint8_t)(proto | SMBUS_HOCTL_START);

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & 0xfcU) == 0U) {
            continue;
        }
        if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
            if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                smbus_channel_reset(ch);
            }
            smbus_timer1_stop();
            ok = 0U;
            break;
        }

        *buf++ = *hobdb;
        if (rem == 0U) {
            rem = *d0reg;
            smbus_log_rx_len(rem);
            g_smb_last_rx_cnt = rem;
        }
        rem--;
        if (rem == 1U) {
            *hoctl |= SMBUS_HOCTL_LAST_BYTE;
        }
        *hosta = SMBUS_HOSTA_CLR_ALL;
        if (rem == 0U) {
            smbus_timer1_stop();
            ok = 1U;
            break;
        }
    }

    if (SBIT_TF1) {
        smbus_timer1_stop();
        smbus_channel_reset(ch);
        ok = 0U;
    }

    *hoctl &= (uint8_t)~SMBUS_HOCTL_LAST_BYTE;
    *hosta = SMBUS_HOSTA_CLR_ALL;
    return ok;
}

/*
 * i2c_master_block_xfer
 * Original: COMMON::21bb (369 bytes)
 * Writes SMBus block from g_i2c_wr_buf_hi/lo with optional PEC.
 * Absorbs outlined fragments common:2707, 2724.
 */
uint8_t i2c_master_block_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr)
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    __xdata uint8_t *buf = (__xdata uint8_t *)read_u16_be(g_i2c_wr_buf_hi, g_i2c_wr_buf_lo);
    volatile __xdata uint8_t *hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    volatile __xdata uint8_t *hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    volatile __xdata uint8_t *hocmd = reg_ptr_u8(desc->hocmd_hi, desc->hocmd_lo);
    volatile __xdata uint8_t *hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    volatile __xdata uint8_t *d0reg = reg_ptr_u8(desc->d0reg_hi, desc->d0reg_lo);
    volatile __xdata uint8_t *hobdb = reg_ptr_u8(desc->hobdb_hi, desc->hobdb_lo);
    uint8_t proto = (uint8_t)(mode & 0x7fU);
    uint8_t pec = g_i2c_wr_pec_or_cnt;
    uint8_t len = g_i2c_wr_len;
    uint8_t rem;
    uint8_t status;
    uint8_t ok = 0U;

    if (i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    if (pec != 0U) {
        g_smb_pec_acc = 0U;
        smbus_pec_update(slave_addr);
        smbus_pec_update(g_i2c_wr_cmd);
        smbus_pec_update(len);
        smbus_pec_update(*buf);
    }

    *hosaddr = slave_addr;
    *hocmd = g_i2c_wr_cmd;
    *d0reg = len;
    rem = len;
    *hobdb = *buf;
    *hosta = SMBUS_HOSTA_CLR_ALL;

    if (pec != 0U) {
        *hoctl = (uint8_t)(proto | SMBUS_HOCTL_START | SMBUS_HOCTL_PEC_EN);
    } else {
        *hoctl = (uint8_t)(proto | SMBUS_HOCTL_START);
    }

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & 0xfcU) == 0U) {
            continue;
        }
        if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
            if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                smbus_channel_reset(ch);
            }
            smbus_timer1_stop();
            ok = 0U;
            break;
        }

        rem--;
        buf++;
        if (rem == 0U) {
            smbus_timer1_stop();
            ok = 1U;
            break;
        }

        if (pec != 0U) {
            *hobdb = *buf;
            smbus_pec_update(*buf);
            if (rem == 1U) {
                *reg_ptr_u8(desc->hoctl2_hi, desc->hoctl2_lo) = g_smb_pec_acc;
            }
        } else {
            *hobdb = *buf;
        }
        *hosta = SMBUS_HOSTA_CLR_ALL;
    }

    if (SBIT_TF1) {
        smbus_timer1_stop();
        smbus_channel_reset(ch);
        ok = 0U;
    }

    *hosta = SMBUS_HOSTA_CLR_ALL;
    return ok;
}

/*
 * i2c_master_read
 * Original: COMMON::23ec (210 bytes)
 * Single-byte SMBus receive into *out_val.
 */
uint8_t i2c_master_read(uint8_t ch, uint8_t slave_addr, uint8_t *out_val)
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    volatile __xdata uint8_t *hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    volatile __xdata uint8_t *hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    volatile __xdata uint8_t *hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    volatile __xdata uint8_t *d0reg = reg_ptr_u8(desc->d0reg_hi, desc->d0reg_lo);
    uint8_t status = 0U;
    uint8_t err = 0xeeU;

    if (i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    *hosaddr = (uint8_t)(slave_addr | 0x01U);
    *hosta = SMBUS_HOSTA_CLR_ALL;
    *hoctl = 0x44U;

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & 0x7eU) != 0U) {
            smbus_timer1_stop();
            break;
        }
    }

    if (SBIT_TF1) {
        smbus_timer1_stop();
        smbus_channel_reset(ch);
        err = 0xeeU;
    } else if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
        if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
            smbus_channel_reset(ch);
        }
        err = 0xeeU;
    } else {
        err = 0U;
    }

    if (err == 0xeeU) {
        *hosta = SMBUS_HOSTA_CLR_ALL;
        return 0U;
    }

    *out_val = *d0reg;
    *hosta = SMBUS_HOSTA_CLR_ALL;
    return 1U;
}

/* ==========================================================================
 * PART 3: Extended SMBus Master Helpers (bank2:8248..87dd)
 * ========================================================================== */

/*
 * ite_smbus_ext_xfer
 * Original: BANK2::8248 (375 bytes)
 * Extended SMBus read with optional trailing PEC bytes.
 * Absorbs outlined fragments bank2:870d, 8710, 8713, 8736, 8739, 8747, 874e,
 * 875a, 876f, 877b, 8786, 878d, 8794, 87a4, 87ad, 87b7, 87d1.
 */
uint8_t ite_smbus_ext_xfer(uint8_t ch, uint8_t slave_addr) BANKED
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    const __code smbus_chan_reg_desc_t *rdesc = &g_smbus_chan_reg_tbl[ch];
    volatile __xdata uint8_t *hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    volatile __xdata uint8_t *hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    volatile __xdata uint8_t *hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    volatile __xdata uint8_t *hobdb = reg_ptr_u8(desc->hobdb_hi, desc->hobdb_lo);
    volatile __xdata uint8_t *hoctl2 = reg_ptr_u8(rdesc->hctl2_hi, rdesc->hctl2_lo);
    __xdata uint8_t *buf = (__xdata uint8_t *)g_smb_ext_buf_96bc;
    uint16_t rem = g_smb_ext_len_96ba;
    uint8_t pec = g_smb_ext_pec_96be;
    uint8_t pec_rem = (uint8_t)(pec != 0U ? 2U : 0U);
    uint8_t ok = 0U;
    uint8_t status;

    if (rem == 0U || i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    *hoctl2 = 0x13U;
    *hosaddr = (uint8_t)(slave_addr | 0x01U);
    if (rem == 1U) {
        *hoctl |= SMBUS_HOCTL_LAST_BYTE;
    }
    *hoctl = 0x5cU;
    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & SMBUS_HOSTA_CLR_ALL) == 0U) {
            continue;
        }
        if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
            if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                smbus_channel_reset(ch);
            }
            SBIT_TR1 = 0;
            SBIT_TF1 = 0;
            break;
        }
        if ((status & 0x80U) == 0U) {
            SBIT_TR1 = 0;
            SBIT_TF1 = 0;
            if (rem == 0U) {
                ok = 1U;
            }
            break;
        }

        if (rem != 0U) {
            uint8_t byte = *hobdb;
            *buf++ = byte;
            rem--;
            if (pec != 0U && pec_rem != 0U) {
                pec_rem--;
                g_smb_ext_buf_96c1[pec_rem] = byte;
                if (pec_rem == 0U) {
                    rem = read_u16_be(g_smb_ext_buf_96c1[0], g_smb_ext_buf_96c1[1]);
                    if (rem > 2U) {
                        rem -= 2U;
                    }
                }
            }
        }
        if (rem == 1U) {
            *hoctl |= SMBUS_HOCTL_LAST_BYTE;
        }
        *hosta = 0xfcU;
        smbus_timer1_arm();
    }

    if (SBIT_TF1) {
        smbus_channel_reset(ch);
    }
    smbus_write_chan_cmd_11(&ch);
    *hosta = SMBUS_HOSTA_CLR_ALL;
    smbus_timer1_stop();
    return ok;
}

/*
 * ite_smbus_ext_helper
 * Original: BANK2::83bf (265 bytes)
 * Extended SMBus multi-byte write helper.
 * Absorbs outlined fragments bank2:8730, 8733, 875c, 8766, 87c4, 87dd.
 */
uint8_t ite_smbus_ext_helper(uint8_t ch) BANKED
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    const __code smbus_chan_reg_desc_t *rdesc = &g_smbus_chan_reg_tbl[ch];
    volatile __xdata uint8_t *hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    volatile __xdata uint8_t *hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    volatile __xdata uint8_t *hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    volatile __xdata uint8_t *hobdb = reg_ptr_u8(desc->hobdb_hi, desc->hobdb_lo);
    volatile __xdata uint8_t *hoctl2 = reg_ptr_u8(rdesc->hctl2_hi, rdesc->hctl2_lo);
    __xdata uint8_t *buf = (__xdata uint8_t *)g_smb_ext_buf_96b4;
    uint16_t rem = g_smb_ext_len_96b2;
    uint8_t ok = 0U;
    uint8_t status;

    if (rem == 0U || i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    *hoctl2 = 0x13U;
    *hosaddr = g_smb_ext_addr_96b1;
    *hobdb = *buf;
    *hoctl = 0x5cU;
    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & SMBUS_HOSTA_CLR_ALL) == 0U) {
            continue;
        }
        if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
            if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                smbus_channel_reset(ch);
            }
            ok = 0U;
            break;
        }
        if ((status & SMBUS_HOSTA_INTR) != 0U) {
            SBIT_TR1 = 0;
            SBIT_TF1 = 0;
            if (rem == 0U) {
                ok = 1U;
            }
            break;
        }

        if (rem != 0U) {
            rem--;
            if (rem != 0U) {
                buf++;
                *hobdb = *buf;
            } else {
                *hoctl2 = 0x11U;
            }
            *hosta = 0xfcU;
        }
        smbus_timer1_arm();
    }

    if (SBIT_TF1) {
        smbus_channel_reset(ch);
    }
    smbus_write_chan_cmd_11(&ch);
    *hosta = SMBUS_HOSTA_CLR_ALL;
    smbus_timer1_stop();
    return ok;
}

/*
 * ite_smbus_ext_poll
 * Original: BANK2::84c8 (556 bytes)
 * Combined write-then-repeated-start-read SMBus extended transaction.
 * Absorbs outlined fragments bank2:870b, 8721, 8757, 8763, 877e, 87af.
 */
uint8_t ite_smbus_ext_poll(uint8_t ch, uint8_t slave_addr)
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    const __code smbus_chan_reg_desc_t *rdesc = &g_smbus_chan_reg_tbl[ch];
    volatile __xdata uint8_t *hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    volatile __xdata uint8_t *hosaddr = reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo);
    volatile __xdata uint8_t *hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    volatile __xdata uint8_t *hobdb = reg_ptr_u8(desc->hobdb_hi, desc->hobdb_lo);
    volatile __xdata uint8_t *hoctl2 = reg_ptr_u8(rdesc->hctl2_hi, rdesc->hctl2_lo);
    __xdata uint8_t *wr_buf = (__xdata uint8_t *)g_smb_ext_buf_96af;
    uint16_t wr_rem = g_smb_ext_len_96ad;
    __xdata uint8_t *rd_buf = (__xdata uint8_t *)g_smb_ext_buf_96b4;
    uint16_t rd_rem = g_smb_ext_len_96b2;
    uint8_t pec = g_smb_ext_pec_96b5;
    uint8_t pec_rem = (uint8_t)(pec != 0U ? 2U : 0U);
    uint8_t phase_ok = 0U;
    uint8_t status;

    if (wr_rem == 0U || i2c_bus_wait_ready(ch, 1U) == 0U) {
        return 0U;
    }

    *hoctl2 = 0x13U;
    *hosaddr = (uint8_t)(slave_addr & 0xfeU);
    *hobdb = *wr_buf;
    *hoctl = 0x5cU;
    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    smbus_timer1_arm();

    while (!SBIT_TF1) {
        status = *hosta;
        if ((status & 0xfcU) == 0U) {
            continue;
        }
        if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
            if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                smbus_channel_reset(ch);
            }
            phase_ok = 0U;
            break;
        }
        if ((status & SMBUS_HOSTA_INTR) != 0U) {
            SBIT_TR1 = 0;
            SBIT_TF1 = 0;
            phase_ok = 0U;
            continue;
        }
        if (wr_rem == 0U) {
            continue;
        }

        wr_rem--;
        if (wr_rem != 0U) {
            wr_buf++;
            *hobdb = *wr_buf;
            *hosta = 0xfcU;
            smbus_timer1_arm();
        } else {
            *hoctl2 |= 0x0cU;
            *hosta = 0xfcU;
            if (rd_rem == 1U) {
                *hoctl |= SMBUS_HOCTL_LAST_BYTE;
            }
            *hoctl2 &= (uint8_t)~0x04U;
            phase_ok = 1U;
            break;
        }
    }

    if (phase_ok != 0U) {
        phase_ok = 0U;
        smbus_timer1_arm();

        while (!SBIT_TF1) {
            status = *hosta;
            if ((status & SMBUS_HOSTA_CLR_ALL) == 0U) {
                continue;
            }
            if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
                if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                    smbus_channel_reset(ch);
                }
                SBIT_TR1 = 0;
                SBIT_TF1 = 0;
                break;
            }
            if ((status & 0x80U) == 0U) {
                SBIT_TR1 = 0;
                SBIT_TF1 = 0;
                if (rd_rem == 0U) {
                    phase_ok = 1U;
                }
                break;
            }

            if (rd_rem != 0U) {
                uint8_t byte = *hobdb;
                *rd_buf++ = byte;
                rd_rem--;
                if (pec != 0U && pec_rem != 0U) {
                    pec_rem--;
                    g_smb_ext_buf_96b8[pec_rem] = byte;
                    if (pec_rem == 0U) {
                        rd_rem = read_u16_be(g_smb_ext_buf_96b8[0], g_smb_ext_buf_96b8[1]);
                        if (rd_rem > 2U) {
                            rd_rem -= 2U;
                        }
                    }
                }
            }
            if (rd_rem == 1U) {
                *hoctl |= SMBUS_HOCTL_LAST_BYTE;
            }
            *hosta = 0xfcU;
            smbus_timer1_arm();
        }
    }

    if (SBIT_TF1) {
        smbus_channel_reset(ch);
    }
    *hosta = SMBUS_HOSTA_CLR_ALL;
    *hoctl2 = 0x11U;
    smbus_timer1_stop();
    return phase_ok;
}

/* ==========================================================================
 * PART 4: Async SMBus A..F Transaction Starters & Completion Handlers
 * (bank0:a966, b259..be38 + outlined fragments be6e..c1f7)
 * ========================================================================== */

static void smbus_enable_irq_bit(uint8_t ch)
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];
    *reg_ptr_u8(desc->ier_hi, desc->ier_lo) |= desc->irq_mask;
}

/*
 * smbus_async_start_common
 * Covers bank0:b259 (43 bytes) and shared tail of b284..b4ac.
 * Absorbs outlined fragments bank0:be6e, be76, be9b, bea9, bedf, bf1c, bfcf, c005, c008, c0c4, c150, c151.
 */
static void smbus_async_start_common(uint8_t ch, uint8_t slave_addr, uint8_t cmd,
                                     uint8_t d0, uint8_t d1, uint8_t hoctl_val,
                                     uint8_t use_cmd, uint8_t use_d0, uint8_t use_d1)
{
    const __code smbus_ctl_desc_t *desc = &g_smbus_ctl_tbl[ch];

    if (i2c_bus_wait_ready(ch, 0U) == 0U) {
        g_smb_ch_active[ch] = 0U;
        return;
    }

    smbus_enable_irq_bit(ch);
    *reg_ptr_u8(desc->hosaddr_hi, desc->hosaddr_lo) = slave_addr;
    if (use_d0 != 0U) {
        *reg_ptr_u8(desc->d0reg_hi, desc->d0reg_lo) = d0;
    }
    if (use_d1 != 0U) {
        *reg_ptr_u8(desc->d1reg_hi, desc->d1reg_lo) = d1;
    }
    if (use_cmd != 0U) {
        *reg_ptr_u8(desc->hocmd_hi, desc->hocmd_lo) = cmd;
    }
    *reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo) = hoctl_val;
}

/* Original: BANK0::b259 (43 bytes) */
void smbus_async_send_byte_tail(uint8_t ch, uint8_t addr)
{
    smbus_async_start_common(ch, (uint8_t)(addr | 0x01U), 0U, 0U, 0U, 0x45U, 0U, 0U, 0U);
}

/* Original: BANK0::b284 (87 bytes) */
void smbus_async_send_byte(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr & 0xfeU), cmd, 0U, 0U, 0x45U, 1U, 0U, 0U);
}

/* Original: BANK0::b2db (84 bytes) */
void smbus_async_write_byte(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr | 0x01U), cmd, 0U, 0U, 0x49U, 1U, 0U, 0U);
}

/* Original: BANK0::b32f (95 bytes) */
void smbus_async_write_byte_data(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr & 0xfeU), cmd, g_smb_async_d0_96a3, 0U, 0x49U, 1U, 1U, 0U);
    (void)g_smb_async_cmd_96a2;
}

/* Original: BANK0::b38e (87 bytes) */
void smbus_async_read_byte(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr | 0x01U), cmd, 0U, 0U, 0x4dU, 1U, 0U, 0U);
}

/* Original: BANK0::b3e5 (112 bytes) */
void smbus_async_read_word_data(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr & 0xfeU), cmd, g_smb_async_d0_96a3, g_smb_async_d1_96a4,
                             0x4dU, 1U, 1U, 1U);
}

/* Original: BANK0::b455 (87 bytes) */
void smbus_async_read_block(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr | 0x01U), cmd, 0U, 0U, 0x55U, 1U, 0U, 0U);
}

/* Original: BANK0::b4ac (96 bytes) */
void smbus_async_write_block(uint8_t ch, uint8_t addr, uint8_t cmd)
{
    smbus_async_start_common(ch, (uint8_t)(addr & 0xfeU), cmd, g_smb_async_d0_96a3, 0U, 0x55U, 1U, 1U, 0U);
}

/*
 * smbus_poll_dispatch_cb
 * Dispatches SMBus periodic poll completion callbacks decoded from 0x3082/0x3088:
 *   - SMBUS_POLL_CB_OK  (bank0:a937 -> c1c0(0x33)): g_boot_zero_block_c[0]=0x33, g_boot_zero_block_a=0
 *   - SMBUS_POLL_CB_ERR (bank0:a93d -> c1c0(0x44)): g_boot_zero_block_c[0]=0x44, g_boot_zero_block_a=0
 */
static void smbus_poll_dispatch_cb(uint8_t cb_id)
{
    switch ((smbus_poll_cb_id_t)cb_id) {
    case SMBUS_POLL_CB_OK:
        g_boot_zero_block_c[0] = 0x33U;
        g_boot_zero_block_a = 0U;
        break;
    case SMBUS_POLL_CB_ERR:
        g_boot_zero_block_c[0] = 0x44U;
        g_boot_zero_block_a = 0U;
        break;
    default:
        break;
    }
}

/*
 * smbus_ch_slave_irq_common
 * Implements the shared per-channel state machine for bank0:b50c..be38
 * (smba..smbf_slave_irq_handler).
 * Absorbs outlined fragments bank0:beb4, bec3, becc, bed3, bed4, bed8, bef2,
 * beff, bf11, bf13, bf2f, bf38, bf3a, bf53, bf62, bf64, bf84, bf86, bf8f,
 * bf92, bfa6, bfa8, bfb1, bfc5, bfd9, c035, c15a, c15c, c165, c168, c16f,
 * c172, c1b5, c1d4, c1db, c1e2, c1e9, c1f0, c1f7.
 */
#define g_smb_blk_len_0058        XDATA_REG(uint8_t, 0x0058)

static void smbus_ch_slave_irq_common(uint8_t ch, __xdata uint8_t *blk_ptr)
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static const __code smbus_ctl_desc_t * __xdata desc;
    static const __code smbus_poll_desc_t * __xdata pdesc;
    static volatile __xdata uint8_t * __xdata hosta;
    static volatile __xdata uint8_t * __xdata hoctl;
    static volatile __xdata uint8_t * __xdata d0reg;
    static volatile __xdata uint8_t * __xdata d1reg;
    static volatile __xdata uint8_t * __xdata hobdb;
    static volatile __xdata uint8_t * __xdata ier;
    static volatile __xdata uint8_t * __xdata irq_state;
    static __xdata uint8_t shift;
    static __xdata uint8_t ok_bit;
    static __xdata uint8_t err_bit;
    static __xdata uint8_t clear_mask;

    desc = &g_smbus_ctl_tbl[ch];
    pdesc = &g_smbus_poll_desc_tbl[ch + g_smb_poll_idx[ch]];
    hosta = reg_ptr_u8(desc->hosta_hi, desc->hosta_lo);
    hoctl = reg_ptr_u8(desc->hoctl_hi, desc->hoctl_lo);
    d0reg = reg_ptr_u8(desc->d0reg_hi, desc->d0reg_lo);
    d1reg = reg_ptr_u8(desc->d1reg_hi, desc->d1reg_lo);
    hobdb = reg_ptr_u8(desc->hobdb_hi, desc->hobdb_lo);
    ier = reg_ptr_u8(desc->ier_hi, desc->ier_lo);
    irq_state = (ch < 4U) ? &g_smb_ad_irq_state : &g_smb_ef_irq_state;
    shift = (uint8_t)((ch & 0x03U) * 2U);
    ok_bit = (uint8_t)(1U << shift);
    err_bit = (uint8_t)(2U << shift);
    clear_mask = (uint8_t)~(ok_bit | err_bit);

    if (g_smb_ch_active[ch] != 0U) {
        uint8_t status;
        *irq_state &= clear_mask;
        status = *hosta;

        if ((status & SMBUS_HOSTA_ERR_MASK) != 0U) {
            if ((status & SMBUS_HOSTA_TIMEOUT_MASK) != 0U) {
                smbus_channel_reset(ch);
            }
            *irq_state |= err_bit;
        } else if (pdesc->flags == 0x07U) {
            if ((status & 0x82U) == 0U) {
                *irq_state |= err_bit;
            } else {
                uint16_t addr;
                if (g_smb_slave_blk_len[ch] == 0U) {
                    uint8_t len;
                    /* pdesc->target_hi/lo (+3..+4) is the ROM data buffer pointer. */
                    blk_ptr[0] = pdesc->target_hi;
                    blk_ptr[1] = pdesc->target_lo;
                    len = *d0reg;
                    if (len > SMBUS_MAX_BLOCK_LEN) {
                        len = SMBUS_MAX_BLOCK_LEN;
                    }
                    g_smb_slave_blk_len[ch] = len;
                    g_smb_last_xfer_len = len;
                    g_smb_blk_len_0058 = len;
                    addr = read_u16_be(blk_ptr[0], blk_ptr[1]);
                    *(__xdata uint8_t *)addr = *hobdb;
                    g_smb_slave_blk_len[ch]--;
                } else {
                    addr = (uint16_t)(read_u16_be(blk_ptr[0], blk_ptr[1]) + 1U);
                    blk_ptr[0] = (uint8_t)(addr >> 8);
                    blk_ptr[1] = (uint8_t)(addr & 0xffU);
                    *(__xdata uint8_t *)addr = *hobdb;
                    g_smb_slave_blk_len[ch]--;
                    if (g_smb_slave_blk_len[ch] == 1U) {
                        *hoctl |= SMBUS_HOCTL_LAST_BYTE;
                    }
                }
                if (g_smb_slave_blk_len[ch] != 0U) {
                    *hosta = SMBUS_HOSTA_CLR_ALL;
                    /* Preserve stock vendor quirk at bank0:ba35 (ch3 block read sets IER0 |= 0x01). */
                    *ier |= (ch == 3U) ? 0x01U : desc->irq_mask;
                } else {
                    *hoctl &= (uint8_t)~SMBUS_HOCTL_LAST_BYTE;
                    *irq_state |= ok_bit;
                }
            }
        } else if (pdesc->flags == 0x08U) {
            if ((status & 0x82U) == 0U) {
                *irq_state |= err_bit;
            } else {
                g_smb_slave_blk_len[ch]--;
                if (g_smb_slave_blk_len[ch] == 0U) {
                    *irq_state |= ok_bit;
                } else {
                    uint16_t addr = (uint16_t)(read_u16_be(blk_ptr[0], blk_ptr[1]) + 1U);
                    blk_ptr[0] = (uint8_t)(addr >> 8);
                    blk_ptr[1] = (uint8_t)(addr & 0xffU);
                    *hobdb = *(__xdata uint8_t *)addr;
                    *hosta = SMBUS_HOSTA_CLR_ALL;
                    *ier |= desc->irq_mask;
                }
            }
        } else if ((status & SMBUS_HOSTA_INTR) != 0U) {
            /* pdesc->target_hi/lo (+3..+4) is the ROM data buffer pointer. */
            __xdata uint8_t *dst = (__xdata uint8_t *)read_u16_be(pdesc->target_hi, pdesc->target_lo);
            *dst = *d0reg;
            if (pdesc->flags == 0x05U) {
                dst[1] = *d1reg;
            }
            *irq_state |= ok_bit;
        } else {
            *irq_state |= err_bit;
        }
    }

    if ((*irq_state & (ok_bit | err_bit)) != 0U) {
        /* pdesc->buf_hi/lo (+6..+7) is the status var pointer; pdesc->len (+5) is its clear mask. */
        __xdata uint8_t *st_dst = (__xdata uint8_t *)read_u16_be(pdesc->buf_hi, pdesc->buf_lo);
        uint8_t cb_id;

        *hosta = SMBUS_HOSTA_CLR_ALL;
        g_smb_ch_active[ch] = 0U;
        *st_dst &= (uint8_t)~pdesc->len;

        if ((*irq_state & err_bit) != 0U) {
            cb_id = pdesc->err_cb_id;
        } else {
            cb_id = pdesc->ok_cb_id;
        }
        smbus_poll_dispatch_cb(cb_id);
        *irq_state &= clear_mask;
    }
}

/* Original: BANK0::b50c (348 bytes) */
void smba_slave_irq_handler(void) BANKED { smbus_ch_slave_irq_common(0U, g_smb_rx_word_a); }
/* Original: BANK0::b668 (400 bytes) */
void smbb_slave_irq_handler(void) BANKED { smbus_ch_slave_irq_common(1U, g_smb_rx_word_b); }
/* Original: BANK0::b7f8 (400 bytes) */
void smbc_slave_irq_handler(void) BANKED { smbus_ch_slave_irq_common(2U, g_smb_rx_word_c); }
/* Original: BANK0::b988 (403 bytes) */
void smbd_slave_irq_handler(void) BANKED { smbus_ch_slave_irq_common(3U, g_smb_rx_word_d); }
/* Original: BANK0::bb1b (401 bytes) */
void smbe_slave_irq_handler(void) BANKED { smbus_ch_slave_irq_common(4U, g_smb_rx_word_e); }
/* Original: BANK0::bcac (397 bytes) */
void smbf_slave_irq_handler(void) BANKED { smbus_ch_slave_irq_common(5U, g_smb_rx_word_f); }

/*
 * smbus_poll_pending_irqs
 * Original: BANK0::a966 (73 bytes)
 */
void smbus_poll_pending_irqs(void)
{
    if (g_smb_irq_pending[0] == 1U) {
        g_smb_irq_pending[0] = 0U;
        smba_slave_irq_handler();
    }
    if (g_smb_irq_pending[1] == 1U) {
        g_smb_irq_pending[1] = 0U;
        smbb_slave_irq_handler();
    }
    if (g_smb_irq_pending[2] == 1U) {
        g_smb_irq_pending[2] = 0U;
        smbc_slave_irq_handler();
    }
    if (g_smb_irq_pending[3] == 1U) {
        g_smb_irq_pending[3] = 0U;
        smbd_slave_irq_handler();
    }
    if (g_smb_irq_pending[4] == 1U) {
        g_smb_irq_pending[4] = 0U;
        smbe_slave_irq_handler();
    }
    if (g_smb_irq_pending[5] == 1U) {
        g_smb_irq_pending[5] = 0U;
        smbf_slave_irq_handler();
    }
}

/* ==========================================================================
 * PART 5: SMBus Slave Controller Setup & ISR State Machines
 * (bank2:932b..971a, bank0:e1bd, e208, common:0ed8, 0ee5, 11ad, 11e8)
 * ========================================================================== */

/*
 * ite_smbus_intc_setup
 * Original: BANK2::939b (117 bytes)
 * Absorbs outlined fragments bank2:96bf, 96d9, 96e4 and ROM pin table 0x6cb0.
 */
static const __code uint16_t g_smbus_slave_gpcr_tbl[3][2] = {
    { 0x161bU, 0x161cU }, /* sub_idx 0: GPCRB3, GPCRB4 */
    { 0x1621U, 0x1622U }, /* sub_idx 1: GPCRC1, GPCRC2 */
    { 0x163eU, 0x163fU }  /* sub_idx 2: GPCRF6, GPCRF7 */
};

static void smbus_slave_gpcr_alt(uint8_t sub_idx)
{
    XDATA_REG(uint8_t, g_smbus_slave_gpcr_tbl[sub_idx][0]) = 0U;
    XDATA_REG(uint8_t, g_smbus_slave_gpcr_tbl[sub_idx][1]) = 0U;
}

void ite_smbus_intc_setup(uint8_t bus_grp, uint8_t sub_idx)
{
    if (bus_grp == 0U && sub_idx <= 1U) {
        ITE_SMBA_HOCTL2 |= 0x20U;
        smbus_slave_gpcr_alt(sub_idx);
        ITE_INTC_ISR1 = 0x02U;
        ITE_INTC_IER1 |= 0x02U;
    } else if (bus_grp == 1U && sub_idx <= 1U) {
        ITE_SMBB_HOCTL2 |= 0x20U;
        smbus_slave_gpcr_alt(sub_idx);
        ITE_INTC_ISR1 = 0x04U;
        ITE_INTC_IER1 |= 0x04U;
    } else if (bus_grp == 2U && sub_idx <= 2U) {
        ITE_SMBC_HOCTL2 |= 0x20U;
        smbus_slave_gpcr_alt(sub_idx);
        ITE_INTC_ISR2 = 0x01U;
        ITE_INTC_IER2 |= 0x01U;
    }
}

/* Original: BANK2::9410 (45 bytes); absorbs bank2:9714 */
void smba_slave_addr_cfg(uint8_t addr1, uint8_t addr2)
{
    ITE_SMBA_HOCTL2 = 0x20U;
    ITE_SMBA_SICR = 0x0fU;
    ITE_SMBA_RESLADR = addr1;
    if (addr2 != 0U) {
        ITE_SMBA_RESLADR2 = (uint8_t)(addr2 + 0x80U);
    }
    ITE_SMBA_HOCTL = SMBUS_HOCTL_KILL;
    ITE_SMBA_HOCTL = 0U;
    ITE_SMBA_HOSTA = 0xffU;
    ITE_SMBA_SLSTA = 0xffU;
}

/* Original: BANK2::943d (45 bytes) */
void smbb_slave_addr_cfg(uint8_t addr1, uint8_t addr2)
{
    ITE_SMBB_HOCTL2 = 0x20U;
    ITE_SMBB_SICR = 0x0fU;
    ITE_SMBB_RESLADR = addr1;
    if (addr2 != 0U) {
        ITE_SMBB_RESLADR2 = (uint8_t)(addr2 + 0x80U);
    }
    ITE_SMBB_HOCTL = SMBUS_HOCTL_KILL;
    ITE_SMBB_HOCTL = 0U;
    ITE_SMBB_HOSTA = 0xffU;
    ITE_SMBB_SLSTA = 0xffU;
}

/* Original: BANK2::946a (48 bytes) */
void smbe_slave_addr_cfg(uint8_t addr1, uint8_t addr2)
{
    ITE_SMBC_HOCTL2 = 0x20U;
    ITE_SMB_1c53 = 0x0fU;
    ITE_SMB_1c5a = addr1;
    if (addr2 != 0U) {
        ITE_SMB_1c54 = (uint8_t)(addr2 + 0x80U);
    }
    ITE_SMBC_HOCTL = SMBUS_HOCTL_KILL;
    ITE_SMBC_HOCTL = 0U;
    ITE_SMBC_HOSTA = 0xffU;
    ITE_SMB_1c52 = 0xffU;
}

/* Original: BANK2::932b (72 bytes) */
void smbus_slave_ab_init(uint8_t sub_a, uint8_t sub_b, uint8_t addr_arg) BANKED
{
    ite_smbus_intc_setup(0U, sub_a);
    ite_smbus_intc_setup(1U, sub_b);
    if (sub_a <= 1U) {
        smba_slave_addr_cfg(addr_arg, g_smb_ab_addr_a2_969b);
    }
    if (sub_b <= 1U) {
        smbb_slave_addr_cfg(g_smb_ab_addr_b1_969c, g_smb_ab_addr_b2_969d);
    }
}

/* Original: BANK2::9373 (40 bytes) */
void smbus_slave_c_init(uint8_t sub_c, uint8_t addr1, uint8_t addr2)
{
    ite_smbus_intc_setup(2U, sub_c);
    if (sub_c <= 2U) {
        smbe_slave_addr_cfg(addr1, addr2);
    }
}

/*
 * Slave ISR state machines (bank2:949a..96bb)
 * Absorbs outlined fragments bank2:96ed, 96fe, 970c.
 * Note on Keil runtime zero-init stubs (flagged, NOT dropped):
 *   - bank2:922c (21B): clears g_smba_rx_off and g_smba_tx_off via C_LSTKXDATA.
 *   - bank2:9241 (21B): clears g_smbb_rx_off and g_smbb_tx_off via C_LSTKXDATA.
 *   - bank2:9256 (21B): clears g_smbe_rx_off and g_smbe_tx_off via C_LSTKXDATA.
 */
static void smbus_slave_isr_common(volatile __xdata uint8_t *slsta,
                                   volatile __xdata uint8_t *slda,
                                   __xdata uint32_t *rx_off,
                                   __xdata uint32_t *tx_off,
                                   __xdata uint8_t *rx_buf,
                                   __xdata uint8_t *tx_buf,
                                   smbus_cb_fn_t cb_wr,
                                   smbus_cb_fn_t cb_rd,
                                   smbus_cb_fn_t cb_err,
                                   uint8_t is_match)
{
    uint8_t sts = *slsta;

    if ((sts & SMBUS_SLSTA_ACTIVE) != 0U) {
        if ((sts & SMBUS_SLSTA_DIR_READ) != 0U) {
            *slda = tx_buf[*tx_off];
            *slsta = SMBUS_SLSTA_ACTIVE;
            *slda = 0U;
            (*tx_off)++;
        } else {
            rx_buf[*rx_off] = *slda;
            *slsta = SMBUS_SLSTA_ACTIVE;
            (void)*slda;
            (*rx_off)++;
        }
        return;
    }

    if ((sts & SMBUS_SLSTA_STOP) != 0U) {
        smbus_cb_fn_t cb = (is_match == 1U) ? cb_rd : cb_wr;
        *slsta = SMBUS_SLSTA_STOP;
        if (cb != 0) {
            cb();
        }
        *rx_off = 0UL;
        *tx_off = 0UL;
        return;
    }

    if ((sts & SMBUS_SLSTA_NACK) != 0U) {
        *slsta = SMBUS_SLSTA_NACK;
        if (cb_err != 0) {
            cb_err();
        }
        *rx_off = 0UL;
        *tx_off = 0UL;
    }
}

/* --- SMBus slave callback registration structs (bank2:926b, 92ab, 92eb) --- */
/* Typed SDCC pointers/callbacks; replaces Keil 3-byte generic ptr + u16 fn ptrs. */
typedef struct {
    __xdata uint8_t *tx_buf;
    smbus_cb_fn_t    cb_stop_wr;
    smbus_cb_fn_t    cb_stop_rd;
    smbus_cb_fn_t    cb_err;
} smbus_slave_cb_cfg_t;

static __xdata smbus_slave_cb_cfg_t g_smba_cb_cfg;
static __xdata smbus_slave_cb_cfg_t g_smbb_cb_cfg;
static __xdata smbus_slave_cb_cfg_t g_smbe_cb_cfg;

/* Original: BANK2::926b (64 bytes) */
void smba_slave_register_callbacks(__xdata uint8_t *rx_buf_ptr)
{
    g_smba_rx_buf_ptr     = rx_buf_ptr;
    g_smba_tx_buf_ptr     = g_smba_cb_cfg.tx_buf;
    g_smba_stop_cb_wr_fn  = g_smba_cb_cfg.cb_stop_wr;
    g_smba_stop_cb_rd_fn  = g_smba_cb_cfg.cb_stop_rd;
    g_smba_err_cb_fn      = g_smba_cb_cfg.cb_err;
}

/* Original: BANK2::92ab (64 bytes) */
void smbb_slave_register_callbacks(__xdata uint8_t *rx_buf_ptr)
{
    g_smbb_rx_buf_ptr     = rx_buf_ptr;
    g_smbb_tx_buf_ptr     = g_smbb_cb_cfg.tx_buf;
    g_smbb_stop_cb_wr_fn  = g_smbb_cb_cfg.cb_stop_wr;
    g_smbb_stop_cb_rd_fn  = g_smbb_cb_cfg.cb_stop_rd;
    g_smbb_err_cb_fn      = g_smbb_cb_cfg.cb_err;
}

/* Original: BANK2::92eb (64 bytes) */
void smbe_slave_register_callbacks(__xdata uint8_t *rx_buf_ptr)
{
    g_smbe_rx_buf_ptr     = rx_buf_ptr;
    g_smbe_tx_buf_ptr     = g_smbe_cb_cfg.tx_buf;
    g_smbe_stop_cb_wr_fn  = g_smbe_cb_cfg.cb_stop_wr;
    g_smbe_stop_cb_rd_fn  = g_smbe_cb_cfg.cb_stop_rd;
    g_smbe_err_cb_fn      = g_smbe_cb_cfg.cb_err;
}

/* Original: BANK2::949a (157 bytes) */
void ite_smba_slave_init(uint8_t is_match)
{
    smbus_slave_isr_common(&ITE_SMBA_SLSTA, &ITE_SMBA_SLDA,
                           &g_smba_rx_off, &g_smba_tx_off,
                           g_smba_rx_buf_ptr, g_smba_tx_buf_ptr,
                           g_smba_stop_cb_wr_fn, g_smba_stop_cb_rd_fn, g_smba_err_cb_fn,
                           is_match);
}

/* Original: BANK2::9537 (23 bytes) */
void smba_slave_isr_dispatch(void)
{
    ITE_INTC_ISR1 = 0x02U;
    ite_smba_slave_init((uint8_t)(((ITE_SMBA_SLSTA & SMBUS_SLSTA_MATCH) != 0U) ? 1U : 0U));
}

/* Original: BANK2::9551 (157 bytes) */
void ite_smbb_slave_init(uint8_t is_match)
{
    smbus_slave_isr_common(&ITE_SMBB_SLSTA, &ITE_SMBB_SLDA,
                           &g_smbb_rx_off, &g_smbb_tx_off,
                           g_smbb_rx_buf_ptr, g_smbb_tx_buf_ptr,
                           g_smbb_stop_cb_wr_fn, g_smbb_stop_cb_rd_fn, g_smbb_err_cb_fn,
                           is_match);
}

/* Original: BANK2::95ee (23 bytes) */
void smbb_slave_isr_dispatch(void)
{
    ITE_INTC_ISR1 = 0x04U;
    ite_smbb_slave_init((uint8_t)(((ITE_SMBB_SLSTA & SMBUS_SLSTA_MATCH) != 0U) ? 1U : 0U));
}

/* Original: BANK2::9608 (157 bytes) */
void ite_smbe_slave_init(uint8_t is_match)
{
    smbus_slave_isr_common(&ITE_SMB_1c52, &ITE_SMB_1c5b,
                           &g_smbe_rx_off, &g_smbe_tx_off,
                           g_smbe_rx_buf_ptr, g_smbe_tx_buf_ptr,
                           g_smbe_stop_cb_wr_fn, g_smbe_stop_cb_rd_fn, g_smbe_err_cb_fn,
                           is_match);
}

/* Original: BANK2::96a5 (23 bytes) */
void smbe_slave_isr_dispatch(void)
{
    ITE_INTC_ISR2 = 0x01U;
    ite_smbe_slave_init((uint8_t)(((ITE_SMB_1c52 & SMBUS_SLSTA_MATCH) != 0U) ? 1U : 0U));
}

/*
 * smbus_c_0ee5 (SMBA slave TX byte streamer for HID-over-I2C)
 * Original: COMMON::0ee5 (240 bytes)
 * Absorbs outlined fragments common:19fa, 1a04, 1a0b.
 */
void smba_slave_tx_byte(void)
{
    uint8_t byte;

    if (g_smb_slave_cmd_id == 0x0001U || g_smb_slave_cmd_id == 0x0020U) {
        byte = g_hid_desc_rpt_20[g_smba_slave_tx_idx];
        g_smb_slave_io_a = byte;
        g_smb_slave_io_b = byte;
        ITE_SMBA_SLDA = byte;
        ITE_SMBA_SLDA = byte;
        g_smba_slave_tx_idx++;
        return;
    }

    if (g_smb_slave_cmd_id == 0x0021U) {
        byte = g_hid_desc_rpt_21[g_smba_slave_tx_idx];
        g_smb_slave_io_a = byte;
        g_smb_slave_io_b = byte;
        ITE_SMBA_SLDA = byte;
        ITE_SMBA_SLDA = byte;
        g_smba_slave_tx_idx++;
        return;
    }

    if (g_smb_slave_cmd_id == 0x0022U) {
        if (g_smba_slave_tx_idx < 3U) {
            byte = g_smb_slave_resp_hdr[g_smba_slave_tx_idx];
            g_smb_slave_io_a = byte;
            g_smb_slave_io_b = byte;
        } else if (g_smb_slave_pwr_mode <= 2U) {
            uint16_t addr = read_u16_be(g_smba_slave_rd_ptr_hi, g_smba_slave_rd_ptr_lo);
            if (g_smb_slave_pwr_mode == 2U) {
                byte = *(__idata uint8_t *)(uint8_t)(addr & 0xffU);
            } else {
                byte = *(__xdata uint8_t *)addr;
            }
            g_smb_slave_io_a = byte;
            g_smb_slave_io_b = byte;
            addr++;
            g_smba_slave_rd_ptr_hi = (uint8_t)(addr >> 8);
            g_smba_slave_rd_ptr_lo = (uint8_t)(addr & 0xffU);
        }
        ITE_SMBA_SLDA = g_smb_slave_io_a;
        ITE_SMBA_SLDA = g_smb_slave_io_b;
        g_smba_slave_tx_idx++;
        return;
    }

    if (g_smb_slave_req_zero != 0U) {
        return;
    }

    if (g_smb_slave_req_cmd == 0xecU) {
        if (g_hid_pkt_buf[0] != 0U) {
            byte = g_hid_pkt_buf[g_smba_slave_tx_idx];
            g_smb_slave_io_a = byte;
            g_smb_slave_io_b = byte;
            ITE_SMBA_SLDA = byte;
            ITE_SMBA_SLDA = byte;
        } else {
            ITE_SMBA_SLDA = 0U;
            ITE_SMBA_SLDA = 0U;
        }
        g_smba_slave_tx_idx++;
        if (g_smba_slave_tx_idx >= g_hid_pkt_buf[0]) {
            g_hid_pkt_buf[0] = 0U;
            g_smb_slave_req_cmd = 0U;
        }
        return;
    }

    ITE_SMBA_SLDA = 0U;
    ITE_SMBA_SLDA = 0U;
}

/*
 * smba_slave_protocol_poll
 * Original: COMMON::11ad (531 bytes, covers 0fd5..11e7)
 * Absorbs outlined fragments common:0ed8 (empty ret), 19dc, 1a15, 1a23, 1a2d.
 */
void smba_slave_protocol_poll(void)
{
    g_smb_slave_io_a = ITE_SMBA_SLDA;
    g_smb_slave_io_b = ITE_SMBA_SLDA;
    g_smba_slave_tx_idx = 0U;

    if (g_smba_slave_rx_idx >= SMBUS_SLAVE_RX_MAX) {
        g_smba_slave_rx_idx++;
        return;
    }

    g_smb_slave_rx_buf[g_smba_slave_rx_idx++] = g_smb_slave_io_a;
    if (g_smba_slave_rx_idx < 2U) {
        return;
    }

    g_smb_slave_cmd_id = read_u16_be(g_smb_slave_rx_buf[1], g_smb_slave_rx_buf[0]);

    if (g_smb_slave_cmd_id == 0x0022U) {
        if (g_smba_slave_rx_idx < 4U) {
            return;
        }
        g_smb_slave_rpt_type = (uint8_t)(g_smb_slave_rx_buf[3] & 0x0fU);
        if (g_smb_slave_rpt_type == 0x02U) {
            if (g_smb_slave_rx_buf[4] == 0x39U) {
                g_smb_slave_resp_hdr[0] = 0x0bU;
                g_smb_slave_resp_hdr[1] = 0x00U;
                g_smb_slave_resp_hdr[2] = 0x39U;
            } else if (g_smb_slave_rx_buf[4] == 0x3aU) {
                g_smb_slave_resp_hdr[0] = 0x43U;
                g_smb_slave_resp_hdr[1] = 0x00U;
                g_smb_slave_resp_hdr[2] = 0x3aU;
            }
        } else if (g_smb_slave_rpt_type == 0x03U) {
            if (g_smb_slave_rx_buf[4] == 0x39U && g_smba_slave_rx_idx == 0x11U) {
                uint16_t addr = read_u16_be(g_smb_slave_rx_buf[11], g_smb_slave_rx_buf[12]);
                uint8_t sub_op = g_smb_slave_rx_buf[10];
                g_smba_slave_rd_ptr_hi = (uint8_t)(addr >> 8);
                g_smba_slave_rd_ptr_lo = (uint8_t)(addr & 0xffU);
                if (sub_op == 0x81U) {
                    uint8_t cnt = g_smb_slave_rx_buf[13];
                    uint8_t i;
                    if (cnt > 4U) {
                        cnt = 4U;
                    }
                    for (i = 0U; i < cnt; i++) {
                        *(__xdata uint8_t *)addr++ = g_smb_slave_rx_buf[14U + i];
                    }
                    g_smba_slave_rd_ptr_hi = (uint8_t)(addr >> 8);
                    g_smba_slave_rd_ptr_lo = (uint8_t)(addr & 0xffU);
                    g_smb_slave_rx_buf[10] = 0U;
                } else if (sub_op == 0x80U) {
                    g_smb_slave_pwr_mode = 0U;
                    if (g_smb_slave_rx_buf[11] == 0x80U) {
                        g_smb_slave_pwr_mode = 1U;
                    } else if (g_smb_slave_rx_buf[11] == 0xc0U) {
                        g_smb_slave_pwr_mode = 2U;
                    }
                    g_smb_slave_rx_buf[10] = 0U;
                } else if (sub_op == 0xbbU) {
                    g_smb_slave_mode_bb = g_smb_slave_rx_buf[11];
                }
            } else if (g_smb_slave_rx_buf[4] == 0x3aU && g_smba_slave_rx_idx == 0x4aU) {
                uint16_t addr = read_u16_be(g_smba_slave_rd_ptr_hi, g_smba_slave_rd_ptr_lo);
                uint8_t i;
                g_smb_slave_pwr_mode = 0U;
                for (i = 0U; i < 0x40U; i++) {
                    *(__xdata uint8_t *)addr++ = g_smb_slave_rx_buf[10U + i];
                }
                g_smba_slave_rd_ptr_hi = (uint8_t)(addr >> 8);
                g_smba_slave_rd_ptr_lo = (uint8_t)(addr & 0xffU);
            }
        } else if (g_smb_slave_rpt_type == 0x01U) {
            uint8_t i;
            for (i = 0U; i < 0x20U; i++) {
                g_hid_pkt_buf[i] = 0U;
            }
            g_smb_slave_req_cmd = 0xecU;
            g_smb_slave_req_zero = 0U;
            g_smb_slave_req_arg = 0U;
            ITE_GPIO_GPDRF |= 0x10U;
            ITE_GCTRL_BADDRSEL = 0U;
            ITE_GCTRL_BADDRSEL = 0U;
            ITE_GPIO_GPDRF &= (uint8_t)~0x10U;
        } else if (g_smb_slave_rpt_type == 0x08U) {
            g_smb_slave_feature_id = g_smb_slave_rx_buf[2];
        }
        return;
    }

    if (g_smb_slave_cmd_id == 0x0017U) {
        if (g_smba_slave_rx_idx >= 6U && g_smb_slave_rx_buf[4] == 0x32U) {
            uint8_t bits = g_smb_slave_rx_buf[5];
            if ((bits & 0x01U) != 0U) {
                hid_i2c_feat_9f90();
            } else {
                hid_i2c_feat_9f98();
            }
            if ((bits & 0x02U) != 0U) {
                hid_i2c_feat_9fa0();
            } else {
                hid_i2c_feat_9fa8();
            }
        }
        return;
    }

    if (g_smb_slave_cmd_id != 0x0001U &&
        g_smb_slave_cmd_id != 0x0020U &&
        g_smb_slave_cmd_id != 0x0021U &&
        g_smb_slave_cmd_id != 0x0024U &&
        g_smb_slave_cmd_id != 0x0006U) {
        g_smba_slave_rx_idx = 0U;
    }
}

/*
 * smba_slave_tx_fallback
 * Original: COMMON::11e8 (22 bytes)
 */
void smba_slave_tx_fallback(void)
{
    uint8_t byte = smba_slave_tx_lookup(g_smba_slave_tx_idx);
    ITE_SMBA_SLDA = byte;
    ITE_SMBA_SLDA = byte;
    g_smba_slave_tx_idx++;
}

/*
 * smba_slave_hw_isr
 * Original: BANK0::e1bd (75 bytes)
 */
void smba_slave_hw_isr(void) BANKED
{
    uint8_t sts;

    ITE_INTC_ISR1 = 0x02U;
    sts = ITE_SMBA_SLSTA;
    if ((sts & SMBUS_SLSTA_ACTIVE) != 0U) {
        ITE_SMBA_SLSTA = SMBUS_SLSTA_ACTIVE;
        sts = ITE_SMBA_SLSTA;
        if ((sts & SMBUS_SLSTA_MATCH) == 0U) {
            if ((sts & SMBUS_SLSTA_DIR_READ) != 0U) {
                smba_slave_tx_byte();
            } else {
                smba_slave_protocol_poll();
            }
        }
    }

    if ((ITE_SMBA_SLSTA & SMBUS_SLSTA_STOP) != 0U) {
        ITE_SMBA_SLSTA = SMBUS_SLSTA_STOP;
        g_smba_slave_tx_idx = 0U;
        g_smba_slave_rx_idx = 0U;
        g_smb_slave_cmd_id = 0U;
    }

    if ((ITE_SMBA_SLSTA & SMBUS_SLSTA_NACK) != 0U) {
        ITE_SMBA_SLSTA = SMBUS_SLSTA_NACK;
    }
}

/*
 * host_cmd_clear_buffers  [MISCLASSIFIED: host_cmd buffer clear, not smbus_i2c]
 * Original: BANK0::d7dc (59 bytes)
 */
void host_cmd_clear_buffers(void)
{
    uint8_t i;
    for (i = 0U; i < 0x40U; i++) {
        g_ec_cmd_req_payload[i] = 0U;
        g_ec_cmd_resp_payload[i] = 0U;
    }
    for (i = 0U; i < 9U; i++) {
        g_ec_cmd_req_hdr[i] = 0U;
    }
    for (i = 0U; i < 10U; i++) {
        g_ec_cmd_resp_hdr[i] = 0U;
    }
}

/*
 * smbb_slave_hw_isr
 * Original: BANK0::e208 (107 bytes)
 */
void smbb_slave_hw_isr(void) BANKED
{
    uint8_t sts;

    ITE_INTC_ISR1 = 0x04U;
    sts = ITE_SMBB_SLSTA;
    if ((sts & SMBUS_SLSTA_ACTIVE) != 0U) {
        ITE_SMBB_SLSTA = SMBUS_SLSTA_ACTIVE;
        sts = ITE_SMBB_SLSTA;
        if ((sts & SMBUS_SLSTA_MATCH) != 0U) {
            if ((sts & SMBUS_SLSTA_DIR_READ) != 0U) {
                uint8_t byte = ec_cmd_read_resp_byte(g_smbb_slave_tx_idx);
                ITE_SMBB_SLDA = byte;
                ITE_SMBB_SLDA = byte;
                g_smbb_slave_tx_idx++;
            } else {
                uint8_t byte = ITE_SMBB_SLDA;
                ec_cmd_rx_byte(g_smbb_slave_rx_idx, byte);
                (void)ITE_SMBB_SLDA;
                g_smbb_slave_rx_idx++;
            }
        }
    }

    if ((ITE_SMBB_SLSTA & SMBUS_SLSTA_STOP) != 0U) {
        ITE_SMBB_SLSTA = SMBUS_SLSTA_STOP;
        g_smbb_slave_tx_idx = 0U;
        g_smbb_slave_rx_idx = 0U;
        host_cmd_clear_buffers();
    }

    if ((ITE_SMBB_SLSTA & SMBUS_SLSTA_NACK) != 0U) {
        ITE_SMBB_SLSTA = SMBUS_SLSTA_NACK;
    }
}

/* ==========================================================================
 * PART 6: I2C Ch5 Helpers & Misclassified Charger / GreenPAK Routines
 * ========================================================================== */

/*
 * i2c_ch5_write_byte
 * Original: BANK1::bf15 (29 bytes)
 * Absorbs outlined fragment bank1:c178/c179 (sets R3 = 0x72, TSL2540 ALS addr).
 */
uint8_t i2c_ch5_write_byte(uint8_t reg, uint8_t value) BANKED
{
    g_i2c_ch5_tx_byte = value;
    g_i2c_xfer_cmd = reg;
    g_i2c_xfer_buf_hi = (uint8_t)((uint16_t)&g_i2c_ch5_tx_byte >> 8);
    g_i2c_xfer_buf_lo = (uint8_t)((uint16_t)&g_i2c_ch5_tx_byte & 0xffU);
    g_i2c_xfer_pec_en = 0U;
    return i2c_master_cmd_xfer(5U, 0x88U, 0x72U);
}

/*
 * i2c_ch5_read_byte
 * Original: BANK1::bf32 (40 bytes)
 * Absorbs outlined fragment bank1:c179 (sets R3 = 0x72, TSL2540 ALS addr).
 */
uint8_t i2c_ch5_read_byte(uint8_t reg, __xdata uint8_t *out_val) BANKED
{
    g_i2c_ch5_rx_ptr = (uint16_t)out_val;
    g_i2c_xfer_cmd = reg;
    g_i2c_xfer_buf_hi = (uint8_t)(g_i2c_ch5_rx_ptr >> 8);
    g_i2c_xfer_buf_lo = (uint8_t)(g_i2c_ch5_rx_ptr & 0xffU);
    g_i2c_xfer_pec_en = 0U;
    return i2c_master_cmd_xfer(5U, 0x08U, 0x72U);
}

/*
 * charger_sc8886_init  [MISCLASSIFIED: SC8886 charger init, not smbus_i2c]
 * Original: BANK0::a30a (210 bytes)
 * Externally declared in src/power.c.
 * Absorbs outlined fragments bank0:a828, a82b, a8a2, a8a4, a8ca.
 */
void charger_sc8886_init(void) BANKED
{
    uint16_t max_volt;

    charger_post_step_a8e8();
    g_pwr_seq_hold_cnt = 0U;
    charger_pre_step_a900();

    g_chg_opt_regs[1] = 0xc210U; /* 0x8582 */
    g_chg_opt_regs[2] = 0x0384U; /* 0x8584 */
    g_chg_opt_regs[3] = 0x1a44U; /* 0x8586 */
    g_chg_opt_regs[4] = 0x4a54U; /* 0x8588 */
    g_chg_opt_regs[5] = 0x8100U; /* 0x858a */

    max_volt = (g_chg_reg_word_8518 != 0U) ? g_chg_reg_word_8518 : 0x3390U;
    g_chg_max_volt_reg = max_volt;
    g_chg_input_limit_reg = 0x0c00U;
    g_chg_input_limit_reg = 0x0c80U;

    g_chg_staged_val_hi = (uint8_t)(g_chg_input_limit_reg >> 8);
    g_chg_staged_val_lo = (uint8_t)(g_chg_input_limit_reg & 0xffU);
    g_i2c_xfer_cmd = 0x3fU;
    g_i2c_xfer_buf_hi = (uint8_t)((uint16_t)&g_chg_staged_val_hi >> 8);
    g_i2c_xfer_buf_lo = (uint8_t)((uint16_t)&g_chg_staged_val_hi & 0xffU);
    g_i2c_xfer_pec_en = 0U;
    i2c_master_cmd_xfer(4U, 0x8cU, 0x12U);

    g_chg_staged_val_hi = (uint8_t)(g_chg_opt_regs[0] >> 8);
    g_chg_staged_val_lo = (uint8_t)(g_chg_opt_regs[0] & 0xffU);
    g_i2c_xfer_cmd = 0x12U;
    i2c_master_cmd_xfer(4U, 0x8cU, 0x12U);

    g_charger_mode_reg = 0U;

    g_chg_staged_val_hi = (uint8_t)(g_charger_mode_reg >> 8);
    g_chg_staged_val_lo = (uint8_t)(g_charger_mode_reg & 0xffU);
    g_i2c_xfer_cmd = 0x14U;
    i2c_master_cmd_xfer(4U, 0x8cU, 0x12U);

    g_chg_staged_val_hi = (uint8_t)(g_chg_max_volt_reg >> 8);
    g_chg_staged_val_lo = (uint8_t)(g_chg_max_volt_reg & 0xffU);
    g_i2c_xfer_cmd = 0x15U;
    i2c_master_cmd_xfer(4U, 0x8cU, 0x12U);
}

/*
 * i2c_check_slave_addr  [MISCLASSIFIED: GreenPAK / Renesas I2C probe]
 * Original: BANK1::809b (141 bytes)
 * Absorbs outlined fragment bank1:8572.
 */
uint16_t i2c_check_slave_addr(void)
{
    g_smb_probe_status = 1U;
    for (g_smb_probe_idx = 0U; g_smb_probe_idx < 0x0fU; g_smb_probe_idx++) {
        uint8_t addr_7bit = (uint8_t)((g_smb_probe_idx << 3) & 0xf8U);
        g_smb_probe_status = rRenByte(g_smb_probe_idx, 0U, 0xcaU, &g_smb_probe_out);
        if (g_smb_probe_status == 1U) {
            ec_log_printf(1U, FMT_SLAVE_PROBE,
                          (uint8_t)(addr_7bit << 1),
                          g_smb_probe_out,
                          (g_smb_probe_status != 0U) ? STR_PROBE_GOOD : STR_PROBE_BAD);
            return (uint16_t)g_smb_probe_out;
        }
        ec_log_printf(1U, FMT_SLAVE_MISMATCH, (uint8_t)(addr_7bit << 1));
    }
    return 0x0100U;
}

/*
 * greenpak_probe_and_read  [MISCLASSIFIED: GreenPAK chip probe, not smbus_i2c]
 * Original: BANK1::84e4 (14 bytes)
 */
void greenpak_probe_and_read(void)
{
    g_greenpak_probe_mode = 2U;
    rGreenPakChip((uint8_t)i2c_check_slave_addr(), 2U);
}
