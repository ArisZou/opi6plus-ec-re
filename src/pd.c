/*
 * pd.c - Realtek RTS54xx USB-C Power Delivery controller driver (SMBus/I2C ch5).
 *
 * Accounts for all 95 entries mapped to "pd" in tools/subsystem_map.json:
 *   - Core protocol & buffer helpers (bank1):
 *       bank1:9394 (pd_clear_xfer_bufs),
 *       bank1:93b4 (pd_write_trans_protocol),
 *       bank1:942e (rPDTransProtocol),
 *       bank1:94b0 (rPDTransProtocol_Alt).
 *   - Capabilities, PDO/RDO parsing & power-path switching (bank1):
 *       bank1:953a (pd_read_capabilities),
 *       bank1:95c1 (pd_parse_pdo_list),
 *       bank1:9749 (pd_read_rdo_list),
 *       bank1:97e2 (pd_log_and_inc_rdo_idx -> inlined in pd_read_rdo_list),
 *       bank1:97ec (pd_prepare_and_select_switch),
 *       bank1:991b (pd_log_info_msg -> inlined at ec_log_printf call sites),
 *       bank1:9923 (pd_parse_src_pdo).
 *   - Interrupt, status, role switch & port init (bank1):
 *       bank1:9b37 (pd_trigger_interrupt_slave),
 *       bank1:9b6b (pd_ack_rtk_status),
 *       bank1:9baa (pd_read_connector_status),
 *       bank1:9be4 (pd_read_rtk_status),
 *       bank1:9c6e (pd_set_power_role),
 *       bank1:9c8d (pd_read_ic_status_and_ver),
 *       bank1:9d35 (pd_init_port),
 *       bank1:9e1c (pd_poll_ports_ce_d0).
 *   - Firmware update (bank1):
 *       bank1:9f0d (pd_prog_flash_chunk),
 *       bank1:a004 (pd_fw_update).
 *   - Port 1/2 attach wrappers (bank1, LX51 outlined from gpio_poll_port_a_pd_int):
 *       bank1:c9c5 (pd_get_port1_attached),
 *       bank1:c9db (log_port1_usb_cable_helper - absorbed into src/gpio.c),
 *       bank1:c9e9 (pd_get_port2_attached),
 *       bank1:c9ff (log_port2_usb_cable_helper - absorbed into src/gpio.c).
 *   - Outlined / fall-through Keil LX51 fragments absorbed above (69):
 *       bank1:a229, a238, a245, a24d, a25d, a267, a26f, a2db, a2e4, a2e6,
 *       a2e9, a2eb, a2f8, a306, a308, a30c, a31a, a31d, a320, a324, a333,
 *       a33a, a359, a35e, a366, a374, a38a, a399, a3aa, a3b6, a3bc, a3bd,
 *       a3e2, a3e5, a413, a417, a418, a41c, a423, a452, a464, a469, a474,
 *       a477, a47e, a48f, a4a5, a4ad, a4b5, a4bd, a4cf, a4e0, a4f1, a4f4,
 *       a4fc, a505, a517, a526, a540, a555, a55d, a566, a56d, a574, a57e,
 *       a585, a58b, a591, a59d.
 *       (All 69 verified to be called exclusively from bank1:9394..a228.)
 *   - Misclassified Keil C51 runtime helper (1):
 *       common:6f60 (121B, IEEE-754 float compare ?C?FPCMP / ?C?FPCMP3).
 *       NOT a PD function; not re-implemented here (SDCC provides __fslt/__fsgt).
 *
 * Cross-file notes:
 *   - src/gpio.c: declares extern pd_trigger_interrupt_slave, pd_get_port1_attached,
 *     pd_get_port2_attached, pd_parse_src_pdo (all match). Also clears
 *     g_pd_p1_extra_94fc/94fe and g_pd_pwr_budget_p1/p2 on detach inside
 *     gpio_poll_port_a_pd_int (bank1:c8a4), which absorbs bank1:c9db and c9ff.
 *   - src/battery.c: declares extern pd_init_port(uint8_t) (matches).
 *   - src/host_cmd.c: declares extern uint8_t pd_fw_update(uint8_t, uint8_t, uint8_t)
 *     and pd_prog_flash_chunk(void) (both match; args are port_addr, port_idx, is_start).
 *   - src/power.c: declares extern pd_init_port(uint8_t) and calls
 *     pd_init_port(0xceU)/pd_init_port(0xd0U) matching ec_main_entry.
 *   - Note on ec_globals.h naming from gpio.c:
 *       0x8330/0x8340/0x8350 store current (mA), 0x8332/0x8342/0x8352 store
 *       voltage (mV), 0x8334/0x8344/0x8354 store power (W), and 0x8360 stores
 *       the selected port's current (mA).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Constants --- */
#define PD_I2C_CH                 5U
#define PD_ADDR_PORT1             0xceU
#define PD_ADDR_PORT2             0xd0U
#define PD_ADDR_ARA               0x18U   /* SMBus Alert Response Address */
#define PD_BUF_SIZE               0x24U   /* 36 bytes TX & RX buffers */

#define I2C_MODE_BLOCK_WRITE      0x94U   /* SMBus block write (no PEC) */
#define I2C_MODE_BLOCK_READ       0x14U   /* SMBus block read */

#define PD_STATUS_POLL_LIMIT      0xc8U   /* 200 retries for ping status */
#define PD_STATUS_DONE_MASK       0x03U
#define PD_STATUS_COMPLETE        0x01U

#define PD_CMD_VENDOR_EN          0x01U
#define PD_CMD_FLASH_WRITE_B0     0x04U
#define PD_CMD_RESET_BANK         0x05U
#define PD_CMD_FLASH_WRITE_B1     0x06U
#define PD_CMD_GET_CAP            0x06U
#define PD_CMD_ACK_CC_CI          0x0aU
#define PD_CMD_GET_RTK_STATUS     0x09U
#define PD_CMD_GET_CONN_STATUS    0x12U
#define PD_CMD_ISP_VALIDATE       0x16U
#define PD_CMD_GET_IC_STATUS      0x3aU
#define PD_CMD_SET_PWR_ROLE       0x21U
#define PD_CMD_FLASH_WRITE_B0_ALT 0x13U
#define PD_CMD_FLASH_WRITE_B1_ALT 0x14U
#define PD_CMD_GET_PDO            0x83U
#define PD_CMD_GET_RDO            0x84U

#define PD_ROLE_SOURCE_OR_OFF     0x50U   /* 'P' */
#define PD_ROLE_ACTIVE_SELECT     0x53U   /* 'S' */

#define PD_PING_DELAY_SHORT       0x0514U /* 1300 NOP loops */
#define PD_PING_DELAY_LONG        0x6590U /* 26000 NOP loops */
#define PD_REBOOT_POLL_DELAY      0x2710U /* 10000 NOP loops */
#define PD_REBOOT_WAIT_ITERS      0x6eU   /* 110 iterations */

/* --- Shared Keil overlay slots for core SMBus/I2C engines --- */
#define g_i2c_wr_cmd              XDATA_REG(uint8_t, 0x96b8)
#define g_i2c_wr_buf_hi           XDATA_REG(uint8_t, 0x96b9)
#define g_i2c_wr_buf_lo           XDATA_REG(uint8_t, 0x96ba)
#define g_i2c_wr_len              XDATA_REG(uint8_t, 0x96bb)
#define g_i2c_wr_pec_or_cnt       XDATA_REG(uint8_t, 0x96bc)

/* --- ROM format strings & literals (COMMON bank) --- */
#define FMT_PD_W_TIMEOUT          "wPDTransProtocol timeout addr:%bx error:%bx.\n"
#define FMT_PD_R_STATUS           "rPDTransProtocol addr:%bx status:%bx, len:%bd.\n"
#define FMT_PD_R_ERROR            "rPDTransProtocol addr:%bx error:%bx.\n"
#define FMT_PD_R_ALT_STATUS       "rPDTransProtocol_Alt addr:%bx status:%bx, len:%bd.\n"
#define FMT_PD_R_ALT_ERROR        "rPDTransProtocol_Alt addr:%bx error:%bx.\n"
#define FMT_PD_CAP_BYTE           "rLen:%bd, capability[%bd]:%bx.\n"
#define FMT_PD_PDO_BYTE           "rLen:%bd, PDO[%bd]:%bx.\n"
#define FMT_PD_PDO_VAR            "PDO_b[%bd]: MaxCurrent:%.2f A, MinVoltage:%.2f V, MaxVoltage:%.2f V.\n"
#define FMT_PD_PDO_FIXED          "PDO_f[%bd]: MaxCurrent:%.2f A, Voltage:%.2f V\n"
#define FMT_PD_PDO_APDO           "PDO_a[%bd]: MaxCurrent:%.2f A, MinVoltage:%.2f V, MaxVoltage:%.2f V.\n"
#define FMT_PD_RDO_BYTE           "rLen:%bd, RDO[%bd]:%bx.\n"
#define FMT_PD_RDO_ENTRY          "RDO[%bd]: MaxCurrent:%.2f A, MinVoltage:%.2f V, MaxVoltage:%.2f V.\n"
#define FMT_PD_PREPARE_SWITCH     "Prepare pd switch, PD1 MaxPdoCapacity MaxCurrent:%.2f A, Voltage:%.2f V; PD2 MaxPdoCapacity MaxCurrent:%.2f A, Voltage:%.2f V \n"
#define FMT_PD_SELECT_PD1         "Select PD1 MaxPdoCapacity MaxCurrent:%.2f A, Voltage:%.2f V\n"
#define FMT_PD_SELECT_PD2         "Select PD2 MaxPdoCapacity MaxCurrent:%.2f A, Voltage:%.2f V\n"
#define FMT_PD_SRC_PDO_BYTE       "rLen:%bd, SrcPDO[%bd]:%bx.\n"
#define FMT_PD_MAX_PDO_CHG        "PD(0x%bx) MaxPdoCapacity change to MaxCurrent:%.2f A, Voltage:%.2f V\n"
#define FMT_PD_SRC_PDO_ENTRY      "SrcPDO[%bd]: MaxCurrent:%.2f A, Voltage:%.2f V\n"
#define FMT_PD_TRIG_INT           "Trigger interrupt SlaveAddr:%bx.\n"
#define FMT_PD_CONN_STATUS_BYTE   "rLen:%bd, CONNECTOR_STATUS[%bd]:%bx.\n"
#define FMT_PD_RTK_STATUS_BYTE    "addr:%bx, rLen:%bd, RTK_STATUS[%bd]:%bx.\n"
#define FMT_PD_IC_STATUS_BYTE     "rLen:%bd, IC_STATUS[%bd]:%bx.\n"
#define FMT_PD_FW_VERSION         "PD%bd FW version is %04x\n"
#define FMT_PD_INIT               "PD init addr:%bx, trig_addr:%bx.\n"
#define FMT_PD_USB_CABLE          "usb cable %s. \n"
#define STR_PD_ATTACHED           "attached"
#define STR_PD_UNATTACHED         "unattached"
#define FMT_PD_PROG_CHUNK         "PD prog (Cmd:%bx, addr:%04x, Dlen:%bd) %bx-%bx.\n"
#define FMT_PD_W_FLASH_FAIL       "PD w flash curaddr:0x%04x (cnt:%bd) fail."
#define FMT_PD_FW_UPD_STATE       "PD FW update(addr:%bx, index:%bd) %s...\n"
#define STR_PD_START              "start"
#define STR_PD_STOP               "stop"
#define STR_PD_VENDOR_EN_FAIL     "PD vendor command enable fail."
#define STR_PD_ERR_BLANK_INFO     "PD Error blank info..."
#define FMT_PD_NOW_CODE_BANK      "PD now is in %s(%bd) code, running in bank%bx(%bx).\n"
#define STR_PD_ROM                "rom"
#define STR_PD_FLASH              "flash"
#define STR_PD_ERR_CODE_INFO      "PD Error code info..."
#define STR_PD_FLASH_EN_FAIL      "PD flash access enable fail."
#define STR_PD_FLASH_DIS_FAIL     "PD flash access disable fail."
#define STR_PD_ISP_VAL_FAIL       "PD flash isp validation fail."
#define STR_PD_REBOOT_FAIL        "PD reboot at another bank fail."
#define FMT_PD_NOW_RUNNING_BANK   "PD now is running in bank%bx(%bx).\n"
#define STR_PD_FW_UPD_FINISH      "PD FW update finish.\n"
#define STR_PD_FW_UPD_TERMINATE   "Terminate PD FW update...\n"

/* --- External declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern uint8_t i2c_master_write_read(uint8_t ch, uint8_t proto, uint8_t slave_addr) BANKED;
extern uint8_t i2c_master_block_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr);
extern uint8_t i2c_master_read(uint8_t ch, uint8_t slave_addr, uint8_t *out_val);
extern void busy_wait_nop_loops(uint16_t loops);

/* --- Inline staging helpers --- */
static void stage_i2c_block_write(uint8_t cmd, __xdata uint8_t *buf, uint8_t len)
{
    uint16_t addr = (uint16_t)buf;
    g_i2c_wr_cmd = cmd;
    g_i2c_wr_buf_hi = (uint8_t)(addr >> 8);
    g_i2c_wr_buf_lo = (uint8_t)(addr & 0xffU);
    g_i2c_wr_len = len;
    g_i2c_wr_pec_or_cnt = 0U;
}

static void stage_i2c_block_read(uint8_t cmd, __xdata uint8_t *buf)
{
    uint16_t addr = (uint16_t)buf;
    g_i2c_wr_cmd = cmd;
    g_i2c_wr_buf_hi = (uint8_t)(addr >> 8);
    g_i2c_wr_buf_lo = (uint8_t)(addr & 0xffU);
}

static void pd_stage_vendor_prefix(void)
{
    g_pd_tx_buf[0] = 0xdaU;
    g_pd_tx_buf[1] = 0x0bU;
    g_pd_tx_buf[2] = 0x01U;
}

/* ==========================================================================
 * PART 1: Core RTK Protocol Transport & Buffer Helpers
 * ========================================================================== */

/* bank1:9394 (32B) */
void pd_clear_xfer_bufs(void)
{
    uint8_t i;

    for (i = 0U; i < PD_BUF_SIZE; i++) {
        g_pd_tx_buf[i] = 0U;
        g_pd_rx_buf[i] = 0U;
    }
}

/* bank1:93b4 (122B); absorbs a423, a4a5, a4fc, a56d */
uint8_t pd_write_trans_protocol(uint8_t port_addr, uint8_t cmd,
                                __xdata uint8_t *tx_buf, uint8_t len)
{
    uint8_t status = 0U;
    uint8_t tries = 0U;

    stage_i2c_block_write(cmd, tx_buf, len);
    i2c_master_block_xfer(PD_I2C_CH, I2C_MODE_BLOCK_WRITE, port_addr);

    while (tries < PD_STATUS_POLL_LIMIT) {
        busy_wait_nop_loops(PD_PING_DELAY_SHORT);
        i2c_master_read(PD_I2C_CH, port_addr, &status);
        if (status == PD_STATUS_COMPLETE) {
            return 1U;
        }
        tries++;
    }

    ec_log_printf(1U, FMT_PD_W_TIMEOUT, port_addr, status);
    return status;
}

/* bank1:942e (130B); absorbs a423, a4bd, a4cf, a4fc, a56d */
uint8_t rPDTransProtocol(uint8_t port_addr, uint8_t cmd,
                         __xdata uint8_t *tx_buf, uint8_t len)
{
    uint8_t status = 0U;

    stage_i2c_block_write(cmd, tx_buf, len);
    i2c_master_block_xfer(PD_I2C_CH, I2C_MODE_BLOCK_WRITE, port_addr);
    busy_wait_nop_loops(PD_PING_DELAY_LONG);
    i2c_master_read(PD_I2C_CH, port_addr, &status);

    if ((status & PD_STATUS_DONE_MASK) == PD_STATUS_COMPLETE) {
        ec_log_printf(1U, FMT_PD_R_STATUS, port_addr, status, (uint8_t)(status >> 2));
        stage_i2c_block_read(0x80U, g_pd_rx_buf);
        i2c_master_write_read(PD_I2C_CH, I2C_MODE_BLOCK_READ, port_addr);
    } else {
        ec_log_printf(1U, FMT_PD_R_ERROR, port_addr, status);
    }

    return g_smb_last_rx_cnt;
}

/* bank1:94b0 (138B); absorbs a423, a4bd, a4e0, a4fc, a56d */
uint8_t rPDTransProtocol_Alt(uint8_t port_addr, uint8_t cmd,
                             __xdata uint8_t *tx_buf, uint8_t len)
{
    uint8_t status = 0U;

    stage_i2c_block_write(cmd, tx_buf, len);
    i2c_master_block_xfer(PD_I2C_CH, I2C_MODE_BLOCK_WRITE, port_addr);
    busy_wait_nop_loops(PD_PING_DELAY_LONG);
    i2c_master_read(PD_I2C_CH, port_addr, &status);

    if ((status & PD_STATUS_DONE_MASK) == PD_STATUS_COMPLETE) {
        ec_log_printf(1U, FMT_PD_R_ALT_STATUS, port_addr, status, (uint8_t)(status >> 2));
        stage_i2c_block_read(0x80U, g_pd_rx_buf);
        i2c_master_write_read(PD_I2C_CH, I2C_MODE_BLOCK_READ, port_addr);
        return (uint8_t)(status >> 2);
    }

    ec_log_printf(1U, FMT_PD_R_ALT_ERROR, port_addr, status);
    return g_smb_last_rx_cnt;
}

/* ==========================================================================
 * PART 2: Capabilities, PDO/RDO Parsing & Power-Path Selection
 * ========================================================================== */

/* bank1:953a (65B); absorbs a31a, a374, a477, a47e */
void pd_read_capabilities(uint8_t port_addr)
{
    uint8_t rlen;
    uint8_t i;

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = PD_CMD_GET_CAP;
    rlen = rPDTransProtocol(port_addr, 0x0eU, g_pd_tx_buf, 2U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_CAP_BYTE, rlen, i, g_pd_rx_buf[i]);
    }
}

/* bank1:95c1 (392B); absorbs a26f, a2db, a2e4, a2e6, a2e9, a2eb, a333, a33a,
 * a359, a35e, a3aa, a3b6, a3bd, a3e2, a3e5, a413, a452, a477, a4ad, a4b5,
 * a4f1, a4f4, a505, a520, a566, a574, a57e, a585 */
void pd_parse_pdo_list(uint8_t port_addr, uint8_t role_sel)
{
    uint8_t rlen;
    uint8_t pdo_count;
    uint8_t i;

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = PD_CMD_GET_PDO;
    g_pd_tx_buf[1] = 0x00U;
    g_pd_tx_buf[2] = role_sel;
    rlen = rPDTransProtocol_Alt(port_addr, 0x08U, g_pd_tx_buf, 3U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_PDO_BYTE, rlen, i, g_pd_rx_buf[i]);
    }

    pdo_count = (uint8_t)(rlen >> 2);
    for (i = 0U; i < pdo_count; i++) {
        uint8_t base = (uint8_t)(i * 4U);
        uint8_t b0 = g_pd_rx_buf[base];
        uint8_t b1 = g_pd_rx_buf[base + 1U];
        uint8_t b2 = g_pd_rx_buf[base + 2U];
        uint8_t b3 = g_pd_rx_buf[base + 3U];
        uint8_t pdo_type = (uint8_t)((b3 >> 6) & 0x03U);

        if (pdo_type == 0U) {
            /* Fixed supply PDO */
            g_pd_src_curr_raw = (uint16_t)(((uint16_t)(b1 & 0x03U) << 8) | b0);
            g_pd_src_volt_raw = (uint16_t)(((uint16_t)(b2 & 0x0fU) << 6) |
                                           ((b1 >> 2) & 0x3fU));
            ec_log_printf(1U, FMT_PD_PDO_FIXED, i,
                          ((float)g_pd_src_curr_raw * 10.0f) / 1000.0f,
                          ((float)g_pd_src_volt_raw * 50.0f) / 1000.0f);
        } else if (pdo_type == 1U || pdo_type == 2U) {
            /* Battery / Variable supply PDO */
            g_pd_pdo_curr_raw = (uint16_t)(((uint16_t)(b1 & 0x03U) << 8) | b0);
            g_pd_pdo_min_volt_raw = (uint16_t)(((uint16_t)(b2 & 0x0fU) << 6) |
                                               ((b1 >> 2) & 0x3fU));
            g_pd_pdo_max_volt_raw = (uint16_t)(((uint16_t)(b3 & 0x3fU) << 4) |
                                               ((b2 >> 4) & 0x0fU));
            g_pd_pdo_type_tmp = pdo_type;
            ec_log_printf(1U, FMT_PD_PDO_VAR, i,
                          ((float)g_pd_pdo_curr_raw * 10.0f) / 1000.0f,
                          ((float)g_pd_pdo_min_volt_raw * 50.0f) / 1000.0f,
                          ((float)g_pd_pdo_max_volt_raw * 50.0f) / 1000.0f);
        } else {
            /* Programmable Power Supply (APDO) */
            g_pd_apdo_curr_raw = (uint8_t)((b0 & 0x7fU) >> 1);
            g_pd_apdo_min_volt_raw = b1;
            /* Matches ROM: b3 bit 0 is masked into unused high register byte. */
            g_pd_apdo_max_volt_raw = (uint8_t)((b2 & 0xfeU) >> 1);
            ec_log_printf(1U, FMT_PD_PDO_APDO, i,
                          ((float)g_pd_apdo_curr_raw * 50.0f) / 1000.0f,
                          ((float)g_pd_apdo_min_volt_raw * 100.0f) / 1000.0f,
                          ((float)g_pd_apdo_max_volt_raw * 100.0f) / 1000.0f);
        }
    }
}

/* bank1:9749 (153B); absorbs bank1:97e2, a26f, a31a, a345, a374, a3aa, a3bc,
 * a3e2, a452, a477, a486, a4ad, a4f1, a505, a57e */
void pd_read_rdo_list(uint8_t port_addr)
{
    uint8_t rlen;
    uint8_t rdo_count;
    uint8_t i;

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = PD_CMD_GET_RDO;
    rlen = rPDTransProtocol(port_addr, 0x08U, g_pd_tx_buf, 2U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_RDO_BYTE, rlen, i, g_pd_rx_buf[i]);
    }

    rdo_count = (uint8_t)(rlen >> 2);
    for (i = 0U; i < rdo_count; i++) {
        uint8_t base = (uint8_t)(i * 4U);
        uint8_t b0 = g_pd_rx_buf[base];
        uint8_t b1 = g_pd_rx_buf[base + 1U];
        uint8_t b2 = g_pd_rx_buf[base + 2U];
        uint8_t b3 = g_pd_rx_buf[base + 3U];

        g_pd_pdo_curr_raw = (uint16_t)(((uint16_t)(b1 & 0x03U) << 8) | b0);
        g_pd_pdo_min_volt_raw = (uint16_t)(((uint16_t)(b2 & 0x0fU) << 6) |
                                           ((b1 >> 2) & 0x3fU));
        g_pd_pdo_max_volt_raw = (uint16_t)(((uint16_t)(b3 & 0x3fU) << 4) |
                                           ((b2 >> 4) & 0x0fU));
        g_pd_pdo_type_tmp = (uint8_t)((b3 >> 6) & 0x03U);
        ec_log_printf(1U, FMT_PD_RDO_ENTRY, i,
                      ((float)g_pd_pdo_curr_raw * 10.0f) / 1000.0f,
                      ((float)g_pd_pdo_min_volt_raw * 50.0f) / 1000.0f,
                      ((float)g_pd_pdo_max_volt_raw * 50.0f) / 1000.0f);
    }
}

/* bank1:9c6e (31B); absorbs a320, a417, a574 */
void pd_set_power_role(uint8_t port_addr, uint8_t role_cmd)
{
    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = PD_CMD_SET_PWR_ROLE;
    g_pd_tx_buf[1] = 0x00U;
    g_pd_tx_buf[2] = role_cmd;
    rPDTransProtocol(port_addr, 0x08U, g_pd_tx_buf, 3U);
}

/* bank1:97ec (303B); absorbs bank1:991b, a2db, a2eb, a38a, a399, a39e, a43e,
 * a444, a48f, a498, a526, a58b, a591 */
void pd_prepare_and_select_switch(void)
{
    uint16_t p1_prod = (uint16_t)(g_pd_p1_max_curr_raw * g_pd_p1_max_volt_raw);
    uint16_t p2_prod = (uint16_t)(g_pd_p2_max_curr_raw * g_pd_p2_max_volt_raw);
    float p1_score;
    float p2_score;

    if (p1_prod == p2_prod) {
        return;
    }

    ec_log_printf(1U, FMT_PD_PREPARE_SWITCH,
                  ((float)g_pd_p1_max_curr_raw * 10.0f) / 1000.0f,
                  ((float)g_pd_p1_max_volt_raw * 50.0f) / 1000.0f,
                  ((float)g_pd_p2_max_curr_raw * 10.0f) / 1000.0f,
                  ((float)g_pd_p2_max_volt_raw * 50.0f) / 1000.0f);

    p1_score = ((float)g_pd_p1_max_volt_raw * 0.0005f) * (float)g_pd_p1_max_curr_raw;
    p2_score = ((float)g_pd_p2_max_volt_raw * 0.0005f) * (float)g_pd_p2_max_curr_raw;

    if (p1_score > p2_score) {
        g_pd_p1_extra_94fc = g_pd_p1_max_curr_raw;
        g_pd_p1_extra_94fe = g_pd_p1_max_volt_raw;
        ec_log_printf(1U, FMT_PD_SELECT_PD1,
                      ((float)g_pd_p1_extra_94fc * 10.0f) / 1000.0f,
                      ((float)g_pd_p1_extra_94fe * 50.0f) / 1000.0f);
        pd_set_power_role(PD_ADDR_PORT2, PD_ROLE_SOURCE_OR_OFF);
        pd_set_power_role(PD_ADDR_PORT1, PD_ROLE_ACTIVE_SELECT);
    } else {
        g_pd_p1_extra_94fc = g_pd_p2_max_curr_raw;
        g_pd_p1_extra_94fe = g_pd_p2_max_volt_raw;
        ec_log_printf(1U, FMT_PD_SELECT_PD2,
                      ((float)g_pd_p1_extra_94fc * 10.0f) / 1000.0f,
                      ((float)g_pd_p1_extra_94fe * 50.0f) / 1000.0f);
        pd_set_power_role(PD_ADDR_PORT1, PD_ROLE_SOURCE_OR_OFF);
        pd_set_power_role(PD_ADDR_PORT2, PD_ROLE_ACTIVE_SELECT);
    }
}

/* bank1:9923 (522B); absorbs bank1:9b2d, a2db, a2eb, a310, a330, a345, a374,
 * a395, a399, a39e, a3aa, a3c5, a3c6, a3f5, a40d, a417, a43e, a444, a45a,
 * a477, a486, a498, a50e, a520, a533, a54d */
void pd_parse_src_pdo(uint8_t port_addr) BANKED
{
    uint8_t rlen;
    uint8_t pdo_count;
    uint8_t i;
    uint16_t curr_ma;
    uint16_t volt_mv;
    uint16_t power_w;

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = 0xa7U;
    g_pd_tx_buf[1] = 0x00U;
    rlen = rPDTransProtocol(port_addr, 0x08U, g_pd_tx_buf, 2U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_SRC_PDO_BYTE, rlen, i, g_pd_rx_buf[i]);
    }

    pdo_count = (uint8_t)(rlen >> 2);
    for (i = 0U; i < pdo_count; i++) {
        uint8_t base = (uint8_t)(i * 4U);
        uint8_t b0 = g_pd_rx_buf[base];
        uint8_t b1 = g_pd_rx_buf[base + 1U];
        uint8_t b2 = g_pd_rx_buf[base + 2U];

        g_pd_src_curr_raw = (uint16_t)(((uint16_t)(b1 & 0x03U) << 8) | b0);
        g_pd_src_volt_raw = (uint16_t)(((uint16_t)(b2 & 0x0fU) << 6) |
                                       ((b1 >> 2) & 0x3fU));

        if ((uint16_t)(g_pd_src_curr_raw * g_pd_src_volt_raw) >
            (uint16_t)(g_pd_p1_extra_94fc * g_pd_p1_extra_94fe)) {
            g_pd_p1_extra_94fc = g_pd_src_curr_raw;
            g_pd_p1_extra_94fe = g_pd_src_volt_raw;
            ec_log_printf(1U, FMT_PD_MAX_PDO_CHG, port_addr,
                          ((float)g_pd_p1_extra_94fc * 10.0f) / 1000.0f,
                          ((float)g_pd_p1_extra_94fe * 50.0f) / 1000.0f);
        }

        ec_log_printf(1U, FMT_PD_SRC_PDO_ENTRY, i,
                      ((float)g_pd_src_curr_raw * 10.0f) / 1000.0f,
                      ((float)g_pd_src_volt_raw * 50.0f) / 1000.0f);
    }

    if (g_pd_src_curr_raw == 0U || g_pd_src_volt_raw == 0U) {
        return;
    }

    g_pd_tmp_curr_a = (uint16_t)(((float)g_pd_src_curr_raw * 10.0f) / 1000.0f);
    g_pd_tmp_volt_v = (uint16_t)(((float)g_pd_src_volt_raw * 50.0f) / 1000.0f);
    g_pd_tmp_power_w = (uint16_t)(g_pd_tmp_curr_a * g_pd_tmp_volt_v);

    curr_ma = (uint16_t)((float)g_pd_src_curr_raw * 10.0f);
    volt_mv = (uint16_t)((float)g_pd_src_volt_raw * 50.0f);
    power_w = (uint16_t)((((uint32_t)curr_ma * (uint32_t)volt_mv) / 1000U) / 1000U);

    g_pd_pwr_budget_a = curr_ma;
    g_pd_active_volt_mv = volt_mv;
    g_pd_active_power_w = power_w;

    if (port_addr == PD_ADDR_PORT1) {
        g_pd_pwr_budget_p1 = curr_ma;
        g_pd_p1_volt_mv = volt_mv;
        g_pd_p1_curr_ma = power_w;  /* 0x8344 holds watts (see header note) */
        g_pd_pwr_budget_sel = (g_pd_pwr_budget_p2 == 0U)
                              ? g_pd_pwr_budget_p1
                              : g_pd_pwr_budget_p2;
    } else if (port_addr == PD_ADDR_PORT2) {
        g_pd_pwr_budget_p2 = curr_ma;
        g_pd_p2_volt_mv = volt_mv;
        g_pd_p2_curr_ma = power_w;  /* 0x8354 holds watts (see header note) */
        g_pd_pwr_budget_sel = (g_pd_pwr_budget_p1 == 0U)
                              ? g_pd_pwr_budget_p2
                              : g_pd_pwr_budget_p1;
    }
}

/* ==========================================================================
 * PART 3: Alert/Status Handling, Version Query & Port Init
 * ========================================================================== */

/* bank1:9b37 (52B); absorbs a4a5 */
uint8_t pd_trigger_interrupt_slave(void) BANKED
{
    uint8_t slave_addr = 0U;

    i2c_master_read(PD_I2C_CH, PD_ADDR_ARA, &slave_addr);
    ec_log_printf(1U, FMT_PD_TRIG_INT, slave_addr);

    if (slave_addr == PD_ADDR_PORT1) {
        return 1U;
    }
    if (slave_addr == PD_ADDR_PORT2) {
        return 2U;
    }
    return 0U;
}

/* bank1:9b6b (63B); absorbs a464, a566 */
void pd_ack_rtk_status(uint8_t port_addr)
{
    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = 0x00U;
    g_pd_tx_buf[1] = 0x00U;
    g_pd_tx_buf[2] = g_pd_rtk_status_buf[0];
    g_pd_tx_buf[3] = g_pd_rtk_status_buf[1];
    g_pd_tx_buf[4] = g_pd_rtk_status_buf[2];
    g_pd_tx_buf[5] = g_pd_rtk_status_buf[3];
    g_pd_tx_buf[6] = 0x01U;

    pd_write_trans_protocol(port_addr, PD_CMD_ACK_CC_CI, g_pd_tx_buf, 7U);
}

/* bank1:9baa (58B); absorbs a31d, a374, a413, a477, a54d */
void pd_read_connector_status(uint8_t port_addr)
{
    uint8_t rlen;
    uint8_t i;

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = PD_CMD_GET_CONN_STATUS;
    rlen = rPDTransProtocol(port_addr, 0x0eU, g_pd_tx_buf, 2U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_CONN_STATUS_BYTE, rlen, i, g_pd_rx_buf[i]);
    }
}

/* bank1:9be4 (138B); absorbs a324, a464, a477, a555 */
uint8_t pd_read_rtk_status(uint8_t port_addr)
{
    uint8_t rlen;
    uint8_t i;

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = 0x00U;
    g_pd_tx_buf[1] = 0x00U;
    g_pd_tx_buf[2] = 0x06U;
    rlen = rPDTransProtocol(port_addr, PD_CMD_GET_RTK_STATUS, g_pd_tx_buf, 3U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_RTK_STATUS_BYTE, port_addr, rlen, i, g_pd_rx_buf[i]);
    }

    g_pd_rtk_status_buf[0] = g_pd_rx_buf[0];
    g_pd_rtk_status_buf[1] = g_pd_rx_buf[1];
    g_pd_rtk_status_buf[2] = g_pd_rx_buf[2];
    g_pd_rtk_status_buf[3] = g_pd_rx_buf[3];

    /* Bit 7 of RTK_STATUS byte 4 indicates USB-C cable attached. */
    return ((g_pd_rx_buf[4] & 0x80U) != 0U) ? 1U : 0U;
}

/* bank1:c9c5 (22B): LX51 outlined attach check for Port 1 (called by gpio.c) */
uint8_t pd_get_port1_attached(void) BANKED
{
    uint8_t attached = pd_read_rtk_status(PD_ADDR_PORT1);
    pd_ack_rtk_status(PD_ADDR_PORT1);
    return attached;
}

/* bank1:c9e9 (22B): LX51 outlined attach check for Port 2 (called by gpio.c) */
uint8_t pd_get_port2_attached(void) BANKED
{
    uint8_t attached = pd_read_rtk_status(PD_ADDR_PORT2);
    pd_ack_rtk_status(PD_ADDR_PORT2);
    return attached;
}

/* bank1:9c8d (168B); absorbs a30c, a324, a374, a418, a469, a477, a517, a540, a555, a55d */
void pd_read_ic_status_and_ver(uint8_t port_addr, uint8_t port_idx) BANKED
{
    uint8_t rlen;
    uint8_t i;
    uint16_t fw_ver;

    pd_clear_xfer_bufs();
    pd_stage_vendor_prefix();
    pd_write_trans_protocol(port_addr, PD_CMD_VENDOR_EN, g_pd_tx_buf, 3U);

    pd_clear_xfer_bufs();
    g_pd_tx_buf[2] = 0x14U;
    rlen = rPDTransProtocol(port_addr, PD_CMD_GET_IC_STATUS, g_pd_tx_buf, 3U);

    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_IC_STATUS_BYTE, rlen, i, g_pd_rx_buf[i]);
    }

    fw_ver = (uint16_t)(((uint16_t)g_pd_rx_buf[3] << 8) | g_pd_rx_buf[4]);
    if (port_idx == 0U) {
        g_pd_fw_ver_p1 = fw_ver;
    } else if (port_idx == 1U) {
        g_pd_fw_ver_p2 = fw_ver;
    }

    ec_log_printf(1U, FMT_PD_FW_VERSION, port_idx,
                  (port_idx == 0U) ? g_pd_fw_ver_p1 : g_pd_fw_ver_p2);
}

/* bank1:9d35 (231B); absorbs a30c, a41c, a517 */
void pd_init_port(uint8_t port_addr) BANKED
{
    uint8_t trig_addr = 0U;
    uint8_t attached;

    i2c_master_read(PD_I2C_CH, PD_ADDR_ARA, &trig_addr);
    ec_log_printf(1U, FMT_PD_INIT, port_addr, trig_addr);

    if (trig_addr == 0U) {
        trig_addr = port_addr;
    }

    attached = pd_read_rtk_status(trig_addr);
    pd_ack_rtk_status(trig_addr);
    ec_log_printf(1U, FMT_PD_USB_CABLE,
                  (attached != 0U) ? STR_PD_ATTACHED : STR_PD_UNATTACHED);
    if (attached == 1U) {
        pd_parse_src_pdo(trig_addr);
    } else {
        g_pd_p1_extra_94fe = 0U;
        g_pd_p1_extra_94fc = 0U;
    }

    pd_clear_xfer_bufs();
    pd_stage_vendor_prefix();
    pd_write_trans_protocol(port_addr, PD_CMD_VENDOR_EN, g_pd_tx_buf, 3U);

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = 0x01U;
    g_pd_tx_buf[1] = 0x00U;
    g_pd_tx_buf[2] = 0x40U;
    g_pd_tx_buf[3] = 0x40U;
    g_pd_tx_buf[4] = 0x00U;
    g_pd_tx_buf[5] = 0x00U;
    pd_write_trans_protocol(port_addr, 0x08U, g_pd_tx_buf, 6U);

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = 0x01U;
    g_pd_tx_buf[1] = 0x00U;
    pd_write_trans_protocol(port_addr, 0x0eU, g_pd_tx_buf, 2U);
}

/* bank1:9e1c (43B) */
void pd_poll_ports_ce_d0(void)
{
    pd_trigger_interrupt_slave();
    pd_parse_src_pdo(PD_ADDR_PORT1);
    pd_parse_src_pdo(PD_ADDR_PORT2);

    pd_read_connector_status(PD_ADDR_PORT1);
    pd_read_rtk_status(PD_ADDR_PORT1);
    pd_ack_rtk_status(PD_ADDR_PORT1);

    pd_read_connector_status(PD_ADDR_PORT2);
    pd_read_rtk_status(PD_ADDR_PORT2);
    pd_ack_rtk_status(PD_ADDR_PORT2);
}

/* ==========================================================================
 * PART 4: Firmware Update Engine
 * ========================================================================== */

/* bank1:9f0d (247B); absorbs a540, a55d */
void pd_prog_flash_chunk(void) BANKED
{
    uint16_t cur_addr;
    uint8_t dlen;
    uint8_t cmd;
    uint8_t tries;
    uint8_t status;

    if (g_pd_fw_code_type != 1U) {
        return;
    }

    cur_addr = (uint16_t)(((uint16_t)g_pd_fw_rx_buf[2] << 8) | g_pd_fw_rx_buf[3]);
    dlen = g_pd_fw_rx_buf[4];

    ec_log_printf(1U, FMT_PD_PROG_CHUNK, g_pd_fw_rx_buf[0], cur_addr, dlen,
                  g_pd_fw_rx_buf[5], g_pd_fw_rx_buf[4U + dlen]);

    if ((g_pd_fw_rx_buf[0] & 0x7fU) == 0x04U) {
        cmd = (g_pd_fw_bank_id == 1U) ? PD_CMD_FLASH_WRITE_B0 : PD_CMD_FLASH_WRITE_B0_ALT;
    } else {
        cmd = (g_pd_fw_bank_id == 1U) ? PD_CMD_FLASH_WRITE_B1 : PD_CMD_FLASH_WRITE_B1_ALT;
    }

    for (tries = 0U; tries < 3U; tries++) {
        status = pd_write_trans_protocol(g_pd_fw_target_addr, cmd,
                                         &g_pd_fw_rx_buf[2], (uint8_t)(dlen + 3U));
        if (status == 1U) {
            return;
        }
        ec_log_printf(1U, FMT_PD_W_FLASH_FAIL, cur_addr, tries);
    }
}

/* bank1:a004 (549B); absorbs a229, a238, a245, a24d, a25d, a267, a2f8, a306,
 * a308, a324, a366, a41c, a469, a474, a517, a59d */
uint8_t pd_fw_update(uint8_t port_addr, uint8_t port_idx, uint8_t is_start) BANKED
{
    uint8_t status;
    uint8_t rlen;
    uint8_t i;
    uint8_t code_type;
    uint8_t bank_id;

    if (port_idx == 0U) {
        g_host_evt_suppress_a = 1U;
    } else {
        g_host_evt_suppress_b = 1U;
    }

    ec_log_printf(1U, FMT_PD_FW_UPD_STATE, port_addr, port_idx,
                  (is_start == 1U) ? STR_PD_START : STR_PD_STOP);

    if (is_start == 1U) {
        pd_clear_xfer_bufs();
        pd_stage_vendor_prefix();
        status = pd_write_trans_protocol(port_addr, PD_CMD_VENDOR_EN, g_pd_tx_buf, 3U);
        if (status != 1U) {
            ec_log_printf(1U, STR_PD_VENDOR_EN_FAIL);
            goto fail;
        }

        pd_clear_xfer_bufs();
        g_pd_tx_buf[2] = 0x14U;
        rlen = rPDTransProtocol(port_addr, PD_CMD_GET_IC_STATUS, g_pd_tx_buf, 3U);
        for (i = 0U; i < rlen; i++) {
            ec_log_printf(1U, FMT_PD_IC_STATUS_BYTE, rlen, i, g_pd_rx_buf[i]);
        }

        if (g_pd_rx_buf[0] != 0U && g_pd_rx_buf[0] != 1U) {
            ec_log_printf(1U, STR_PD_ERR_CODE_INFO);
            goto fail;
        }
        code_type = (g_pd_rx_buf[0] == 0U) ? 0U : 1U;

        if (g_pd_rx_buf[14] != 0x00U && g_pd_rx_buf[14] != 0x10U) {
            ec_log_printf(1U, STR_PD_ERR_BLANK_INFO);
            goto fail;
        }
        bank_id = (g_pd_rx_buf[14] == 0x00U) ? 0U : 1U;

        ec_log_printf(1U, FMT_PD_NOW_CODE_BANK,
                      (g_pd_rx_buf[0] == 0U) ? STR_PD_ROM : STR_PD_FLASH,
                      g_pd_rx_buf[0],
                      (uint8_t)(g_pd_rx_buf[14] >> 4),
                      g_pd_rx_buf[14]);

        pd_clear_xfer_bufs();
        pd_stage_vendor_prefix();
        g_pd_tx_buf[2] = 0x03U;
        status = pd_write_trans_protocol(port_addr, PD_CMD_VENDOR_EN, g_pd_tx_buf, 3U);
        if (status != 1U) {
            ec_log_printf(1U, STR_PD_FLASH_EN_FAIL);
            goto fail;
        }

        g_pd_fw_code_type = code_type;
        g_pd_fw_bank_id = bank_id;
        g_pd_fw_target_addr = port_addr;
        return 1U;
    }

    pd_clear_xfer_bufs();
    pd_stage_vendor_prefix();
    status = pd_write_trans_protocol(port_addr, PD_CMD_VENDOR_EN, g_pd_tx_buf, 3U);
    if (status != 1U) {
        ec_log_printf(1U, STR_PD_FLASH_DIS_FAIL);
        goto fail;
    }

    pd_clear_xfer_bufs();
    g_pd_tx_buf[0] = 0x01U;
    status = pd_write_trans_protocol(port_addr, PD_CMD_ISP_VALIDATE, g_pd_tx_buf, 1U);
    if (status != 1U) {
        ec_log_printf(1U, STR_PD_ISP_VAL_FAIL);
        goto fail;
    }

    pd_clear_xfer_bufs();
    pd_stage_vendor_prefix();
    status = pd_write_trans_protocol(port_addr, PD_CMD_RESET_BANK, g_pd_tx_buf, 3U);
    if (status != 1U) {
        ec_log_printf(1U, STR_PD_REBOOT_FAIL);
        goto fail;
    }

    for (i = 0U; i < PD_REBOOT_WAIT_ITERS; i++) {
        busy_wait_nop_loops(PD_REBOOT_POLL_DELAY);
        busy_wait_nop_loops(PD_REBOOT_POLL_DELAY);
        busy_wait_nop_loops(PD_REBOOT_POLL_DELAY);
    }

    pd_clear_xfer_bufs();
    g_pd_tx_buf[2] = 0x14U;
    rlen = rPDTransProtocol(port_addr, PD_CMD_GET_IC_STATUS, g_pd_tx_buf, 3U);
    for (i = 0U; i < rlen; i++) {
        ec_log_printf(1U, FMT_PD_IC_STATUS_BYTE, rlen, i, g_pd_rx_buf[i]);
    }

    ec_log_printf(1U, FMT_PD_NOW_RUNNING_BANK,
                  (uint8_t)(g_pd_rx_buf[14] >> 4),
                  g_pd_rx_buf[14]);

    pd_read_ic_status_and_ver(port_addr, port_idx);

    if (port_idx == 0U) {
        g_host_evt_suppress_a = 2U;
    } else {
        g_host_evt_suppress_b = 2U;
    }
    ec_log_printf(1U, STR_PD_FW_UPD_FINISH);
    return 1U;

fail:
    if (port_idx == 0U) {
        g_host_evt_suppress_a = 3U;
    } else {
        g_host_evt_suppress_b = 3U;
    }
    ec_log_printf(1U, STR_PD_FW_UPD_TERMINATE);
    return 0U;
}
