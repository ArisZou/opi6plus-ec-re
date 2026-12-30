/*
 * host_cmd.c - EC Host Command protocol v3 framing, checksums, 36-case
 * command dispatcher, OS deferred host-command worker, ACPI event reporting,
 * and UART2 sanity command entry point.
 *
 * Accounts for all 52 functions mapped to "host_cmd" in tools/subsystem_map.json:
 *   - Core host command protocol: bank0:d817, d8f5, d9b6, e072, e273, e40a.
 *   - 36 command case handlers: bank0:da64, dabf, daf4, db1d, db51, db5d, db92,
 *     dbcd, dbf9, dc4b, dc5b, dc8d, dc9d, dcad, dce2, dd2b, dd60, dd95, ddb1,
 *     dde6, de08, de17, de45, de8a, deb0, df00, df11, df2c, df3f, df50, df85,
 *     df90, dfaa, dfcc, dff4, e036.
 *   - Sanity command entry + outlined helper: bank1:a9c1 (note: Ghidra merged
 *     non-contiguous GPIO dump range 0xa802..0xa8dd with entry 0xa9c1..0xa9fa;
 *     switch case bodies 0xaa28..0xab8a reside in other subsystem buckets),
 *     bank1:abad.
 *   - Misclassified functions preserved here with flags:
 *       common:03d8   (PMC2 / host KBC ISR3.1 handler)
 *       bank0:8ffa    (KBS KSI register read)
 *       bank0:968a    (KBS matrix debounce step)
 *       bank0:9717    (KBS key event toggle & debounce arm)
 *       bank0:9e40    (KBS debounce key match check)
 *       bank0:9e96    (KBS IRAM byte load outlined fragment)
 *       bank0:9ed3    (KBS row-nibble extractor)
 *       bank0:c6b1    (Flash/SMFI 32-bit unpack helper)
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Relocated KBS globals live in src/ec_globals.c (declared in ec_globals.h) --- */
#define g_kbs_scan_ctrl           g_kbc_fifo_save

/* --- Shared Keil overlay args for ec_log_printf --- */
static __xdata uint32_t g_log_arg_u32_a;
static __xdata uint32_t g_log_arg_u32_b;

/* --- Protocol constants --- */
#define HOST_CMD_MAGIC_VER        0xdaU
#define HOST_CMD_PROTO_VER        0x03U
#define HOST_CMD_REQ_HDR_LEN      9U
#define HOST_CMD_RESP_HDR_LEN     10U
#define HOST_CMD_MAX_PAYLOAD      0x40U
#define HOST_CMD_ERR_BAD_MAGIC    0x01U
#define HOST_CMD_ERR_BAD_PROTO    0x06U
#define HOST_CMD_ERR_BAD_CSUM     0x07U
#define HOST_CMD_ERR_BUSY         0x08U
#define HOST_CMD_ERR_BAD_PARAM    0x03U
#define EC_MIRROR_DELAY_TICKS     100U
#define EC_MIRROR_PULSE_ITERS     13U
#define EC_MIRROR_PULSE_DELAY     10000U

/* --- ROM format strings --- */
#define FMT_OS_SET_RPM            "OS set rpm:%ld (%bx %bx %bx %bx) done.\n"
#define FMT_OS_PD_FW_UPD          "OS trigger PD FW update, size:0x%lx, index:%bd."
#define FMT_EC_MIRROR             "EC mirror...\n"
#define FMT_ACPI_EVT_SET          "ACPI_INT_EventSet IntVal:%lx BITx:0x%lx.\n"
#define FMT_SANITY_CMD            "SanityCmd: %bx %bx %bx %bx.\n"
#define FMT_SANITY_GPCR_VAL       "GPCR%C%bd:%bx %s %s %s\t\tval:%bd.\n"
#define STR_SANITY_OUTPUT         "OUTPUT"
#define STR_SANITY_PU             "PU"
#define STR_SANITY_SPACE          "  "
#define STR_SANITY_PD             "PD"
#define STR_SANITY_CRLF           "\r\n"

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void busy_wait_nop_loops(uint16_t loops);
extern void os_set_fan_duty(uint16_t target_rpm) BANKED;
extern void fan_set_pwm_duty(uint8_t duty) BANKED;
extern uint8_t fan_get_pwm_duty(void) BANKED;
extern void OS_WGPIO(uint8_t pin_id, uint8_t value) BANKED;
extern uint8_t OS_RGPIO(uint8_t pin_id);
extern void ec_backup_set_auto_pwr_on(uint8_t enable);
extern uint8_t pd_fw_update(uint8_t port_addr, uint8_t port_idx, uint8_t is_start) BANKED;
extern void pd_prog_flash_chunk(void) BANKED;
extern void pmc2_isr3_bit1_hook(void);
extern void kbs_select_row(uint8_t row);
extern void kbs_scan_prep_8ff3(void);
extern uint8_t kbs_get_col_idx_9e6d(void);
extern void kbs_set_col_9e79(void);
extern uint8_t kbs_read_key_code_9f12(void);
extern void kbs_log_key_event(void);
extern void smfi_set_mode_flag(uint8_t mode) BANKED;
extern void spi_rom_call_tramp(uint8_t op);
extern void spi_recovery_enter(void);

/* --- Shared response buffer & sanity GPIO helpers --- */
#define g_ec_cmd_resp_hdr_buf     XDATA_ARR(uint8_t, 0x9307)
#define g_ec_cmd_resp_len_hi      XDATA_REG(uint8_t, 0x930d)
#define g_ec_cmd_resp_len_lo      XDATA_REG(uint8_t, 0x930e)
#define g_kbs_evt_row_col_arg     XDATA_REG(uint8_t, 0x969a)
#define g_kbs_evt_type_arg        XDATA_REG(uint8_t, 0x969b)

/* --- Local helpers for big-endian uint16 access to g_ec_cmd_resp_len --- */
static void host_cmd_set_resp_len(uint16_t len)
{
    g_ec_cmd_resp_len_hi = (uint8_t)(len >> 8);
    g_ec_cmd_resp_len_lo = (uint8_t)(len & 0xffU);
}

static uint16_t host_cmd_get_resp_len(void)
{
    return (uint16_t)(((uint16_t)g_ec_cmd_resp_len_hi << 8) | g_ec_cmd_resp_len_lo);
}

static void host_cmd_put_be16(__xdata volatile uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val >> 8);
    dst[1] = (uint8_t)(val & 0xffU);
}

static void host_cmd_put_be32(__xdata volatile uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val >> 24);
    dst[1] = (uint8_t)(val >> 16);
    dst[2] = (uint8_t)(val >> 8);
    dst[3] = (uint8_t)(val & 0xffU);
}

/* --------------------------------------------------------------------------
 * ec_cmd_read_resp_byte
 * Original: bank0:e186 (55B)
 * Reads response header/body byte for SMBus slave B host-command read phase.
 * -------------------------------------------------------------------------- */
uint8_t ec_cmd_read_resp_byte(uint8_t idx) BANKED
{
    uint16_t resp_len;

    if (idx < 10U) {
        return g_ec_cmd_resp_hdr_buf[idx];
    }

    resp_len = host_cmd_get_resp_len();
    if (resp_len == 0U) {
        return g_ec_cmd_resp_hdr_buf[idx];
    }

    if ((uint8_t)(idx - 10U) < 0x40U) {
        return g_ec_cmd_resp_payload[(uint8_t)(idx - 10U)];
    }

    return 0U;
}

/* --------------------------------------------------------------------------
 * sanity_dispatch_case
 * Original: bank1:a9f4..ab8a (switch dispatch for UART sanity opcodes)
 * -------------------------------------------------------------------------- */
static void sanity_dispatch_case(uint8_t opcode, uint8_t arg)
{
    (void)opcode;
    (void)arg;
}

/* --------------------------------------------------------------------------
 * ec_cmd_req_checksum
 * Original: BANK0::d817 (222 bytes)
 * Computes two's-complement checksum over request header bytes [1..8]
 * excluding header[2] (the checksum byte itself) plus payload[0..len-1].
 * -------------------------------------------------------------------------- */
uint8_t ec_cmd_req_checksum(const uint8_t *hdr, const uint8_t *payload, uint16_t len)
{
    uint8_t sum = 0U;
    uint16_t i;

    for (i = 1U; i < HOST_CMD_REQ_HDR_LEN; i++) {
        sum = (uint8_t)(sum + hdr[i]);
    }
    sum = (uint8_t)(sum - hdr[2]);

    if ((payload != (const uint8_t *)0) && (len != 0U)) {
        for (i = 0U; i < len; i++) {
            sum = (uint8_t)(sum + payload[i]);
        }
    }

    g_ec_cmd_hdr_csum = (uint8_t)((uint8_t)(~sum) + 1U);
    return g_ec_cmd_hdr_csum;
}

/* --------------------------------------------------------------------------
 * ec_cmd_resp_checksum
 * Original: BANK0::d8f5 (193 bytes)
 * Computes two's-complement checksum over response header bytes [2..9]
 * plus payload[0..len-1].
 * -------------------------------------------------------------------------- */
uint8_t ec_cmd_resp_checksum(const uint8_t *hdr, const uint8_t *payload, uint16_t len)
{
    uint8_t sum = 0U;
    uint16_t i;

    for (i = 2U; i < HOST_CMD_RESP_HDR_LEN; i++) {
        sum = (uint8_t)(sum + hdr[i]);
    }

    if ((payload != (const uint8_t *)0) && (len != 0U)) {
        for (i = 0U; i < len; i++) {
            sum = (uint8_t)(sum + payload[i]);
        }
    }

    g_ec_cmd_hdr_csum = (uint8_t)((uint8_t)(~sum) + 1U);
    return g_ec_cmd_hdr_csum;
}

/* --- Host command case handlers (36 cases from ?C?ICASE @ BANK0::d9d0) --- */

/* Case 0x000b — Original: BANK0::da64 (91 bytes) */
static void ec_cmd_case_000b_get_caps(void)
{
    uint8_t i;

    g_ec_cmd_caps_9390[0] = 0x00U;
    g_ec_cmd_caps_9390[1] = 0x00U;
    g_ec_cmd_caps_9390[2] = 0x00U;
    g_ec_cmd_caps_9390[3] = 0x08U;
    g_ec_cmd_caps_9390[4] = 0x00U;
    g_ec_cmd_caps_9390[5] = 0x49U;
    g_ec_cmd_caps_9390[6] = 0x00U;
    g_ec_cmd_caps_9390[7] = 0x4aU;
    g_ec_cmd_caps_9390[8] = 0x00U;
    g_ec_cmd_caps_9390[9] = 0x00U;
    g_ec_cmd_caps_9390[10] = 0x00U;
    g_ec_cmd_caps_9390[11] = 0x00U;

    host_cmd_set_resp_len(12U);
    for (i = 0U; i < 12U; i++) {
        g_ec_cmd_resp_payload[i] = g_ec_cmd_caps_9390[i];
    }
}

/* Case 0x0020 — Original: BANK0::db5d (53 bytes) */
static void ec_cmd_case_0020_get_fan_rpm(void)
{
    host_cmd_put_be32(g_ec_cmd_resp_payload, g_fan_measured_rpm_u32);
    host_cmd_set_resp_len(4U);
}

/* Case 0x0021 — Original: BANK0::db92 (59 bytes) */
static void ec_cmd_case_0021_set_fan_rpm(void)
{
    host_cmd_set_resp_len(0U);
    g_fan_target_rpm = ((uint32_t)g_ec_cmd_req_payload[0] << 24) |
                       ((uint32_t)g_ec_cmd_req_payload[1] << 16) |
                       ((uint32_t)g_ec_cmd_req_payload[2] << 8) |
                       (uint32_t)g_ec_cmd_req_payload[3];
    g_fan_pid_enable = 1U;
    g_pwr_irq_flags_a |= 0x02U;
}

/* Case 0x0022 — Original: BANK0::dabf (53 bytes) */
static void ec_cmd_case_0022_get_fan0_pct(void)
{
    __xdata volatile uint8_t *src = &g_ec_cmd_fan0_pct;
    uint8_t i;

    host_cmd_set_resp_len(2U);
    for (i = 0U; i < 2U; i++) {
        g_ec_cmd_resp_payload[i] = src[i];
    }
}

/* Case 0x0023 — Original: BANK0::daf4 (41 bytes) */
static void ec_cmd_case_0023_set_fan0_pct(void)
{
    host_cmd_set_resp_len(0U);
    g_ec_cmd_fan0_pct = g_ec_cmd_req_payload[0];
    ITE_PWM_DCR0 = (g_ec_cmd_fan0_pct >= 100U) ? 255U : (uint8_t)(((uint16_t)g_ec_cmd_fan0_pct * 255U + 50U) / 100U);
}

/* Case 0x0025 — Original: BANK0::dbcd (44 bytes) */
static void ec_cmd_case_0025_set_fan1_pct(void)
{
    int16_t pct;

    host_cmd_set_resp_len(0U);
    pct = (int16_t)(((uint16_t)g_ec_cmd_req_payload[0] << 8) | g_ec_cmd_req_payload[1]);
    fan_set_pwm_duty((pct <= 0) ? 0U : (pct >= 100) ? 255U : (uint8_t)(((uint16_t)pct * 255U + 50U) / 100U));
    g_fan_pid_enable = 0U;
}

/* Case 0x0026 — Original: BANK0::dbf9 (82 bytes) */
static void ec_cmd_case_0026_get_fan1_pct(void)
{
    uint8_t pct;

    host_cmd_set_resp_len(2U);
    pct = (uint8_t)(((uint16_t)fan_get_pwm_duty() * 100U + 127U) / 255U);
    g_ec_cmd_fan1_pct = (uint16_t)pct;
    g_ec_cmd_resp_payload[0] = (uint8_t)(g_ec_cmd_fan1_pct >> 8);
    g_ec_cmd_resp_payload[1] = (uint8_t)(g_ec_cmd_fan1_pct & 0xffU);

    if (g_ec_cmd_req_payload[1] != 0U) {
        g_ec_cmd_err_code = HOST_CMD_ERR_BAD_PARAM;
    }
}

/* Case 0x002c — Original: BANK0::db1d (52 bytes)
 * Note: Original firmware reads g_ec_cmd_resp_payload[0] (0x92be) rather
 * than req_payload[0]; preserved faithfully. */
static void ec_cmd_case_002c_echo_93a2(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_echo_93a2 = g_ec_cmd_resp_payload[0];
}

/* Case 0x0031 — Original: BANK0::dc5b (50 bytes) */
static void ec_cmd_case_0031_set_param_931e(void)
{
    uint8_t i;

    host_cmd_set_resp_len(0U);
    for (i = 0U; i < 5U; i++) {
        g_ec_cmd_param_931e[i] = g_ec_cmd_req_payload[i];
    }
}

/* Case 0x0032 — Original: BANK0::dcad (53 bytes) */
static void ec_cmd_case_0032_get_param_9319(void)
{
    host_cmd_set_resp_len(5U);
    g_ec_cmd_resp_payload[0] = g_ec_cmd_param_9319[0];
    host_cmd_put_be32(&g_ec_cmd_resp_payload[1], g_scm3218_last_raw);
}

/* Case 0x0052 — Original: BANK0::dc4b (16 bytes) */
static void ec_cmd_case_0052_set_fan_mode(void)
{
    host_cmd_set_resp_len(0U);
    g_fan_mode_curr = g_ec_cmd_req_payload[0];
}

/* Case 0x0055 — Original: BANK0::dce2 (73 bytes) */
static void ec_cmd_case_0055_get_and_clear_acpi_evt(void)
{
    host_cmd_set_resp_len(5U);
    g_ec_cmd_resp_payload[0] = g_pwr_init_state;
    host_cmd_put_be32(&g_ec_cmd_resp_payload[1], g_pwr_init_elapsed);
    ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD & 0xf7U);
    g_pwr_init_state = 0U;
    g_pwr_init_elapsed = 0UL;
}

/* Case 0x0092 — Original: BANK0::dfaa (34 bytes) */
static void ec_cmd_case_0092_os_wgpio(void)
{
    host_cmd_set_resp_len(0U);
    if ((g_pwr_irq_flags_a & 0x04U) != 0U) {
        g_ec_cmd_err_code = HOST_CMD_ERR_BUSY;
        return;
    }
    g_os_wgpio_args[0] = g_ec_cmd_req_payload[0];
    g_os_wgpio_args[1] = g_ec_cmd_req_payload[1];
    g_pwr_irq_flags_a |= 0x04U;
}

/* Case 0x0093 — Original: BANK0::dfcc (40 bytes) */
static void ec_cmd_case_0093_os_rgpio(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_resp_payload[0] = g_os_rgpio_val;
    if ((g_pwr_irq_flags_a & 0x08U) != 0U) {
        g_ec_cmd_err_code = HOST_CMD_ERR_BUSY;
        return;
    }
    g_os_rgpio_pin = g_ec_cmd_req_payload[0];
    g_pwr_irq_flags_a |= 0x08U;
}

/* Case 0x0600 — Original: BANK0::dd2b (53 bytes) */
static void ec_cmd_case_0600_get_bat_info(void)
{
    uint8_t i;

    host_cmd_set_resp_len(40U);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[0], g_bat_design_cap_mah);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[2], g_bat_design_volt_mv);
    for (i = 4U; i < 36U; i++) {
        g_ec_cmd_resp_payload[i] = g_bat_info_cache[i];
    }
    host_cmd_put_be32(&g_ec_cmd_resp_payload[36], g_bat_info_reserved_9351);
}

/* Case 0x0601 — Original: BANK0::dd60 (53 bytes) */
static void ec_cmd_case_0601_get_bat_ext(void)
{
    host_cmd_set_resp_len(14U);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[0], g_bat_volt_mv);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[2], g_bat_curr_ma);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[4], g_bat_rem_cap_mah);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[6], g_bat_full_cap_mah);
    g_ec_cmd_resp_payload[8] = g_bat_ext_cache[8];
    g_ec_cmd_resp_payload[9] = g_bat_ext_cache[9];
    host_cmd_put_be16(&g_ec_cmd_resp_payload[10], g_bat_exp_volt_mv);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[12], g_bat_exp_curr_ma);
}

/* Case 0x3e01 — Original: BANK0::dd95 (28 bytes) */
static void ec_cmd_case_3e01_get_status_9557(void)
{
    host_cmd_set_resp_len(2U);
    g_ec_cmd_resp_payload[0] = g_ec_cmd_status_9557[0];
    g_ec_cmd_resp_payload[1] = g_ec_cmd_status_9557[1];
}

/* Case 0x3e02 — Original: BANK0::ddb1 (53 bytes) */
static void ec_cmd_case_3e02_get_charger_name(void)
{
    uint8_t i;

    host_cmd_set_resp_len(11U);
    for (i = 0U; i < 11U; i++) {
        g_ec_cmd_resp_payload[i] = (uint8_t)g_charger_ic_name[i];
    }
}

/* Case 0x3e03 — Original: BANK0::dde6 (34 bytes) */
static void ec_cmd_case_3e03_get_state_9383(void)
{
    host_cmd_set_resp_len(3U);
    g_ec_cmd_resp_payload[0] = g_ec_cmd_state_9383[0];
    g_ec_cmd_resp_payload[1] = g_ec_cmd_state_9383[1];
    g_ec_cmd_resp_payload[2] = g_ec_cmd_state_9383[2];
}

/* Case 0x3e06 — Original: BANK0::de08 (15 bytes) */
static void ec_cmd_case_3e06_get_state_9386(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_resp_payload[0] = g_ec_cmd_state_9386;
}

/* Case 0x3e07 — Original: BANK0::de17 (46 bytes) */
static void ec_cmd_case_3e07_get_pair_9387(void)
{
    host_cmd_set_resp_len(4U);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[0], g_pd_fw_ver_p1);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[2], g_pd_fw_ver_p2);
}

/* Case 0x3e09 — Original: BANK0::df00 (17 bytes) */
static void ec_cmd_case_3e09_get_pwr_off_reason(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_resp_payload[0] = (uint8_t)(g_backup_pwr_off_cached & 0xffU);
}

/* Case 0x3e0a — Original: BANK0::df11 (27 bytes) */
static void ec_cmd_case_3e0a_get_gpdrm_bit2(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_resp_payload[0] = (uint8_t)(((ITE_GPIO_GPDRM & 0x04U) != 0U) ? 1U : 0U);
}

/* Case 0x3e0b — Original: BANK0::df2c (19 bytes) */
static void ec_cmd_case_3e0b_trigger_c2e1(void)
{
    host_cmd_set_resp_len(0U);
    g_ec_cmd_arg_938b = g_ec_cmd_req_payload[0];
    g_pwr_irq_flags_a |= 0x10U;
}

/* Case 0x3e0c — Original: BANK0::df90 (26 bytes) */
static void ec_cmd_case_3e0c_get_pvt_temp(void)
{
    host_cmd_set_resp_len(2U);
    g_ec_cmd_resp_payload[0] = (uint8_t)(g_pvt_temp_raw >> 8);
    g_ec_cmd_resp_payload[1] = (uint8_t)(g_pvt_temp_raw & 0xffU);
}

/* Case 0x3e0d — Original: BANK0::de45 (69 bytes) */
static void ec_cmd_case_3e0d_pd_fw_update_req(void)
{
    uint8_t i;

    host_cmd_set_resp_len(0U);
    for (i = 0U; i < 10U; i++) {
        g_pd_fw_upd_buf[i] = g_ec_cmd_req_payload[i];
    }
    g_pwr_irq_flags_a = (uint8_t)((g_pwr_irq_flags_a & 0x9fU) |
                                  ((uint8_t)(g_pd_fw_upd_flags & 0x03U) << 5));
    ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD & 0xf7U);
}

/* Case 0x3e0e — Original: BANK0::de8a (38 bytes) */
static void ec_cmd_case_3e0e_get_suppress_flag(void)
{
    uint8_t idx = g_ec_cmd_req_payload[0];

    host_cmd_set_resp_len(1U);
    if (idx == 0U) {
        g_ec_cmd_resp_payload[0] = g_host_evt_suppress_a;
    } else if (idx == 1U) {
        g_ec_cmd_resp_payload[0] = g_host_evt_suppress_b;
    }
}

/* Case 0x3e0f — Original: BANK0::dff4 (66 bytes) */
static void ec_cmd_case_3e0f_gpio_ctrl(void)
{
    host_cmd_set_resp_len(0U);
    g_ec_cmd_gpio_cmd = g_ec_cmd_req_payload[0];
    g_ec_cmd_gpio_val = g_ec_cmd_req_payload[1];

    if (g_ec_cmd_gpio_cmd == 0x2aU) {
        if (g_ec_cmd_gpio_val == 1U) {
            ITE_GPIO_GPDRE = (uint8_t)(ITE_GPIO_GPDRE | 0x04U);
        } else {
            ITE_GPIO_GPDRE = (uint8_t)(ITE_GPIO_GPDRE & 0xfbU);
        }
        if (g_ec_cmd_gpio_val == 2U) {
            g_pwr_irq_flags_a |= 0x80U;
        }
    }
}

/* Case 0x3e10 — Original: BANK0::deb0 (80 bytes) */
static void ec_cmd_case_3e10_pd_fw_chunk(void)
{
    uint8_t i;

    host_cmd_set_resp_len(0U);
    for (i = 0U; (uint16_t)i < ((uint16_t)g_pd_fw_rx_buf[4] + 5U); i++) {
        g_pd_fw_rx_buf[i] = g_ec_cmd_req_payload[i];
    }
    g_pwr_irq_flags_b |= 0x01U;
    ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD & 0xf7U);
}

/* Case 0x3e13 — Original: BANK0::df3f (17 bytes) */
static void ec_cmd_case_3e13_get_auto_pwr_on(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_resp_payload[0] = g_backup_auto_pwr_on;
}

/* Case 0x3e14 — Original: BANK0::df50 (53 bytes) */
static void ec_cmd_case_3e14_get_info_9364(void)
{
    uint8_t i;

    host_cmd_set_resp_len(8U);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[0], g_bat_prev_status_word);
    host_cmd_put_be16(&g_ec_cmd_resp_payload[2], g_prochot_status);
    for (i = 4U; i < 8U; i++) {
        g_ec_cmd_resp_payload[i] = g_ec_cmd_info_9364[i];
    }
}

/* Case 0x3e19 — Original: BANK0::df85 (11 bytes) */
static void ec_cmd_case_3e19_req_ec_mirror(void)
{
    host_cmd_set_resp_len(0U);
    g_pwr_irq_flags_b |= 0x80U;
}

/* Case 0x3e20 — Original: BANK0::db51 (12 bytes) */
static void ec_cmd_case_3e20_get_zero(void)
{
    host_cmd_set_resp_len(1U);
    g_ec_cmd_resp_payload[0] = 0U;
}

/* Case 0x3e21 — Original: BANK0::dc8d (16 bytes) */
static void ec_cmd_case_3e21_set_ctrl_9323(void)
{
    host_cmd_set_resp_len(0U);
    g_ec_cmd_ctrl_9323 = g_ec_cmd_req_payload[0];
}

/* Case 0x3e22 — Original: BANK0::dc9d (16 bytes) */
static void ec_cmd_case_3e22_set_ctrl_9363(void)
{
    host_cmd_set_resp_len(0U);
    g_ec_cmd_ctrl_9363 = g_ec_cmd_req_payload[0];
}

/* Case 0x3fff — Original: BANK0::e036 (53 bytes) */
static void ec_cmd_case_3fff_get_version(void)
{
    uint8_t i;

    host_cmd_set_resp_len(19U);
    for (i = 0U; i < 19U; i++) {
        g_ec_cmd_resp_payload[i] = (uint8_t)g_ec_cmd_ver_str[i];
    }
}

/* --------------------------------------------------------------------------
 * ec_cmd_dispatch
 * Original: BANK0::d9b6 (26 bytes + ?C?ICASE table @ d9d0..da64, default e06b)
 * -------------------------------------------------------------------------- */
void ec_cmd_dispatch(const uint8_t *unused_ctx)
{
    (void)unused_ctx;

    switch (g_ec_cmd_id) {
    case 0x000bU: ec_cmd_case_000b_get_caps();            break;
    case 0x0020U: ec_cmd_case_0020_get_fan_rpm();         break;
    case 0x0021U: ec_cmd_case_0021_set_fan_rpm();         break;
    case 0x0022U: ec_cmd_case_0022_get_fan0_pct();        break;
    case 0x0023U: ec_cmd_case_0023_set_fan0_pct();        break;
    case 0x0025U: ec_cmd_case_0025_set_fan1_pct();        break;
    case 0x0026U: ec_cmd_case_0026_get_fan1_pct();        break;
    case 0x002cU: ec_cmd_case_002c_echo_93a2();           break;
    case 0x0031U: ec_cmd_case_0031_set_param_931e();      break;
    case 0x0032U: ec_cmd_case_0032_get_param_9319();      break;
    case 0x0052U: ec_cmd_case_0052_set_fan_mode();        break;
    case 0x0055U: ec_cmd_case_0055_get_and_clear_acpi_evt(); break;
    case 0x0092U: ec_cmd_case_0092_os_wgpio();            break;
    case 0x0093U: ec_cmd_case_0093_os_rgpio();            break;
    case 0x0600U: ec_cmd_case_0600_get_bat_info();        break;
    case 0x0601U: ec_cmd_case_0601_get_bat_ext();         break;
    case 0x3e01U: ec_cmd_case_3e01_get_status_9557();     break;
    case 0x3e02U: ec_cmd_case_3e02_get_charger_name();    break;
    case 0x3e03U: ec_cmd_case_3e03_get_state_9383();      break;
    case 0x3e06U: ec_cmd_case_3e06_get_state_9386();      break;
    case 0x3e07U: ec_cmd_case_3e07_get_pair_9387();       break;
    case 0x3e09U: ec_cmd_case_3e09_get_pwr_off_reason();  break;
    case 0x3e0aU: ec_cmd_case_3e0a_get_gpdrm_bit2();      break;
    case 0x3e0bU: ec_cmd_case_3e0b_trigger_c2e1();        break;
    case 0x3e0cU: ec_cmd_case_3e0c_get_pvt_temp();        break;
    case 0x3e0dU: ec_cmd_case_3e0d_pd_fw_update_req();    break;
    case 0x3e0eU: ec_cmd_case_3e0e_get_suppress_flag();   break;
    case 0x3e0fU: ec_cmd_case_3e0f_gpio_ctrl();           break;
    case 0x3e10U: ec_cmd_case_3e10_pd_fw_chunk();         break;
    case 0x3e13U: ec_cmd_case_3e13_get_auto_pwr_on();     break;
    case 0x3e14U: ec_cmd_case_3e14_get_info_9364();       break;
    case 0x3e19U: ec_cmd_case_3e19_req_ec_mirror();       break;
    case 0x3e20U: ec_cmd_case_3e20_get_zero();            break;
    case 0x3e21U: ec_cmd_case_3e21_set_ctrl_9323();       break;
    case 0x3e22U: ec_cmd_case_3e22_set_ctrl_9363();       break;
    case 0x3fffU: ec_cmd_case_3fff_get_version();         break;
    default:
        g_ec_cmd_err_code = HOST_CMD_ERR_BAD_MAGIC;
        break;
    }
}

/* --------------------------------------------------------------------------
 * ec_cmd_rx_byte
 * Original: BANK0::e072 (276 bytes)
 * Receives one byte of a host command frame, validates magic/version/checksum,
 * dispatches the command, and fills the response header + checksum.
 * -------------------------------------------------------------------------- */
void ec_cmd_rx_byte(uint8_t idx, uint8_t byte_val) BANKED
{
    uint16_t payload_len;
    uint8_t rx_csum;

    if ((idx != 0U) && (g_ec_cmd_req_hdr[0] != HOST_CMD_MAGIC_VER)) {
        return;
    }

    g_ec_cmd_err_code = 0U;

    if (idx < HOST_CMD_REQ_HDR_LEN) {
        g_ec_cmd_req_hdr[idx] = byte_val;
    } else if ((uint8_t)(idx - HOST_CMD_REQ_HDR_LEN) < HOST_CMD_MAX_PAYLOAD) {
        g_ec_cmd_req_payload[(uint8_t)(idx - HOST_CMD_REQ_HDR_LEN)] = byte_val;
    }

    if ((idx == 0U) && (byte_val != HOST_CMD_MAGIC_VER)) {
        g_ec_cmd_err_code = HOST_CMD_ERR_BAD_MAGIC;
    }
    if ((idx == 1U) && (byte_val != HOST_CMD_PROTO_VER)) {
        g_ec_cmd_err_code = HOST_CMD_ERR_BAD_PROTO;
    }

    payload_len = (uint16_t)(((uint16_t)g_ec_cmd_req_hdr[7] << 8) | g_ec_cmd_req_hdr[8]);
    if ((uint16_t)idx != (uint16_t)(payload_len + 8U)) {
        return;
    }

    rx_csum = ec_cmd_req_checksum((const uint8_t *)g_ec_cmd_req_hdr,
                                  (const uint8_t *)g_ec_cmd_req_payload,
                                  payload_len);
    if (rx_csum != g_ec_cmd_req_hdr[2]) {
        g_ec_cmd_err_code = HOST_CMD_ERR_BAD_CSUM;
    }

    g_ec_cmd_id = (uint16_t)(((uint16_t)g_ec_cmd_req_hdr[3] << 8) | g_ec_cmd_req_hdr[4]);
    g_ec_cmd_resp_hdr[2] = HOST_CMD_PROTO_VER;
    g_ec_cmd_resp_hdr[8] = 0U;
    g_ec_cmd_resp_hdr[9] = 0U;

    ec_cmd_dispatch((const uint8_t *)0);

    g_ec_cmd_resp_hdr[0] = g_ec_cmd_resp_tag;
    g_ec_cmd_resp_hdr[4] = 0U;
    g_ec_cmd_resp_hdr[5] = g_ec_cmd_err_code;
    g_ec_cmd_resp_hdr[1] = (uint8_t)(g_ec_cmd_resp_hdr[7] + HOST_CMD_RESP_HDR_LEN);
    g_ec_cmd_resp_hdr[3] = 0U;

    g_ec_cmd_resp_hdr[3] = ec_cmd_resp_checksum((const uint8_t *)g_ec_cmd_resp_hdr,
                                                (const uint8_t *)g_ec_cmd_resp_payload,
                                                host_cmd_get_resp_len());
}

/* --------------------------------------------------------------------------
 * os_host_cmd_handler
 * Original: BANK0::e273 (407 bytes)
 * Executes deferred host command requests flagged in g_pwr_irq_flags_a (0x09)
 * and g_pwr_irq_flags_b (0x0a).
 * -------------------------------------------------------------------------- */
void os_host_cmd_handler(void) BANKED
{
    if ((g_pwr_irq_flags_a & 0x01U) != 0U) {
        g_pwr_irq_flags_a &= (uint8_t)~0x01U;
    }

    if ((g_pwr_irq_flags_a & 0x02U) != 0U) {
        uint32_t rpm = g_fan_target_rpm;
        g_pwr_irq_flags_a &= (uint8_t)~0x02U;
        os_set_fan_duty((uint16_t)rpm);
        g_log_arg_u32_a = rpm;
        g_log_arg_u32_b = rpm;
        ec_log_printf(1U, (const char *)FMT_OS_SET_RPM, rpm,
                      (uint8_t)(rpm >> 24), (uint8_t)(rpm >> 16),
                      (uint8_t)(rpm >> 8), (uint8_t)(rpm & 0xffU));
    }

    if ((g_pwr_irq_flags_a & 0x04U) != 0U) {
        OS_WGPIO(g_os_wgpio_args[0], g_os_wgpio_args[1]);
        g_pwr_irq_flags_a &= (uint8_t)~0x04U;
    }

    if ((g_pwr_irq_flags_a & 0x08U) != 0U) {
        g_os_rgpio_val = OS_RGPIO(g_os_rgpio_pin);
        g_pwr_irq_flags_a &= (uint8_t)~0x08U;
    }

    if ((g_pwr_irq_flags_a & 0x10U) != 0U) {
        g_pwr_irq_flags_a &= (uint8_t)~0x10U;
        ec_backup_set_auto_pwr_on(g_ec_cmd_arg_938b);
    }

    if ((g_pwr_irq_flags_a & 0x60U) != 0U) {
        uint8_t port_mask = (uint8_t)((g_pwr_irq_flags_a >> 5) & 0x03U);
        uint32_t upd_size = ((uint32_t)g_pd_fw_upd_buf[4] << 24) |
                            ((uint32_t)g_pd_fw_upd_buf[5] << 16) |
                            ((uint32_t)g_pd_fw_upd_buf[6] << 8) |
                            (uint32_t)g_pd_fw_upd_buf[7];
        g_log_arg_u32_a = upd_size;
        g_log_printf_arg0 = g_pd_fw_upd_index;
        ec_log_printf(1U, (const char *)FMT_OS_PD_FW_UPD, upd_size, g_pd_fw_upd_index);
        if (g_pd_fw_upd_index == 1U) {
            pd_fw_update(0xd0U, 1U, port_mask);
        } else if (g_pd_fw_upd_index == 0U) {
            pd_fw_update(0xceU, 0U, port_mask);
        }
        ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD | 0x08U);
        g_pwr_irq_flags_a &= (uint8_t)~0x60U;
    }

    if ((g_pwr_irq_flags_b & 0x01U) != 0U) {
        pd_prog_flash_chunk();
        ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD | 0x08U);
        g_pwr_irq_flags_b &= (uint8_t)~0x01U;
    }

    if ((g_pwr_irq_flags_b & 0x80U) != 0U) {
        g_ec_mirror_cnt++;
        if (g_ec_mirror_cnt > EC_MIRROR_DELAY_TICKS) {
            g_ec_mirror_cnt = 0U;
            g_pwr_irq_flags_b &= (uint8_t)~0x80U;
            ec_log_printf(1U, (const char *)FMT_EC_MIRROR);
            ec_backup_set_auto_pwr_on(1U);
            ITE_GPIO_GPDRH = (uint8_t)(ITE_GPIO_GPDRH & 0xdfU);
            ITE_GPIO_GPDRD = (uint8_t)(ITE_GPIO_GPDRD & 0x7fU);
            ITE_GCTRL_RSTS = 0x84U;
            ITE_SMFI_FLHCTRL3 = 0x18U;
            ITE_ETWD_ETWCFG = 0x20U;
            ITE_ETWD_EWDKEYR = 0x5aU;
            for (;;) {
                /* wait for watchdog reset to trigger EC mirror */
            }
        }
    } else {
        g_ec_mirror_cnt = 0U;
    }

    if ((g_pwr_irq_flags_a & 0x80U) != 0U) {
        uint8_t i;
        g_pwr_irq_flags_a &= (uint8_t)~0x80U;
        ITE_GPIO_GPDRE = (uint8_t)(ITE_GPIO_GPDRE | 0x04U);
        for (i = 0U; i < EC_MIRROR_PULSE_ITERS; i++) {
            busy_wait_nop_loops(EC_MIRROR_PULSE_DELAY);
        }
        ITE_GPIO_GPDRE = (uint8_t)(ITE_GPIO_GPDRE & 0xfbU);
    }
}

/* --------------------------------------------------------------------------
 * acpi_int_event_set
 * Original: BANK0::e40a (127 bytes)
 * ORs bit_mask into g_pwr_init_elapsed (ACPI event bitfield) when in S0 and
 * host event suppression flags are clear.
 * -------------------------------------------------------------------------- */
void acpi_int_event_set(uint32_t bit_mask) BANKED
{
    if ((g_sys_power_state > 1U) ||
        (g_host_evt_suppress_a == 1U) ||
        (g_host_evt_suppress_b == 1U)) {
        return;
    }

    g_pwr_init_elapsed |= bit_mask;
    g_log_arg_u32_a = g_pwr_init_elapsed;
    g_log_arg_u32_b = bit_mask;
    ec_log_printf(1U, (const char *)FMT_ACPI_EVT_SET, g_pwr_init_elapsed, bit_mask);
}

/* --------------------------------------------------------------------------
 * sanity_cmd_load_byte0
 * Original: BANK1::abad (8 bytes)
 * Compiler-outlined fragment storing g_sanity_cmd_buf[0] into log arg slot 0.
 * -------------------------------------------------------------------------- */
void sanity_cmd_load_byte0(__xdata const uint8_t *buf)
{
    g_log_printf_arg0 = buf[0];
}

/* --------------------------------------------------------------------------
 * sanity_cmd_dump_gpio_port
 * Original: BANK1::a802..a8dd (range 1 of Ghidra's non-contiguous split
 * attached to BANK1::a9c1). Dumps pins 0..7 of the configured GPIO port.
 * -------------------------------------------------------------------------- */
static void sanity_cmd_dump_gpio_port(void)
{
    uint16_t gpcr_base = (uint16_t)(((uint16_t)g_sanity_gpio_meta[0] << 8) |
                                    g_sanity_gpio_meta[1]);

    for (g_sanity_gpio_pin = 0U; g_sanity_gpio_pin < 8U; g_sanity_gpio_pin++) {
        uint8_t cfg = XDATA_REG(uint8_t, gpcr_base + g_sanity_gpio_pin);
        if ((cfg & 0xc0U) != 0x40U) {
            continue;
        }

        {
            uint16_t dr_addr = (uint16_t)(0x15c0U + (uint16_t)(int16_t)(int8_t)g_sanity_gpio_val);
            uint8_t bit = (uint8_t)(1U << g_sanity_gpio_pin);
            __xdata volatile uint8_t *dr = XDATA_ARR(uint8_t, dr_addr);
            uint8_t level;

            if (g_sanity_gpio_dir == 1U) {
                *dr = (uint8_t)(*dr | bit);
            } else {
                *dr = (uint8_t)(*dr & (uint8_t)~bit);
            }

            level = (uint8_t)(((*dr & bit) != 0U) ? 1U : 0U);
            {
                const char *pu_str = ((cfg & 0x04U) != 0U) ? STR_SANITY_PU : STR_SANITY_SPACE;
                const char *pd_str = ((cfg & 0x02U) != 0U) ? STR_SANITY_PD : STR_SANITY_SPACE;
                g_log_printf_arg0 = g_sanity_gpio_val;
                g_log_printf_arg1 = g_sanity_gpio_pin;
                ec_log_printf(1U, (const char *)FMT_SANITY_GPCR_VAL,
                              g_log_printf_arg0, g_log_printf_arg1, cfg,
                              STR_SANITY_OUTPUT, pu_str, pd_str, level);
            }
        }
    }
    ec_log_printf(1U, (const char *)STR_SANITY_CRLF);
}

/* --------------------------------------------------------------------------
 * sanity_cmd_handler
 * Original: BANK1::a9c1 (range 2: 58 bytes; switch case bodies 0xaa28..0xab8a
 * live in other subsystem buckets — dispatched via sanity_dispatch_case).
 * -------------------------------------------------------------------------- */
void sanity_cmd_handler(void) BANKED
{
    sanity_cmd_load_byte0(g_sanity_cmd_buf);
    g_log_printf_arg1 = g_sanity_cmd_buf[1];
    g_log_printf_arg2 = g_sanity_cmd_buf[2];
    g_log_printf_arg3 = g_sanity_cmd_buf[3];
    ec_log_printf(1U, (const char *)FMT_SANITY_CMD,
                  g_log_printf_arg0, g_log_printf_arg1,
                  g_log_printf_arg2, g_log_printf_arg3);

    switch (g_sanity_cmd_buf[1]) {
    case 0x01U:
    case 0x02U:
    case 0x10U:
    case 0x11U:
    case 0x12U:
    case 0x13U:
    case 0x16U:
    case 0x17U:
    case 0x18U:
    case 0x27U:
    case 0x28U:
    case 0x29U:
    case 0x30U:
    case 0x31U:
    case 0x88U:
        sanity_dispatch_case(g_sanity_cmd_buf[1], g_sanity_cmd_buf[0]);
        break;
    case 0xf0U:
        if ((g_sanity_cmd_buf[0] == 0x00U) &&
            (g_sanity_cmd_buf[2] == 'S') &&
            (g_sanity_cmd_buf[3] == 'P') &&
            (g_sanity_cmd_buf[4] == 'I') &&
            (g_sanity_cmd_buf[5] == 'R') &&
            (g_sanity_cmd_buf[6] == 0x00U)) {
            spi_recovery_enter();
        }
        break;
    default:
        sanity_cmd_dump_gpio_port();
        break;
    }
}

/* ==========================================================================
 * MISCLASSIFIED NON-HOST-CMD FUNCTIONS (mapped to host_cmd in subsystem_map)
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * pmc2_intc_isr3_bit1_handler  [MISCLASSIFIED: PMC2/KBC ISR, not host_cmd]
 * Original: COMMON::03d8 (29 bytes)
 * -------------------------------------------------------------------------- */
void pmc2_intc_isr3_bit1_handler(void) BANKED
{
    if ((ITE_PMC_PM2STS & 0x02U) != 0U) {
        g_tmr_shared_bits_hi |= 0x02U; /* bit 0x39 */
    } else {
        g_tmr_shared_bits |= 0x40U;    /* bit 0x36 */
    }
    ITE_INTC_IER3 = (uint8_t)(ITE_INTC_IER3 & 0xfdU);
    ITE_INTC_ISR3 = 0x02U;
    pmc2_isr3_bit1_hook();
}

/* --------------------------------------------------------------------------
 * kbs_read_ksi  [MISCLASSIFIED: KBS keyboard matrix, not host_cmd]
 * Original: BANK0::8ffa (6 bytes)
 * -------------------------------------------------------------------------- */
uint8_t kbs_read_ksi(void)
{
    return ITE_KBS_KSI;
}

/* --------------------------------------------------------------------------
 * kbs_extract_row_nibble  [MISCLASSIFIED: KBS, not host_cmd]
 * Original: BANK0::9ed3 (7 bytes)
 * -------------------------------------------------------------------------- */
static uint8_t kbs_extract_row_nibble(void)
{
    return (uint8_t)((g_kbs_row_col_curr >> 4) & 0x0fU);
}

/* --------------------------------------------------------------------------
 * kbs_load_matrix_byte  [MISCLASSIFIED: KBS outlined fragment, not host_cmd]
 * Original: BANK0::9e96 (8 bytes)
 * -------------------------------------------------------------------------- */
static uint8_t kbs_load_matrix_byte(uint8_t row_idx)
{
    return g_kbs_matrix_all_rows[row_idx];
}

/* --------------------------------------------------------------------------
 * kbs_check_debounce_match  [MISCLASSIFIED: KBS, not host_cmd]
 * Original: BANK0::9e40 (26 bytes)
 * -------------------------------------------------------------------------- */
uint8_t kbs_check_debounce_match(uint8_t row, uint8_t col)
{
    if ((g_kbs_db_row != row) || (g_kbs_db_col != col)) {
        return 1U;
    }
    return (uint8_t)((g_kbs_db_timer == 0U) ? 1U : 0U);
}

/* --------------------------------------------------------------------------
 * kbs_commit_key_event  [MISCLASSIFIED: KBS, not host_cmd]
 * Original: BANK0::9717 (98 bytes; previously misnamed ec_get_version_banner)
 * -------------------------------------------------------------------------- */
void kbs_commit_key_event(void)
{
    uint8_t col = kbs_get_col_idx_9e6d();
    uint8_t row = kbs_extract_row_nibble();
    volatile __xdata uint8_t *slot = &g_kbs_matrix_all_rows[row];

    g_kbs_col_mask = (uint8_t)(1U << col);
    g_kbs_matrix_byte = (uint8_t)(*slot ^ g_kbs_col_mask);
    *slot = g_kbs_matrix_byte;

    g_kbs_key_released = 1U;
    if ((g_kbs_col_mask & g_kbs_matrix_byte) != 0U) {
        g_kbs_key_released = 0U;
        g_kbs_row_col_last = g_kbs_row_col_curr;
        g_kbs_scan_ctrl = (uint8_t)((g_kbs_scan_ctrl & 0x0fU) | 0x20U);
        g_kbs_last_code = kbs_read_key_code_9f12();
        g_kbs_db_timer = 0x32U;
        g_kbs_db_row = kbs_extract_row_nibble();
        g_kbs_db_col = (uint8_t)(g_kbs_row_col_curr & 0x07U);
    }

    g_kbs_evt_row_col_arg = g_kbs_row_col_curr;
    g_kbs_evt_type_arg = g_kbs_key_released;
    kbs_log_key_event();
    g_kbs_row_col_curr = 0U;
    g_kbs_scan_state = 0U;
}

/* --------------------------------------------------------------------------
 * kbs_debounce_step  [MISCLASSIFIED: KBS, not host_cmd]
 * Original: BANK0::968a (141 bytes; previously misnamed ec_version_str_helper_968a)
 * -------------------------------------------------------------------------- */
void kbs_debounce_step(void)
{
    uint8_t row = (uint8_t)((g_kbs_row_col_curr >> 4) & 0x0fU);
    uint8_t col_mask;
    uint8_t mat_byte;

    g_kbs_row_active = (uint8_t)((g_kbs_row_active & 0xf0U) | row);
    kbs_select_row(row);
    kbs_scan_prep_8ff3();
    g_kbs_ksi_inv = (uint8_t)(kbs_read_ksi() ^ 0xffU);

    g_kbs_ksi_hit = (uint8_t)(g_kbs_ksi_inv & (uint8_t)(1U << kbs_get_col_idx_9e6d()));
    kbs_set_col_9e79();

    if (((g_kbs_ksi_hit != 0U) && ((g_kbs_scan_state & 0x02U) == 0U)) ||
        ((g_kbs_ksi_hit == 0U) && ((g_kbs_scan_state & 0x02U) != 0U))) {
        g_kbs_scan_state |= 0x10U;
    } else {
        g_kbs_scan_state &= (uint8_t)~0x10U;
    }

    if ((g_kbs_scan_state & 0x10U) == 0U) {
        g_kbs_row_col_curr = 0U;
        g_kbs_scan_state = 0U;
        return;
    }

    mat_byte = kbs_load_matrix_byte(row);
    col_mask = (uint8_t)(1U << (g_kbs_row_col_curr & 0x07U));
    if (((col_mask & mat_byte) != 0U) ||
        (kbs_check_debounce_match(kbs_extract_row_nibble(),
                                  (uint8_t)(g_kbs_row_col_curr & 0x07U)) != 0U)) {
        kbs_commit_key_event();
    } else {
        g_kbs_row_col_curr = 0U;
        g_kbs_scan_state = 0U;
    }
}

/* --------------------------------------------------------------------------
 * fw_unpack_u32_fields  [MISCLASSIFIED: Flash/SMFI helper, not host_cmd]
 * Original: BANK0::c6b1 (152 bytes)
 * -------------------------------------------------------------------------- */
void fw_unpack_u32_fields(uint32_t word_a)
{
    g_ec_cmd_unpack_a = word_a;

    g_ec_cmd_unpack_out_b[3] = (uint8_t)(g_ec_cmd_unpack_b >> 24);
    g_ec_cmd_unpack_out_b[2] = (uint8_t)(g_ec_cmd_unpack_b >> 16);
    g_ec_cmd_unpack_out_b[1] = (uint8_t)(g_ec_cmd_unpack_b >> 8);
    g_ec_cmd_unpack_out_b[0] = (uint8_t)(g_ec_cmd_unpack_b & 0xffU);

    g_ec_cmd_unpack_out_a[3] = (uint8_t)(g_ec_cmd_unpack_a >> 24);
    g_ec_cmd_unpack_out_a[2] = (uint8_t)(g_ec_cmd_unpack_a >> 16);
    g_ec_cmd_unpack_out_a[1] = (uint8_t)(g_ec_cmd_unpack_a >> 8);
    g_ec_cmd_unpack_out_a[0] = (uint8_t)(g_ec_cmd_unpack_a & 0xffU);

    smfi_set_mode_flag(g_ec_cmd_unpack_mode);
    if (g_ec_cmd_unpack_mode == 1U) {
        ITE_SMFI_FLHCTRL3 = 0x00U;
    }
    spi_rom_call_tramp(SPI_OP_SUM_ENDPOINTS);
}
