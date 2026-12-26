/*
 * battery.c - Smart battery SMBus register accessors, shipping/shutdown mode
 * control, static cache population, periodic status polling & protection logic,
 * SCM3218 ambient-light sensor driver, and charge-mode entry/periodic loop.
 *
 * Accounts for all 47 entries mapped to "battery" in tools/subsystem_map.json:
 *   - Charge-mode entry & timer loop:
 *       bank0:cddc (enter_charge_mode), bank1:c195 (charge_mode_periodic),
 *       bank1:c1bf (charge_mode_timer_cb).
 *   - Smart battery SMBus accessors (bank1):
 *       bank1:aa78 (bat_enter_shipping_mode_wrap),
 *       bank1:b3e9 (rBatReg), bank1:b428 (wBatReg),
 *       bank1:b467 (bat_read_current_ma), bank1:b48d (bat_read_voltage_mv),
 *       bank1:b4b3 (bat_read_rsoc), bank1:b4d5 (bat_read_temp_dk),
 *       bank1:b4fe (bat_read_design_capacity),
 *       bank1:b544 (bat_read_design_voltage), bank1:b58a (bat_read_cycles),
 *       bank1:b5c8 (bat_read_charging_current),
 *       bank1:b606 (bat_read_charging_voltage),
 *       bank1:b630 (bat_read_remaining_capacity),
 *       bank1:b659 (bat_read_full_charge_capacity),
 *       bank1:b682 (bat_read_status), bank1:b6ab (bat_read_mode_clear_cap),
 *       bank1:b6e6 (bat_set_shipping_mode).
 *   - Battery cache, polling, protection & low-power recovery (bank1):
 *       bank1:b7a1 (bat_refresh_static_info),
 *       bank1:b875 (bat_poll_status_and_protect),
 *       bank1:bc1b (bat_quit_low_power_mode).
 *   - SCM3218 ambient-light sensor [MISCLASSIFIED under battery]:
 *       bank1:bdd7 (rSCM3218_word), bank1:be2b (bat_scm3218_read_id),
 *       bank1:be43 (rSCM3218_raw),  bank1:bd6d/bed5 (wSCM3218_word),
 *       bank1:be8f/bee1 (rSCM3218_reg), bank1:bee7 (bat_scm3218_als_poll).
 *   - Empty/no-op stubs retained explicitly (bank1):
 *       bank1:d33c (bat_set_target_volt_stub),
 *       bank1:d345 (bat_set_target_curr_stub),
 *       bank1:d359 (bat_read_mode_stub).
 *   - Outlined / fall-through Keil C51 compiler fragments absorbed above (15):
 *       bank1:bcd5, bce6, bced, bcf4, bcfc, bd0c, bd23, bd33, bd3c, bd3e,
 *       bd45, bd4c, bd58, bd63, bf0d.
 *
 * Cross-file notes:
 *   - src/power.c: declares extern bat_poll_status_and_protect,
 *     bat_refresh_static_info, charge_mode_periodic (all match).
 *   - src/fan_thermal.c & src/gpio.c: declare extern
 *     bat_poll_status_and_protect (matches).
 *   - src/kbc_hid.c: references bank2:895b (kbc_backlight_set), called by
 *     bat_scm3218_als_poll (bank1:bee7).
 *   - External stub bank1:d34e (charge-enable callback, unclassified_bank1) is
 *     a 6-byte overlay-store no-op in the binary; declared as static helper.
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Constants --- */
#define BAT_I2C_CH                4U
#define BAT_SLAVE_ADDR            0x16U
#define SCM3218_I2C_CH            5U
#define SCM3218_SLAVE_ADDR        0x52U
#define I2C_MODE_READ_WORD        0x0cU
#define I2C_MODE_WRITE_WORD       0x8cU

#define BAT_REG_MODE              0x03U
#define BAT_REG_TEMP_DK           0x08U
#define BAT_REG_VOLT_MV           0x09U
#define BAT_REG_CURR_MA           0x0aU
#define BAT_REG_RSOC              0x0dU
#define BAT_REG_REM_CAP           0x0fU
#define BAT_REG_FULL_CAP          0x10U
#define BAT_REG_CHG_CURR          0x14U
#define BAT_REG_CHG_VOLT          0x15U
#define BAT_REG_STATUS            0x16U
#define BAT_REG_DESIGN_CAP        0x18U
#define BAT_REG_DESIGN_VOLT       0x19U
#define BAT_REG_SHIPPING          0x34U

#define BAT_DEFAULT_DESIGN_CAP    0x1149U  /* 4425 mAh */
#define BAT_DEFAULT_DESIGN_VOLT   0x3480U  /* 13440 mV */
#define BAT_DEFAULT_REM_CAP       0x0bb8U  /* 3000 mAh */
#define BAT_DEFAULT_EXP_CURR      0x01f4U  /* 500 mA */
#define BAT_DEFAULT_PRECHG_CURR   0x0100U  /* 256 mA */

#define BAT_PRECHG_PROTECT_TICKS  0x10e0U  /* 4320 ticks (~6 hours) */
#define BAT_CHG_PROTECT_TICKS     0x21c0U  /* 8640 ticks */
#define BAT_QUIT_MAX_RETRIES      6U

/* --- Shared Keil overlay slots for core SMBus/I2C engines --- */
#define g_i2c_xfer_cmd            XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_buf_hi         XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_buf_lo         XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pec_en         XDATA_REG(uint8_t, 0x96c3)

/* --- ROM format strings & literals --- */
#define FMT_ENTER_CHG_MODE        "Enter in charge mode...\n"
#define FMT_BAT_RD_FAIL           "rBatReg fail(%bx)\n"
#define FMT_BAT_WR_FAIL           "wBatReg fail(%bx)\n"
#define FMT_BAT_DESIGN_CAP        "Design capacity: (%bx, %bx)%dmAh.\n"
#define FMT_BAT_DESIGN_VOLT       "Design voltage: (%bx, %bx)%dmV.\n"
#define FMT_BAT_CYCLES            "BAT Cycles: (%bx, %bx)%d.\n"
#define FMT_BAT_CHG_CURR_FAIL     "rBATChargingCurrent fail, use pre-charger current.\n"
#define FMT_BAT_SHIP_MODE         "Battery %s shipping mode.\n"
#define STR_BAT_ENTER             "enter"
#define STR_BAT_EXIT              "exit"
#define FMT_BAT_LOW_SHDN          "EC trigger shutdown by soc less than 2.\n"
#define FMT_BAT_LOW_ALERT         "Send bat less than 5% event to OS.\n"
#define FMT_BAT_PRECHG_PROT       "long than 6 hours pre-charger protect.\n"
#define FMT_BAT_STATUS_LOG        "%s, sChg:%02x(%s), FCC:%d mAh, RmnC:%d mAh, RSOC:%bd, V:%d mV, I:%d mA, temp:%d C, BAT(ol:%bd, expt V:%d mV, I:%d mA. sta:%04x, mode:%04x). Lid:%s. (PCT:%d,CT:%d).\n"
#define STR_BAT_CHGING            "chging"
#define STR_BAT_DISCHGING         "dis-chging"
#define STR_LID_OPEN              "open"
#define FMT_BAT_QUIT_SHDN         "Bat try%bd quit shutdown mode.\n"
#define FMT_BAT_QUIT_SHIP         "Bat try%bd quit shipping mode.\n"
#define FMT_SCM3218_WR_FAIL       "wSCM3218_word fail(%bx)\n"
#define FMT_SCM3218_RD_FAIL       "rSCM3218_word fail(%bx)\n"
#define FMT_SCM3218_RAW           "rSCM3218 raw:(0x%bx%bx)\n"
#define FMT_SCM3218_REG           "rSCM3218 reg%bd:(0x%bx%bx)\n"
#define FMT_CHG_MODE_AC_OUT       "AC plug out in charge mode, ec self shutdown...\n"

/* --- External declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr) BANKED;
extern void acpi_int_event_set(uint32_t bit_mask) BANKED;     /* bank0:e40a (host_cmd.c) */
extern void OS_Shutdown(void);                         /* bank0:d42e (power.c) */
extern void ec_self_shutdown_hold(void);               /* bank0:d458 (power.c) */
extern void timer2_hw_stop(void);                      /* bank1:930b (timers.c) */
extern void sw_timer_start(uint16_t target_ticks, void (*callback)(void));
extern void pd_init_port(uint8_t port_addr) BANKED;           /* bank1:9d35 (pd module) */
extern void gpio_poll_port_j_alw_pg(void) BANKED;             /* bank1:cf47 (gpio.c) */
extern void fan_rpm_poll_tick(void);                   /* bank0:ccc1 (fan_thermal.c) */
extern void fan_control_tick(void);                    /* bank0:cc8b (fan_thermal.c) */
extern void charger_budget_and_rate_update(void) BANKED;      /* bank0:9fed (gpio.c) */
extern uint16_t swap_u16_bytes(uint16_t val) BANKED;          /* bank0:a236 (gpio.c) */
extern void busy_wait_nop_loops(uint16_t loops);       /* bank0:c949 */
extern void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) BANKED; /* bank2:895b */

/* --- Helpers --- */
static __xdata uint8_t g_bat_i2c_stage[2];

static void stage_i2c_word_xfer(uint8_t reg, __xdata uint8_t *buf)
{
    uint16_t addr = (uint16_t)buf;

    g_i2c_xfer_cmd = reg;
    g_i2c_xfer_buf_hi = (uint8_t)(addr >> 8);
    g_i2c_xfer_buf_lo = (uint8_t)(addr & 0xffU);
    g_i2c_xfer_pec_en = 0U;
}

static uint16_t le_bytes_to_u16(const uint8_t *buf)
{
    return (uint16_t)(((uint16_t)buf[1] << 8) | buf[0]);
}

/* bank1:d33c (9B) - empty stub in original binary */
static void bat_set_target_volt_stub(uint16_t mv)
{
    (void)mv;
}

/* bank1:d345 (9B) - empty stub in original binary */
static void bat_set_target_curr_stub(uint16_t ma)
{
    (void)ma;
}

/* bank1:d34e (6B, unclassified_bank1) - empty charge-enable stub in binary */
static void bat_set_chg_enable_stub(uint8_t enable)
{
    (void)enable;
}

/* bank1:d359 (4B) - returns 0 in original binary */
static uint16_t bat_read_mode_stub(void)
{
    return 0U;
}

/* ==========================================================================
 * PART 1: Smart battery SMBus word accessors (bank1:b3e9..b76e)
 * ========================================================================== */

/* bank1:b3e9 (63B); absorbs bank1:bd0c, bd63 */
uint8_t rBatReg(uint8_t reg, uint8_t *buf)
{
    uint8_t status;

    g_bat_i2c_stage[0] = 0U;
    g_bat_i2c_stage[1] = 0U;
    stage_i2c_word_xfer(reg, g_bat_i2c_stage);
    status = i2c_master_cmd_xfer(BAT_I2C_CH, I2C_MODE_READ_WORD, BAT_SLAVE_ADDR);
    buf[0] = g_bat_i2c_stage[0];
    buf[1] = g_bat_i2c_stage[1];
    if (status != 1U) {
        ec_log_printf(1U, FMT_BAT_RD_FAIL, reg);
    }
    return status;
}

/* bank1:b428 (63B); absorbs bank1:bd0c, bd63 */
uint8_t wBatReg(uint8_t reg, uint8_t *buf)
{
    uint8_t status;

    g_bat_i2c_stage[0] = buf[0];
    g_bat_i2c_stage[1] = buf[1];
    stage_i2c_word_xfer(reg, g_bat_i2c_stage);
    status = i2c_master_cmd_xfer(BAT_I2C_CH, I2C_MODE_WRITE_WORD, BAT_SLAVE_ADDR);
    if (status != 1U) {
        ec_log_printf(1U, FMT_BAT_WR_FAIL, reg);
    }
    return status;
}

/* bank1:b467 (38B); absorbs bank1:bce6 */
int16_t bat_read_current_ma(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_CURR_MA, buf);
    return (int16_t)le_bytes_to_u16(buf);
}

/* bank1:b48d (38B); absorbs bank1:bce6 */
uint16_t bat_read_voltage_mv(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_VOLT_MV, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b4b3 (34B); absorbs bank1:bced, bcf4 */
uint8_t bat_read_rsoc(void) BANKED
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_RSOC, buf);
    return buf[0];
}

/* bank1:b4d5 (41B); absorbs bank1:bced, bcf4 */
uint16_t bat_read_temp_dk(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_TEMP_DK, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b4fe (70B); absorbs bank1:bcf4, bcfc, bd33, bd3c */
uint16_t bat_read_design_capacity(void)
{
    uint8_t buf[2] = { 0U, 0U };

    if (rBatReg(BAT_REG_DESIGN_CAP, buf) != 1U) {
        return BAT_DEFAULT_DESIGN_CAP;
    }
    ec_log_printf(1U, FMT_BAT_DESIGN_CAP, buf[0], buf[1], le_bytes_to_u16(buf));
    return le_bytes_to_u16(buf);
}

/* bank1:b544 (70B); absorbs bank1:bcf4, bcfc, bd33, bd3c */
uint16_t bat_read_design_voltage(void)
{
    uint8_t buf[2] = { 0U, 0U };

    if (rBatReg(BAT_REG_DESIGN_VOLT, buf) != 1U) {
        return BAT_DEFAULT_DESIGN_VOLT;
    }
    ec_log_printf(1U, FMT_BAT_DESIGN_VOLT, buf[0], buf[1], le_bytes_to_u16(buf));
    return le_bytes_to_u16(buf);
}

/* bank1:b58a (62B); absorbs bank1:bced, bcf4, bcfc, bd3e */
uint16_t bat_read_cycles(void)
{
    uint8_t buf[2] = { 0U, 0U };

    /* Note: original firmware reads register 0x19 (DesignVoltage) here. */
    rBatReg(BAT_REG_DESIGN_VOLT, buf);
    ec_log_printf(1U, FMT_BAT_CYCLES, buf[0], buf[1], le_bytes_to_u16(buf));
    return le_bytes_to_u16(buf);
}

/* bank1:b5c8 (62B); absorbs bank1:bcf4, bd33 */
uint16_t bat_read_charging_current(void)
{
    uint8_t buf[2] = { 0U, 0U };

    if (rBatReg(BAT_REG_CHG_CURR, buf) != 1U) {
        ec_log_printf(1U, FMT_BAT_CHG_CURR_FAIL);
        return BAT_DEFAULT_PRECHG_CURR;
    }
    return le_bytes_to_u16(buf);
}

/* bank1:b606 (41B); absorbs bank1:bced, bcf4 */
uint16_t bat_read_charging_voltage(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_CHG_VOLT, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b630 (41B); absorbs bank1:bced, bcf4 */
uint16_t bat_read_remaining_capacity(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_REM_CAP, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b659 (41B); absorbs bank1:bced, bcf4 */
uint16_t bat_read_full_charge_capacity(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_FULL_CAP, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b682 (41B); absorbs bank1:bced, bcf4 */
uint16_t bat_read_status(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_STATUS, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b6ab (59B); absorbs bank1:bced, bcf4 */
uint16_t bat_read_mode_clear_cap(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rBatReg(BAT_REG_MODE, buf);
    buf[1] &= 0x7fU;
    wBatReg(BAT_REG_MODE, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:b6e6 (137B); absorbs bank1:bcf4, bd45 */
void bat_set_shipping_mode(uint8_t enter)
{
    static __xdata uint8_t enter_seq[4];
    static __xdata uint8_t exit_seq[4];

    enter_seq[0] = 0x00U; enter_seq[1] = 0x00U;
    enter_seq[2] = 0x00U; enter_seq[3] = 0x10U;
    exit_seq[0]  = 0x00U; exit_seq[1]  = 0x20U;
    exit_seq[2]  = 0x00U; exit_seq[3]  = 0x40U;

    ec_log_printf(1U, FMT_BAT_SHIP_MODE,
                  (enter != 0U) ? STR_BAT_ENTER : STR_BAT_EXIT);
    if (enter == 1U) {
        wBatReg(BAT_REG_SHIPPING, &enter_seq[0]);
        wBatReg(BAT_REG_SHIPPING, &enter_seq[2]);
    } else {
        wBatReg(BAT_REG_SHIPPING, &exit_seq[0]);
        wBatReg(BAT_REG_SHIPPING, &exit_seq[2]);
    }
}

/* bank1:aa78 (7B, non-contiguous trampoline) */
void bat_enter_shipping_mode_wrap(void)
{
    bat_set_shipping_mode(1U);
}

/* ==========================================================================
 * PART 2: Static info cache, polling/protection & low-power exit (bank1)
 * ========================================================================== */

/* bank1:b7a1 (212B) */
void bat_refresh_static_info(void) BANKED
{
    uint8_t i;

    g_bat_design_cap_mah = bat_read_design_capacity();
    g_bat_design_volt_mv = bat_read_design_voltage();
    bat_read_cycles();
    g_bat_info_reserved_9351 = 0UL;

    for (i = 0U; i < 8U; i++) {
        g_bat_mfr_name[i] = 0;
        g_bat_dev_name[i] = 0;
        g_bat_serial_str[i] = 0;
        g_bat_chemistry_str[i] = 0;
    }

    g_bat_mfr_name[0] = 'C';
    g_bat_mfr_name[1] = 'I';
    g_bat_mfr_name[2] = 'X';

    g_bat_dev_name[0] = 'A';
    g_bat_dev_name[1] = 'B';
    g_bat_dev_name[2] = 'C';

    g_bat_serial_str[0] = '1';
    g_bat_serial_str[1] = '2';
    g_bat_serial_str[2] = '3';

    g_bat_chemistry_str[0] = 'L';
    g_bat_chemistry_str[1] = 'i';
    g_bat_chemistry_str[2] = 'o';
    g_bat_chemistry_str[3] = 'n';

    g_bat_volt_mv = BAT_DEFAULT_DESIGN_VOLT;
    g_bat_curr_ma = BAT_DEFAULT_EXP_CURR;
    g_bat_rem_cap_mah = BAT_DEFAULT_REM_CAP;
    g_bat_full_cap_mah = BAT_DEFAULT_DESIGN_CAP;
    g_bat_temp_status = 0U;
    g_bat_exp_volt_mv = BAT_DEFAULT_DESIGN_VOLT;
    g_bat_exp_curr_ma = BAT_DEFAULT_EXP_CURR;
}

/* bank1:bc1b (186B); absorbs bank1:bcd5, bced, bcf4 */
uint8_t bat_quit_low_power_mode(void)
{
    static __xdata uint8_t buf_ship[2];
    static __xdata uint8_t buf_shdn[2];
    static __xdata uint8_t ok;

    buf_ship[0] = 0U; buf_ship[1] = 0U;
    buf_shdn[0] = 0U; buf_shdn[1] = 0U;
    ok = 1U;

    if (((ITE_GPIO_GPDRB & 0x01U) != 0U) || ((ITE_GPIO_GPDRB & 0x04U) != 0U)) {
        g_bat_quit_shdn_tries = 0U;
        g_bat_quit_ship_tries = 0U;
        return 1U;
    }

    if (rBatReg(0x00U, buf_shdn) != 1U) {
        if (g_bat_quit_shdn_tries < BAT_QUIT_MAX_RETRIES) {
            ec_log_printf(1U, FMT_BAT_QUIT_SHDN, g_bat_quit_shdn_tries);
            g_bat_quit_shdn_tries++;
            bat_set_target_volt_stub(0x3300U);
            bat_set_target_curr_stub(0x0100U);
            bat_set_chg_enable_stub(0U);
            return 0U;
        }
    } else {
        g_bat_quit_shdn_tries = 0U;
    }

    ok = rBatReg(BAT_REG_SHIPPING, buf_ship);
    if ((ok == 1U) && (buf_ship[0] == 0U) && (buf_ship[1] == 1U)) {
        if (g_bat_quit_ship_tries < BAT_QUIT_MAX_RETRIES) {
            ec_log_printf(1U, FMT_BAT_QUIT_SHIP, g_bat_quit_ship_tries);
            g_bat_quit_ship_tries++;
            bat_set_shipping_mode(0U);
            return 0U;
        }
    } else {
        g_bat_quit_ship_tries = 0U;
    }

    return 1U;
}

/* bank1:b875 (934B); absorbs bank1:bd23, bd4c, bd58 */
void bat_poll_status_and_protect(void) BANKED
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to stay well inside SSEG. */
    static __xdata uint16_t chg_status;
    static __xdata int16_t curr_ma;
    static __xdata uint16_t bat_mode_swapped;
    static __xdata uint16_t bat_stat;
    static __xdata uint16_t temp_c;
    static __xdata uint16_t bat_mode_reg;
    static __xdata uint8_t ac_present;
    static __xdata uint8_t chg_active;
    static __xdata uint8_t lid_open;

    chg_status = 0U;

    g_bat_rsoc_curr = bat_read_rsoc();
    g_bat_volt_mv = bat_read_voltage_mv();

    curr_ma = bat_read_current_ma();
    g_bat_curr_ma = (curr_ma >= 0) ? (uint16_t)curr_ma : (uint16_t)(-curr_ma);

    g_bat_full_cap_mah = bat_read_full_charge_capacity();
    if (g_bat_rsoc_curr == 100U) {
        g_bat_rem_cap_mah = g_bat_full_cap_mah;
    } else {
        g_bat_rem_cap_mah = bat_read_remaining_capacity();
    }

    chg_status = bat_read_mode_stub();
    if ((uint8_t)(chg_status & 0xffU) != (uint8_t)(g_bat_prev_status_word & 0xffU)) {
        g_bat_prev_status_word = chg_status;
    }

    bat_stat = bat_read_status();
    if ((bat_stat & 0x0040U) != 0U) {
        g_pwr_init_flags |= 0x04U;
        g_pwr_init_flags &= (uint8_t)~0x08U;
    } else {
        g_pwr_init_flags |= 0x08U;
        g_pwr_init_flags &= (uint8_t)~0x04U;
    }

    bat_mode_swapped = swap_u16_bytes(g_bat_soc_cache);
    if ((bat_mode_swapped & 0x0020U) != 0U) {
        if (((ITE_GPIO_GPDRB & 0x01U) == 0U) && ((ITE_GPIO_GPDRB & 0x04U) == 0U)) {
            g_pwr_init_flags &= (uint8_t)~0x0cU;
        }
    } else if (((ITE_GPIO_GPDRB & 0x01U) == 0U) && ((ITE_GPIO_GPDRB & 0x04U) == 0U)) {
        g_pwr_init_flags |= 0x08U;
        g_pwr_init_flags &= (uint8_t)~0x04U;
        chg_status |= 0x0600U;
    }

    if ((ITE_GPIO_GPDRB & 0x01U) != 0U) {
        g_pwr_init_flags |= 0x04U;
        g_pwr_init_flags &= (uint8_t)~0x08U;
        chg_status &= (uint16_t)~0x0600U;
    }

    if ((ITE_GPIO_GPDRB & 0x04U) != 0U) {
        g_pwr_init_flags &= (uint8_t)~0x0cU;
    }

    if ((uint8_t)(chg_status & 0xffU) != (uint8_t)(g_bat_prev_status_word & 0xffU)) {
        g_bat_prev_status_word = chg_status;
        if (g_sys_power_state == 0U) {
            acpi_int_event_set(0x00002000UL);
        }
    }

    if (bat_quit_low_power_mode() == 0U) {
        return;
    }

    g_bat_exp_volt_mv = bat_read_charging_voltage();
    g_bat_exp_curr_ma = bat_read_charging_current();
    bat_set_target_volt_stub(g_bat_exp_volt_mv);
    bat_set_target_curr_stub(g_bat_exp_curr_ma);

    if (g_bat_rsoc_curr != g_bat_rsoc_prev) {
        if (g_bat_rsoc_curr == 100U) {
            g_bat_full_chg_latch = 1U;
            acpi_int_event_set(0x00004000UL);
            bat_set_chg_enable_stub(1U);
        } else if (((ITE_GPIO_GPDRB & 0x01U) == 0U) &&
                   ((ITE_GPIO_GPDRB & 0x04U) == 0U)) {
            if ((g_bat_full_chg_latch == 1U) && (g_bat_rsoc_curr <= 94U)) {
                g_bat_full_chg_latch = 0U;
                bat_set_chg_enable_stub(0U);
            }
        } else {
            g_bat_full_chg_latch = 0U;
        }
        g_bat_rsoc_prev = g_bat_rsoc_curr;
    }

    ac_present = (((ITE_GPIO_GPDRB & 0x01U) != 0U) || ((ITE_GPIO_GPDRB & 0x04U) != 0U)) ? 1U : 0U;
    if ((g_bat_rsoc_curr <= 2U) && (ac_present == 0U)) {
        ec_log_printf(1U, FMT_BAT_LOW_SHDN);
        OS_Shutdown();
    }

    if ((g_bat_rsoc_curr < 5U) && (g_bat_low_alert_sent == 0U)) {
        g_bat_low_alert_sent = 1U;
        ec_log_printf(1U, FMT_BAT_LOW_ALERT);
        acpi_int_event_set(0x00000020UL);
    } else if (g_bat_rsoc_curr >= 5U) {
        g_bat_low_alert_sent = 0U;
    }

    if ((chg_status & 0x0002U) != 0U) {
        g_bat_prechg_timeout_cnt++;
        if (g_bat_prechg_timeout_cnt >= BAT_PRECHG_PROTECT_TICKS) {
            g_bat_prechg_timeout_cnt = BAT_PRECHG_PROTECT_TICKS;
            ec_log_printf(1U, FMT_BAT_PRECHG_PROT);
            bat_set_chg_enable_stub(1U);
        }
    } else {
        g_bat_prechg_timeout_cnt = 0U;
    }

    chg_active = ((chg_status & 0x0600U) != 0U) ? 1U : 0U;
    if (chg_active != 0U) {
        g_bat_chg_timeout_cnt++;
        if (g_bat_chg_timeout_cnt >= BAT_CHG_PROTECT_TICKS) {
            g_bat_chg_timeout_cnt = BAT_CHG_PROTECT_TICKS;
            bat_set_chg_enable_stub(1U);
        }
    } else {
        g_bat_chg_timeout_cnt = 0U;
    }

    curr_ma = bat_read_current_ma();
    temp_c = (uint16_t)((bat_read_temp_dk() / 10U) - 273U);
    bat_stat = bat_read_status();
    bat_mode_reg = bat_read_mode_clear_cap();
    lid_open = ((ITE_GPIO_GPDRB & 0x04U) == 0U) ? 1U : 0U;

    ec_log_printf(1U, "%s, sChg:%02x(%s), FCC:%d mAh, RmnC:%d mAh, ",
                  g_pwr_state_names[g_sys_power_state],
                  chg_status,
                  (chg_active != 0U) ? STR_BAT_CHGING : STR_BAT_DISCHGING,
                  g_bat_full_cap_mah,
                  g_bat_rem_cap_mah);
    ec_log_printf(1U, "RSOC:%bd, V:%d mV, I:%d mA, temp:%d C, ",
                  g_bat_rsoc_curr,
                  g_bat_volt_mv,
                  curr_ma,
                  temp_c);
    ec_log_printf(1U, "BAT(ol:%bd, expt V:%d mV, I:%d mA. sta:%04x, mode:%04x). ",
                  lid_open,
                  g_bat_exp_volt_mv,
                  g_bat_exp_curr_ma,
                  bat_stat,
                  bat_mode_reg);
    ec_log_printf(1U, "Lid:%s. (PCT:%d,CT:%d).\n",
                  STR_LID_OPEN,
                  g_bat_prechg_timeout_cnt,
                  g_bat_chg_timeout_cnt);
}

/* ==========================================================================
 * PART 3: SCM3218 ALS sensor [MISCLASSIFIED under battery] (bank1:bd6d..bf0c)
 * ========================================================================== */

/* bank1:bdd7 (84B); absorbs bank1:bf0d */
uint8_t rSCM3218_word(uint8_t reg, uint8_t *buf)
{
    uint8_t status;

    g_bat_i2c_stage[0] = 0U;
    g_bat_i2c_stage[1] = 0U;
    stage_i2c_word_xfer(reg, g_bat_i2c_stage);
    status = i2c_master_cmd_xfer(SCM3218_I2C_CH, I2C_MODE_READ_WORD, SCM3218_SLAVE_ADDR);
    buf[0] = g_bat_i2c_stage[0];
    buf[1] = g_bat_i2c_stage[1];
    if (status != 1U) {
        ec_log_printf(1U, FMT_SCM3218_RD_FAIL, reg);
    }
    return status;
}

/* bank1:bd6d..bdd6 / bed5..bee0 (118B); absorbs bank1:bf0d */
uint8_t wSCM3218_word(uint8_t reg, uint16_t val)
{
    uint8_t status;

    /* Note: original firmware computes low byte via (val % 0x00ffU) at bank1:bd8e. */
    g_bat_i2c_stage[0] = (uint8_t)(val >> 8);
    g_bat_i2c_stage[1] = (uint8_t)(val % 0x00ffU);

    stage_i2c_word_xfer(reg, g_bat_i2c_stage);
    status = i2c_master_cmd_xfer(SCM3218_I2C_CH, I2C_MODE_WRITE_WORD, SCM3218_SLAVE_ADDR);
    if (status != 1U) {
        ec_log_printf(1U, FMT_SCM3218_WR_FAIL, reg);
    }
    return status;
}

/* bank1:be2b (24B) */
uint16_t bat_scm3218_read_id(void)
{
    uint8_t buf[2] = { 0U, 0U };

    rSCM3218_word(0x07U, buf);
    return le_bytes_to_u16(buf);
}

/* bank1:be43 (76B) */
uint16_t rSCM3218_raw(void)
{
    uint8_t buf[2] = { 0U, 0U };
    uint16_t raw;

    rSCM3218_word(0x04U, buf);
    ec_log_printf(1U, FMT_SCM3218_RAW, buf[1], buf[0]);
    raw = le_bytes_to_u16(buf);
    g_scm3218_last_raw = (uint32_t)(int32_t)(int16_t)raw;
    return raw;
}

/* bank1:be8f..bed3 / bee1..bee6 (75B) */
void rSCM3218_reg(void) BANKED
{
    uint8_t reg;
    uint8_t buf[2];

    wSCM3218_word(0x00U, 0x0004U);
    for (reg = 0U; reg < 7U; reg++) {
        buf[0] = 0U;
        buf[1] = 0U;
        rSCM3218_word(reg, buf);
        ec_log_printf(1U, FMT_SCM3218_REG, reg, buf[1], buf[0]);
    }
}

/* bank1:bee7 (38B) */
void bat_scm3218_als_poll(void)
{
    uint16_t raw = rSCM3218_raw();
    uint8_t pct = (raw >= 0x0080U) ? 100U : 50U;

    pwm_set_duty_pct(0U, pct);
}

/* ==========================================================================
 * PART 4: Charge-mode entry, timer callback & periodic loop
 * ========================================================================== */

/* bank1:c1bf (7B) — defined in COMMON (src/timers.c) for safe 2-byte ISR callback */
extern void charge_mode_timer_cb(void);

/* bank0:cddc (138B) */
uint8_t enter_charge_mode(void) BANKED
{
    if (g_backup_auto_pwr_on == 1U) {
        ITE_GPIO_GPDRJ |= 0x10U;
        busy_wait_nop_loops(100U);
        ITE_GPIO_GPDRJ &= (uint8_t)~0x10U;
        g_pwr_seq_stage = 0x16U;
        return 1U;
    }

    if ((ITE_GPIO_GPDRB & 0x08U) == 0U) {
        timer2_hw_stop();
        busy_wait_nop_loops(200U);
        if ((ITE_GPIO_GPDRB & 0x08U) == 0U) {
            ITE_GPIO_GPDRJ |= 0x10U;
            while ((ITE_GPIO_GPDRB & 0x08U) == 0U) {
                /* Wait for button release */
            }
            ITE_GPIO_GPDRJ &= (uint8_t)~0x10U;
            g_charge_mode_flag = 0U;
            g_pwr_seq_stage = 0xa6U;
            return 1U;
        }
        return 0U;
    }

    if (g_charge_mode_init_done == 0U) {
        g_charge_mode_init_done = 1U;
        pd_init_port(0xceU);
        pd_init_port(0xd0U);
        ec_log_printf(1U, FMT_ENTER_CHG_MODE);
    }
    sw_timer_start(1U, charge_mode_timer_cb);
    g_pwr_seq_stage = 0x26U;
    return 0U;
}

/* bank1:c195 (42B) */
void charge_mode_periodic(void) BANKED
{
    if ((ITE_GPIO_GPDRB & 0x01U) != 0U) {
        ec_log_printf(1U, FMT_CHG_MODE_AC_OUT);
        ec_self_shutdown_hold();
    }
    gpio_poll_port_j_alw_pg();
    fan_rpm_poll_tick();
    fan_control_tick();
    charger_budget_and_rate_update();
}
