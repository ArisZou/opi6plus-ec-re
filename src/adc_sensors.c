/*
 * adc_sensors.c — ITE IT5570E ADC, NTC thermistor, and TSL ALS sensor driver
 *
 * Rewritten cleanly for SDCC 4.6.0 (--model-large --std-c99) from
 * Orange Pi 6 Plus EC firmware (ITE IT5570E, ec_fw.bin).
 *
 * Original functions covered:
 *   - bank0:ca58 (adc_read_raw_channel, 105B)
 *   - bank0:cac1 (ite_adc_init, 41B)
 *   - bank0:e80b (adc_read_temp_channel, 233B; absorbs e8f4, e900, e91e, e932)
 *   - bank1:bf5a (tsl_update_bits, 82B; absorbs bfaf, c171)
 *   - bank1:bfbb (tsl_check_revid, 57B)
 *   - bank1:bff4 (tsl_read_visdata, 81B; absorbs c18d)
 *   - bank1:c045 (tsl_read_irdata, 56B)
 *   - bank1:c07d (tsl_read_status, 36B)
 *   - bank1:c0a1 (tsl_init_sensor, 36B)
 *   - bank1:c0c5 (tsl_dump_regs_84_86, 36B)
 *   - bank1:c0e9 (tsl_read_and_update, 101B; absorbs c14e, c180, c186)
 *   - bank1:c15d (tsl_poll_ir_and_vis, 20B)
 *   - bank2:8001 (adc_hw_reset_pulse, 20B)
 *   - bank2:8015 (adc_hw_chip_setup, 51B)
 *   - bank2:8129 (adc_post_enable_init, 189B; absorbs bank2:8225, 8236)
 *   - bank2:81e6 (adc_table_read_word, 26B)
 *
 * Cross-file references:
 *   - src/fan_thermal.c: extern float adc_read_temp_channel(uint8_t channel);
 *   - src/power.c:       extern void ite_adc_init(void);
 *   - src/intc_gctrl.c:  extern void adc_hw_chip_setup(void) BANKED;
 */

#include <math.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Additional IT5570E ADC MMIO registers --- */
#define ITE_ADC_VCH1DATM          XDATA_REG(uint8_t, 0x1908)
#define ITE_ADC_VCH1DATL          XDATA_REG(uint8_t, 0x1907)
#define ITE_ADC_VCH2DATM          XDATA_REG(uint8_t, 0x190b)
#define ITE_ADC_VCH2DATL          XDATA_REG(uint8_t, 0x190a)
#define ITE_ADC_VCH3DATM          XDATA_REG(uint8_t, 0x190e)
#define ITE_ADC_VCH3DATL          XDATA_REG(uint8_t, 0x190d)
#define ITE_ADC_VCH4DATM          XDATA_REG(uint8_t, 0x1939)
#define ITE_ADC_VCH4DATL          XDATA_REG(uint8_t, 0x193a)
#define ITE_ADC_VCH5DATM          XDATA_REG(uint8_t, 0x193c)
#define ITE_ADC_VCH5DATL          XDATA_REG(uint8_t, 0x193d)
#define ITE_ADC_CFG03             XDATA_REG(uint8_t, 0x1903)
#define ITE_ADC_CFG32             XDATA_REG(uint8_t, 0x1932)
#define ITE_ADC_SCAN_MASK         XDATA_REG(uint8_t, 0x1944)
#define ITE_ADC_CH_ENABLE         XDATA_REG(uint8_t, 0x1955)

#define ITE_EC_CHIP_ID_HI         XDATA_REG(uint8_t, 0x2000)
#define ITE_EC_CHIP_VER           XDATA_REG(uint8_t, 0x2002)

/* --- ADC/TSL XDATA overlay scratch --- */
#define g_adc_init_idx            XDATA_REG(uint8_t, 0x960b)
#define g_adc_init_mask           XDATA_REG(uint8_t, 0x960c)
#define g_adc_raw_cache           XDATA_REG(uint16_t, 0x96ac)
#define g_adc_cfg_table           (&g_adc_chan_desc_tbl[3])

#define g_tsl_vis_raw_global      XDATA_REG(int32_t, 0x931a)
#define g_tsl_reg_addr            XDATA_REG(uint8_t, 0x9575)
#define g_tsl_reg_val             XDATA_REG(uint8_t, 0x9576)
#define g_tsl_reg_mask            XDATA_REG(uint8_t, 0x9577)
#define g_tsl_reg_buf             XDATA_REG(uint8_t, 0x9578)
#define g_tsl_i2c_err             XDATA_REG(uint8_t, 0x9579)
#define g_tsl_revid               XDATA_REG(uint8_t, 0x957a)
#define g_tsl_vis_hi              XDATA_REG(uint8_t, 0x957b)
#define g_tsl_vis_lo              XDATA_REG(uint8_t, 0x957c)
#define g_tsl_ir_hi               XDATA_REG(uint8_t, 0x957d)
#define g_tsl_ir_lo               XDATA_REG(uint8_t, 0x957e)
#define g_tsl_status              XDATA_REG(uint8_t, 0x957f)
#define g_tsl_dump_reg            XDATA_REG(uint8_t, 0x9580)
#define g_tsl_dump_val            XDATA_REG(uint8_t, 0x9581)
#define g_tsl_vis_cache           XDATA_REG(uint16_t, 0x9582)

/* --- Format strings in CODE space --- */
#define FMT_ADC_TEMP_LOG          "Channel%bd: (%bx, %bx)%.3fV T:%.3f(%.1f C) Rt:%.3f.\n"
#define FMT_TSL_REVID             "TSL revid is 0x%bx(%s).\n"
#define STR_TSL_OK                "right"
#define STR_TSL_FAIL              "wrong"
#define FMT_TSL_VIS               "Visdata 0x%bx%bx\n"
#define FMT_TSL_IR                "IRdata 0x%bx%bx\n"
#define FMT_TSL_STATUS            "TSL_STATUS 0x%bx\n"

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void adc_channels_enable_mask(uint8_t mask);
extern uint8_t i2c_ch5_write_byte(uint8_t reg, uint8_t value) BANKED;
extern uint8_t i2c_ch5_read_byte(uint8_t reg, __xdata uint8_t *out_val) BANKED;
extern void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) BANKED;

/* --------------------------------------------------------------------------
 * adc_read_raw_channel
 * Original: bank0:ca58 (105B)
 * Reads the 16-bit raw ADC sample pair for channels 0..5.
 * -------------------------------------------------------------------------- */
uint16_t adc_read_raw_channel(uint8_t ch)
{
    uint8_t hi;
    uint8_t lo;

    switch (ch) {
    case 0U: hi = ITE_ADC_VCH0DATM; lo = ITE_ADC_VCH0DATL; break;
    case 1U: hi = ITE_ADC_VCH1DATM; lo = ITE_ADC_VCH1DATL; break;
    case 2U: hi = ITE_ADC_VCH2DATM; lo = ITE_ADC_VCH2DATL; break;
    case 3U: hi = ITE_ADC_VCH3DATM; lo = ITE_ADC_VCH3DATL; break;
    case 4U: hi = ITE_ADC_VCH4DATM; lo = ITE_ADC_VCH4DATL; break;
    case 5U: hi = ITE_ADC_VCH5DATM; lo = ITE_ADC_VCH5DATL; break;
    default: return 0U;
    }

    return (uint16_t)(((uint16_t)hi << 8) | lo);
}

/* --------------------------------------------------------------------------
 * adc_hw_reset_pulse
 * Original: bank2:8001 (20B)
 * Pulses ADC reset bit (bit 3) in ADCSTS (0x1900).
 * -------------------------------------------------------------------------- */
void adc_hw_reset_pulse(void)
{
    ITE_ADC_ADCSTS |= 0x08U;
    __asm nop __endasm;
    __asm nop __endasm;
    __asm nop __endasm;
    __asm nop __endasm;
    ITE_ADC_ADCSTS &= (uint8_t)~0x08U;
    __asm nop __endasm;
    __asm nop __endasm;
    __asm nop __endasm;
    __asm nop __endasm;
}

/* --------------------------------------------------------------------------
 * adc_hw_chip_setup
 * Original: bank2:8015 (51B)
 * Applies silicon-specific ADC tuning for IT858x/IT82xx revisions <= 6.
 * -------------------------------------------------------------------------- */
void adc_hw_chip_setup(void) BANKED
{
    uint8_t id = ITE_EC_CHIP_ID_HI;

    if ((id == 0x85U || id == 0x82U) && (ITE_EC_CHIP_VER & 0x0fU) <= 6U) {
        ITE_ADC_CFG03 |= 0x07U;
        ITE_ADC_CFG32 |= 0x0eU;
    }
    ITE_ADC_ADCCFG = 0x21U;
}

/* --------------------------------------------------------------------------
 * ite_adc_init
 * Original: bank0:cac1 (41B)
 * Resets the ADC block, enables channels 0..5, and arms scan enable mask.
 * -------------------------------------------------------------------------- */
void ite_adc_init(void) BANKED
{
    adc_hw_reset_pulse();
    adc_channels_enable_mask(0x01U);
    adc_channels_enable_mask(0x02U);
    adc_channels_enable_mask(0x04U);
    adc_channels_enable_mask(0x08U);
    adc_channels_enable_mask(0x10U);
    adc_channels_enable_mask(0x20U);
    ITE_ADC_CH_ENABLE |= 0x3fU;
}

/* Live XDATA per-channel ADC sample cache (replaces vendor 0xff6357..0xff6365 dummy CODE ptrs) */
static __xdata uint16_t s_adc_chan_val[8];

/* --------------------------------------------------------------------------
 * adc_table_read_word
 * Original: bank2:81e6 (26B; absorbs bank2:8225)
 * Reads the cached 16-bit ADC channel sample for channel `idx`.
 * -------------------------------------------------------------------------- */
uint16_t adc_table_read_word(uint8_t idx)
{
    if (idx >= 8U) {
        return 0U;
    }
    return s_adc_chan_val[idx];
}

/* --------------------------------------------------------------------------
 * adc_post_enable_init
 * Original: bank2:8129 (189B; absorbs bank2:8225, 8236)
 * Advances round-robin ADC channel initialization for enabled mask bits.
 * -------------------------------------------------------------------------- */
void adc_post_enable_init(void)
{
    if ((ITE_ADC_ADCCFG & 0x01U) == 0U || g_adc_init_mask == 0U) {
        return;
    }

    while (g_adc_init_idx < 8U) {
        uint8_t bit = (uint8_t)(1U << g_adc_init_idx);
        if ((g_adc_init_mask & bit) != 0U) {
            if ((ITE_ADC_SCAN_MASK & bit) != 0U) {
                const __code uint8_t *entry = g_adc_cfg_table +
                                              (uint16_t)g_adc_init_idx * 15U;
                uint16_t datm_addr = (uint16_t)(((uint16_t)entry[1] << 8) | entry[2]);
                uint16_t datl_addr = (uint16_t)(((uint16_t)entry[4] << 8) | entry[5]);
                uint16_t sample = (uint16_t)(((uint16_t)XDATA_REG(uint8_t, datm_addr) << 8) |
                                             XDATA_REG(uint8_t, datl_addr));
                s_adc_chan_val[g_adc_init_idx] = sample;
                ITE_ADC_SCAN_MASK |= bit;
            }
            g_adc_init_idx++;
            break;
        }
        g_adc_init_idx++;
    }

    if (g_adc_init_idx >= 8U) {
        g_adc_init_idx = 0U;
    }
}

/* --------------------------------------------------------------------------
 * adc_read_temp_channel
 * Original: bank0:e80b (233B; absorbs e8f4, e900, e91e, e932)
 * Converts raw ADC sample to temperature (C) via B=4250 NTC equation.
 * -------------------------------------------------------------------------- */
float adc_read_temp_channel(uint8_t channel)
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM and split printf to shrink SSEG frame. */
    static __xdata uint16_t raw;
    static __xdata float raw_f;
    static __xdata float norm;
    static __xdata float r_ntc;
    static __xdata float temp_k_inv;
    static __xdata float temp_k;
    static __xdata float temp_c;
    static __xdata float voltage;

    raw = adc_read_raw_channel(channel);
    g_adc_raw_cache = raw;
    raw_f = (float)raw;
    /* Faithful to stock ec_fw.bin bank0:e8f4 falling through into e900 (/ 1023.0f). */
    norm = raw_f / 1023.0f;
    r_ntc = (24.0f * norm) / (1.0f - norm);
    temp_k_inv = logf(r_ntc / 100.0f) / 4250.0f + (1.0f / 298.5f);
    temp_k = 1.0f / temp_k_inv;
    temp_c = temp_k - 273.5f;
    voltage = (raw_f * 3.3f) / 1023.0f;

    ec_log_printf(1U, "Channel%bd: (%bx, %bx)%.3fV ",
                  channel, (uint8_t)(raw >> 8), (uint8_t)(raw & 0xffU), voltage);
    ec_log_printf(1U, "T:%.3f(%.1f C) Rt:%.3f.\n",
                  temp_k, temp_c, r_ntc);
    return temp_c;
}

/* --------------------------------------------------------------------------
 * tsl_update_bits
 * Original: bank1:bf5a (82B; absorbs bfaf, c171)
 * Read-modify-writes a register on the TSL ambient light sensor over SMBus ch 5.
 * -------------------------------------------------------------------------- */
uint8_t tsl_update_bits(uint8_t reg, uint8_t value, uint8_t mask)
{
    g_tsl_reg_addr = reg;
    g_tsl_reg_val = value;
    g_tsl_reg_mask = mask;
    g_tsl_reg_buf = 0U;
    g_tsl_i2c_err = 0U;

    g_tsl_i2c_err = (uint8_t)(g_tsl_i2c_err + i2c_ch5_read_byte(reg, &g_tsl_reg_buf));
    g_tsl_reg_buf = (uint8_t)((g_tsl_reg_buf & (uint8_t)~mask) | value);
    g_tsl_i2c_err = (uint8_t)(g_tsl_i2c_err + i2c_ch5_write_byte(reg, g_tsl_reg_buf));
    return (g_tsl_i2c_err == 2U) ? 1U : 0U;
}

/* --------------------------------------------------------------------------
 * tsl_check_revid
 * Original: bank1:bfbb (57B)
 * Reads TSL revid register 0x91 and checks against expected ID 0x61.
 * -------------------------------------------------------------------------- */
uint8_t tsl_check_revid(void)
{
    (void)i2c_ch5_read_byte(0x91U, &g_tsl_revid);
    ec_log_printf(1U, FMT_TSL_REVID, g_tsl_revid,
                  (g_tsl_revid == 0x61U) ? STR_TSL_OK : STR_TSL_FAIL);
    return g_tsl_revid;
}

/* --------------------------------------------------------------------------
 * tsl_read_visdata
 * Original: bank1:bff4 (81B; absorbs c18d)
 * Reads visible-channel 16-bit sample from registers 0x95 (hi) and 0x94 (lo).
 * -------------------------------------------------------------------------- */
uint16_t tsl_read_visdata(void)
{
    int16_t vis;

    (void)i2c_ch5_read_byte(0x95U, &g_tsl_vis_hi);
    (void)i2c_ch5_read_byte(0x94U, &g_tsl_vis_lo);
    ec_log_printf(1U, FMT_TSL_VIS, g_tsl_vis_hi, g_tsl_vis_lo);

    vis = (int16_t)(((uint16_t)g_tsl_vis_hi << 8) | g_tsl_vis_lo);
    g_tsl_vis_raw_global = (int32_t)vis;
    return (uint16_t)vis;
}

/* --------------------------------------------------------------------------
 * tsl_read_irdata
 * Original: bank1:c045 (56B)
 * Reads IR-channel 16-bit sample from registers 0x97 (hi) and 0x96 (lo).
 * -------------------------------------------------------------------------- */
uint16_t tsl_read_irdata(void)
{
    (void)i2c_ch5_read_byte(0x97U, &g_tsl_ir_hi);
    (void)i2c_ch5_read_byte(0x96U, &g_tsl_ir_lo);
    ec_log_printf(1U, FMT_TSL_IR, g_tsl_ir_hi, g_tsl_ir_lo);
    return (uint16_t)(((uint16_t)g_tsl_ir_hi << 8) | g_tsl_ir_lo);
}

/* --------------------------------------------------------------------------
 * tsl_read_status
 * Original: bank1:c07d (36B)
 * Reads and logs TSL status register 0x93.
 * -------------------------------------------------------------------------- */
uint8_t tsl_read_status(void)
{
    (void)i2c_ch5_read_byte(0x93U, &g_tsl_status);
    ec_log_printf(1U, FMT_TSL_STATUS, g_tsl_status);
    return g_tsl_status;
}

/* --------------------------------------------------------------------------
 * tsl_init_sensor
 * Original: bank1:c0a1 (36B; absorbs bank1:bf15)
 * Probes TSL revid, configures integration/gain/power registers, reads status.
 * -------------------------------------------------------------------------- */
uint8_t tsl_init_sensor(void)
{
    (void)tsl_check_revid();
    (void)i2c_ch5_write_byte(0xd6U, 0x00U);
    (void)i2c_ch5_write_byte(0x8cU, 0x03U);
    (void)i2c_ch5_write_byte(0x80U, 0x03U);
    (void)tsl_update_bits(0xabU, 0x80U, 0x80U);
    return tsl_read_status();
}

/* --------------------------------------------------------------------------
 * tsl_dump_regs_84_86
 * Original: bank1:c0c5 (36B)
 * Reads TSL threshold registers 0x84..0x86 sequentially.
 * -------------------------------------------------------------------------- */
void tsl_dump_regs_84_86(void)
{
    for (g_tsl_dump_reg = 0x84U; g_tsl_dump_reg <= 0x87U; g_tsl_dump_reg++) {
        (void)i2c_ch5_read_byte(g_tsl_dump_reg, &g_tsl_dump_val);
    }
}

/* --------------------------------------------------------------------------
 * tsl_read_and_update
 * Original: bank1:c0e9 (101B; absorbs c14e, c180, c186)
 * Reads visible light, updates ALS interrupt thresholds, and drives backlight.
 * -------------------------------------------------------------------------- */
uint8_t tsl_read_and_update(void)
{
    uint16_t vis = tsl_read_visdata();

    g_tsl_vis_cache = vis;
    if (vis >= 0x20U) {
        (void)i2c_ch5_write_byte(0x84U, 0x10U);
        (void)i2c_ch5_write_byte(0x85U, 0x00U);
        (void)i2c_ch5_write_byte(0x86U, 0xffU);
        (void)i2c_ch5_write_byte(0x87U, 0xffU);
    } else if (vis <= 0x10U) {
        (void)i2c_ch5_write_byte(0x84U, 0x00U);
        (void)i2c_ch5_write_byte(0x85U, 0x00U);
        (void)i2c_ch5_write_byte(0x86U, 0x10U);
        (void)i2c_ch5_write_byte(0x87U, 0x00U);
    } else {
        (void)i2c_ch5_write_byte(0x84U, 0x10U);
        (void)i2c_ch5_write_byte(0x85U, 0x00U);
        (void)i2c_ch5_write_byte(0x86U, 0x20U);
        (void)i2c_ch5_write_byte(0x87U, 0x00U);
    }

    tsl_dump_regs_84_86();
    pwm_set_duty_pct(0U, (vis > 0x20U) ? 0U : 100U);
    return tsl_read_status();
}

/* --------------------------------------------------------------------------
 * tsl_poll_ir_and_vis
 * Original: bank1:c15d (20B)
 * Reads IR and visible channels and resets backlight level command.
 * -------------------------------------------------------------------------- */
void tsl_poll_ir_and_vis(void)
{
    (void)tsl_read_irdata();
    (void)tsl_read_visdata();
    pwm_set_duty_pct(0U, 0U);
}
