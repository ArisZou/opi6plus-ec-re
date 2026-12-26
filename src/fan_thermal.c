/*
 * fan_thermal.c - Fan PWM, tachometer, PID loop, thermal T-state hysteresis,
 * and PVT temperature polling for the Orange Pi 6 Plus EC (ITE IT5570E).
 *
 * All 26 functions currently grouped under "fan_thermal" in tools/subsystem_map.json
 * are accounted for below (including compiler-outlined helper fragments absorbed
 * back into their parent C expressions, plus two PS/2->HID routines pending
 * reclassification to kbc_hid.c).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void busy_wait_nop_loops(uint16_t loops);
extern uint8_t smbus_csu_write_cmd(uint8_t channel, uint8_t addr, const uint8_t *buf, uint16_t len) BANKED;
extern uint8_t rCsuPM(uint16_t *out_value);

extern float adc_read_temp_channel(uint8_t channel);
extern void ec_backup_regs_sync(uint32_t code_value);
extern void ite_etwd_watchdog_init(uint32_t timeout_ms);
extern void ec_power_state_handler(void);
extern void bat_poll_status_and_protect(void) BANKED;
extern void wPM_reg(uint8_t reg_addr);
extern uint8_t kbc_scancode_fifo_pop(void) BANKED;

/* --- BANK2 pure-data ROM tables (PWM descriptors & PS/2->HID tables) --- */
static const __code uint8_t s_pwm_grp_desc_tbl[39] = {
    0x01U, 0x18U, 0x41U, 0x01U, 0x18U, 0x27U, 0x01U, 0x18U, 0x28U, 0x01U, 0x18U, 0x0bU, 0x02U,
    0x01U, 0x18U, 0x42U, 0x01U, 0x18U, 0x2bU, 0x01U, 0x18U, 0x2cU, 0x01U, 0x18U, 0x0bU, 0x04U,
    0x01U, 0x18U, 0x43U, 0x01U, 0x18U, 0x2dU, 0x01U, 0x18U, 0x2eU, 0x01U, 0x18U, 0x0bU, 0x08U
};

static const __code uint8_t s_pwm_chan_desc_tbl[72] = {
    0x01U, 0x18U, 0x02U, 0x01U, 0x18U, 0x0cU, 0x01U, 0x16U, 0x10U,
    0x01U, 0x18U, 0x03U, 0x01U, 0x18U, 0x0cU, 0x01U, 0x16U, 0x11U,
    0x01U, 0x18U, 0x04U, 0x01U, 0x18U, 0x0cU, 0x01U, 0x16U, 0x12U,
    0x01U, 0x18U, 0x05U, 0x01U, 0x18U, 0x0cU, 0x01U, 0x16U, 0x13U,
    0x01U, 0x18U, 0x06U, 0x01U, 0x18U, 0x0dU, 0x01U, 0x16U, 0x14U,
    0x01U, 0x18U, 0x07U, 0x01U, 0x18U, 0x0dU, 0x01U, 0x16U, 0x15U,
    0x01U, 0x18U, 0x08U, 0x01U, 0x18U, 0x0dU, 0x01U, 0x16U, 0x16U,
    0x01U, 0x18U, 0x09U, 0x01U, 0x18U, 0x0dU, 0x01U, 0x16U, 0x17U
};

static const __code uint8_t g_ps2_std_to_hid_tbl[144] = {
    0x00U, 0x42U, 0x00U, 0x3eU, 0x3cU, 0x3aU, 0x3bU, 0x45U, 0x68U, 0x43U, 0x41U, 0x3fU, 0x3dU, 0x2bU, 0x35U, 0x67U,
    0x69U, 0xe2U, 0xe1U, 0x88U, 0xe0U, 0x14U, 0x1eU, 0x00U, 0x6aU, 0x00U, 0x1dU, 0x16U, 0x04U, 0x1aU, 0x1fU, 0x00U,
    0x6bU, 0x06U, 0x1bU, 0x07U, 0x08U, 0x21U, 0x20U, 0x8cU, 0x6cU, 0x2cU, 0x19U, 0x09U, 0x17U, 0x15U, 0x22U, 0x00U,
    0x6dU, 0x11U, 0x05U, 0x0bU, 0x0aU, 0x1cU, 0x23U, 0x00U, 0x6eU, 0x00U, 0x10U, 0x0dU, 0x18U, 0x24U, 0x25U, 0x00U,
    0x6fU, 0x36U, 0x0eU, 0x0cU, 0x12U, 0x27U, 0x26U, 0x00U, 0x70U, 0x37U, 0x38U, 0x0fU, 0x33U, 0x13U, 0x2dU, 0x00U,
    0x71U, 0x87U, 0x34U, 0x00U, 0x2fU, 0x2eU, 0x00U, 0x72U, 0x39U, 0xe5U, 0x28U, 0x30U, 0x00U, 0x31U, 0x00U, 0x73U,
    0x00U, 0x64U, 0x93U, 0x92U, 0x8aU, 0x00U, 0x2aU, 0x8bU, 0x00U, 0x59U, 0x89U, 0x5cU, 0x5fU, 0x85U, 0x00U, 0x00U,
    0x62U, 0x63U, 0x5aU, 0x5dU, 0x5eU, 0x60U, 0x29U, 0x53U, 0x44U, 0x57U, 0x5bU, 0x56U, 0x55U, 0x61U, 0x47U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x40U, 0x00U, 0x48U, 0x00U, 0x00U, 0x32U, 0x94U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x88U
};

static const __code uint8_t g_ps2_ext_to_hid_tbl[136] = {
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x21U, 0xe6U, 0x00U, 0x70U, 0xe4U, 0xb6U, 0x00U, 0x00U, 0x2aU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xe3U,
    0x27U, 0xeaU, 0x00U, 0xe2U, 0x00U, 0x00U, 0x00U, 0xe7U, 0x26U, 0x00U, 0x00U, 0x92U, 0x00U, 0x00U, 0x00U, 0x65U,
    0x25U, 0x00U, 0xe9U, 0x00U, 0xcdU, 0x00U, 0x81U, 0x66U, 0x24U, 0x00U, 0x23U, 0xb7U, 0x00U, 0x00U, 0x00U, 0x82U,
    0x94U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x8aU, 0x00U, 0x54U, 0x00U, 0x00U, 0xb5U, 0x00U, 0x00U,
    0x83U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x58U, 0x00U, 0x00U, 0x00U, 0x83U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x4dU, 0x00U, 0x50U, 0x4aU, 0x00U, 0x00U, 0x6fU,
    0x49U, 0x4cU, 0x51U, 0x00U, 0x4fU, 0x52U, 0x00U, 0x00U, 0x00U, 0x00U, 0x4eU, 0x00U, 0x46U, 0x4bU, 0x00U, 0xf1U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
};

static const __code uint8_t g_ps2_ext_meta_tbl[136] = {
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0xc2U, 0x70U, 0x00U, 0xc0U, 0x70U, 0xc0U, 0x00U, 0x00U, 0xc2U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x70U,
    0xc2U, 0xc0U, 0x00U, 0xc0U, 0x00U, 0x00U, 0x00U, 0x70U, 0xc2U, 0x00U, 0x00U, 0xc1U, 0x00U, 0x00U, 0x00U, 0x70U,
    0xc2U, 0x00U, 0xc0U, 0x00U, 0xc0U, 0x00U, 0x10U, 0x70U, 0xc2U, 0x00U, 0xc2U, 0xc0U, 0x00U, 0x00U, 0x00U, 0x10U,
    0xc1U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xc1U, 0x00U, 0x70U, 0x00U, 0x00U, 0xc0U, 0x00U, 0x00U,
    0xc1U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x70U, 0x00U, 0x00U, 0x00U, 0x10U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x70U, 0x00U, 0x70U, 0x70U, 0x00U, 0x00U, 0xc0U,
    0x70U, 0x70U, 0x70U, 0x00U, 0x70U, 0x70U, 0x00U, 0x00U, 0x00U, 0x00U, 0x70U, 0x00U, 0x70U, 0x70U, 0x00U, 0xf1U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
};

#define PWM_CHAN_DESC_BASE         s_pwm_chan_desc_tbl
#define PWM_GRP_DESC_BASE          s_pwm_grp_desc_tbl
#define PWM_CLK_GATE_REG           XDATA_REG(uint8_t, 0x1823)
#define PWM_FREQ_SCRATCH_ERR       XDATA_REG(uint32_t, 0x96a2)
#define PWM_FREQ_SCRATCH_DIV       XDATA_REG(uint32_t, 0x96a6)
#define PWM_FREQ_SCRATCH_CTR       XDATA_REG(uint32_t, 0x969e)

static __xdata volatile uint8_t *pwm_desc_ptr(const __code uint8_t *base, uint8_t idx, uint8_t stride, uint8_t off)
{
    const __code uint8_t *entry = base + (uint16_t)idx * stride + off;
    uint16_t addr = (uint16_t)(((uint16_t)entry[1] << 8) | entry[2]);
    return XDATA_ARR(uint8_t, addr);
}

/* --------------------------------------------------------------------------
 * pwm_set_duty_pct
 * Original: bank2:895b (109B)
 * Programs PWM duty cycle percentage (0..100) for channel 0..7.
 * -------------------------------------------------------------------------- */
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) BANKED
{
    volatile __xdata uint8_t *pcfsr;
    volatile __xdata uint8_t *dcr;
    volatile __xdata uint8_t *ctr_reg;
    uint8_t shift;
    uint8_t group;
    uint16_t val;

    if (duty_pct > 100U || channel >= 8U) {
        return;
    }

    shift = (uint8_t)((channel & 0x03U) << 1);
    pcfsr = pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 3U);
    group = (uint8_t)((*pcfsr >> shift) & 0x03U);
    if (group != 0U) {
        group--;
    }

    ctr_reg = pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 0U);
    dcr = pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 0U);

    if (duty_pct == 100U) {
        *dcr = *ctr_reg;
    } else {
        val = (uint16_t)(((uint16_t)(*ctr_reg) + 1U) * duty_pct) / 100U;
        *dcr = (uint8_t)val;
    }
}

/* --------------------------------------------------------------------------
 * pwm_disable_channel
 * Original: bank2:89c8 (18B; absorbs LX51 helper bank2:8d20)
 * Clears DCR and CKS/output enable register for PWM channel 0..7.
 * -------------------------------------------------------------------------- */
void pwm_disable_channel(uint8_t channel)
{
    if (channel >= 8U) {
        return;
    }
    *pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 0U) = 0U;
    *pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 6U) = 0U;
}

/* --------------------------------------------------------------------------
 * pwm_set_clock_sel
 * Original: bank2:89ed (67B)
 * Selects PWM prescaler clock group (mode + 1) in PCFSR for channel 0..7.
 * -------------------------------------------------------------------------- */
void pwm_set_clock_sel(uint8_t channel, uint8_t mode)
{
    volatile __xdata uint8_t *pcfsr;
    uint8_t shift;
    uint8_t mask;

    if (channel >= 8U) {
        return;
    }
    shift = (uint8_t)((channel & 0x03U) << 1);
    mask = (uint8_t)(0x03U << shift);
    pcfsr = pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 3U);
    *pcfsr = (uint8_t)((*pcfsr & (uint8_t)~mask) | (((uint8_t)(mode + 1U) << shift) & mask));
}

/* --------------------------------------------------------------------------
 * pwm_set_prescaler
 * Original: bank2:8a54 (57B)
 * Programs 16-bit prescaler divider (CPR lo/hi) for PWM group 0..2.
 * -------------------------------------------------------------------------- */
void pwm_set_prescaler(uint8_t group, uint16_t divider)
{
    if (group >= 3U) {
        return;
    }
    PWM_CLK_GATE_REG &= (uint8_t)~0x02U;
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 6U) = (uint8_t)(divider >> 8);
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 3U) = (uint8_t)(divider & 0xffU);
    PWM_CLK_GATE_REG |= 0x02U;
}

/* --------------------------------------------------------------------------
 * pwm_set_cycle_time
 * Original: bank2:8a8d (37B)
 * Programs cycle time register (CTR) for PWM group 0..2 (ctr_value >= 4).
 * -------------------------------------------------------------------------- */
void pwm_set_cycle_time(uint8_t group, uint8_t ctr_value)
{
    if (group >= 3U || ctr_value < 4U) {
        return;
    }
    PWM_CLK_GATE_REG &= (uint8_t)~0x02U;
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 0U) = ctr_value;
    PWM_CLK_GATE_REG |= 0x02U;
}

/* --------------------------------------------------------------------------
 * pwm_set_frequency
 * Original: bank2:8ab2 (415B)
 * Searches optimal prescaler/CTR pair for `freq_hz` (1..10000 Hz) and writes
 * the resulting divider and cycle time registers for the channel's group.
 * -------------------------------------------------------------------------- */
void pwm_set_frequency(uint8_t channel, uint32_t freq_hz)
{
    uint32_t div_val;
    uint32_t best_div = 0U;
    uint32_t best_ctr = 0xffffffffUL;
    uint32_t freq_p1;
    volatile __xdata uint8_t *ctr_reg;
    volatile __xdata uint8_t *pcfsr;
    uint8_t group;
    uint8_t shift;
    uint8_t mask;
    uint8_t field_mask;

    if (channel >= 8U || freq_hz == 0U || freq_hz > 10000UL) {
        return;
    }

    freq_p1 = freq_hz + 1UL;
    PWM_FREQ_SCRATCH_ERR = 0x0000ffffUL;
    for (div_val = 0xffU; div_val != 0U; div_val--) {
        uint32_t q = (div_val * freq_p1) / 50UL;
        if (q != 0U && q <= 120UL) {
            uint32_t rem = (freq_p1 * div_val) - (q * 50UL);
            if (rem < PWM_FREQ_SCRATCH_ERR) {
                PWM_FREQ_SCRATCH_ERR = rem;
                best_div = q - 1UL;
                best_ctr = div_val;
            }
        }
    }

    PWM_FREQ_SCRATCH_DIV = best_div;
    PWM_FREQ_SCRATCH_CTR = best_ctr;

    if (best_ctr == 0xffffffffUL) {
        return;
    }

    group = (uint8_t)((*pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 3U) >>
                       ((channel & 0x03U) << 1)) & 0x03U);
    if (group >= 3U) {
        return;
    }

    PWM_CLK_GATE_REG &= (uint8_t)~0x02U;
    ctr_reg = pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 0U);
    field_mask = s_pwm_grp_desc_tbl[(uint16_t)group * 13U + 12U];
    *ctr_reg = (uint8_t)best_ctr;
    shift = (uint8_t)((channel & 0x03U) << 1);
    mask = (uint8_t)(field_mask << shift);
    pcfsr = pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 9U);
    *pcfsr = (uint8_t)((*pcfsr & (uint8_t)~mask) | ((uint8_t)(channel << shift) & mask));
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 3U) = (uint8_t)(best_div & 0xffU);
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 6U) = (uint8_t)((best_div >> 8) & 0xffU);
    PWM_CLK_GATE_REG |= 0x02U;
}

/* --------------------------------------------------------------------------
 * pwm_get_clock_sel
 * Original: bank2:8a30 (36B)
 * Returns the 2-bit PCFSR prescaler clock-group field for PWM channel 0..7,
 * or 0xff if `channel` is out of range.
 * -------------------------------------------------------------------------- */
uint8_t pwm_get_clock_sel(uint8_t channel)
{
    volatile __xdata uint8_t *pcfsr;
    uint8_t shift;

    if (channel >= 8U) {
        return 0xffU;
    }
    shift = (uint8_t)((channel & 0x03U) << 1);
    pcfsr = pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 3U);
    return (uint8_t)((*pcfsr >> shift) & 0x03U);
}

/* --------------------------------------------------------------------------
 * pwm_set_frequency_div100
 * Original: bank2:87e7 (372B)
 * Alternate PWM frequency/prescaler solver using divisor 100 (sibling of
 * pwm_set_frequency at bank2:8ab2 which uses divisor 50).
 * -------------------------------------------------------------------------- */
#define PWM_FREQ_ALT_SCRATCH_ERR   XDATA_REG(uint32_t, 0x9617)
#define PWM_FREQ_ALT_SCRATCH_DIV   XDATA_REG(uint32_t, 0x9613)
#define PWM_FREQ_ALT_SCRATCH_CTR   XDATA_REG(uint32_t, 0x961b)
#define PWM_FREQ_ALT_SCRATCH_Q     XDATA_REG(uint32_t, 0x961f)

uint32_t pwm_set_frequency_div100(uint8_t channel, uint8_t freq_hz)
{
    uint32_t div_val;
    uint32_t best_div = 0U;
    uint32_t best_ctr = 0xffffffffUL;
    uint32_t freq_p1;
    volatile __xdata uint8_t *ctr_reg;
    volatile __xdata uint8_t *pcfsr;
    uint8_t group;
    uint8_t shift;
    uint8_t mask;
    uint8_t field_mask;

    PWM_FREQ_ALT_SCRATCH_ERR = 0x0000ffffUL;
    if (channel >= 8U || freq_hz == 0U) {
        return PWM_FREQ_ALT_SCRATCH_ERR;
    }

    freq_p1 = (uint32_t)freq_hz + 1UL;
    PWM_FREQ_ALT_SCRATCH_Q = freq_p1 / 100UL;
    for (div_val = 0xffU; div_val != 0U; div_val--) {
        uint32_t q = (div_val * freq_p1) / 100UL;
        if (q != 0U && q <= 120UL) {
            uint32_t rem = (freq_p1 * div_val) - (q * 100UL);
            if (rem < PWM_FREQ_ALT_SCRATCH_ERR) {
                PWM_FREQ_ALT_SCRATCH_ERR = rem;
                best_div = q - 1UL;
                best_ctr = div_val;
            }
        }
    }

    PWM_FREQ_ALT_SCRATCH_DIV = best_div;
    PWM_FREQ_ALT_SCRATCH_CTR = best_ctr;

    if (best_ctr == 0xffffffffUL) {
        return PWM_FREQ_ALT_SCRATCH_ERR;
    }

    group = (uint8_t)((*pwm_desc_ptr(PWM_CHAN_DESC_BASE, channel, 9U, 3U) >>
                       ((channel & 0x03U) << 1)) & 0x03U);
    if (group >= 3U) {
        return PWM_FREQ_ALT_SCRATCH_ERR;
    }

    PWM_CLK_GATE_REG &= (uint8_t)~0x02U;
    ctr_reg = pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 0U);
    field_mask = s_pwm_grp_desc_tbl[(uint16_t)group * 13U + 12U];
    *ctr_reg = (uint8_t)best_ctr;
    shift = (uint8_t)((channel & 0x03U) << 1);
    mask = (uint8_t)(field_mask << shift);
    pcfsr = pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 9U);
    *pcfsr = (uint8_t)((*pcfsr & (uint8_t)~mask) | ((uint8_t)(channel << shift) & mask));
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 3U) = (uint8_t)(best_div & 0xffU);
    *pwm_desc_ptr(PWM_GRP_DESC_BASE, group, 13U, 6U) = (uint8_t)((best_div >> 8) & 0xffU);
    PWM_CLK_GATE_REG |= 0x02U;

    return PWM_FREQ_ALT_SCRATCH_ERR;
}

/* --- Subsystem constants --- */
#define FAN_PWM_CH0                0U
#define FAN_PWM_CH2                2U
#define FAN_TACH_RPM_NUMERATOR     2156250UL /* 0x0020e6da */
#define FAN_TACH_OVERFLOW          0xffffU
#define FAN_RPM_MIN_CLAMP          2500U     /* 0x09c4 */
#define FAN_RPM_MAX_CLAMP          5500U     /* 0x157c */
#define FAN_RPM_DUTY_DIVISOR       21U       /* 0x15 */
#define FAN_PID_DEADBAND_RPM       50        /* 0x32 */
#define FAN_THERMTRIP_TEMP_C       85        /* 0x55 */
#define FAN_TEMP_CHANNEL_COUNT     6U
#define FAN_TSTATE_COUNT           7U
#define HID_KEY_BUF_LEN            6U

/* --------------------------------------------------------------------------
 * fan0_pwm_init
 * Original: BANK0::caea (63 bytes, previously fan_b0_caea)
 * -------------------------------------------------------------------------- */
void fan0_pwm_init(void) BANKED
{
    pwm_set_duty_pct(FAN_PWM_CH0, 50U);
    pwm_set_clock_sel(FAN_PWM_CH0, 0U);
    pwm_set_prescaler(FAN_PWM_CH0, 1U);
    pwm_set_cycle_time(FAN_PWM_CH0, 0xffU);
    pwm_set_frequency(FAN_PWM_CH0, 10000UL);
    pwm_disable_channel(FAN_PWM_CH0);
    ITE_PWM_DCR0 = 0U;
    ITE_GPIO_GPDRA &= (uint8_t)~0x02U;
}

/* --------------------------------------------------------------------------
 * fan1_pwm_init
 * Original: BANK1::c315 (48 bytes, previously fan_b1_c315)
 * -------------------------------------------------------------------------- */
void fan1_pwm_init(void) BANKED
{
    pwm_set_duty_pct(FAN_PWM_CH2, 50U);
    pwm_set_clock_sel(FAN_PWM_CH2, 2U);
    pwm_set_prescaler(FAN_PWM_CH2, 1U);
    pwm_set_cycle_time(FAN_PWM_CH2, 0xffU);
    pwm_disable_channel(FAN_PWM_CH2);
    ITE_PWM_DCR2 = 0U;
    ITE_PWM_1824 &= (uint8_t)~0x04U;
}

/* --------------------------------------------------------------------------
 * fan_get_pwm_duty
 * Original: BANK1::c3af (6 bytes)
 * -------------------------------------------------------------------------- */
uint8_t fan_get_pwm_duty(void) BANKED
{
    return ITE_PWM_DCR2;
}

/* --------------------------------------------------------------------------
 * fan_set_pwm_duty
 * Original: BANK1::c3b5 (6 bytes)
 * -------------------------------------------------------------------------- */
void fan_set_pwm_duty(uint8_t duty) BANKED
{
    ITE_PWM_DCR2 = duty;
}

/* --------------------------------------------------------------------------
 * fan_read_tach_rpm
 * Original: BANK1::c345 (106 bytes)
 * -------------------------------------------------------------------------- */
uint16_t fan_read_tach_rpm(void)
{
    uint8_t hi = ITE_PWM_F1TMRR;
    uint8_t lo = ITE_PWM_F1TLRR;
    uint16_t tach_count = ((uint16_t)hi << 8) | lo;

    if (tach_count == 0U) {
        return 0U;
    }
    if (tach_count >= FAN_TACH_OVERFLOW) {
        return FAN_TACH_OVERFLOW;
    }
    return (uint16_t)(FAN_TACH_RPM_NUMERATOR / (uint32_t)tach_count);
}

/* --------------------------------------------------------------------------
 * os_set_fan_duty
 * Original: BANK1::c3bb (155 bytes)
 * -------------------------------------------------------------------------- */
void os_set_fan_duty(uint16_t target_rpm) BANKED
{
    uint16_t duty_raw;
    uint8_t duty;

    if (target_rpm >= FAN_RPM_MAX_CLAMP) {
        target_rpm = FAN_RPM_MAX_CLAMP;
    }
    if (target_rpm < FAN_RPM_MIN_CLAMP) {
        target_rpm = FAN_RPM_MIN_CLAMP;
    }

    duty_raw = target_rpm / FAN_RPM_DUTY_DIVISOR;
    duty = (duty_raw >= 0x00ffU) ? 0xffU : (uint8_t)duty_raw;

    ec_log_printf(1U, "OS set duty(%bx) %04x.\n", duty, duty_raw);
    fan_set_pwm_duty(duty);
}

/* --------------------------------------------------------------------------
 * fan_pid_set_duty
 * Original: BANK1::c456 (353 bytes)
 * Absorbs Keil C51 outlined fragments:
 *   BANK1::c5b7, BANK1::c5ba, BANK1::c5cc, BANK1::c5cd, BANK1::c5d9, BANK1::c5e4
 * -------------------------------------------------------------------------- */
void fan_pid_set_duty(void)
{
    uint16_t cur_rpm;
    int16_t rpm_err;
    int16_t abs_err;
    int16_t scaled_err;
    int16_t err_mag;
    uint8_t duty = 0U;
    int8_t prop_term = 0;

    if (g_fan_pid_enable != 1U) {
        return;
    }

    cur_rpm = fan_read_tach_rpm();
    g_fan_measured_rpm_u32 = (uint32_t)cur_rpm;
    if (g_fan_target_rpm == 0UL) {
        return;
    }

    rpm_err = (int16_t)g_fan_target_rpm - (int16_t)cur_rpm;
    abs_err = (rpm_err < 0) ? (int16_t)(-rpm_err) : rpm_err;
    if (abs_err < FAN_PID_DEADBAND_RPM) {
        return;
    }

    if (cur_rpm < FAN_RPM_MIN_CLAMP) {
        prop_term = 0;
    } else {
        scaled_err = rpm_err / 100;
        err_mag = (scaled_err < 0) ? (int16_t)(-rpm_err) : rpm_err;
        prop_term = (int8_t)((err_mag / 100) * 2);
    }

    duty = fan_get_pwm_duty();
    if (g_fan_target_rpm >= (uint32_t)cur_rpm) {
        duty = (duty >= 0xffU) ? 0xffU : (uint8_t)(duty + 1U);
        if (((int16_t)duty + (int16_t)prop_term) >= 255) {
            duty = 0xffU;
        } else {
            duty = (uint8_t)(duty + (uint8_t)prop_term);
        }
    } else {
        duty = (duty == 0U) ? 0U : (uint8_t)(duty - 1U);
        if (((int16_t)duty - (int16_t)prop_term) >= 0) {
            duty = (uint8_t)(duty - (uint8_t)prop_term);
        }
    }

    fan_set_pwm_duty(duty);
    ec_log_printf(1U,
                  "target rpm is %ld, current rpm is %d, pid set duty is 0x%bx, P:%bd\n",
                  g_fan_target_rpm, cur_rpm, duty, prop_term);
}

/* --------------------------------------------------------------------------
 * rPVT_TEMP
 * Original: BANK1::c6ef (162 bytes)
 * Returns Q8.8 fixed-point temperature (integer deg C in high byte).
 * -------------------------------------------------------------------------- */
uint16_t rPVT_TEMP(void)
{
    static __xdata uint8_t cmd_buf[2];
    uint16_t sample = 0U;

    cmd_buf[0] = 0x00U;
    cmd_buf[1] = 0x20U;
    if (smbus_csu_write_cmd(2U, 0x08U, cmd_buf, 2U) != 1U) {
        ec_log_printf(1U, "rPVT_TEMP w fail!\n");
    }

    busy_wait_nop_loops(1000U);

    if (rCsuPM(&sample) == 1U) {
        g_pvt_temp_raw = sample;
        if ((sample >> 8) != 0U) {
            g_pvt_temp_cached = sample;
            return sample;
        }
    }

    return g_pvt_temp_cached;
}

/* --------------------------------------------------------------------------
 * fan_control_tick
 * Original: BANK0::cc8b (54 bytes, previously fan_b0_cc8b)
 * -------------------------------------------------------------------------- */
void fan_control_tick(void)
{
    uint8_t prev_tick;

    if (g_charge_mode_flag == 0U) {
        ec_power_state_handler();
    }

    if ((g_fan_ctrl_tick_div & 0x01U) == 0U) {
        if ((g_sys_power_state == 1U) || (g_sys_power_state == 2U)) {
            fan_set_pwm_duty(0U);
        } else {
            fan_pid_set_duty();
        }
    }

    prev_tick = g_fan_ctrl_tick_div;
    g_fan_ctrl_tick_div = (uint8_t)(prev_tick + 1U);
    if (prev_tick >= 10U) {
        g_fan_ctrl_tick_div = 0U;
    }
}

/* --------------------------------------------------------------------------
 * thermal_update_tstate
 * Original: BANK0::e4d1 (181 bytes)
 * Absorbs Keil C51 outlined helpers: BANK0::e95b, BANK0::e967
 * -------------------------------------------------------------------------- */
uint8_t thermal_update_tstate(uint8_t temp_c)
{
    uint8_t idx;
    uint8_t prev_temp = g_thermal_prev_temp;

    if (temp_c != prev_temp) {
        if (temp_c > prev_temp) {
            for (idx = 0U; idx < FAN_TSTATE_COUNT; idx++) {
                if (temp_c < g_fan_temp_hi_thresh[idx]) {
                    g_thermal_next_tstate = idx;
                    if (idx < g_thermal_prev_tstate) {
                        g_thermal_next_tstate = g_thermal_prev_tstate;
                    }
                    break;
                }
            }
        } else {
            for (idx = 0U; idx < FAN_TSTATE_COUNT; idx++) {
                if (temp_c < g_fan_temp_lo_thresh[idx]) {
                    g_thermal_next_tstate = idx;
                    if (idx > g_thermal_prev_tstate) {
                        g_thermal_next_tstate = g_thermal_prev_tstate;
                    }
                    break;
                }
            }
        }

        ec_log_printf(1U,
                      "TState from %bd to %bd, temp from %bd to %bd.\n",
                      g_thermal_prev_tstate,
                      g_thermal_next_tstate,
                      g_thermal_prev_temp,
                      temp_c);

        g_thermal_prev_temp = temp_c;
        g_thermal_prev_tstate = g_thermal_next_tstate;
    }

    g_fan_active_tstate = g_thermal_next_tstate;
    return g_thermal_next_tstate;
}

/* --------------------------------------------------------------------------
 * fan_control_update
 * Original: BANK0::e586 (624 bytes)
 * Absorbs Keil C51 outlined helpers:
 *   BANK0::e90b, BANK0::e90f, BANK0::e940, BANK0::e94e
 * -------------------------------------------------------------------------- */
void fan_control_update(void) BANKED
{
    uint8_t ch;
    uint8_t idx;
    uint8_t new_tstate;
    int16_t ch_temp;
    int16_t max_temp = 0;
    uint16_t cur_rpm;

    for (ch = 0U; ch < FAN_TEMP_CHANNEL_COUNT; ch++) {
        g_temp_sensor_filtered[ch] = adc_read_temp_channel(ch);
        ch_temp = (int16_t)g_temp_sensor_filtered[ch];
        g_temp_channel_c[ch] = (uint8_t)ch_temp;
        if (ch_temp > max_temp) {
            max_temp = ch_temp;
        }
    }

    if (g_temp_override_deg_c != 0U) {
        max_temp = (int16_t)g_temp_override_deg_c;
    }

    if (max_temp >= FAN_THERMTRIP_TEMP_C) {
        ITE_GPIO_GPDRI |= 0x80U;
        ec_log_printf(1U, "EC output thermtrip trigger.\n");
        ec_backup_regs_sync(2UL);
        ite_etwd_watchdog_init(1000UL);
    } else {
        ITE_GPIO_GPDRI &= (uint8_t)~0x80U;
    }

    g_pvt_temp_deg_c = (uint8_t)(rPVT_TEMP() >> 8);
    ec_log_printf(1U, "MY EC FAN Step: %bd.\n", g_fan_active_tstate);
    ec_log_printf(1U, "MY EC See Temperature: %bd.\n", g_pvt_temp_deg_c);
    ec_log_printf(1U, "MY EC Set PWM Duty: %bd.\n", g_fan_active_duty_pct);

    cur_rpm = fan_read_tach_rpm();
    g_fan_last_rpm = cur_rpm;
    ec_log_printf(1U, "MY EC Get FAN Speed RPM: %d.\n", cur_rpm);
    ec_log_printf(1U, "Current fan rpm is %d.\n", fan_read_tach_rpm());

    if (g_fan_manual_override_en == 1U) {
        pwm_set_duty_pct(FAN_PWM_CH2, g_fan_manual_override_pct);
        return;
    }

    if (g_fan_mode_curr != g_fan_mode_prev) {
        ec_log_printf(1U,
                      "Switch from %s to %s mode.\n",
                      g_fan_mode_names[g_fan_mode_prev],
                      g_fan_mode_names[g_fan_mode_curr]);
        g_fan_mode_prev = g_fan_mode_curr;
        g_tstate_curr = 0U;
    }

    switch ((fan_mode_t)g_fan_mode_curr) {
    case FAN_MODE_MANUAL:
        break;

    case FAN_MODE_AUTO:
    case FAN_MODE_NORMAL:
        new_tstate = thermal_update_tstate(g_pvt_temp_deg_c);
        if (new_tstate != g_tstate_curr) {
            for (idx = 0U; idx < FAN_TSTATE_COUNT; idx++) {
                if (new_tstate == g_tstate_table_7x3[idx].state) {
                    ec_log_printf(1U,
                                  "TState from %bd to %bd, duty:%bd, rpm:%bd.\n",
                                  g_tstate_curr,
                                  g_tstate_table_7x3[idx].state,
                                  g_tstate_table_7x3[idx].duty_pct,
                                  g_tstate_table_7x3[idx].rpm_scaled);
                    g_fan_pid_enable = 0U;
                    pwm_set_duty_pct(FAN_PWM_CH2, g_tstate_table_7x3[idx].duty_pct);
                    g_fan_active_duty_pct = g_tstate_table_7x3[idx].duty_pct;
                }
            }
            g_tstate_curr = new_tstate;
        }
        break;

    case FAN_MODE_MUTE:
        pwm_set_duty_pct(FAN_PWM_CH2, 0U);
        break;

    case FAN_MODE_PERFORMANCE:
        pwm_set_duty_pct(FAN_PWM_CH2, 100U);
        break;

    default:
        break;
    }
}

/* --------------------------------------------------------------------------
 * fan_rpm_poll_tick
 * Original: BANK0::ccc1 (81 bytes)
 * -------------------------------------------------------------------------- */
void fan_rpm_poll_tick(void)
{
    uint16_t rpm;

    g_fan_div5++;
    if ((g_fan_div5 % 5U) != 0U) {
        return;
    }

    g_fan_div5 = 0U;
    g_fan_div12++;
    bat_poll_status_and_protect();
    fan_control_update();

    if (g_fan_div12 == 4U) {
        bat_poll_status_and_protect();
        wPM_reg(6U);
    } else if (g_fan_div12 == 5U) {
        rpm = fan_read_tach_rpm();
        ec_log_printf(1U, "Current fan rpm is %d.\n", rpm);
    } else if (g_fan_div12 >= 12U) {
        g_fan_div12 = 0U;
    }
}

/* --------------------------------------------------------------------------
 * hid_key_buffer_update
 * Original: COMMON::1453 (124 bytes; grouped with fan_thermal in subsystem_map.json,
 * semantically belongs to kbc_hid.c)
 * -------------------------------------------------------------------------- */
uint8_t hid_key_buffer_update(uint8_t is_release, uint8_t usage)
{
    uint8_t idx;

    if (is_release == 1U) {
        for (idx = 0U; idx < HID_KEY_BUF_LEN; idx++) {
            if (g_hid_key_buffer[idx] == usage) {
                g_hid_key_buffer[idx] = 0U;
            }
        }
        return 1U;
    }

    for (idx = 0U; idx < HID_KEY_BUF_LEN; idx++) {
        if (g_hid_key_buffer[idx] == usage) {
            return 1U;
        }
    }

    for (idx = 0U; idx < HID_KEY_BUF_LEN; idx++) {
        if (g_hid_key_buffer[idx] == 0U) {
            g_hid_key_buffer[idx] = usage;
            return 1U;
        }
    }

    return 0U;
}

/* --------------------------------------------------------------------------
 * ps2_translate_scancode
 * Original: COMMON::14cf (190 bytes, previously fan_c_14cf; grouped with fan_thermal
 * in subsystem_map.json, semantically belongs to kbc_hid.c)
 * -------------------------------------------------------------------------- */
uint8_t ps2_translate_scancode(uint8_t scancode) BANKED
{
    uint8_t usage;
    uint8_t meta;
    uint8_t report_type;
    uint8_t is_release;

    if (scancode == 0xe0U) {
        scancode = kbc_scancode_fifo_pop();
        if (scancode == 0xf0U) {
            scancode = kbc_scancode_fifo_pop();
            usage = g_ps2_ext_to_hid_tbl[scancode];
            if (usage == 0U) {
                return 0U;
            }
            meta = g_ps2_ext_meta_tbl[scancode];
            report_type = (uint8_t)(meta >> 4);
            meta &= 0x0fU;
            if (report_type == 0x0fU) {
                return 0U;
            }
            if (report_type == 0x0cU) {
                g_hid_ext_key_usage = 0U;
                g_hid_ext_key_meta = 0U;
                return 0x0cU;
            }
            if (report_type == 0x07U) {
                hid_key_buffer_update(1U, usage);
            }
            return 0x07U;
        }

        usage = g_ps2_ext_to_hid_tbl[scancode];
        if (usage == 0U) {
            return 0U;
        }
        meta = g_ps2_ext_meta_tbl[scancode];
        report_type = (uint8_t)(meta >> 4);
        meta &= 0x0fU;
        if (report_type == 0x0fU) {
            return 0x0fU;
        }
        if (report_type == 0x0cU) {
            g_hid_ext_key_usage = usage;
            g_hid_ext_key_meta = meta;
            return 0x0cU;
        }
        if (report_type == 0x07U) {
            hid_key_buffer_update(0U, usage);
        }
        return 0x07U;
    }

    if (scancode == 0xf0U) {
        scancode = kbc_scancode_fifo_pop();
        usage = g_ps2_std_to_hid_tbl[scancode];
        is_release = 1U;
    } else {
        usage = g_ps2_std_to_hid_tbl[scancode];
        if (usage == 0U) {
            return 0U;
        }
        is_release = 0U;
    }

    hid_key_buffer_update(is_release, usage);
    return 0x07U;
}
