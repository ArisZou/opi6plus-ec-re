/*
 * timers.c - Hardware timers (Timer 0/1/2), software callback timer,
 * and ITE IT5570E ETWD external timer / watchdog configuration.
 *
 * All 26 functions grouped under "timers" in tools/subsystem_map.json are
 * accounted for below (including compiler-outlined helper fragments from
 * BANK2::8f98..8fec absorbed back into their parent C expressions).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core timer & interrupt SFR/SBIT definitions --- */
SFR_AT(SFR_TL0,    0x8a);
SFR_AT(SFR_TL1,    0x8b);
SFR_AT(SFR_TH0,    0x8c);
SFR_AT(SFR_TH1,    0x8d);
SFR_AT(SFR_T2CON,  0xc8);
SFR_AT(SFR_T2MOD,  0xc9);
SFR_AT(SFR_RCAP2L, 0xca);
SFR_AT(SFR_RCAP2H, 0xcb);
SFR_AT(SFR_TL2,    0xcc);
SFR_AT(SFR_TH2,    0xcd);

SBIT_AT(SBIT_TF0,  0x8d); /* TCON.5 */
SBIT_AT(SBIT_TR1,  0x8e); /* TCON.6 */
SBIT_AT(SBIT_TF1,  0x8f); /* TCON.7 */
SBIT_AT(SBIT_TR2,  0xca); /* T2CON.2 */
SBIT_AT(SBIT_TF2,  0xcf); /* T2CON.7 */
SBIT_AT(SBIT_ET2,  0xad); /* IE.5 */

/* --- External subsystem declarations --- */
extern void ec_self_shutdown_hold(void);

/* --- Subsystem constants --- */
#define TIMER0_RELOAD_TH0          0xfdU
#define TIMER1_RELOAD_TL1          0x01U
#define TIMER1_RELOAD_TH1          0xfaU
#define TIMER2_RELOAD_TH2          0xfdU
#define DEBOUNCE_THRESHOLD_MS      15U       /* 0x0f */
#define PWR_BTN_HOLD_TIMEOUT_MS    8000U     /* 0x1f40 */

#define PWR_FLAG_BTN_DEBOUNCE_EN   0x20U
#define PWR_FLAG_LID_DEBOUNCE_EN   0x40U
#define SYS_EVT_PWR_HOLD_EN        0x10U
#define SYS_EVT_LID_EVENT          0x20U
#define BTN_EVT_PWR_BTN            0x01U
#define TMR_BIT_TMR1_DONE          0x04U     /* bit 0x32 in byte 0x26 */
#define TMR_BIT_TMR0_1MS           0x20U     /* bit 0x35 in byte 0x26 */
#define TMR1_FLAG_RELOAD_REQ       0x10U

#define ET1_MAX_PERIOD_MS          86400000UL /* 0x05265c00 (24 hours) */
#define ET1_PRESCALER_2_THRESH_MS  16000000UL /* 0x00f42400 */
#define ET1_PRESCALER_1_THRESH_MS  500000UL   /* 0x0007a120 */

#define WDT_MIN_PERIOD_MS          1000UL     /* 0x03e8 */
#define WDT_MAX_PERIOD_MS          1800000UL  /* 0x1b7740 (30 min) */
#define WDT_PRESCALER_2_THRESH_MS  60000UL    /* 0xea60 */
#define WDT_PRESCALER_1_THRESH_MS  1800UL     /* 0x0708 */

#define ETWD_DIV_32HZ              3125UL     /* 0x0c35: (ms / 3125) * 100 = 32 Hz */
#define ETWD_SCALE_32HZ            100UL
#define ETWD_DIV_1024HZ            1000UL     /* 0x03e8: (ms / 1000) * 1024 */
#define ETWD_SCALE_1024HZ          1024UL
#define ETWD_SCALE_32768HZ         3276UL     /* 0x0ccc: (ms * 3276) / 100 */
#define ETWD_DIV_32768HZ           100UL

#define ETWD_ISR7_ET1_FLAG         0x04U

/* --------------------------------------------------------------------------
 * timer0_reload_1ms
 * Original: COMMON::279b (9 bytes)
 * -------------------------------------------------------------------------- */
static void timer0_reload_1ms(void)
{
    SFR_TL0 = 0x00U;
    SFR_TH0 = TIMER0_RELOAD_TH0;
    SBIT_TF0 = 0;
}

/* --------------------------------------------------------------------------
 * timer1_stop_and_clear
 * Original: COMMON::27ba (7 bytes)
 * -------------------------------------------------------------------------- */
static void timer1_stop_and_clear(void)
{
    SBIT_TR1 = 0;
    SBIT_TF1 = 0;
    g_tmr_shared_bits &= (uint8_t)~TMR_BIT_TMR1_DONE;
}

/* --------------------------------------------------------------------------
 * timer0_countdown_tick
 * Original: BANK0::d2c3 (45 bytes)
 * -------------------------------------------------------------------------- */
void timer0_countdown_tick(void)
{
    if (g_tmr0_countdown_a > 0U) {
        g_tmr0_countdown_a--;
    }
    if (g_tmr0_countdown_b > 0U) {
        g_tmr0_countdown_b--;
    }
}

/* --------------------------------------------------------------------------
 * timer0_1ms_tick
 * Original: BANK0::cd12 (67 bytes)
 * -------------------------------------------------------------------------- */
void timer0_1ms_tick(void)
{
    timer0_countdown_tick();

    if ((g_pwr_flags & PWR_FLAG_LID_DEBOUNCE_EN) != 0U) {
        g_lid_debounce_cnt++;
        if (g_lid_debounce_cnt >= DEBOUNCE_THRESHOLD_MS) {
            g_pwr_flags &= (uint8_t)~PWR_FLAG_LID_DEBOUNCE_EN;
            g_sys_event_flags |= SYS_EVT_LID_EVENT;
            g_lid_debounce_cnt = 0U;
        }
    } else {
        g_lid_debounce_cnt = 0U;
    }

    if ((g_pwr_flags & PWR_FLAG_BTN_DEBOUNCE_EN) != 0U) {
        g_pwr_btn_debounce_cnt++;
        if (g_pwr_btn_debounce_cnt >= DEBOUNCE_THRESHOLD_MS) {
            g_pwr_flags &= (uint8_t)~PWR_FLAG_BTN_DEBOUNCE_EN;
            g_btn_event_flags |= BTN_EVT_PWR_BTN;
            g_pwr_btn_debounce_cnt = 0U;
        }
    } else {
        g_pwr_btn_debounce_cnt = 0U;
    }
}

/* --------------------------------------------------------------------------
 * sw_timer_clear
 * Original: BANK1::9384 (16 bytes)
 * -------------------------------------------------------------------------- */
void sw_timer_clear(void)
{
    g_sw_timer_cnt = 0U;
    g_sw_timer_target = 0U;
    g_sw_timer_active = 0U;
}

/* --------------------------------------------------------------------------
 * timer2_hw_start
 * Original: BANK1::92fa (17 bytes)
 * -------------------------------------------------------------------------- */
void timer2_hw_start(void)
{
    SFR_T2MOD = 0x00U;
    SFR_T2CON = 0x00U;
    SFR_TL2 = 0x00U;
    SFR_TH2 = TIMER2_RELOAD_TH2;
    SBIT_TF2 = 0;
    SBIT_ET2 = 1;
    SBIT_TR2 = 1;
}

/* --------------------------------------------------------------------------
 * timer2_hw_stop
 * Original: BANK1::930b (8 bytes)
 * -------------------------------------------------------------------------- */
void timer2_hw_stop(void)
{
    SBIT_TF2 = 0;
    SBIT_TR2 = 0;
    sw_timer_clear();
}

/* --------------------------------------------------------------------------
 * sw_timer_start_cb
 * Original: BANK1::9314 (52 bytes; previously tmr_b1_9314)
 * Schedules a one-shot software timer callback without toggling charge mode.
 * -------------------------------------------------------------------------- */
void sw_timer_start_cb(uint16_t target_ticks, void (*callback)(void))
{
    g_sw_timer_target_arg = target_ticks;
    if (g_sw_timer_active == 1U) {
        return;
    }

    g_sw_timer_cnt = 0U;
    g_sw_timer_target = g_sw_timer_target_arg;
    g_sw_timer_cb = callback;
    timer2_hw_start();
    g_sw_timer_active = 1U;
}

/* --------------------------------------------------------------------------
 * sw_timer_start
 * Original: BANK1::c1c6 (60 bytes)
 * Schedules a one-shot software timer callback and sets g_charge_mode_flag.
 * -------------------------------------------------------------------------- */
void sw_timer_start(uint16_t target_ticks, void (*callback)(void))
{
    if (g_sw_timer_active == 1U) {
        return;
    }

    g_charge_mode_flag = 1U;
    g_sw_timer_cnt = 0U;
    g_sw_timer_target = target_ticks;
    g_sw_timer_cb = callback;
    timer2_hw_start();
    g_sw_timer_active = 1U;
}

/* --------------------------------------------------------------------------
 * timer2_sw_dispatch
 * Original: BANK1::9348 (60 bytes)
 * -------------------------------------------------------------------------- */
uint8_t timer2_sw_dispatch(void)
{
    void (*cb)(void);

    if (g_sw_timer_cnt < g_sw_timer_target) {
        g_sw_timer_cnt++;
        return 0U;
    }

    sw_timer_clear();
    cb = g_sw_timer_cb;
    if (cb != 0) {
        cb();
    }
    timer2_hw_stop();
    return 1U;
}

/* --------------------------------------------------------------------------
 * charge_mode_timer_cb
 * Original: BANK1::c1bf (7 bytes) — placed in COMMON so the 2-byte software
 * timer callback pointer passed to sw_timer_start() is valid from isr_timer2.
 * -------------------------------------------------------------------------- */
void charge_mode_timer_cb(void)
{
    g_charge_tick_flag = 1U;
}

/* --------------------------------------------------------------------------
 * isr_timer0
 * Original: COMMON::0598 (94 bytes)
 * -------------------------------------------------------------------------- */
void isr_timer0(void) INTERRUPT(1) USING_BANK(2)
{
    timer0_reload_1ms();
    timer0_1ms_tick();
    g_tmr_shared_bits |= TMR_BIT_TMR0_1MS;

    if (g_delay_ms_cnt > 0) {
        g_delay_ms_cnt--;
        if (g_delay_ms_cnt == 0) {
            g_delay_flag_lo = 0xffU;
            g_delay_flag_hi = 0xffU;
        }
    }

    if ((g_sys_event_flags & SYS_EVT_PWR_HOLD_EN) != 0U) {
        g_pwr_btn_hold_ticks++;
        if (g_pwr_btn_hold_ticks >= PWR_BTN_HOLD_TIMEOUT_MS) {
            ec_self_shutdown_hold();
        }
    } else {
        g_pwr_btn_hold_ticks = 0U;
    }
}

/* --------------------------------------------------------------------------
 * isr_timer1
 * Original: COMMON::065f (40 bytes)
 * -------------------------------------------------------------------------- */
void isr_timer1(void) INTERRUPT(3) USING_BANK(2)
{
    timer1_stop_and_clear();
    if ((g_tmr1_ctrl_flags & TMR1_FLAG_RELOAD_REQ) != 0U) {
        g_tmr_shared_bits |= TMR_BIT_TMR1_DONE;
        g_tmr1_ctrl_flags &= (uint8_t)~TMR1_FLAG_RELOAD_REQ;
        SFR_TL1 = TIMER1_RELOAD_TL1;
        SFR_TH1 = TIMER1_RELOAD_TH1;
        SBIT_TF1 = 0;
        SBIT_TR1 = 1;
    }
}

/* --------------------------------------------------------------------------
 * isr_timer2
 * Original: COMMON::0692 (35 bytes)
 * -------------------------------------------------------------------------- */
void isr_timer2(void) INTERRUPT(5) USING_BANK(2)
{
    SBIT_TF2 = 0;
    SFR_RCAP2L = 0x00U;
    SFR_RCAP2H = TIMER2_RELOAD_TH2;
    timer2_sw_dispatch();
}

/* --------------------------------------------------------------------------
 * ite_etwd_ext_timer1_init
 * Original: BANK2::8dec (174 bytes)
 * Absorbs Keil C51 outlined fragments:
 *   BANK2::8f98, 8f9a, 8f9d, 8fa4, 8fab, 8fb3, 8fc8, 8fcc, 8fd5, 8fe1, 8fec
 * Configures ITE IT5570E external timer 1 (24-bit count) and clears ISR7 bit 2.
 * -------------------------------------------------------------------------- */
void ite_etwd_ext_timer1_init(uint32_t period_ms)
{
    uint8_t prescaler;
    uint32_t count;

    if ((period_ms == 0UL) || (period_ms > ET1_MAX_PERIOD_MS)) {
        return;
    }

    if (period_ms > ET1_PRESCALER_2_THRESH_MS) {
        prescaler = 2U;
        count = (period_ms / ETWD_DIV_32HZ) * ETWD_SCALE_32HZ;
    } else if (period_ms > ET1_PRESCALER_1_THRESH_MS) {
        prescaler = 1U;
        count = (period_ms / ETWD_DIV_1024HZ) * ETWD_SCALE_1024HZ;
    } else {
        prescaler = 0U;
        count = (period_ms * ETWD_SCALE_32768HZ) / ETWD_DIV_32768HZ;
    }

    ITE_INTC_ISR7 = ETWD_ISR7_ET1_FLAG;
    ITE_ETWD_ET1PSR = prescaler;
    ITE_ETWD_ET1CNTLHR = (uint8_t)(count >> 16);
    ITE_ETWD_ET1CNTLMR = (uint8_t)(count >> 8);
    ITE_ETWD_ET1CNTLLR = (uint8_t)count;
}

/* --------------------------------------------------------------------------
 * ite_etwd_watchdog_init
 * Original: BANK2::8ec3 (192 bytes)
 * Absorbs Keil C51 outlined fragments:
 *   BANK2::8f9d, 8fa4, 8fab, 8fb3, 8fe1, 8fec
 * Configures ITE IT5570E watchdog timer timeout (1000 ms .. 1800000 ms).
 * -------------------------------------------------------------------------- */
void ite_etwd_watchdog_init(uint32_t timeout_ms)
{
    uint8_t prescaler;
    uint32_t count;

    if ((timeout_ms < WDT_MIN_PERIOD_MS) || (timeout_ms > WDT_MAX_PERIOD_MS)) {
        return;
    }

    if (timeout_ms > WDT_PRESCALER_2_THRESH_MS) {
        prescaler = 2U;
        count = (timeout_ms / ETWD_DIV_32HZ) * ETWD_SCALE_32HZ;
    } else if (timeout_ms > WDT_PRESCALER_1_THRESH_MS) {
        prescaler = 1U;
        count = (timeout_ms / ETWD_DIV_1024HZ) * ETWD_SCALE_1024HZ;
    } else {
        prescaler = 0U;
        count = (timeout_ms * ETWD_SCALE_32768HZ) / ETWD_DIV_32768HZ;
    }

    ITE_ETWD_ETPSR = prescaler;
    ITE_ETWD_ETCNTLHR = 0xffU;
    ITE_ETWD_ETWCFG |= 0x30U;
    ITE_ETWD_ETWCTRL = (uint8_t)((ITE_ETWD_ETWCTRL | 0x10U) & (uint8_t)~0x20U);
    ITE_ETWD_EWDCNTHR = (uint8_t)(count >> 8);
    ITE_ETWD_EWDCNTLR = (uint8_t)count;
}
