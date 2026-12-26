/*
 * intc_gctrl.c - Interrupt controller (INTC), Wake-Up Control (WUC) edge
 * handlers, EC2I Super-I/O bridge init, GCTRL reset/delay helpers, and
 * ECPM power-down helper.
 *
 * Accounts for all 40 functions mapped to "intc_gctrl" in tools/subsystem_map.json:
 *   - Core INTC/GCTRL/EC2I/ECPM: common:002e, 03c3, 03f8, 05f6, 06cf;
 *     bank0:a7f1, a808, a91f, c854, cbf2.
 *   - INTC/WUC IRQ handlers: bank0:ea97, eaac, eacd, eadd, eaf1, eb01, eb17,
 *     eb3f, ebca, ebff, ec50, ec7f, ec9f, ecc1, ece0, ecff, ed43, edbc, edf4,
 *     ee14, ee4b, ee6c, eea3, eeb5.
 *   - Misclassified ADC helpers (using g_adc_chan_desc_tbl @ 0x62df):
 *       bank2:8050, bank2:80be, and Keil outlined fragments bank2:8200,
 *       bank2:8203, bank2:8210, bank2:8235 (absorbed into the C helpers below).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core interrupt & power-control SFR/SBIT definitions --- */
SFR_AT(SFR_PCON,  0x87);
SBIT_AT(SBIT_EX1, 0xaa); /* IE.2 */
SBIT_AT(SBIT_EA,  0xaf); /* IE.7 */

/* --- g_iram_b0_flags and g_intc_override_byte relocated to src/ec_globals.c --- */

/* --- Shared Keil overlay scratch used by misclassified ADC routines --- */
#define g_adc_mask_scratch        XDATA_REG(uint8_t, 0x9698)
#define g_adc_idx_scratch         XDATA_REG(uint8_t, 0x9699)
#define g_adc_dis_mask_scratch    XDATA_REG(uint8_t, 0x9607)
#define g_adc_dis_idx_scratch     XDATA_REG(uint8_t, 0x9608)
#define g_adc_reg_shadow          XDATA_REG(uint8_t, 0x960c)

/* --- Constants --- */
#define DELAY_1MS_SPIN_ITERS      0x42U /* 66 writes to GCTRL_BADDRSEL */
#define EC2I_SIO_PAIR_COUNT       20U   /* 0x14 {index, data} pairs at 0x3cb6 */
#define ADC_CHANNEL_COUNT         8U
#define ADC_DESC_STRIDE           15U   /* 5 x 3-byte Keil generic pointers */
#define PWR_BTN_DEBOUNCE_LOOPS    200U

/* --- External subsystem declarations --- */
extern void busy_wait_nop_loops(uint16_t loops);
extern void intc_pre_dispatch_hook(void);
extern void intc_post_dispatch_hook(void);
extern void intc_isr3_bit0_hook(void);
extern void intc_isr3_bit3_hook(void);
extern void uart2_rx_cmd_parser(void);
extern void smba_slave_hw_isr(void) BANKED;
extern void smbb_slave_hw_isr(void) BANKED;
extern void ps2_ch1_isr_body(void) BANKED;
extern void ps2_ch2_isr_body(void) BANKED;
extern void ps2_ch3_isr_body(void) BANKED;
extern void pmc2_intc_isr3_bit1_handler(void) BANKED;
extern void adc_post_enable_init(uint8_t arg) BANKED;

/* --- Forward declarations for local INTC/WUC handlers dispatched by isr_ext1_intc --- */
void intc_isr0_bit4_handler(void);
void intc_isr1_bit3_handler(void);
void intc_isr1_bit7_handler(void);
void intc_isr2_bit0_handler(void);
void intc_isr8_bit3_handler(void);
void intc_isr19_bit7_handler(void);
void intc_isr20_bit0_handler(void);
void intc_isr20_bit1_handler(void);
void intc_uart2_rx_handler(void);
void intc_ivect_37_handler(void);
void wuc2_bit3_handler(void);
void wuc2_bit2_handler(void);
void wuc2_bit1_handler(void);
void wuc5_bit0_handler(void);
void wuc5_bit2_handler(void);
void wuc5_bit5_handler(void);
void wuc6_bit6_handler(void);
void wuc8_bit0_handler(void);
void wuc8_bit2_handler(void);
void wuc7_bit3_handler(void);
void wuc7_bit4_handler(void);
void wuc7_bit5_handler(void);
void wuc9_bit4_handler(void);
void wuc9_bit5_handler(void);
void wuc9_bit7_pwr_btn_handler(void);
void wuc10_bit0_lid_handler(void);
void wuc10_bit5_handler(void);
void wuc10_bit7_handler(void);
void wuc11_bit0_handler(void);
void wuc13_bit3_handler(void);
void wuc13_bit6_handler(void);

/* --------------------------------------------------------------------------
 * iram_b0_set_bit7
 * Original: COMMON::002e (7 bytes)
 * Note: Uses indirect IRAM addressing (MOV R0,#0xb0; @R0), not SFR P3.
 * -------------------------------------------------------------------------- */
void iram_b0_set_bit7(void)
{
    g_iram_b0_flags = (uint8_t)(g_iram_b0_flags | 0x80U);
}

/* --------------------------------------------------------------------------
 * intc_isr3_bit0_handler
 * Original: COMMON::03c3 (21 bytes)
 * -------------------------------------------------------------------------- */
void intc_isr3_bit0_handler(void)
{
    iram_b0_set_bit7();
    ITE_INTC_IER3 = (uint8_t)(ITE_INTC_IER3 & 0xfeU);
    ITE_INTC_ISR3 = 0x01U;
    g_tmr_shared_bits |= 0x01U; /* bit 0x30 */
    intc_isr3_bit0_hook();
}

/* --------------------------------------------------------------------------
 * intc_isr3_bit3_handler
 * Original: COMMON::03f8 (16 bytes)
 * -------------------------------------------------------------------------- */
void intc_isr3_bit3_handler(void)
{
    ITE_INTC_IER3 = (uint8_t)(ITE_INTC_IER3 & 0xf7U);
    ITE_INTC_ISR3 = 0x08U;
    intc_isr3_bit3_hook();
}

/* --------------------------------------------------------------------------
 * isr_ext1_intc
 * Original: COMMON::05f6 (105 bytes)
 * IT5570E INT1 vector handler: switch-dispatches all 39 active non-RET IVECT
 * slots decoded from ec_fw.bin (0x09c1 / 0x09e1..0x0b40) directly to live C
 * handlers (SDCC emits __sdcc_banked_call automatically for banked targets).
 * -------------------------------------------------------------------------- */
void isr_ext1_intc(void) INTERRUPT(2) USING_BANK(2)
{
    if ((g_intc_override_byte & 0x40U) != 0U) {
        intc_pre_dispatch_hook();
    } else {
        uint8_t ivect = ITE_INTC_IVECT;

        switch (ivect) {
        case 0x14U: intc_isr0_bit4_handler();       break; /* bank0:ea97 */
        case 0x16U: wuc2_bit3_handler();            break; /* bank0:eaac */
        case 0x19U: smba_slave_hw_isr();            break; /* bank0:e1bd (BANK0) */
        case 0x1aU: smbb_slave_hw_isr();            break; /* bank0:e208 (BANK0) */
        case 0x1bU: intc_isr1_bit3_handler();       break; /* common:0138 */
        case 0x1fU: intc_isr1_bit7_handler();       break; /* bank0:eaf1 */
        case 0x20U: intc_isr2_bit0_handler();       break; /* bank0:eb01 */
        case 0x22U: ps2_ch3_isr_body();             break; /* common:015c (BANK1) */
        case 0x23U: ps2_ch2_isr_body();             break; /* common:01ab (BANK1) */
        case 0x24U: ps2_ch1_isr_body();             break; /* common:0371 (BANK1) */
        case 0x25U: wuc2_bit2_handler();            break; /* bank0:eb17 */
        case 0x28U: intc_isr3_bit0_handler();       break; /* common:03c3 */
        case 0x29U: pmc2_intc_isr3_bit1_handler();  break; /* common:03d8 (BANK1) */
        case 0x2bU: intc_isr3_bit3_handler();       break; /* common:03f8 */
        case 0x2fU: wuc2_bit1_handler();            break; /* bank0:eb3f */
        case 0x36U: intc_uart2_rx_handler();        break; /* common:0426 -> bank0:eb64 */
        case 0x37U: intc_ivect_37_handler();        break; /* bank0:ebbe */
        case 0x40U: wuc5_bit0_handler();            break; /* bank0:ebca */
        case 0x42U: wuc5_bit2_handler();            break; /* bank0:ebff */
        case 0x45U: wuc5_bit5_handler();            break; /* bank0:ec20 */
        case 0x53U: intc_isr8_bit3_handler();       break; /* bank0:ec38 */
        case 0x5eU: wuc6_bit6_handler();            break; /* bank0:ec50 */
        case 0x65U: wuc8_bit0_handler();            break; /* bank0:ec7f */
        case 0x67U: wuc8_bit2_handler();            break; /* bank0:ec9f */
        case 0x6bU: wuc7_bit3_handler();            break; /* bank0:ecc1 */
        case 0x6cU: wuc7_bit4_handler();            break; /* bank0:ece0 */
        case 0x6dU: wuc7_bit5_handler();            break; /* bank0:ecff */
        case 0x79U: wuc9_bit4_handler();            break; /* bank0:ed29 */
        case 0x7aU: wuc9_bit5_handler();            break; /* bank0:ed37 */
        case 0x7cU: wuc9_bit7_pwr_btn_handler();    break; /* bank0:ed43 */
        case 0x7dU: wuc10_bit0_lid_handler();       break; /* bank0:edbc */
        case 0x82U: wuc10_bit5_handler();           break; /* bank0:edf4 */
        case 0x84U: wuc10_bit7_handler();           break; /* bank0:ee14 */
        case 0x85U: wuc11_bit0_handler();           break; /* bank0:ee33 */
        case 0x93U: wuc13_bit3_handler();           break; /* bank0:ee4b */
        case 0x96U: wuc13_bit6_handler();           break; /* bank0:ee6c */
        case 0xafU: intc_isr19_bit7_handler();      break; /* bank0:ee9c */
        case 0xb0U: intc_isr20_bit0_handler();      break; /* bank0:eea3 */
        case 0xb1U: intc_isr20_bit1_handler();      break; /* bank0:eeb5 */
        default:                                    break;
        }
    }

    intc_post_dispatch_hook();
}

/* --------------------------------------------------------------------------
 * ite_intc_init
 * Original: COMMON::06cf (91 bytes; tail-calls enable_global_irqs @ 0x06bc)
 * Clears all INTC pending status registers (ISR0..ISR20), enables INT1 and EA.
 * -------------------------------------------------------------------------- */
void ite_intc_init(void)
{
    ITE_INTC_ISR0  = 0xffU;
    ITE_INTC_ISR1  = 0xffU;
    ITE_INTC_ISR2  = 0xffU;
    ITE_INTC_ISR3  = 0xffU;
    ITE_INTC_ISR4  = 0xffU;
    ITE_INTC_ISR5  = 0xffU;
    ITE_INTC_ISR6  = 0xffU;
    ITE_INTC_ISR7  = 0xffU;
    ITE_INTC_ISR8  = 0xffU;
    ITE_INTC_ISR9  = 0xffU;
    ITE_INTC_ISR10 = 0xffU;
    ITE_INTC_ISR11 = 0xffU;
    ITE_INTC_ISR12 = 0xffU;
    ITE_INTC_ISR13 = 0xffU;
    ITE_INTC_ISR14 = 0xffU;
    ITE_INTC_ISR15 = 0xffU;
    ITE_INTC_ISR16 = 0xffU;
    ITE_INTC_ISR17 = 0xffU;
    ITE_INTC_ISR18 = 0xffU;
    ITE_INTC_ISR19 = 0xffU;
    ITE_INTC_ISR20 = 0xffU;
    SBIT_EX1 = 1;
    SBIT_EA  = 1;
}

/* --------------------------------------------------------------------------
 * delay_1ms_spin
 * Original: BANK0::a7f1 (23 bytes)
 * Busy-waits ~1 ms via 66 dummy writes to ITE_GCTRL_BADDRSEL.
 * -------------------------------------------------------------------------- */
void delay_1ms_spin(void)
{
    for (g_delay_spin_idx = 0U; g_delay_spin_idx < DELAY_1MS_SPIN_ITERS; g_delay_spin_idx++) {
        ITE_GCTRL_BADDRSEL = 0x00U;
    }
}

/* --------------------------------------------------------------------------
 * delay_ms_busy
 * Original: BANK0::a808 (32 bytes)
 * -------------------------------------------------------------------------- */
void delay_ms_busy(uint16_t ms)
{
    g_delay_ms_rem = ms;
    do {
        delay_1ms_spin();
        g_delay_ms_rem--;
    } while (g_delay_ms_rem != 0U);
}

/* --------------------------------------------------------------------------
 * gctrl_save_and_clear_rsts
 * Original: BANK0::a91f (16 bytes)
 * -------------------------------------------------------------------------- */
void gctrl_save_and_clear_rsts(void)
{
    g_gctrl_rsts_saved = ITE_GCTRL_RSTS;
    ITE_GCTRL_RSTS = (uint8_t)(ITE_GCTRL_RSTS | 0x03U);
}

/* --------------------------------------------------------------------------
 * ec2i_write_sio_table
 * Original: BANK0::c854 (108 bytes)
 * Enables EC2I bridge, writes 20 {index, data} pairs from ROM 0x3cb6,
 * polling IBCTL bit 2 between writes, then disables the bridge.
 * -------------------------------------------------------------------------- */
static const __code uint8_t g_ec2i_sio_init_tbl[40] = {
    0x07U, 0x06U, 0x70U, 0x01U, 0x30U, 0x01U, 0x07U, 0x05U, 0x70U, 0x0cU,
    0x30U, 0x01U, 0x07U, 0x11U, 0x70U, 0x00U, 0x30U, 0x01U, 0x07U, 0x12U,
    0x70U, 0x00U, 0x30U, 0x01U, 0x07U, 0x04U, 0x30U, 0x00U, 0x07U, 0x10U,
    0x62U, 0x03U, 0x63U, 0x80U, 0x30U, 0x01U, 0x07U, 0x0fU, 0x30U, 0x01U
};

void ec2i_write_sio_table(void)
{
    uint8_t i;
    uint8_t pos = 0U;

    ITE_EC2I_LSIOHA = (uint8_t)(ITE_EC2I_LSIOHA | 0x01U);
    ITE_EC2I_IBMAE  = (uint8_t)(ITE_EC2I_IBMAE  | 0x01U);
    ITE_EC2I_IBCTL  = (uint8_t)(ITE_EC2I_IBCTL  | 0x01U);

    for (i = 0U; i < EC2I_SIO_PAIR_COUNT; i++) {
        ITE_EC2I_IHIOA = 0x00U;
        ITE_EC2I_IHD   = g_ec2i_sio_init_tbl[pos++];
        while ((ITE_EC2I_IBCTL & 0x04U) != 0U) {
            /* wait until EC2I input buffer is free */
        }

        ITE_EC2I_IHIOA = 0x01U;
        ITE_EC2I_IHD   = g_ec2i_sio_init_tbl[pos++];
        while ((ITE_EC2I_IBCTL & 0x04U) != 0U) {
            /* wait until EC2I input buffer is free */
        }
    }

    ITE_EC2I_LSIOHA = (uint8_t)(ITE_EC2I_LSIOHA & 0xfeU);
    ITE_EC2I_IBMAE  = (uint8_t)(ITE_EC2I_IBMAE  & 0xfeU);
    ITE_EC2I_IBCTL  = (uint8_t)(ITE_EC2I_IBCTL  & 0xfeU);
}

/* --------------------------------------------------------------------------
 * ecpm_enter_power_down
 * Original: BANK0::cbf2 (25 bytes)
 * Sets CGCTRL1=1 and PCON=2 (8051 Power-Down), executes 8 NOPs, clears GPDRE.1.
 * -------------------------------------------------------------------------- */
void ecpm_enter_power_down(void)
{
    ITE_ECPM_CGCTRL1 = 0x01U;
    SFR_PCON = 0x02U;
    NOP();
    NOP();
    NOP();
    NOP();
    NOP();
    NOP();
    NOP();
    NOP();
    ITE_GPIO_GPDRE = (uint8_t)(ITE_GPIO_GPDRE & 0xfdU);
}

/* --- Internal helper for standard WUC clear-and-toggle-edge handlers --- */
static void wuc_clear_and_toggle_edge(__xdata volatile uint8_t *wuesr,
                                      __xdata volatile uint8_t *wuemr,
                                      uint8_t mask)
{
    *wuesr = (uint8_t)(*wuesr | mask);
    if ((*wuemr & mask) == 0U) {
        *wuemr = (uint8_t)(*wuemr | mask);
    } else {
        *wuemr = (uint8_t)(*wuemr & (uint8_t)~mask);
    }
}

/* --------------------------------------------------------------------------
 * INTC ISR handlers (bank0:ea97, eacd, eadd, eaf1, eb01, eea3, eeb5)
 * -------------------------------------------------------------------------- */

/* Original: BANK0::ea97 (20 bytes) */
void intc_isr0_bit4_handler(void)
{
    ITE_INTC_IER0 = (uint8_t)(ITE_INTC_IER0 & 0xefU);
    ITE_INTC_ISR0 = 0x10U;
    g_intc_isr0_bit4_flag = 1U;
}

/* Original: BANK0::eacd (16 bytes) */
void intc_isr1_bit1_handler(void)
{
    ITE_INTC_IER1 = (uint8_t)(ITE_INTC_IER1 & 0xfdU);
    ITE_INTC_ISR1 = 0x02U;
    g_tmr_shared_bits_hi |= 0x10U; /* bit 0x3c */
}

/* Original: BANK0::eadd (16 bytes) */
void intc_isr1_bit2_handler(void)
{
    ITE_INTC_IER1 = (uint8_t)(ITE_INTC_IER1 & 0xfbU);
    ITE_INTC_ISR1 = 0x04U;
    g_tmr_shared_bits_hi |= 0x20U; /* bit 0x3d */
}

/* Original: BANK0::eaf1 (16 bytes) */
void intc_isr1_bit7_handler(void)
{
    ITE_INTC_IER1 = (uint8_t)(ITE_INTC_IER1 & 0x7fU);
    ITE_INTC_ISR1 = 0x80U;
    g_tmr_shared_bits_hi |= 0x04U; /* bit 0x3a */
}

/* Original: BANK0::eb01 (18 bytes) */
void intc_isr2_bit0_handler(void)
{
    ITE_INTC_IER2 = (uint8_t)(ITE_INTC_IER2 & 0xfeU);
    ITE_INTC_ISR2 = 0x01U;
    g_intc_isr2_bit0_flag = 1U;
}

/* Original: COMMON::0138 (18 bytes; tail-calls 1B RET at bank0:eaed) */
void intc_isr1_bit3_handler(void)
{
    ITE_INTC_IER1 = (uint8_t)(ITE_INTC_IER1 & 0xf7U);
    ITE_INTC_ISR1 = 0x08U;
    g_tmr_shared_bits |= 0x80U; /* bit 0x37 */
}

/* Original: COMMON::0426 (13 bytes; clears ISR4.6 via bank2:9076(0x26), reads UART2 IIR, calls eb64) */
void intc_uart2_rx_handler(void)
{
    ITE_INTC_ISR4 = 0x40U;
    (void)ITE_UART2_2702;
    uart2_rx_cmd_parser();
}

/* Original: BANK0::ebbe (4 bytes) */
void intc_ivect_37_handler(void)
{
    g_pwr_init_mask_19 |= 0x04U;
}

/* Original: BANK0::ec38 (14 bytes) */
void intc_isr8_bit3_handler(void)
{
    ITE_INTC_IER8 = (uint8_t)(ITE_INTC_IER8 & 0xf7U);
    ITE_INTC_ISR8 = 0x08U;
}

/* Original: BANK0::ee9c (7 bytes) */
void intc_isr19_bit7_handler(void)
{
    ITE_INTC_ISR19 = 0x80U;
}

/* Original: BANK0::eea3 (18 bytes) */
void intc_isr20_bit0_handler(void)
{
    ITE_INTC_IER20 = (uint8_t)(ITE_INTC_IER20 & 0xfeU);
    ITE_INTC_ISR20 = 0x01U;
    g_intc_isr20_bit0_flag = 1U;
}

/* Original: BANK0::eeb5 (19 bytes) */
void intc_isr20_bit1_handler(void)
{
    ITE_INTC_IER20 = (uint8_t)(ITE_INTC_IER20 & 0xfdU);
    ITE_INTC_ISR20 = 0x02U;
    g_intc_isr20_bit1_flag = 1U;
}

/* --------------------------------------------------------------------------
 * WUC wake-up edge handlers (bank0:eaac..ee6c)
 * -------------------------------------------------------------------------- */

/* Original: BANK0::eaac (31 bytes) */
void wuc2_bit3_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR2, &ITE_WUC_WUEMR2, 0x08U);
    g_pwr_init_mask_1d |= 0x40U;
}

/* Original: BANK0::eb17 (31 bytes) */
void wuc2_bit2_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR2, &ITE_WUC_WUEMR2, 0x04U);
    g_pwr_init_mask_1d |= 0x10U;
}

/* Original: BANK0::eb3f (31 bytes) */
void wuc2_bit1_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR2, &ITE_WUC_WUEMR2, 0x02U);
    g_pwr_init_mask_1e |= 0x02U;
}

/* Original: BANK0::ebca (52 bytes) */
void wuc5_bit0_handler(void)
{
    ITE_WUC_WUESR5 = (uint8_t)(ITE_WUC_WUESR5 | 0x01U);
    if ((ITE_WUC_WUEMR5 & 0x01U) == 0U) {
        ITE_WUC_WUEMR5 = (uint8_t)(ITE_WUC_WUEMR5 | 0x01U);
        g_pwr_wake_mask |= 0x02U;
    } else {
        ITE_WUC_WUEMR5 = (uint8_t)(ITE_WUC_WUEMR5 & 0xfeU);
        g_pwr_wake_mask |= 0x01U;
    }
    if ((ITE_GPIO_GPDRH & 0x01U) != 0U) {
        g_btn_event_flags |= 0x02U;
    } else {
        g_btn_event_flags &= (uint8_t)~0x02U;
    }
    g_btn_event_flags |= 0x01U;
}

/* Original: BANK0::ebff (31 bytes) */
void wuc5_bit2_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR5, &ITE_WUC_WUEMR5, 0x04U);
    g_btn_event_flags |= 0x04U;
}

/* Original: BANK0::ec20 (11 bytes) */
void wuc5_bit5_handler(void)
{
    ITE_WUC_WUESR5 = (uint8_t)(ITE_WUC_WUESR5 | 0x20U);
    g_pwr_init_mask_19 |= 0x08U;
}

/* Original: BANK0::ec50 (31 bytes) */
void wuc6_bit6_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR6, &ITE_WUC_WUEMR6, 0x40U);
    g_pwr_init_mask_1a |= 0x08U;
}

/* Original: BANK0::ec7f (31 bytes) */
void wuc8_bit0_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR8, &ITE_WUC_WUEMR8, 0x01U);
    g_btn_event_flags |= 0x10U;
}

/* Original: BANK0::ec9f (31 bytes) */
void wuc8_bit2_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR8, &ITE_WUC_WUEMR8, 0x04U);
    g_btn_event_flags |= 0x40U;
}

/* Original: BANK0::ecc1 (31 bytes) */
void wuc7_bit3_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR7, &ITE_WUC_WUEMR7, 0x08U);
    g_pwr_init_mask_1a |= 0x01U;
}

/* Original: BANK0::ece0 (31 bytes) */
void wuc7_bit4_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR7, &ITE_WUC_WUEMR7, 0x10U);
    g_sys_event_flags |= 0x04U;
}

/* Original: BANK0::ecff (31 bytes) */
void wuc7_bit5_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR7, &ITE_WUC_WUEMR7, 0x20U);
    g_pwr_init_mask_1d |= 0x01U;
}

/* Original: BANK0::ed29 (14 bytes) */
void wuc9_bit4_handler(void)
{
    ITE_WUC_WUESR9 = (uint8_t)(ITE_WUC_WUESR9 | 0x10U);
    g_pwr_init_mask_1a |= 0x02U;
    g_pwr_init_mask_1a &= (uint8_t)~0x02U;
}

/* Original: BANK0::ed37 (11 bytes) */
void wuc9_bit5_handler(void)
{
    ITE_WUC_WUESR9 = (uint8_t)(ITE_WUC_WUESR9 | 0x20U);
    g_sys_event_flags |= 0x01U;
}

/* --------------------------------------------------------------------------
 * wuc9_bit7_pwr_btn_handler
 * Original: BANK0::ed43 (121 bytes)
 * Handles power-button edge (WUESR9.7 / GPDRB.3), updates hold latch and
 * drives GPDRJ.4 indicator, and sets G3 resume flag on button release in G3.
 * -------------------------------------------------------------------------- */
void wuc9_bit7_pwr_btn_handler(void)
{
    ITE_WUC_WUESR9 = (uint8_t)(ITE_WUC_WUESR9 | 0x80U);
    g_sys_event_flags |= 0x08U;

    if ((ITE_GPIO_GPDRB & 0x08U) != 0U) {
        g_sys_event_flags &= (uint8_t)~0x10U;
        if (g_pwr_btn_release_flag == 1U) {
            g_pwr_btn_release_flag = 2U;
        }
    } else {
        g_sys_event_flags |= 0x10U;
        g_pwr_btn_release_flag = 1U;
    }

    if ((g_pwr_flags & 0x01U) != 0U) {
        if ((ITE_GPIO_GPDRB & 0x08U) != 0U) {
            ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ & 0xefU);
        } else {
            busy_wait_nop_loops(PWR_BTN_DEBOUNCE_LOOPS);
            if ((ITE_GPIO_GPDRB & 0x08U) == 0U) {
                ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ | 0x10U);
            }
        }
    }

    if ((g_sys_power_state == PWR_STATE_G3) && (g_pwr_btn_release_flag == 2U)) {
        g_pwr_btn_release_flag = 0U;
        g_pwr_flags |= 0x02U;
    }
}

/* Original: BANK0::edbc (52 bytes) */
void wuc10_bit0_lid_handler(void)
{
    ITE_WUC_WUESR10 = (uint8_t)(ITE_WUC_WUESR10 | 0x01U);
    if ((ITE_WUC_WUEMR10 & 0x01U) == 0U) {
        ITE_WUC_WUEMR10 = (uint8_t)(ITE_WUC_WUEMR10 | 0x01U);
        g_pwr_wake_mask |= 0x08U;
    } else {
        ITE_WUC_WUEMR10 = (uint8_t)(ITE_WUC_WUEMR10 & 0xfeU);
        g_pwr_wake_mask |= 0x04U;
    }
    if ((ITE_GPIO_GPDRB & 0x20U) != 0U) {
        g_sys_event_flags |= 0x40U;
    } else {
        g_sys_event_flags &= (uint8_t)~0x40U;
    }
    g_sys_event_flags |= 0x20U;
}

/* Original: BANK0::edf4 (31 bytes) */
void wuc10_bit5_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR10, &ITE_WUC_WUEMR10, 0x20U);
    g_pwr_init_mask_1d |= 0x02U;
}

/* Original: BANK0::ee14 (31 bytes) */
void wuc10_bit7_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR10, &ITE_WUC_WUEMR10, 0x80U);
    g_pwr_init_mask_1e |= 0x10U;
}

/* Original: BANK0::ee33 (11 bytes) */
void wuc11_bit0_handler(void)
{
    ITE_WUC_WUESR11 = (uint8_t)(ITE_WUC_WUESR11 | 0x01U);
    g_pwr_init_mask_1e |= 0x20U;
}

/* Original: BANK0::ee4b (31 bytes) */
void wuc13_bit3_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR13, &ITE_WUC_WUEMR13, 0x08U);
    g_pwr_init_mask_1a |= 0x10U;
}

/* Original: BANK0::ee6c (31 bytes) */
void wuc13_bit6_handler(void)
{
    wuc_clear_and_toggle_edge(&ITE_WUC_WUESR13, &ITE_WUC_WUEMR13, 0x40U);
    g_pwr_init_mask_1a |= 0x04U;
}

/* ==========================================================================
 * MISCLASSIFIED ADC FUNCTIONS (mapped to intc_gctrl in subsystem_map.json)
 * Descriptor layout at g_adc_chan_desc_tbl (0x62df), stride 15 bytes:
 *   +0:  VCHxCTL  (3B Keil generic ptr: tag=0x01 XDATA, hi, lo)
 *   +3:  VCHxDATL (3B)
 *   +6:  VCHxDATM (3B)
 *   +9:  GPCRIx   (3B)
 *   +12: VCHx_CFG (3B CODE/XDATA ptr)
 * Outlined fragments BANK2::8200, 8203, 8210, 8235 are absorbed below.
 * ========================================================================== */

static uint16_t adc_desc_ptr_addr(uint8_t ch, uint8_t field_off)
{
    uint16_t base = (uint16_t)((uint16_t)ch * ADC_DESC_STRIDE + field_off);
    return (uint16_t)(((uint16_t)g_adc_chan_desc_tbl[base + 1U] << 8) |
                      g_adc_chan_desc_tbl[base + 2U]);
}

/* --------------------------------------------------------------------------
 * adc_channels_enable_mask  [MISCLASSIFIED: ADC, not INTC/GCTRL]
 * Original: BANK2::8050 (110 bytes)
 * -------------------------------------------------------------------------- */
void adc_channels_enable_mask(uint8_t mask)
{
    g_adc_mask_scratch = mask;
    if (mask == 0U) {
        return;
    }

    for (g_adc_idx_scratch = 0U; g_adc_idx_scratch < ADC_CHANNEL_COUNT; g_adc_idx_scratch++) {
        uint8_t bit = (uint8_t)(1U << g_adc_idx_scratch);
        if ((bit & g_adc_mask_scratch) != 0U) {
            uint16_t gpcr_addr = adc_desc_ptr_addr(g_adc_idx_scratch, 9U);
            uint16_t ctl_addr  = adc_desc_ptr_addr(g_adc_idx_scratch, 0U);

            g_adc_reg_shadow = (uint8_t)(g_adc_reg_shadow | bit);
            XDATA_REG(uint8_t, gpcr_addr) = 0x00U;
            if (g_adc_idx_scratch < 4U) {
                XDATA_REG(uint8_t, ctl_addr) = (uint8_t)(0x80U + g_adc_idx_scratch);
            } else {
                XDATA_REG(uint8_t, ctl_addr) = 0x90U;
            }
        }
    }

    adc_post_enable_init(g_adc_idx_scratch);
}

/* --------------------------------------------------------------------------
 * adc_channels_disable_mask  [MISCLASSIFIED: ADC, not INTC/GCTRL]
 * Original: BANK2::80be (107 bytes)
 * -------------------------------------------------------------------------- */
void adc_channels_disable_mask(uint8_t mask)
{
    g_adc_dis_mask_scratch = mask;
    if (mask == 0U) {
        return;
    }

    for (g_adc_dis_idx_scratch = 0U; g_adc_dis_idx_scratch < ADC_CHANNEL_COUNT; g_adc_dis_idx_scratch++) {
        uint8_t bit = (uint8_t)(1U << g_adc_dis_idx_scratch);
        if ((bit & g_adc_dis_mask_scratch) != 0U) {
            uint16_t gpcr_addr = adc_desc_ptr_addr(g_adc_dis_idx_scratch, 9U);
            uint16_t ctl_addr  = adc_desc_ptr_addr(g_adc_dis_idx_scratch, 0U);

            g_adc_reg_shadow = (uint8_t)(g_adc_reg_shadow & (uint8_t)~bit);
            XDATA_REG(uint8_t, gpcr_addr) = 0x80U;
            if (g_adc_dis_idx_scratch < 4U) {
                XDATA_REG(uint8_t, ctl_addr) = 0x9fU;
            } else {
                XDATA_REG(uint8_t, ctl_addr) = 0x80U;
            }
        }
    }
}
