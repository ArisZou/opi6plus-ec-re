/*
 * ec_misc.c — Early EC startup/init, ROM SPI flash helpers, and misc state
 *
 * Rewritten cleanly for SDCC 4.6.0 (--model-large --std-c99) from
 * Orange Pi 6 Plus EC firmware (ITE IT5570E, ec_fw.bin).
 *
 * Original functions covered:
 *   - common:0c1e (ec_state_table_lookup, 52B)
 *   - common:27c1 (ec_timers01_init, 30B)
 *   - common:2869 (ec_hw_iram_init, 87B)
 *   - common:28c0 (ec_flag_iram_clear, 14B)
 *   - common:28cf (ec_early_init, 25B)
 *   - common:28e1 (ec_ram_zero_init, 49B)
 *   - bank0:875f  (spi_flash_select_rom_handler, 34B)
 *   - bank0:883a  (spi_rom_call_tramp, 50B)
 *   - bank0:8899  (spi_flash_set_cmd_addr, 35B)
 *   - bank0:8bc1  (spi_flash_program_page, 49B)
 *   - bank0:9ffb  (ec_state_flag_tick, 37B)
 *   - bank0:be39  (ec_any_flag_active, 53B)
 *   - bank0:c25a  (ec_mode_set_slot, 166B)
 *   - bank0:c300  (ec_mode_get_slot, 85B)
 *   - bank0:c7c8  (spi_rom_call_setup, 57B)
 *   - bank0:f2d8  (flash_backup_read_byte, 46B; absorbs bank0:8ba0)
 *   - bank0:f2e5  (flash_backup_erase_sector, 56B)
 *   - bank0:f31d  (flash_backup_write_byte, 54B)
 *
 * Note: flash_backup_read_byte and flash_backup_write_byte match the extern
 * declarations in src/power.c.
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 core timer & interrupt SFR/SBIT definitions --- */
SFR_AT(SFR_TMOD,           0x89);
SFR_AT(SFR_TL0,            0x8a);
SFR_AT(SFR_TL1,            0x8b);
SFR_AT(SFR_TH0,            0x8c);
SFR_AT(SFR_TH1,            0x8d);

SBIT_AT(SBIT_TR0,          0x8c); /* TCON.4 */
SBIT_AT(SBIT_TF0,          0x8d); /* TCON.5 */
SBIT_AT(SBIT_TR1,          0x8e); /* TCON.6 */
SBIT_AT(SBIT_TF1,          0x8f); /* TCON.7 */
SBIT_AT(SBIT_ET0,          0xa9); /* IE.1 */
SBIT_AT(SBIT_ET1,          0xab); /* IE.3 */
SBIT_AT(SBIT_EA,           0xaf); /* IE.7 */

/* --- Hardware / ROM dispatch registers --- */
#define EC_XDATA_BOOT_MODE        XDATA_REG(uint8_t, 0x008f)
#define EC_SPI_ROM_CMD            XDATA_REG(uint8_t, 0x0098)
#define EC_SPI_ROM_ADDR_HI        XDATA_REG(uint8_t, 0x0095)
#define EC_SPI_ROM_ADDR_MID       XDATA_REG(uint8_t, 0x0096)
#define EC_SPI_ROM_ADDR_LO        XDATA_REG(uint8_t, 0x0097)
#define EC_SPI_FLASH_ID_MANUF     XDATA_REG(uint8_t, 0x009d)
#define EC_SPI_FLASH_ID_DEV       XDATA_REG(uint8_t, 0x009e)
#define EC_SPI_PAGE_BUF_0         XDATA_REG(uint8_t, 0x8200)

#define EC_SMFI_FB_CTRL           XDATA_REG(uint8_t, 0x103e)
#define EC_SMFI_FB_BANK           XDATA_REG(uint8_t, 0x103d)
#define EC_SMFI_FB_MID            XDATA_REG(uint8_t, 0x103c)
#define EC_SMFI_FB_LOW            XDATA_REG(uint8_t, 0x103b)
#define EC_SMFI_FB_DATA           XDATA_REG(uint8_t, 0x103f)

#define EC_EARLY_STATE_BYTE       XDATA_REG(uint8_t, 0x9104)
#define EC_STATE_FLAG_CNT         XDATA_REG(uint8_t, 0x913e)
#define EC_MODE_ID                XDATA_REG(uint8_t, 0x916d)
#define EC_MODE_TBL_0D            ((__xdata uint8_t *)0x916a)
#define EC_MODE_TBL_07            ((__xdata uint8_t *)0x916e)
#define EC_MODE_TBL_08            ((__xdata uint8_t *)0x917a)
#define EC_MODE_TBL_0B            ((__xdata uint8_t *)0x9186)
#define EC_FLAG_GROUP             ((__xdata uint8_t *)0x91b9)
#define EC_FB_STATUS_BYTE         XDATA_REG(uint8_t, 0x91ef)

#define EC_FB_ERASE_BANK          XDATA_REG(uint8_t, 0x96af)
#define EC_FB_ERASE_MID           XDATA_REG(uint8_t, 0x96b0)
#define EC_FB_ERASE_LOW           XDATA_REG(uint8_t, 0x96b1)
#define EC_FB_WRITE_LOW           XDATA_REG(uint8_t, 0x96b2)
#define EC_FB_WRITE_VAL           XDATA_REG(uint8_t, 0x96b3)
#define EC_SPI_ERASE_LOW_ARG      XDATA_REG(uint8_t, 0x96b5)
#define EC_SPI_PROG_LOW_ARG       XDATA_REG(uint8_t, 0x96b7)
#define EC_SPI_ROM_FN_PTR         XDATA_REG(uint16_t, 0x96b8)
#define EC_SPI_ROM_PARAM_A        XDATA_REG(uint8_t, 0x96ba)
#define EC_SPI_ROM_PARAM_B        XDATA_REG(uint8_t, 0x96bb)
#define EC_SPI_ROM_PARAM_C        XDATA_REG(uint8_t, 0x96bc)

/* Verified ROM lookup tables (was 0x0df9 and 0x3cb0..0x3cb5) */
static const __code uint8_t s_ec_state_lut[64] = {
    0x00U, 0xfaU, 0xabU, 0xaaU, 0xfcU, 0xeeU, 0xfaU, 0xfeU, 0xfaU, 0x83U, 0xfaU, 0xeeU, 0xaaU, 0xfaU, 0x02U, 0x84U,
    0x00U, 0x43U, 0x41U, 0x3fU, 0x3dU, 0x3bU, 0x3cU, 0x58U, 0x64U, 0x44U, 0x42U, 0x40U, 0x3eU, 0x0fU, 0x29U, 0x59U,
    0x65U, 0x38U, 0x2aU, 0x70U, 0x1dU, 0x10U, 0x02U, 0x5aU, 0x66U, 0x71U, 0x2cU, 0x1fU, 0x1eU, 0x11U, 0x03U, 0x5bU,
    0x67U, 0x2eU, 0x2dU, 0x20U, 0x12U, 0x05U, 0x04U, 0x5cU, 0x68U, 0x39U, 0x2fU, 0x21U, 0x14U, 0x13U, 0x06U, 0x5dU
};
#define EC_ROM_DISPATCH_ADDR_LO   0x1042U /* was CODE[0x3cb0..0x3cb1] */
#define EC_ROM_DISPATCH_ADDR_HI   0x1041U /* was CODE[0x3cb2..0x3cb3] */
#define EC_ROM_DISPATCH_ADDR_AUX  0x1040U /* was CODE[0x3cb4..0x3cb5] */

/* --- Relocated IRAM state/flag aliases (defined in src/ec_globals.c) --- */
#define IRAM_STATE_REG            g_ec_state_reg
#define IRAM_FLAG_REG             g_pwr_init_mask_19
#define IRAM_EARLY_20             g_kbc_misc_bits_20
#define IRAM_EARLY_22             g_iram_early_22
#define IRAM_EARLY_25             g_iram_early_25
#define IRAM_EARLY_26             g_tmr_shared_bits
#define IRAM_EARLY_27             g_tmr_shared_bits_hi
#define IRAM_EARLY_28             g_iram_early_28
#define IRAM_EARLY_29             g_kbc_mod_bits_29
#define IRAM_EARLY_2A             g_iram_early_2a
#define IRAM_EARLY_40             g_hid_mode_flags
#define IRAM_EARLY_41             g_tmr1_ctrl_flags
#define IRAM_EARLY_96             g_kbs_typematic_lo
#define IRAM_EARLY_B0             g_iram_b0_flags
#define IRAM_EARLY_B1             g_iram_early_b1
#define IRAM_EARLY_B2             g_kbc_status_b2
#define IRAM_EARLY_B4             g_kbs_repeat_meta
#define IRAM_EARLY_B5             g_iram_early_b5

/* --- External helpers from other EC modules --- */
extern void kbc_subsystem_init_987c(void) BANKED;
extern void smfi_sys_reg_init_tbl(void) BANKED;
extern void smfi_rom_op_dispatch(uint8_t op) BANKED;
extern void ec_warm_boot_entry(void);
void spi_rom_call_tramp(uint8_t op);
extern void spi_flash_prep_8874(uint8_t flag);
extern void spi_flash_enter_892e(void);
extern void spi_flash_exit_8936(void);

#define g_delay_ms_scratch        XDATA_REG(uint16_t, 0x96a4)
#define g_early_boot_flags        XDATA_ARR(uint8_t, 0x91d7)
#define g_mode_slot_base          XDATA_ARR(uint8_t, 0x9202)
#define g_mode_05_val             XDATA_REG(uint8_t, 0x9192)
#define EC_SPI_PREP_ARG           XDATA_REG(uint8_t, 0x009a)

/* --------------------------------------------------------------------------
 * disable_global_irqs
 * Original: common:06b5 (7B)
 * Disables global interrupts (EA = 0) with 4-NOP settle sequence.
 * -------------------------------------------------------------------------- */
void disable_global_irqs(void)
{
    SBIT_EA = 0;
    NOP();
    NOP();
    NOP();
    NOP();
}

/* --------------------------------------------------------------------------
 * enable_global_irqs
 * Original: common:06bc (3B)
 * Enables global interrupts (EA = 1).
 * -------------------------------------------------------------------------- */
void enable_global_irqs(void)
{
    SBIT_EA = 1;
}

/* --------------------------------------------------------------------------
 * busy_wait_nop_loops
 * Original: bank0:c949 (19B)
 * Software busy-wait executing `loops` NOP iterations.
 * -------------------------------------------------------------------------- */
void busy_wait_nop_loops(uint16_t loops)
{
    uint16_t i;

    for (i = 0U; i < loops; i++) {
        NOP();
    }
}

/* --------------------------------------------------------------------------
 * timer1_delay_ms
 * Original: common:2809 (51B)
 * Polls Timer1 overflow for `ms` ticks with ET1 masked.
 * -------------------------------------------------------------------------- */
void timer1_delay_ms(uint16_t ms)
{
    g_delay_ms_scratch = ms;
    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();

    while (g_delay_ms_scratch != 0U) {
        SFR_TH1 = 0xfdU;
        SFR_TL1 = 0x00U;
        SBIT_TF1 = 0;
        SBIT_TR1 = 1;
        while (!SBIT_TF1) {
        }
        SBIT_TR1 = 0;
        SBIT_TF1 = 0;
        g_delay_ms_scratch--;
    }

    SBIT_ET1 = 1;
}

/* --------------------------------------------------------------------------
 * ec_state_check_983e
 * Original: bank0:983e (3B)
 * Returns constant 0 for early state table selection.
 * -------------------------------------------------------------------------- */
uint8_t ec_state_check_983e(void)
{
    return 0U;
}

/* --------------------------------------------------------------------------
 * ec_mode_slot_ptr_c361
 * Original: bank0:c361 (11B)
 * Returns pointer to mode slot buffer entry `0x9202 + slot`.
 * -------------------------------------------------------------------------- */
__xdata uint8_t *ec_mode_slot_ptr_c361(uint8_t slot)
{
    return &g_mode_slot_base[slot];
}

/* --------------------------------------------------------------------------
 * ec_mode_get_05_c36c
 * Original: bank0:c36c (11B)
 * Reads and clears the mode 0x05 latched byte at XDATA 0x9192.
 * -------------------------------------------------------------------------- */
uint8_t ec_mode_get_05_c36c(uint8_t slot)
{
    uint8_t val = g_mode_05_val;

    (void)slot;
    g_mode_05_val = 0U;
    return val;
}

/* --------------------------------------------------------------------------
 * early_boot_state_init
 * Original: bank0:a94b (27B; range 1 of fn_B0_c81e)
 * Initializes early boot flag block 0x91d7..0x91dc to 1.
 * -------------------------------------------------------------------------- */
void early_boot_state_init(void)
{
    uint8_t i;

    for (i = 0U; i < 6U; i++) {
        g_early_boot_flags[i] = 1U;
    }
}

/* --------------------------------------------------------------------------
 * spi_rom_dispatch_write
 * Original: bank0:c846 (14B)
 * Writes `val` to the resolved SMFI dispatch XDATA register `dst_addr`.
 * -------------------------------------------------------------------------- */
void spi_rom_dispatch_write(uint16_t dst_addr, uint8_t val)
{
    XDATA_REG(uint8_t, dst_addr) = val;
}

/* --------------------------------------------------------------------------
 * spi_flash_prep_8874
 * Original: bank0:8874 (13B)
 * Stores status/prep byte at 0x009a and invokes smfi_flash_write_status.
 * -------------------------------------------------------------------------- */
void spi_flash_prep_8874(uint8_t flag)
{
    EC_SPI_PREP_ARG = flag;
    spi_rom_call_tramp(SPI_OP_WRITE_STATUS);
}

/* --------------------------------------------------------------------------
 * spi_flash_enter_892e
 * Original: bank0:892e (8B)
 * Invokes SPI flash write-enable handler (smfi_flash_write_enable).
 * -------------------------------------------------------------------------- */
void spi_flash_enter_892e(void)
{
    spi_rom_call_tramp(SPI_OP_WRITE_ENABLE);
}

/* --------------------------------------------------------------------------
 * spi_flash_exit_8936
 * Original: bank0:8936 (8B)
 * Invokes SPI flash write-disable/wait handler (smfi_flash_write_disable_wait).
 * -------------------------------------------------------------------------- */
void spi_flash_exit_8936(void)
{
    spi_rom_call_tramp(SPI_OP_WRITE_DISABLE_WAIT);
}

/* --------------------------------------------------------------------------
 * flash_boot_jump_entry
 * Original: common:0200 (warm-boot re-entry vector)
 * Resets 8051 SP to __start__stack-1 and jumps directly to the live SDCC
 * symbol ec_warm_boot_entry (in unbanked COMMON, src/ec_main.c), preventing
 * stack leakage when jumping out of banked flash-update loops.
 * -------------------------------------------------------------------------- */
void flash_boot_jump_entry(void)
{
#if defined(__SDCC) || defined(SDCC)
    __asm
        .globl __start__stack
        .globl _ec_warm_boot_entry
        mov sp, #(__start__stack - 1)
        ljmp _ec_warm_boot_entry
    __endasm;
#else
    ec_warm_boot_entry();
#endif
}

/* --------------------------------------------------------------------------
 * ec_state_table_lookup
 * Original: common:0c1e (52B)
 * Updates low 6 bits of IRAM state byte and returns LUT value at 0x0df9.
 * -------------------------------------------------------------------------- */
uint8_t ec_state_table_lookup(void)
{
    uint8_t idx = (uint8_t)(IRAM_STATE_REG & 0x3fU);

    EC_EARLY_STATE_BYTE = 0U;
    if (idx == 0x02U) {
        EC_EARLY_STATE_BYTE = (ec_state_check_983e() == 0U) ? 0x09U : 0x0fU;
    }

    IRAM_STATE_REG = (uint8_t)((IRAM_STATE_REG & 0xc0U) | EC_EARLY_STATE_BYTE);
    return s_ec_state_lut[idx];
}

/* --------------------------------------------------------------------------
 * ec_timers01_init
 * Original: common:27c1 (30B)
 * Configures Timer0 (reload 0xfd00, running, IRQ on) and Timer1 (reload 0xfa01, IRQ on).
 * -------------------------------------------------------------------------- */
void ec_timers01_init(void)
{
    SBIT_TR0 = 0;
    SBIT_TF0 = 0;
    SFR_TL0 = 0x00U;
    SFR_TH0 = 0xfdU;
    SFR_TMOD = 0x11U;
    SBIT_TR0 = 1;
    SBIT_ET0 = 1;

    SBIT_TR1 = 0;
    SBIT_TF1 = 0;
    SFR_TL1 = 0x01U;
    SFR_TH1 = 0xfaU;
    SBIT_ET1 = 1;
}

/* --------------------------------------------------------------------------
 * ec_hw_iram_init
 * Original: common:2869 (87B)
 * Initializes early IRAM/SFR control registers and clears XDATA 0x0019..0x001c.
 * -------------------------------------------------------------------------- */
void ec_hw_iram_init(void)
{
    uint8_t addr;

    IRAM_EARLY_B4 = 0x22U;
    IRAM_EARLY_96 = 0x2aU;
    IRAM_EARLY_B5 = 0x30U;
    IRAM_EARLY_25 = 0x0fU;
    IRAM_EARLY_28 = 0x00U;
    IRAM_EARLY_2A = 0x00U;

    IRAM_EARLY_B0 = (uint8_t)((IRAM_EARLY_B0 & 0xc3U) | 0x28U);
    IRAM_EARLY_B2 &= (uint8_t)~0x04U;
    IRAM_EARLY_B1 = (uint8_t)((IRAM_EARLY_B1 & 0x01U) | 0x64U);
    IRAM_EARLY_B2 = (uint8_t)((IRAM_EARLY_B2 | 0x01U) & (uint8_t)~0x38U);
    IRAM_EARLY_B2 |= 0x40U;

    IRAM_EARLY_20 = 0x10U;
    for (addr = 0x19U; addr <= 0x1cU; addr++) {
        XDATA_REG(uint8_t, addr) = 0U;
    }
    IRAM_EARLY_22 = 0U;
}

/* --------------------------------------------------------------------------
 * ec_flag_iram_clear
 * Original: common:28c0 (14B)
 * Clears early state/flag IRAM bytes 0x26, 0x27, 0x29, 0x2b, 0x40, 0x41.
 * -------------------------------------------------------------------------- */
void ec_flag_iram_clear(void)
{
    IRAM_EARLY_26 = 0U;
    IRAM_EARLY_27 = 0U;
    IRAM_STATE_REG = 0U;
    IRAM_EARLY_40 = 0U;
    IRAM_EARLY_41 = 0U;
    IRAM_EARLY_29 = 0U;
}

/* --------------------------------------------------------------------------
 * ec_early_init
 * Original: common:28cf (25B; absorbs common:25a3)
 * Orchestrates early EC hardware init before entering the main loop.
 * -------------------------------------------------------------------------- */
void ec_early_init(void)
{
    kbc_subsystem_init_987c();
    ec_hw_iram_init();
    ec_flag_iram_clear();
    ec_timers01_init();
    smfi_sys_reg_init_tbl();
    EC_XDATA_BOOT_MODE = 0x14U;
}

/* --------------------------------------------------------------------------
 * ec_ram_zero_init
 * Original: common:28e1 (49B)
 * Zeroes fixed XDATA windows 0x0000..0x00ff and 0x9000..0x97ff.
 * Note: Original IDATA 0x20..0xbf wipe is omitted because SDCC crt0 already
 * zeroes DSEG/BSEG/XSEG and uses 0x21..0xFF for the --stack-auto stack.
 * -------------------------------------------------------------------------- */
void ec_ram_zero_init(void)
{
    uint16_t addr;

    for (addr = 0x0000U; addr < 0x0100U; addr++) {
        XDATA_REG(uint8_t, addr) = 0U;
    }
    for (addr = 0x9000U; addr < 0x9800U; addr++) {
        XDATA_REG(uint8_t, addr) = 0U;
    }
}

/* --------------------------------------------------------------------------
 * spi_rom_call_setup
 * Original: bank0:c7c8 (57B)
 * Programs IT5570E SMFI Scratch SRAM0 mirror registers (SCAR0L=0x1040,
 * SCAR0M=0x1041, SCAR0H=0x1042) to mirror the 1 KiB flash window containing
 * live SDCC symbol address `fn_ptr` (with flash bank bits[19:16] in `bank_hi`).
 *
 * FLASH SELF-UPDATE NOTE:
 *   External SPI flash ops (ECINDAR3=0x0f) do not stall internal flash fetches.
 *   Internal SPI flash erase/program ops (ECINDAR3=0x4f, e.g. backup regs or
 *   self-flashing) require the executing routine to reside completely inside
 *   the 1 KiB SCAR0 SRAM mirror without fetching from internal flash; all 15
 *   BANK2 handlers dispatched by smfi_rom_op_dispatch() are self-contained
 *   (zero LCALLs, < 512 B each), though internal flash self-writes should still
 *   be bench-verified on real IT5570E silicon.
 * -------------------------------------------------------------------------- */
void spi_rom_call_setup(uint8_t bank_hi, uint16_t fn_ptr)
{
    __xdata uint8_t *ctrl_ptr;

    EC_SPI_ROM_PARAM_A = bank_hi;
    EC_SPI_ROM_PARAM_B = (uint8_t)(fn_ptr >> 8);
    EC_SPI_ROM_PARAM_C = (uint8_t)(fn_ptr & 0xffU);
    EC_SPI_ROM_FN_PTR  = fn_ptr;

    ctrl_ptr = (__xdata uint8_t *)EC_ROM_DISPATCH_ADDR_LO;
    *ctrl_ptr = 0x80U;
    spi_rom_dispatch_write(EC_ROM_DISPATCH_ADDR_HI, EC_SPI_ROM_PARAM_B);
    spi_rom_dispatch_write(EC_ROM_DISPATCH_ADDR_AUX, EC_SPI_ROM_PARAM_C);
    *ctrl_ptr = (uint8_t)(bank_hi & 0x0fU);
}

/* --------------------------------------------------------------------------
 * spi_rom_call_tramp
 * Original: bank0:883a (50B)
 * Dispatches an SMFI SPI flash operation by spi_flash_op_t enum ID with
 * global interrupts disabled via smfi_rom_op_dispatch() (BANK2, flash_smfi.c).
 * -------------------------------------------------------------------------- */
void spi_rom_call_tramp(uint8_t op)
{
    disable_global_irqs();
    smfi_rom_op_dispatch(op);
    enable_global_irqs();
}

/* --------------------------------------------------------------------------
 * spi_flash_select_rom_handler
 * Original: bank0:875f (34B)
 * Dispatches SPI flash vendor program handler based on JEDEC MFR/DEV ID.
 * -------------------------------------------------------------------------- */
void spi_flash_select_rom_handler(void)
{
    uint8_t op;

    if (EC_SPI_FLASH_ID_MANUF == 0xbfU) {
        op = (EC_SPI_FLASH_ID_DEV == 0x01U) ? SPI_OP_AAI_BYTE_PROG : SPI_OP_AAI_WORD_PROG;
    } else {
        op = SPI_OP_PAGE_PROG_256;
    }
    spi_rom_call_tramp(op);
}

/* --------------------------------------------------------------------------
 * spi_flash_set_cmd_addr
 * Original: bank0:8899 (35B)
 * Loads SPI command byte and 24-bit address, then invokes erase routine.
 * -------------------------------------------------------------------------- */
void spi_flash_set_cmd_addr(uint8_t cmd, uint8_t addr_hi, uint8_t addr_mid)
{
    EC_SPI_ROM_CMD = cmd;
    EC_SPI_ROM_ADDR_HI = addr_hi;
    EC_SPI_ROM_ADDR_MID = addr_mid;
    EC_SPI_ROM_ADDR_LO = EC_SPI_ERASE_LOW_ARG;
    spi_rom_call_tramp(SPI_OP_ERASE_ADDR);
}

/* --------------------------------------------------------------------------
 * spi_flash_program_page
 * Original: bank0:8bc1 (49B)
 * Writes 1st byte and 24-bit address, then runs internal flash program seq.
 * -------------------------------------------------------------------------- */
void spi_flash_program_page(uint8_t data, uint8_t addr_hi, uint8_t addr_mid)
{
    EC_SPI_PAGE_BUF_0 = data;
    EC_SPI_ROM_ADDR_HI = addr_hi;
    EC_SPI_ROM_ADDR_MID = addr_mid;
    EC_SPI_ROM_ADDR_LO = EC_SPI_PROG_LOW_ARG;
    spi_rom_call_tramp(SPI_OP_INT_WRITE_ENABLE);
    spi_rom_call_tramp(SPI_OP_INT_PROG_BYTE);
    spi_rom_call_tramp(SPI_OP_INT_WRITE_DISABLE);
}

/* --------------------------------------------------------------------------
 * ec_state_flag_tick
 * Original: bank0:9ffb (37B)
 * Advances debounce counter for IRAM flag bits 4 and 5.
 * -------------------------------------------------------------------------- */
void ec_state_flag_tick(void)
{
    uint8_t prev;

    if ((IRAM_FLAG_REG & 0x20U) != 0U) {
        IRAM_FLAG_REG &= (uint8_t)~0x20U;
        EC_STATE_FLAG_CNT = 0U;
    }

    prev = EC_STATE_FLAG_CNT;
    EC_STATE_FLAG_CNT = (uint8_t)(prev + 1U);
    if (prev >= 2U) {
        EC_STATE_FLAG_CNT = 0U;
        if ((IRAM_FLAG_REG & 0x10U) != 0U) {
            IRAM_FLAG_REG &= (uint8_t)~0x10U;
        }
    }
}

/* --------------------------------------------------------------------------
 * ec_any_flag_active
 * Original: bank0:be39 (53B)
 * Returns 1 if any of the 6 flags at 0x91b9..0x91be equals 1.
 * -------------------------------------------------------------------------- */
uint8_t ec_any_flag_active(void)
{
    uint8_t i;

    for (i = 0U; i < 6U; i++) {
        if (EC_FLAG_GROUP[i] == 1U) {
            return 1U;
        }
    }
    return 0U;
}

/* --------------------------------------------------------------------------
 * ec_mode_set_slot
 * Original: bank0:c25a (166B)
 * Updates mode ID / slot entry depending on active mode state.
 * -------------------------------------------------------------------------- */
void ec_mode_set_slot(uint8_t slot, uint8_t value)
{
    __xdata uint8_t *dst;

    if (slot == 0U) {
        EC_MODE_ID = value;
        if (value == 1U || value == 2U || value == 9U || value == 10U) {
            dst = ec_mode_slot_ptr_c361(0U);
            *dst = value;
        }
        return;
    }

    switch (EC_MODE_ID) {
    case 0x01U:
    case 0x0aU:
        if (slot < 3U) {
            dst = ec_mode_slot_ptr_c361(slot);
            *dst = value;
        }
        if (slot == 2U) {
            g_main_loop_flag_91ee = 1U;
        }
        break;
    case 0x02U:
        if (slot < 4U) {
            dst = ec_mode_slot_ptr_c361(slot);
            *dst = value;
        }
        if (slot == 3U) {
            g_main_loop_flag_91ee = 1U;
        }
        break;
    case 0x09U:
        if (slot < 2U) {
            dst = ec_mode_slot_ptr_c361(slot);
            *dst = value;
        }
        if (slot == 1U) {
            g_main_loop_flag_91ee = 1U;
        }
        break;
    case 0x0bU:
        if (slot < 3U) {
            EC_MODE_TBL_0B[slot - 1U] = value;
        }
        break;
    default:
        break;
    }
}

/* --------------------------------------------------------------------------
 * ec_mode_get_slot
 * Original: bank0:c300 (85B)
 * Reads mode slot value from the table corresponding to active EC_MODE_ID.
 * -------------------------------------------------------------------------- */
uint8_t ec_mode_get_slot(uint8_t slot)
{
    switch (EC_MODE_ID) {
    case 0x0dU: return EC_MODE_TBL_0D[slot];
    case 0x05U: return ec_mode_get_05_c36c(slot);
    case 0x07U: return EC_MODE_TBL_07[slot];
    case 0x08U: return EC_MODE_TBL_08[slot];
    case 0x0bU: return EC_MODE_TBL_0B[slot];
    default:    return 0U;
    }
}

/* --------------------------------------------------------------------------
 * flash_backup_read_byte
 * Original: bank0:f2d8 (46B; absorbs bank0:8ba0)
 * Reads one byte from backup SPI flash via SMFI indirect registers 0x103b..0x103f.
 * -------------------------------------------------------------------------- */
uint8_t flash_backup_read_byte(uint8_t bank, uint8_t mid, uint8_t low)
{
    EC_SMFI_FB_CTRL = 0x40U;
    EC_SMFI_FB_BANK = bank;
    EC_SMFI_FB_MID = mid;
    EC_SMFI_FB_LOW = low;
    return EC_SMFI_FB_DATA;
}

/* --------------------------------------------------------------------------
 * flash_backup_erase_sector
 * Original: bank0:f2e5 (56B)
 * Erases a backup flash sector (mid >= 0xe0) via ROM SPI command 0xd7.
 * Returns 1 if erased, 0 if address is outside the backup region.
 * -------------------------------------------------------------------------- */
uint8_t flash_backup_erase_sector(uint8_t bank, uint8_t mid, uint8_t low)
{
    EC_FB_ERASE_BANK = bank;
    EC_FB_ERASE_MID = mid;
    EC_FB_ERASE_LOW = low;

    if (mid < 0xe0U) {
        return 0U;
    }

    spi_flash_prep_8874(0U);
    spi_flash_enter_892e();
    EC_SPI_ERASE_LOW_ARG = EC_FB_ERASE_LOW;
    spi_flash_set_cmd_addr(0xd7U, EC_FB_ERASE_BANK, EC_FB_ERASE_MID);
    spi_flash_exit_8936();
    return 1U;
}

/* --------------------------------------------------------------------------
 * flash_backup_write_byte
 * Original: bank0:f31d (54B)
 * Programs one byte into backup flash (mid >= 0xe0) via ROM SPI page program.
 * -------------------------------------------------------------------------- */
void flash_backup_write_byte(uint8_t bank, uint8_t mid, uint8_t low, uint8_t val)
{
    EC_FB_ERASE_MID = bank;
    EC_FB_ERASE_LOW = mid;
    EC_FB_WRITE_LOW = low;
    EC_FB_WRITE_VAL = val;

    if (mid >= 0xe0U) {
        spi_flash_prep_8874(0U);
        EC_SPI_PROG_LOW_ARG = EC_FB_WRITE_LOW;
        spi_flash_program_page(EC_FB_WRITE_VAL, EC_FB_ERASE_MID, EC_FB_ERASE_LOW);
        EC_FB_STATUS_BYTE = 0x78U;
    }
}
