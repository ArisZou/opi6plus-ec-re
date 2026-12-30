/*
 * flash_smfi.c - Shared Memory Flash Interface (SMFI), RAM-resident SPI flash
 * indirect-mode command routines, internal/external flash checksum & verify,
 * HRAM window & mirror control, PMC1 flash bootloader loop, and external SPI
 * flash firmware header / board-ID management.
 *
 * Accounts for all 52 functions mapped to "flash_smfi" in tools/subsystem_map.json:
 *   - RAM-resident SPI flash indirect-mode routines (executed via trampoline 0x883a):
 *       bank0:8044, 80f1, 81be, 825c, 82f2, 8393, 8423, 84d2, 8584, 8675,
 *       8788, 89f7, 8a8e, 8b05.
 *   - SMFI indirect read, checksum, verify & init helpers:
 *       bank0:893e, c4a4, c5a9, c619, c8c0, d708; common:2912.
 *   - HRAM window, mirror, SPI update wait, FBC/size config & PMC1 boot loop:
 *       bank0:f023, f035, f03c, f05d, f091, f09c, f0b2, f0c2, f223, f24f, fe00.
 *   - External SPI flash header & board-ID routines:
 *       bank1:af5e, af9b, b16a, b1db, b246, b293.
 *   - Misclassified GPIO helpers preserved here with flags:
 *       bank0:f278 (GPCRH3..6 = 0x80 input mode, falls into f27d)
 *       bank0:f27d (GPCRH3..6 = val writer)
 *   - Compiler-outlined helpers / fragments absorbed into their callers:
 *       bank1:b136 (header mismatch log helper -> ext_flash_parse_fw_header)
 *       bank1:b32c (board-ID update log helper -> ext_flash_update_board_id)
 *       bank1:b35f, b362, b36c, b37d, b38c, b3c1, b3c7, b3ce, b3cf, b3df
 *       (tiny 1B..19B byte-shift, offset-add, mode-set, and XDATA-load fragments).
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- 8051 Timer 1 SFR/SBIT definitions (used for SPI flash polling timeouts) --- */
SFR_AT(SFR_TH1,   0x8d);
SFR_AT(SFR_TL1,   0x8b);
SBIT_AT(SBIT_TR1, 0x8e); /* TCON.6 */
SBIT_AT(SBIT_TF1, 0x8f); /* TCON.7 */
SBIT_AT(SBIT_ET1, 0xab); /* IE.3 */

/* --- SPI flash command opcodes --- */
#define SPI_CMD_WRSR              0x01U
#define SPI_CMD_PP                0x02U
#define SPI_CMD_WRDI              0x04U
#define SPI_CMD_RDSR              0x05U
#define SPI_CMD_WREN              0x06U
#define SPI_CMD_FAST_READ         0x0bU
#define SPI_CMD_EWSR              0x50U
#define SPI_CMD_RDID              0x9fU
#define SPI_CMD_RES               0xabU
#define SPI_CMD_AAI_WORD          0xadU
#define SPI_CMD_AAI_BYTE          0xafU

#define SPI_MFR_SST               0xbfU
#define SPI_SR_WIP                0x01U
#define SPI_SR_WEL                0x02U
#define SPI_SR_WIP_WEL_MASK       0x03U

#define SMFI_AR3_INTERNAL         0x4fU
#define SMFI_AR3_INTERNAL_READ    0x40U
#define SMFI_AR3_EXTERNAL         0x0fU

#define SMFI_SYS_INIT_COUNT       18U
#define SMFI_UPDATE_WAIT_TICKS    0x23U
#define SMFI_BANK2_SCAR0_HI       0x01U /* BANK2 flash offset 0x18000..0x1FFFF -> addr[19:16] = 1 */

/* --- External subsystem declarations --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void spi_rom_call_setup(uint8_t bank_hi, uint16_t fn_ptr);
extern void spi_rom_call_tramp(uint8_t op);
extern void spi_flash_select_rom_handler(void);
extern void spi_flash_prep_8874(uint8_t flag);
extern void spi_flash_enter_892e(void);
extern void spi_flash_exit_8936(void);
extern void flash_boot_jump_entry(void);

/* --- SMFI / SPI ROM trampoline helpers --- */
#define SMFI_TRAMP_MODE_REG       XDATA_REG(uint8_t, 0x009f)
#define SMFI_TRAMP_ADDR_HI        XDATA_REG(uint8_t, 0x0095)
#define SMFI_TRAMP_ADDR_MID       XDATA_REG(uint8_t, 0x0096)
#define SMFI_TRAMP_ADDR_LO        XDATA_REG(uint8_t, 0x0097)

/* --------------------------------------------------------------------------
 * smfi_set_mode_flag
 * Original: bank0:89e6 (17B)
 * Selects external (0x0f) or internal (0x4f) SPI flash mode at XDATA 0x009f.
 * -------------------------------------------------------------------------- */
void smfi_set_mode_flag(uint8_t mode) BANKED
{
    SMFI_TRAMP_MODE_REG = (mode == 0U) ? 0x4fU : 0x0fU;
}

/* --------------------------------------------------------------------------
 * smfi_hram_enable_post
 * Original: bank0:f055 (8B)
 * Sets bit 2 of ITE_SMFI_1020 after HRAM window initialization.
 * -------------------------------------------------------------------------- */
void smfi_hram_enable_post(void)
{
    XDATA_REG(uint8_t, 0x1020) |= 0x04U;
}

/* --------------------------------------------------------------------------
 * smfi_tramp_read_jedec_id
 * Original: bank0:8889 (8B)
 * Invokes JEDEC ID read handler (smfi_flash_read_jedec_id).
 * -------------------------------------------------------------------------- */
void smfi_tramp_read_jedec_id(void)
{
    spi_rom_call_tramp(SPI_OP_READ_JEDEC_ID);
}

/* --------------------------------------------------------------------------
 * smfi_tramp_rom_875f
 * Original: bank0:88bc (38B)
 * Dispatches JEDEC vendor program handler using `buf_addr`, `a_hi`, `a_mid`,
 * and the latched low address byte at g_smfi_addr_lo_9129 (0x9129).
 * -------------------------------------------------------------------------- */
void smfi_tramp_rom_875f(uint16_t buf_addr, uint8_t a_hi, uint8_t a_mid)
{
    g_smfi_buf_ptr_hi   = (uint8_t)(buf_addr >> 8);
    g_smfi_buf_ptr_lo   = (uint8_t)buf_addr;
    SMFI_TRAMP_ADDR_HI  = a_hi;
    SMFI_TRAMP_ADDR_MID = a_mid;
    SMFI_TRAMP_ADDR_LO  = g_smfi_addr_lo_9129;
    spi_flash_select_rom_handler();
}

/* --------------------------------------------------------------------------
 * smfi_tramp_prog_256
 * Original: bank0:88e2 (38B)
 * Programs byte from `buf_addr` via smfi_flash_program_one_byte (was 0x8781 -> 0x84d2).
 * -------------------------------------------------------------------------- */
void smfi_tramp_prog_256(uint16_t buf_addr, uint8_t a_hi, uint8_t a_mid, uint8_t a_lo)
{
    g_smfi_buf_ptr_hi   = (uint8_t)(buf_addr >> 8);
    g_smfi_buf_ptr_lo   = (uint8_t)buf_addr;
    SMFI_TRAMP_ADDR_HI  = a_hi;
    SMFI_TRAMP_ADDR_MID = a_mid;
    SMFI_TRAMP_ADDR_LO  = a_lo;
    spi_rom_call_tramp(SPI_OP_PROG_ONE_BYTE);
}

/* --------------------------------------------------------------------------
 * smfi_tramp_read_256
 * Original: bank0:8908 (38B)
 * Reads 256 bytes into `buf_addr` via smfi_flash_fast_read_256.
 * -------------------------------------------------------------------------- */
void smfi_tramp_read_256(uint16_t buf_addr, uint8_t a_hi, uint8_t a_mid, uint8_t a_lo)
{
    g_smfi_buf_ptr_hi   = (uint8_t)(buf_addr >> 8);
    g_smfi_buf_ptr_lo   = (uint8_t)buf_addr;
    SMFI_TRAMP_ADDR_HI  = a_hi;
    SMFI_TRAMP_ADDR_MID = a_mid;
    SMFI_TRAMP_ADDR_LO  = a_lo;
    spi_rom_call_tramp(SPI_OP_FAST_READ_256);
}

/* --- ROM format strings (COMMON 0x5901..0x5a5c) --- */
#define FMT_FLASH_ID              "Flash ID:%bx %bx %bx.\n"
#define FMT_FW_HDR_INFO           "Firmware header info: %lx %bx %bx %bx %bx.\n"
#define FMT_FW_HDR_MISMATCH       "Firmware header(%x) is not match: %bx %bx %bx %bx.\n"
#define FMT_ENTRY_NUM             "Entry num is %bd.\n"
#define FMT_MEM_ADDR              "MemoryAddress: %lx %bx %bx %bx %bx.\n"
#define FMT_BOARD_ID_INFO         "Board ID is %bx, method is %bx, warning area:%bx.\n"
#define FMT_EXT_FLASH_MISSING     "External flash is not exist.\n"
#define FMT_NO_MEM_CFG            "Can't find memory config area...\n"
#define FMT_FLASH_MISSING         "flash is not exist...\n"
#define FMT_BOARD_ID_UPDATE       "Update borad id form %bx to %bx.\n"
#define FMT_BOARD_ID_UNEXPECT     "Borad id is unexpect...  IDInFlash:%bx, CurrentID:%bx.\n"

/* --- Inline SMFI indirect command sequence macros ---
 * Must be preprocessor macros (NOT static functions) so SDCC --opt-code-size
 * keeps every RAM-resident SPI flash routine dispatched via smfi_rom_op_dispatch()
 * 100% self-contained (zero LCALLs) inside the IT5570E 1 KiB SCAR0 SRAM mirror,
 * matching stock ec_fw.bin (bank0:8044..8b9f). */
#define SMFI_CMD_BEGIN(ar3)                                                   \
    do {                                                                      \
        ITE_SMFI_ECINDAR3 = (ar3);                                            \
        ITE_SMFI_ECINDAR2 = 0xffU;                                            \
        ITE_SMFI_ECINDAR0 = 0x00U;                                            \
    } while (0)

#define SMFI_CMD_PREFIX(spi_cmd)                                              \
    do {                                                                      \
        ITE_SMFI_ECINDAR1 = 0xfeU;                                            \
        ITE_SMFI_ECINDDR  = 0xffU;                                            \
        ITE_SMFI_ECINDAR1 = 0xfdU;                                            \
        ITE_SMFI_ECINDDR  = (spi_cmd);                                        \
    } while (0)

#define SMFI_CMD_END()                                                        \
    do {                                                                      \
        ITE_SMFI_ECINDAR3 = 0x00U;                                            \
        ITE_SMFI_ECINDAR2 = 0x00U;                                            \
    } while (0)

#define SMFI_WAIT_WIP_CLEAR()                                                 \
    do {                                                                      \
        SMFI_CMD_PREFIX(SPI_CMD_RDSR);                                        \
        while ((ITE_SMFI_ECINDDR & SPI_SR_WIP) != 0U) {                       \
        }                                                                     \
    } while (0)

#define SMFI_SEND_FLASH_ADDR()                                                \
    do {                                                                      \
        ITE_SMFI_ECINDDR = g_smfi_flash_addr[0];                              \
        ITE_SMFI_ECINDDR = g_smfi_flash_addr[1];                              \
        ITE_SMFI_ECINDDR = g_smfi_flash_addr[2];                              \
    } while (0)

/* --------------------------------------------------------------------------
 * smfi_flash_write_status
 * Original: BANK0::8044 (173 bytes)
 * RAM-resident: writes SPI flash status register with g_smfi_sr_val.
 * -------------------------------------------------------------------------- */
#ifdef EC_BANKED_BUILD
/* Align SCAR0-dispatched flash ops to 1 KiB (0x400) boundaries inside BANK2
 * (flash_smfi.rel is linked first in BANK2 at 0x38000, well below the
 * 0x3FC00..0x3FFFF / physical 0x1FC00..0x1FFFF EC w_backup erase page). */
#define SMFI_SCAR0_ALIGN_PAGE(tag) \
    static void smfi_scar0_align_##tag(void) __naked { __asm__("\t.bndry 0x0400\n"); }
#else
#define SMFI_SCAR0_ALIGN_PAGE(tag)
#endif

SMFI_SCAR0_ALIGN_PAGE(0)
void smfi_flash_write_status(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_WREN);
    if (g_smfi_jedec_mfr == SPI_MFR_SST) {
        SMFI_CMD_PREFIX(SPI_CMD_EWSR);
    }
    SMFI_CMD_PREFIX(SPI_CMD_WRSR);
    ITE_SMFI_ECINDDR = g_smfi_sr_val;
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_read_jedec_id
 * Original: BANK0::80f1 (205 bytes)
 * RAM-resident: reads 4-byte JEDEC ID (0x9f) into g_smfi_flash_id using
 * Timer 1 to bound RDSR WIP polling loops.
 * -------------------------------------------------------------------------- */
void smfi_flash_read_jedec_id(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    SFR_TH1 = 0xb2U;
    SFR_TL1 = 0x19U;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;
    while (!SBIT_TF1 && ((ITE_SMFI_ECINDDR & SPI_SR_WIP) != 0U)) {
    }
    SBIT_TR1 = 0;
    SBIT_TF1 = 0;

    SMFI_CMD_PREFIX(SPI_CMD_RDID);
    for (g_smfi_loop_idx = 0U; g_smfi_loop_idx < 4U; g_smfi_loop_idx++) {
        g_smfi_flash_id[g_smfi_loop_idx] = ITE_SMFI_ECINDDR;
    }
    g_smfi_jedec_mfr = g_smfi_flash_id[0];

    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    SFR_TH1 = 0xb2U;
    SFR_TL1 = 0x19U;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;
    while (!SBIT_TF1 && ((ITE_SMFI_ECINDDR & SPI_SR_WIP) != 0U)) {
    }
    SBIT_TR1 = 0;
    SBIT_TF1 = 0;
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_read_dev_id
 * Original: BANK0::81be (158 bytes)
 * RAM-resident: issues RES (0xab) + 3 dummy bytes and reads 4 ID bytes.
 * -------------------------------------------------------------------------- */
void smfi_flash_read_dev_id(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_RES);
    ITE_SMFI_ECINDDR = 0x00U;
    ITE_SMFI_ECINDDR = 0x00U;
    ITE_SMFI_ECINDDR = 0x00U;
    for (g_smfi_loop_idx = 0U; g_smfi_loop_idx < 4U; g_smfi_loop_idx++) {
        g_smfi_flash_id[g_smfi_loop_idx] = ITE_SMFI_ECINDDR;
    }
    g_smfi_jedec_mfr = g_smfi_flash_id[0];
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_erase_addr
 * Original: BANK0::825c (150 bytes)
 * RAM-resident: waits for WEL=1/WIP=0, sends g_smfi_erase_cmd + 24-bit addr.
 * -------------------------------------------------------------------------- */
void smfi_flash_erase_addr(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    while ((ITE_SMFI_ECINDDR & SPI_SR_WIP_WEL_MASK) != SPI_SR_WEL) {
    }
    SMFI_CMD_PREFIX(g_smfi_erase_cmd);
    for (g_smfi_loop_idx = 0U; g_smfi_loop_idx < 3U; g_smfi_loop_idx++) {
        ITE_SMFI_ECINDDR = g_smfi_flash_addr[g_smfi_loop_idx];
    }
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_write_enable
 * Original: BANK0::82f2 (161 bytes)
 * RAM-resident: enables writes on selected flash and waits for WEL=1/WIP=0.
 * -------------------------------------------------------------------------- */
void smfi_flash_write_enable(void)
{
    if ((g_smfi_cmd_mode & 0xc0U) == 0x40U) {
        g_smfi_jedec_mfr = SPI_MFR_SST;
    }
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_WREN);
    if (g_smfi_jedec_mfr == SPI_MFR_SST) {
        SMFI_CMD_PREFIX(SPI_CMD_EWSR);
    }
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    while ((ITE_SMFI_ECINDDR & SPI_SR_WIP_WEL_MASK) != SPI_SR_WEL) {
    }
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_write_disable_wait
 * Original: BANK0::8393 (144 bytes)
 * RAM-resident: polls WIP clear, sends WRDI, then polls WIP|WEL clear while
 * updating g_flash_dbg_stage (5->6->7->8).
 * -------------------------------------------------------------------------- */
SMFI_SCAR0_ALIGN_PAGE(1)
void smfi_flash_write_disable_wait(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    while ((ITE_SMFI_ECINDDR & SPI_SR_WIP) != 0U) {
        g_flash_dbg_stage = 5U;
    }
    g_flash_dbg_stage = 6U;

    SMFI_CMD_PREFIX(SPI_CMD_WRDI);
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    while ((ITE_SMFI_ECINDDR & SPI_SR_WIP_WEL_MASK) != 0U) {
        g_flash_dbg_stage = 7U;
    }
    g_flash_dbg_stage = 8U;
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_page_program_256
 * Original: BANK0::8423 (175 bytes)
 * RAM-resident: programs 256 bytes from page-aligned XDATA pointer
 * {g_smfi_buf_ptr_hi, g_smfi_buf_ptr_lo} at g_smfi_flash_addr.
 * -------------------------------------------------------------------------- */
void smfi_flash_page_program_256(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_PP);
    SMFI_SEND_FLASH_ADDR();

    g_smfi_loop_idx = 0U;
    do {
        uint16_t src_addr = (uint16_t)(((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo);
        ITE_SMFI_ECINDDR = XDATA_REG(uint8_t, src_addr);
        g_smfi_loop_idx++;
        g_smfi_buf_ptr_lo++;
    } while (g_smfi_loop_idx != 0U);

    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_program_one_byte
 * Original: BANK0::84d2 (178 bytes)
 * RAM-resident: programs 1 byte (loop exits when index reaches 1) from
 * {g_smfi_buf_ptr_hi, g_smfi_buf_ptr_lo} at g_smfi_flash_addr.
 * -------------------------------------------------------------------------- */
void smfi_flash_program_one_byte(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_PP);
    SMFI_SEND_FLASH_ADDR();

    g_smfi_loop_idx = 0U;
    do {
        uint16_t src_addr = (uint16_t)(((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo);
        ITE_SMFI_ECINDDR = XDATA_REG(uint8_t, src_addr);
        g_smfi_loop_idx++;
        g_smfi_buf_ptr_lo++;
    } while (g_smfi_loop_idx < 1U);

    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_aai_word_program
 * Original: BANK0::8584 (241 bytes)
 * RAM-resident: SST AAI word-program (0xad) loop of 256 bytes.
 * -------------------------------------------------------------------------- */
void smfi_flash_aai_word_program(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_AAI_WORD);
    SMFI_SEND_FLASH_ADDR();

    g_smfi_loop_idx = 0U;
    do {
        uint16_t src_addr = (uint16_t)(((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo);
        ITE_SMFI_ECINDDR = XDATA_REG(uint8_t, src_addr);
        g_smfi_loop_idx++;
        g_smfi_buf_ptr_lo++;
        if ((g_smfi_loop_idx & 0x01U) == 0U) {
            SMFI_WAIT_WIP_CLEAR();
            if (g_smfi_loop_idx != 0U) {
                SMFI_CMD_PREFIX(SPI_CMD_AAI_WORD);
            }
        }
    } while (g_smfi_loop_idx != 0U);

    SMFI_CMD_PREFIX(SPI_CMD_WRDI);
    ITE_GCTRL_BADDRSEL = 0x00U;
    ITE_GCTRL_BADDRSEL = 0x00U;
    ITE_GCTRL_BADDRSEL = 0x00U;
    ITE_GCTRL_BADDRSEL = 0x00U;
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_aai_byte_program
 * Original: BANK0::8675 (234 bytes)
 * RAM-resident: SST AAI byte-program (0xaf) loop of 256 bytes.
 * -------------------------------------------------------------------------- */
SMFI_SCAR0_ALIGN_PAGE(2)
void smfi_flash_aai_byte_program(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_AAI_BYTE);
    SMFI_SEND_FLASH_ADDR();

    g_smfi_loop_idx = 0U;
    do {
        uint16_t src_addr = (uint16_t)(((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo);
        ITE_SMFI_ECINDDR = XDATA_REG(uint8_t, src_addr);
        g_smfi_loop_idx++;
        g_smfi_buf_ptr_lo++;
        SMFI_WAIT_WIP_CLEAR();
        if (g_smfi_loop_idx != 0U) {
            SMFI_CMD_PREFIX(SPI_CMD_AAI_BYTE);
        }
    } while (g_smfi_loop_idx != 0U);

    SMFI_CMD_PREFIX(SPI_CMD_WRDI);
    ITE_GCTRL_BADDRSEL = 0x00U;
    ITE_GCTRL_BADDRSEL = 0x00U;
    ITE_GCTRL_BADDRSEL = 0x00U;
    ITE_GCTRL_BADDRSEL = 0x00U;
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_fast_read_256
 * Original: BANK0::8788 (178 bytes)
 * RAM-resident: FAST_READ (0x0b) 256 bytes into XDATA buffer pointer.
 * -------------------------------------------------------------------------- */
void smfi_flash_fast_read_256(void)
{
    SMFI_CMD_BEGIN(g_smfi_cmd_mode);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_FAST_READ);
    SMFI_SEND_FLASH_ADDR();
    ITE_SMFI_ECINDDR = 0x00U; /* dummy byte */

    g_smfi_loop_idx = 0U;
    do {
        uint16_t dst_addr = (uint16_t)(((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo);
        XDATA_REG(uint8_t, dst_addr) = ITE_SMFI_ECINDDR;
        g_smfi_loop_idx++;
        g_smfi_buf_ptr_lo++;
    } while (g_smfi_loop_idx != 0U);

    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_ecind_read_buf
 * Original: BANK0::893e (168 bytes)
 * Reads g_ecind_len bytes from 24-bit flash address into g_ecind_dst_addr.
 * -------------------------------------------------------------------------- */
void smfi_ecind_read_buf(uint8_t addr_hi, uint8_t addr_mid, uint8_t addr_lo)
{
    g_ecind_saved_ar3      = ITE_SMFI_ECINDAR3;
    g_ecind_saved_flhctrl3 = ITE_SMFI_FLHCTRL3;

    if (g_ecind_mode != 0U && g_ecind_mode != 1U) {
        return;
    }

    if (g_ecind_mode == 0U) {
        ITE_SMFI_ECINDAR3 = SMFI_AR3_INTERNAL_READ;
    } else {
        ITE_SMFI_ECINDAR3 = 0x00U;
        ITE_SMFI_FLHCTRL3 = (uint8_t)(ITE_SMFI_FLHCTRL3 & 0xfeU);
    }

    ITE_SMFI_ECINDAR2 = addr_hi;
    ITE_SMFI_ECINDAR1 = addr_mid;
    ITE_SMFI_ECINDAR0 = addr_lo;

    while (g_ecind_len != 0U) {
        ITE_SMFI_ECINDAR2 = addr_hi;
        ITE_SMFI_ECINDAR1 = addr_mid;
        ITE_SMFI_ECINDAR0 = addr_lo;
        XDATA_REG(uint8_t, g_ecind_dst_addr) = ITE_SMFI_ECINDDR;

        addr_lo++;
        if (addr_lo == 0U) {
            addr_mid++;
            if (addr_mid == 0U) {
                addr_hi++;
            }
        }
        g_ecind_dst_addr++;
        g_ecind_len--;
    }

    ITE_SMFI_ECINDAR3 = g_ecind_saved_ar3;
    ITE_SMFI_FLHCTRL3 = g_ecind_saved_flhctrl3;
}

/* --------------------------------------------------------------------------
 * smfi_int_flash_write_enable
 * Original: BANK0::89f7 (147 bytes, non-contiguous 3 ranges)
 * Internal flash (ECINDAR3=0x4f) WREN + wait for WEL=1/WIP=0.
 * -------------------------------------------------------------------------- */
SMFI_SCAR0_ALIGN_PAGE(3)
void smfi_int_flash_write_enable(void)
{
    SMFI_CMD_BEGIN(SMFI_AR3_INTERNAL);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_WREN);
    if (g_smfi_jedec_mfr == SPI_MFR_SST) {
        SMFI_CMD_PREFIX(SPI_CMD_EWSR);
    }
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    while ((ITE_SMFI_ECINDDR & SPI_SR_WIP_WEL_MASK) != SPI_SR_WEL) {
    }
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_int_flash_write_disable
 * Original: BANK0::8a8e (115 bytes, non-contiguous 3 ranges)
 * Internal flash (ECINDAR3=0x4f) WRDI + wait for WIP|WEL=0.
 * -------------------------------------------------------------------------- */
void smfi_int_flash_write_disable(void)
{
    SMFI_CMD_BEGIN(SMFI_AR3_INTERNAL);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_WRDI);
    SMFI_CMD_PREFIX(SPI_CMD_RDSR);
    while ((ITE_SMFI_ECINDDR & SPI_SR_WIP_WEL_MASK) != 0U) {
    }
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_int_flash_program_byte
 * Original: BANK0::8b05 (151 bytes, non-contiguous 3 ranges)
 * Internal flash (ECINDAR3=0x4f) single-byte program from g_flash_page_buf[0].
 * -------------------------------------------------------------------------- */
void smfi_int_flash_program_byte(void)
{
    SMFI_CMD_BEGIN(SMFI_AR3_INTERNAL);
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_PREFIX(SPI_CMD_PP);
    SMFI_SEND_FLASH_ADDR();
    g_smfi_loop_idx = 0U;
    ITE_SMFI_ECINDDR = g_flash_page_buf[0];
    SMFI_WAIT_WIP_CLEAR();
    SMFI_CMD_END();
}

/* --------------------------------------------------------------------------
 * smfi_flash_checksum_range
 * Original: BANK0::c4a4 (261 bytes)
 * Computes 16-bit two's-complement checksum over [g_flash_start_bytes,
 * g_flash_end_bytes] using ECIND registers.
 * -------------------------------------------------------------------------- */
void smfi_flash_checksum_range(void)
{
    uint8_t hi;
    uint8_t mid;
    uint8_t lo;
    uint8_t end_hi;
    uint8_t end_mid;

    g_flash_checksum  = 0U;
    g_flash_range_ar3 = (uint8_t)((g_smfi_cmd_mode & 0xf0U) | (g_flash_start_bytes[3] & 0x0fU));

    hi      = g_flash_start_bytes[2];
    mid     = g_flash_start_bytes[1];
    lo      = g_flash_start_bytes[0];
    end_hi  = g_flash_end_bytes[2];
    end_mid = g_flash_end_bytes[1];
    g_flash_end_lo = g_flash_end_bytes[0];

    while (hi < 2U) {
        for (;;) {
            if (hi >= end_hi && mid == end_mid) {
                hi = 2U;
                break;
            }
            ITE_SMFI_ECINDAR2 = hi;
            ITE_SMFI_ECINDAR1 = mid;
            while (lo < 0xffU) {
                ITE_SMFI_ECINDAR0 = lo;
                g_flash_checksum = (uint16_t)(g_flash_checksum + ITE_SMFI_ECINDDR);
                lo++;
            }
            ITE_SMFI_ECINDAR0 = lo;
            g_flash_checksum = (uint16_t)(g_flash_checksum + ITE_SMFI_ECINDDR);
            lo = 0U;
            if (mid == 0xffU) {
                break;
            }
            mid++;
        }
        mid = 0U;
        hi++;
    }

    ITE_SMFI_ECINDAR2 = end_hi;
    ITE_SMFI_ECINDAR1 = end_mid;
    lo = 0U;
    while (lo < g_flash_end_lo) {
        ITE_SMFI_ECINDAR0 = lo;
        g_flash_checksum = (uint16_t)(g_flash_checksum + ITE_SMFI_ECINDDR);
        lo++;
    }
    ITE_SMFI_ECINDAR0 = lo;
    g_flash_checksum = (uint16_t)(g_flash_checksum + ITE_SMFI_ECINDDR);

    ITE_SMFI_ECINDAR3 = 0x00U;
    g_flash_checksum = (uint16_t)((uint16_t)(~g_flash_checksum) + 1U);
}

/* --------------------------------------------------------------------------
 * smfi_flash_sum_endpoints
 * Original: BANK0::c5a9 (112 bytes)
 * Sums the single flash bytes at g_flash_end_bytes and g_flash_start_bytes.
 * -------------------------------------------------------------------------- */
void smfi_flash_sum_endpoints(void)
{
    uint16_t sum;

    g_flash_endpoint_sum = 0U;
    ITE_SMFI_ECINDAR3 = (uint8_t)((g_smfi_cmd_mode & 0xf0U) | (g_flash_end_bytes[3] & 0x0fU));
    ITE_SMFI_ECINDAR2 = g_flash_end_bytes[2];
    ITE_SMFI_ECINDAR1 = g_flash_end_bytes[1];
    ITE_SMFI_ECINDAR0 = g_flash_end_bytes[0];
    sum = (uint16_t)((uint16_t)ITE_SMFI_ECINDDR << 8);

    ITE_SMFI_ECINDAR3 = g_flash_start_bytes[3];
    ITE_SMFI_ECINDAR2 = g_flash_start_bytes[2];
    ITE_SMFI_ECINDAR1 = g_flash_start_bytes[1];
    ITE_SMFI_ECINDAR0 = g_flash_start_bytes[0];
    sum = (uint16_t)(sum + ITE_SMFI_ECINDDR);

    g_flash_endpoint_sum = sum;
    ITE_SMFI_ECINDAR3 = 0x00U;
}

/* --------------------------------------------------------------------------
 * smfi_flash_verify_range
 * Original: BANK0::c619 (152 bytes)
 * Stages start/end addresses and invokes smfi_flash_checksum_range via RAM
 * trampoline 0x883a.
 * -------------------------------------------------------------------------- */
void smfi_flash_verify_range(uint32_t start_addr)
{
    g_flash_arg_start = start_addr;
    g_flash_start_bytes[3] = (uint8_t)(g_flash_arg_start >> 24);
    g_flash_start_bytes[2] = (uint8_t)(g_flash_arg_start >> 16);
    g_flash_start_bytes[1] = (uint8_t)(g_flash_arg_start >> 8);
    g_flash_start_bytes[0] = (uint8_t)g_flash_arg_start;

    g_flash_end_bytes[3] = (uint8_t)(g_flash_arg_end >> 24);
    g_flash_end_bytes[2] = (uint8_t)(g_flash_arg_end >> 16);
    g_flash_end_bytes[1] = (uint8_t)(g_flash_arg_end >> 8);
    g_flash_end_bytes[0] = (uint8_t)g_flash_arg_end;

    smfi_set_mode_flag(g_flash_arg_mode);
    if (g_flash_arg_mode == 1U) {
        ITE_SMFI_FLHCTRL3 = 0x00U;
    }
    spi_rom_call_tramp(SPI_OP_CHECKSUM_RANGE);
}

/* --------------------------------------------------------------------------
 * smfi_rom_op_dispatch
 * Banked (BANK2) switch dispatcher for spi_rom_call_tramp(): resolves the
 * live SDCC symbol address of each flash operation, arms SMFI SCAR0 with
 * BANK2 flash hi-nibble (0x01) + live 16-bit symbol address, and calls the
 * live C handler directly (zero hardcoded vendor ROM addresses).
 * -------------------------------------------------------------------------- */
void smfi_rom_op_dispatch(uint8_t op) BANKED
{
    switch ((spi_flash_op_t)op) {
    case SPI_OP_WRITE_STATUS:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_write_status);
        smfi_flash_write_status();
        break;
    case SPI_OP_READ_JEDEC_ID:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_read_jedec_id);
        smfi_flash_read_jedec_id();
        break;
    case SPI_OP_ERASE_ADDR:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_erase_addr);
        smfi_flash_erase_addr();
        break;
    case SPI_OP_WRITE_ENABLE:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_write_enable);
        smfi_flash_write_enable();
        break;
    case SPI_OP_WRITE_DISABLE_WAIT:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_write_disable_wait);
        smfi_flash_write_disable_wait();
        break;
    case SPI_OP_PAGE_PROG_256:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_page_program_256);
        smfi_flash_page_program_256();
        break;
    case SPI_OP_PROG_ONE_BYTE:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_program_one_byte);
        smfi_flash_program_one_byte();
        break;
    case SPI_OP_AAI_WORD_PROG:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_aai_word_program);
        smfi_flash_aai_word_program();
        break;
    case SPI_OP_AAI_BYTE_PROG:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_aai_byte_program);
        smfi_flash_aai_byte_program();
        break;
    case SPI_OP_FAST_READ_256:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_fast_read_256);
        smfi_flash_fast_read_256();
        break;
    case SPI_OP_INT_WRITE_ENABLE:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_int_flash_write_enable);
        smfi_int_flash_write_enable();
        break;
    case SPI_OP_INT_WRITE_DISABLE:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_int_flash_write_disable);
        smfi_int_flash_write_disable();
        break;
    case SPI_OP_INT_PROG_BYTE:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_int_flash_program_byte);
        smfi_int_flash_program_byte();
        break;
    case SPI_OP_CHECKSUM_RANGE:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_checksum_range);
        smfi_flash_checksum_range();
        break;
    case SPI_OP_SUM_ENDPOINTS:
        spi_rom_call_setup(SMFI_BANK2_SCAR0_HI, (uint16_t)(uintptr_t)&smfi_flash_sum_endpoints);
        smfi_flash_sum_endpoints();
        break;
    default:
        break;
    }
}

/* --------------------------------------------------------------------------
 * smfi_ec_ram_map_init
 * Original: BANK0::c8c0 (21 bytes)
 * -------------------------------------------------------------------------- */
void smfi_ec_ram_map_init(void)
{
    ITE_SMFI_105b = 0xa0U;
    ITE_SMFI_105d = (uint8_t)(ITE_SMFI_105d | 0x04U);
    ITE_SMFI_105a = (uint8_t)(ITE_SMFI_105a | 0x01U);
}

/* --------------------------------------------------------------------------
 * smfi_spi_bus_select_ext
 * Original: BANK0::d708 (22 bytes)
 * Note: Also updates GPIO port J.5 (set) and port E.2 (clear).
 * -------------------------------------------------------------------------- */
void smfi_spi_bus_select_ext(void) BANKED
{
    ITE_SMFI_FLHCTRL3 = (uint8_t)(ITE_SMFI_FLHCTRL3 | 0x01U);
    ITE_GPIO_GPDRJ    = (uint8_t)(ITE_GPIO_GPDRJ | 0x20U);
    ITE_GPIO_GPDRE    = (uint8_t)(ITE_GPIO_GPDRE & 0xfbU);
}

/* --------------------------------------------------------------------------
 * smfi_hram_set_cfg_a
 * Original: BANK0::f023 (18 bytes)
 * -------------------------------------------------------------------------- */
void smfi_hram_set_cfg_a(uint8_t bits)
{
    if (bits == 0x00U || bits == 0x40U || bits == 0x80U) {
        ITE_SMFI_1051 = (uint8_t)(ITE_SMFI_1051 | bits);
    }
}

/* --------------------------------------------------------------------------
 * smfi_hram_or_cfg_a
 * Original: BANK0::f035 (7 bytes)
 * -------------------------------------------------------------------------- */
void smfi_hram_or_cfg_a(uint8_t bits)
{
    ITE_SMFI_1051 = (uint8_t)(ITE_SMFI_1051 | bits);
}

/* --------------------------------------------------------------------------
 * smfi_hram_set_cfg_b
 * Original: BANK0::f03c (18 bytes)
 * -------------------------------------------------------------------------- */
void smfi_hram_set_cfg_b(uint8_t bits)
{
    if (bits == 0x00U || bits == 0x40U || bits == 0x80U) {
        ITE_SMFI_1054 = (uint8_t)(ITE_SMFI_1054 | bits);
    }
}

/* --------------------------------------------------------------------------
 * smfi_hram_window_init
 * Original: BANK0::f05d (25 bytes)
 * -------------------------------------------------------------------------- */
void smfi_hram_window_init(void)
{
    ITE_SMFI_104f = 0x01U;
    ITE_SMFI_1050 = 0x80U;
    smfi_hram_set_cfg_a(0x40U);
    smfi_hram_or_cfg_a(0x07U);
    smfi_hram_enable_post();
}

/* --------------------------------------------------------------------------
 * gpio_gpcrh3_to_6_write  [MISCLASSIFIED GPIO HELPER]
 * Original: BANK0::f27d (14 bytes)
 * -------------------------------------------------------------------------- */
void gpio_gpcrh3_to_6_write(uint8_t val)
{
    ITE_GPIO_GPCRH3 = val;
    ITE_GPIO_GPCRH4 = val;
    ITE_GPIO_GPCRH5 = val;
    ITE_GPIO_GPCRH6 = val;
}

/* --------------------------------------------------------------------------
 * gpio_gpcrh3_to_6_set_input  [MISCLASSIFIED GPIO HELPER]
 * Original: BANK0::f278 (5 bytes, falls through into bank0:f27d)
 * -------------------------------------------------------------------------- */
void gpio_gpcrh3_to_6_set_input(void)
{
    gpio_gpcrh3_to_6_write(0x80U);
}

/* --------------------------------------------------------------------------
 * smfi_mirror_enable_a
 * Original: BANK0::f091 (11 bytes)
 * -------------------------------------------------------------------------- */
void smfi_mirror_enable_a(void)
{
    gpio_gpcrh3_to_6_set_input();
    ITE_GCTRL_SPCTRL2 = (uint8_t)(ITE_GCTRL_SPCTRL2 | 0x01U);
}

/* --------------------------------------------------------------------------
 * smfi_ec_mirror_arm
 * Original: BANK0::f09c (22 bytes)
 * -------------------------------------------------------------------------- */
void smfi_ec_mirror_arm(void)
{
    gpio_gpcrh3_to_6_write(0x00U);
    ITE_SMFI_1058 = 0x00U;
    ITE_SMFI_103a = 0x10U;
    ITE_SMFI_1036 = 0x10U;
}

/* --------------------------------------------------------------------------
 * smfi_ec_mirror_disarm
 * Original: BANK0::f0b2 (16 bytes)
 * -------------------------------------------------------------------------- */
void smfi_ec_mirror_disarm(void)
{
    ITE_SMFI_1036 = 0x00U;
    gpio_gpcrh3_to_6_set_input();
    ITE_GCTRL_SPCTRL2 = (uint8_t)(ITE_GCTRL_SPCTRL2 | 0x01U);
}

/* --------------------------------------------------------------------------
 * smfi_spi_flash_update_wait
 * Original: BANK0::f0c2 (136 bytes, non-contiguous 2 ranges)
 * -------------------------------------------------------------------------- */
void smfi_spi_flash_update_wait(void) BANKED
{
    if (ITE_SMFI_1057 != 0x18U) {
        ITE_INTC_ISR7 = 0x08U;
        ITE_SMFI_1058 = 0x0fU;
        ITE_INTC_IER7 = (uint8_t)(ITE_INTC_IER7 | 0x08U);
        return;
    }

    ITE_INTC_ISR7 = 0x08U;
    ITE_SMFI_1058 = 0x0fU;
    g_smfi_update_t1_cnt = 0U;

    SBIT_TR1 = 0;
    SBIT_ET1 = 0;
    NOP();
    NOP();
    NOP();
    NOP();
    SFR_TH1 = 0x00U;
    SFR_TL1 = 0x01U;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;

    for (;;) {
        if ((ITE_INTC_ISR7 & 0x08U) != 0U) {
            ITE_INTC_ISR7 = 0x08U;
            ITE_SMFI_1058 = 0x0fU;
            SFR_TH1 = 0x00U;
            SFR_TL1 = 0x01U;
            SBIT_TF1 = 0;
            g_smfi_update_t1_cnt = 0U;
        } else if (SBIT_TF1) {
            g_smfi_update_t1_cnt++;
            if (g_smfi_update_t1_cnt >= SMFI_UPDATE_WAIT_TICKS) {
                g_smfi_update_t1_cnt = 0xffU;
                break;
            }
            SFR_TH1 = 0x00U;
            SFR_TL1 = 0x01U;
            SBIT_TF1 = 0;
        }
    }

    g_flash_boot_sig = 0x33U;
    SBIT_TR1 = 0;
    SBIT_TF1 = 0;
    SBIT_ET1 = 1;
    flash_boot_jump_entry();
}

/* --------------------------------------------------------------------------
 * smfi_set_fbc_mode
 * Original: BANK0::f223 (44 bytes)
 * Updates bits [5:4] of ITE_SMFI_1031.
 * -------------------------------------------------------------------------- */
void smfi_set_fbc_mode(uint8_t mode)
{
    uint8_t val = (uint8_t)(ITE_SMFI_1031 & 0xcfU);

    if (mode == 1U) {
        val = (uint8_t)(val | 0x10U);
    } else if (mode == 2U) {
        val = (uint8_t)(val | 0x20U);
    } else if (mode == 3U) {
        val = (uint8_t)(val | 0x30U);
    }
    ITE_SMFI_1031 = val;
}

/* --------------------------------------------------------------------------
 * smfi_set_flash_size_cfg
 * Original: BANK0::f24f (41 bytes)
 * -------------------------------------------------------------------------- */
void smfi_set_flash_size_cfg(uint8_t mode)
{
    uint8_t bits = 0x00U;

    if (mode == 1U) {
        bits = 0x08U;
    } else if (mode == 2U) {
        bits = 0x10U;
    } else if (mode == 3U) {
        bits = 0x18U;
    }
    ITE_SMFI_1039 = (uint8_t)(bits + 0x04U);
}

/* --------------------------------------------------------------------------
 * smfi_pmc1_flash_boot_loop
 * Original: BANK0::fe00 (232 bytes)
 * Host-driven PMC1/KBC flash update loop (runs from RAM).
 * -------------------------------------------------------------------------- */
void smfi_pmc1_flash_boot_loop(void)
{
    g_pmc_flash_cmd        = 0x00U;
    g_pmc_flash_data_state = 0x00U;
    ITE_PMC_PM1DO          = 0x33U;

    for (;;) {
        if ((ITE_KBC_KBHISR & 0x02U) != 0U) {
            g_pmc_flash_cmd = ITE_KBC_KBHIDIR;
            continue;
        }
        if ((ITE_PMC_PM1STS & 0x02U) == 0U) {
            continue;
        }
        if ((ITE_PMC_PM1STS & 0x08U) == 0U) {
            continue;
        }

        g_pmc_flash_cmd = ITE_PMC_PM1DI;
        if (g_pmc_flash_data_state == 1U) {
            ITE_SMFI_ECINDDR = g_pmc_flash_cmd;
            g_pmc_flash_data_state = 0U;
        } else if (g_pmc_flash_cmd == 0x01U) {
            ITE_SMFI_ECINDAR3 = g_smfi_cmd_mode;
            ITE_SMFI_ECINDAR2 = 0xffU;
            ITE_SMFI_ECINDAR1 = 0xfeU;
            ITE_SMFI_ECINDAR0 = 0x00U;
            ITE_SMFI_ECINDDR  = 0x00U;
        } else if (g_pmc_flash_cmd == 0x02U) {
            ITE_SMFI_ECINDAR1 = 0xfdU;
            g_pmc_flash_data_state = 1U;
        } else if (g_pmc_flash_cmd == 0x03U) {
            g_pmc_flash_data_state = 1U;
        } else if (g_pmc_flash_cmd == 0x04U) {
            ITE_PMC_PM1DO = ITE_SMFI_ECINDDR;
        } else if (g_pmc_flash_cmd == 0x05U) {
            ITE_SMFI_ECINDAR3 = 0x00U;
            ITE_SMFI_ECINDAR2 = 0x00U;
        } else if (g_pmc_flash_cmd == 0xfcU) {
            g_flash_boot_sig = 0x33U;
            flash_boot_jump_entry();
            return;
        } else if (g_pmc_flash_cmd == 0xfeU) {
            ITE_BRAM_22bf    = 0x55U;
            ITE_ETWD_ETWCFG  = 0x20U;
            ITE_ETWD_EWDCNTLR = 0x01U;
            ITE_ETWD_EWDKEYR = 0x5aU;
            for (;;) {
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * smfi_sys_reg_init_tbl
 * Original: COMMON::2912 (64 bytes)
 * Applies 18 {addr_hi, addr_lo, val} records from g_smfi_sys_init_tbl (0x2952)
 * and clears bit 3 of ITE_SMFI_1032.
 * -------------------------------------------------------------------------- */
static const __code reg_init_entry_t g_smfi_sys_init_tbl[18] = {
    { 0x10U, 0x07U, 0x1fU },
    { 0x20U, 0x0dU, 0x43U },
    { 0x20U, 0x0aU, 0x02U },
    { 0x14U, 0x08U, 0x4eU },
    { 0x14U, 0x0aU, 0x00U },
    { 0x20U, 0x06U, 0x84U },
    { 0x13U, 0x02U, 0x00U },
    { 0x13U, 0x00U, 0x48U },
    { 0x15U, 0x06U, 0x41U },
    { 0x15U, 0x16U, 0x41U },
    { 0x17U, 0x00U, 0x11U },
    { 0x17U, 0x01U, 0x11U },
    { 0x17U, 0x02U, 0x11U },
    { 0x17U, 0x04U, 0x04U },
    { 0x17U, 0x05U, 0x04U },
    { 0x17U, 0x06U, 0x04U },
    { 0x1dU, 0x02U, 0x05U },
    { 0x1dU, 0x05U, 0x04U }
};

void smfi_sys_reg_init_tbl(void) BANKED
{
    uint8_t i;

    for (i = 0U; i < SMFI_SYS_INIT_COUNT; i++) {
        uint16_t addr = (uint16_t)(((uint16_t)g_smfi_sys_init_tbl[i].addr_hi << 8) |
                                   g_smfi_sys_init_tbl[i].addr_lo);
        XDATA_REG(uint8_t, addr) = g_smfi_sys_init_tbl[i].value;
    }
    ITE_SMFI_1032 = (uint8_t)(ITE_SMFI_1032 & 0xf7U);
}

/* --------------------------------------------------------------------------
 * ext_flash_read_id
 * Original: BANK1::af5e (61 bytes)
 * Note: Absorbs outlined fragment bank1:b3c7 (sets g_smfi_cmd_mode = 0x0f).
 * -------------------------------------------------------------------------- */
uint8_t ext_flash_read_id(void)
{
    g_smfi_cmd_mode = SMFI_AR3_EXTERNAL;
    smfi_tramp_read_jedec_id();
    ec_log_printf(1U, FMT_FLASH_ID, g_smfi_flash_id[0], g_smfi_flash_id[1], g_smfi_flash_id[2]);
    if (g_smfi_flash_id[0] != 0U && g_smfi_flash_id[1] != 0U && g_smfi_flash_id[2] != 0U) {
        return 1U;
    }
    return 0U;
}

/* --------------------------------------------------------------------------
 * ext_flash_parse_fw_header
 * Original: BANK1::af9b (411 bytes)
 * Note: Absorbs compiler-outlined helpers bank1:b136, b35f, b362, b36c,
 * b37d, b3c1, b3c7, b3ce, b3cf, b3df.
 * -------------------------------------------------------------------------- */
uint8_t ext_flash_parse_fw_header(uint32_t start_addr)
{
    /* Non-ISR-reachable (main-only): keep locals in XRAM to shrink SSEG frame. */
    static __xdata uint32_t addr;
    static __xdata uint8_t  entry_count;
    static __xdata uint8_t  idx;
    static __xdata uint16_t off;
    static __xdata uint32_t mem_addr;

    addr = start_addr;

    g_smfi_cmd_mode = SMFI_AR3_EXTERNAL;
    for (;;) {
        smfi_tramp_read_256(0x8200U,
                            (uint8_t)(addr >> 16),
                            (uint8_t)(addr >> 8),
                            (uint8_t)addr);
        ec_log_printf(1U, FMT_FW_HDR_INFO, addr,
                      g_flash_page_buf[0], g_flash_page_buf[1],
                      g_flash_page_buf[2], g_flash_page_buf[3]);

        if (g_flash_page_buf[0] == 0xaaU && g_flash_page_buf[1] == 0x55U &&
            g_flash_page_buf[2] == 0xaaU && g_flash_page_buf[3] == 0x55U) {
            break;
        }
        if (addr != g_ext_flash_hdr_addr) {
            ec_log_printf(1U, FMT_FW_HDR_MISMATCH, addr,
                          g_flash_page_buf[0], g_flash_page_buf[1],
                          g_flash_page_buf[2], g_flash_page_buf[3]);
            return 0U;
        }
        addr = 0x00200000UL;
    }

    entry_count = g_flash_page_buf[8];
    ec_log_printf(1U, FMT_ENTRY_NUM, entry_count);

    for (idx = 1U; idx <= entry_count; idx++) {
        off = (uint16_t)((uint16_t)idx * 16U);
        if (g_flash_page_buf[off] == 0x03U) {
            mem_addr  = ((uint32_t)g_flash_page_buf[off + 7U] << 24);
            mem_addr |= ((uint32_t)g_flash_page_buf[off + 6U] << 16);
            mem_addr |= ((uint32_t)g_flash_page_buf[off + 5U] << 8);
            mem_addr |=  (uint32_t)g_flash_page_buf[off + 4U];
            g_ext_flash_mem_cfg_addr = mem_addr;
            ec_log_printf(1U, FMT_MEM_ADDR, mem_addr,
                          g_flash_page_buf[off + 7U], g_flash_page_buf[off + 6U],
                          g_flash_page_buf[off + 5U], g_flash_page_buf[off + 4U]);
            return 1U;
        }
    }
    return 0U;
}

/* --------------------------------------------------------------------------
 * ext_flash_get_board_id_cfg
 * Original: BANK1::b16a (113 bytes)
 * -------------------------------------------------------------------------- */
uint8_t ext_flash_get_board_id_cfg(uint32_t addr, uint8_t __xdata *out_method)
{
    g_smfi_cmd_mode = SMFI_AR3_EXTERNAL;
    smfi_tramp_read_256(0x8200U,
                        (uint8_t)(addr >> 16),
                        (uint8_t)(addr >> 8),
                        (uint8_t)addr);
    *out_method = g_flash_page_buf[0];
    ec_log_printf(1U, FMT_BOARD_ID_INFO,
                  g_flash_page_buf[1], g_flash_page_buf[0], g_flash_page_buf[2]);
    return g_flash_page_buf[1];
}

/* --------------------------------------------------------------------------
 * ext_flash_program_byte_seq
 * Original: BANK1::b1db (107 bytes)
 * Programs a single byte at addr via g_flash_page_buf[0], updating
 * g_flash_dbg_stage (1->2->3->4->9).
 * -------------------------------------------------------------------------- */
static void ext_flash_program_byte_seq(uint32_t addr, uint8_t value)
{
    g_smfi_cmd_mode = SMFI_AR3_EXTERNAL;
    g_flash_page_buf[0] = value;

    g_flash_dbg_stage = 1U;
    spi_flash_prep_8874(0U);

    g_flash_dbg_stage = 2U;
    spi_flash_enter_892e();

    g_flash_dbg_stage = 3U;
    smfi_tramp_prog_256(0x8200U,
                        (uint8_t)(addr >> 16),
                        (uint8_t)(addr >> 8),
                        (uint8_t)addr);

    g_flash_dbg_stage = 4U;
    spi_flash_exit_8936();

    g_flash_dbg_stage = 9U;
}

/* --------------------------------------------------------------------------
 * ext_flash_find_mem_cfg
 * Original: BANK1::b246 (77 bytes)
 * -------------------------------------------------------------------------- */
void ext_flash_find_mem_cfg(void) BANKED
{
    ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ & 0xdfU);
    NOP();
    if (ext_flash_read_id() != 1U) {
        ec_log_printf(1U, FMT_EXT_FLASH_MISSING);
        return;
    }
    if (ext_flash_parse_fw_header(g_ext_flash_hdr_addr) == 1U) {
        g_board_id_in_flash = ext_flash_get_board_id_cfg(g_ext_flash_mem_cfg_addr,
                                                         &g_board_id_method);
        g_mem_cfg_found = 1U;
    } else {
        g_mem_cfg_found = 0U;
        ec_log_printf(1U, FMT_NO_MEM_CFG);
    }
}

/* --------------------------------------------------------------------------
 * ext_flash_update_board_id
 * Original: BANK1::b293 (153 bytes)
 * Note: Absorbs compiler-outlined helpers bank1:b32c and bank1:b38c.
 * -------------------------------------------------------------------------- */
void ext_flash_update_board_id(uint8_t cur_id, uint8_t flash_id, uint8_t method) BANKED
{
    ITE_GPIO_GPDRJ = (uint8_t)(ITE_GPIO_GPDRJ & 0xdfU);
    NOP();
    if (ext_flash_read_id() != 1U) {
        ec_log_printf(1U, FMT_FLASH_MISSING);
        g_board_id_dbg_stage = 0xe2U;
        return;
    }
    if (cur_id == flash_id) {
        return;
    }

    if (flash_id == 0xffU && method == 0xffU) {
        g_board_id_dbg_stage = 0xe3U;
        ec_log_printf(1U, FMT_BOARD_ID_UPDATE, flash_id, cur_id);
        ext_flash_program_byte_seq(g_ext_flash_mem_cfg_addr, 0x02U);
        g_board_id_dbg_stage = 0xe4U;
        ext_flash_program_byte_seq(g_ext_flash_mem_cfg_addr + 1U, cur_id);
        g_board_id_dbg_stage = 0xe5U;
    } else {
        g_board_id_dbg_stage = 0xe6U;
        ec_log_printf(1U, FMT_BOARD_ID_UNEXPECT, flash_id, cur_id);
        ext_flash_program_byte_seq(g_ext_flash_mem_cfg_addr + 2U, cur_id);
        g_board_id_dbg_stage = 0xe7U;
    }
}
