/*
 * ec_globals.c — SDCC-allocated software globals relocated from fixed 8051 IRAM
 *
 * Replaces Keil C51 fixed DATA/IDATA (0x08..0xBF) addresses that collided with
 * SDCC's --stack-auto stack (0x21..0xFF) and DSEG.
 *
 * Placement:
 *   - 15 hot ISR/sleep-guard/debounce flag bytes in __data (fit into free DSEG
 *     holes 0x09..0x0F and 0x18..0x1F without shrinking the 223B stack).
 *   - Remaining 78 software state bytes (including the 19-byte contiguous KBS
 *     matrix array) in __xdata (SDCC XSEG at 0x0200..0x0FFF).
 */

#include "sdcc_compat.h"
#include "ec_globals.h"

/* --- Hot ISR / sleep-guard / timer flags (__data, 15 bytes) --- */
volatile __data uint8_t g_pwr_irq_flags_a     = 0U; /* was IRAM 0x09 */
volatile __data uint8_t g_pwr_irq_flags_b     = 0U; /* was IRAM 0x0a */
volatile __data uint8_t g_pwr_flags           = 0U; /* was IRAM 0x18 */
volatile __data uint8_t g_pwr_init_mask_19    = 0U; /* was IRAM 0x19 */
volatile __data uint8_t g_pwr_init_mask_1a    = 0U; /* was IRAM 0x1a */
volatile __data uint8_t g_pwr_wake_mask       = 0U; /* was IRAM 0x1b */
volatile __data uint8_t g_sys_event_flags     = 0U; /* was IRAM 0x1c */
volatile __data uint8_t g_pwr_init_mask_1d    = 0U; /* was IRAM 0x1d */
volatile __data uint8_t g_pwr_init_mask_1e    = 0U; /* was IRAM 0x1e */
volatile __data uint8_t g_btn_event_flags     = 0U; /* was IRAM 0x1f */
volatile __data uint8_t g_tmr_shared_bits     = 0U; /* was IRAM 0x26 */
volatile __data uint8_t g_tmr_shared_bits_hi  = 0U; /* was IRAM 0x27 */
volatile __data uint8_t g_intc_override_byte  = 0U; /* was IRAM 0x2d */
volatile __data uint8_t g_tmr1_ctrl_flags     = 0U; /* was IRAM 0x41 */
volatile __data uint8_t g_kbs_db_timer        = 0U; /* was IRAM 0x64 */

/* --- Relocated early-boot / scheduler / KBC / PS2 / SMBus state (__xdata) --- */
volatile __xdata uint8_t g_iram_early_slot_08   = 0U; /* was IRAM 0x08 */
volatile __xdata uint8_t g_kbc_misc_bits_20     = 0U; /* was IRAM 0x20 */
volatile __xdata uint8_t g_iram_early_22        = 0U; /* was IRAM 0x22 */
volatile __xdata uint8_t g_kbc_irq_bits_23      = 0U; /* was IRAM 0x23 */
volatile __xdata uint8_t g_iram_early_25        = 0U; /* was IRAM 0x25 */
volatile __xdata uint8_t g_iram_early_28        = 0U; /* was IRAM 0x28 */
volatile __xdata uint8_t g_kbc_mod_bits_29      = 0U; /* was IRAM 0x29 */
volatile __xdata uint8_t g_iram_early_2a        = 0U; /* was IRAM 0x2a */
volatile __xdata uint8_t g_ec_state_reg         = 0U; /* was IRAM 0x2b */
volatile __xdata uint8_t g_ps2_mode_bits_2c     = 0U; /* was IRAM 0x2c */
volatile __xdata uint8_t g_hid_mode_flags       = 0U; /* was IRAM 0x40 */
volatile __xdata uint8_t g_tick_div10           = 0U; /* was IRAM 0x43 */
volatile __xdata uint8_t g_tick_phase           = 0U; /* was IRAM 0x44 */
volatile __xdata uint8_t g_tick_outer           = 0U; /* was IRAM 0x45 */
volatile __xdata uint8_t g_tick_toggle          = 0U; /* was IRAM 0x46 */
volatile __xdata uint8_t g_kbs_scan_state       = 0U; /* was IRAM 0x49 */
volatile __xdata uint8_t g_kbc_fifo_idx         = 0U; /* was IRAM 0x4a */
volatile __xdata uint8_t g_kbc_fifo_save        = 0U; /* was IRAM 0x4b */
volatile __xdata uint8_t g_kbs_row_active       = 0U; /* was IRAM 0x4c */
volatile __xdata uint8_t g_kbs_row_col_curr     = 0U; /* was IRAM 0x4d */
volatile __xdata uint8_t g_kbs_row_col_last     = 0U; /* was IRAM 0x4e */
volatile __xdata uint8_t g_kbs_ext_row_col_curr = 0U; /* was IRAM 0x4f */
volatile __xdata uint8_t g_kbs_ext_scan_ctrl    = 0U; /* was IRAM 0x51 */
volatile __xdata uint8_t g_kbs_ext_row_active   = 0U; /* was IRAM 0x52 */
volatile __xdata uint8_t g_kbs_ext_scan_state   = 0U; /* was IRAM 0x53 */
volatile __xdata uint8_t g_kbs_last_code        = 0U; /* was IRAM 0x54 */
volatile __xdata uint8_t g_kbs_db_row           = 0U; /* was IRAM 0x62 */
volatile __xdata uint8_t g_kbs_db_col           = 0U; /* was IRAM 0x63 */
volatile __xdata uint8_t g_kbs_ksi_inv          = 0U; /* was IRAM 0x65 (KBS) */
volatile __xdata uint8_t g_kbs_ksi_hit          = 0U; /* was IRAM 0x66 (KBS) */
volatile __xdata uint8_t g_kbs_matrix_byte      = 0U; /* was IRAM 0x67 (KBS) */
volatile __xdata uint8_t g_kbs_col_mask         = 0U; /* was IRAM 0x68 */
volatile __xdata uint8_t g_kbs_key_released     = 0U; /* was IRAM 0x69 */
volatile __xdata uint8_t g_kbs_ext_loop_flag    = 0U; /* was IRAM 0x6a */

/* Contiguous 19-byte KBS matrix: [0..15] std rows (0x6d..0x7c), [16..18] ext rows (0x7d..0x7f) */
volatile __xdata uint8_t g_kbs_matrix_all_rows[19];

volatile __xdata uint8_t g_ps2_active_ch        = 0U; /* was IRAM 0x84 */
volatile __xdata uint8_t g_hid_mod_bitmap       = 0U; /* was IRAM 0x92 */
volatile __xdata uint8_t g_kbs_typematic_lo     = 0U; /* was IRAM 0x96 */
volatile __xdata uint8_t g_ps2_ch1_data         = 0U; /* was IRAM 0x97 */
volatile __xdata uint8_t g_ps2_ch2_data         = 0U; /* was IRAM 0x98 */
volatile __xdata uint8_t g_ps2_ch3_data         = 0U; /* was IRAM 0x99 */
volatile __xdata uint8_t g_ps2_rx_timeout       = 0U; /* was IRAM 0xaa */
volatile __xdata uint8_t g_smb_pec_acc          = 0U; /* was IRAM 0xaf */
volatile __xdata uint8_t g_iram_b0_flags        = 0U; /* was IRAM 0xb0 */
volatile __xdata uint8_t g_iram_early_b1        = 0U; /* was IRAM 0xb1 */
volatile __xdata uint8_t g_kbc_status_b2        = 0U; /* was IRAM 0xb2 */
volatile __xdata uint8_t g_kbs_repeat_meta      = 0U; /* was IRAM 0xb4 */
volatile __xdata uint8_t g_iram_early_b5        = 0U; /* was IRAM 0xb5 */
volatile __xdata uint8_t g_smba_slave_tx_idx    = 0U; /* was IRAM 0xb6 */
volatile __xdata uint8_t g_smb_rx_tmp_b7        = 0U; /* was IRAM 0xb7 */
volatile __xdata uint8_t g_smba_slave_rd_ptr_hi = 0U; /* was IRAM 0xb9 */
volatile __xdata uint8_t g_smba_slave_rd_ptr_lo = 0U; /* was IRAM 0xba */
volatile __xdata uint8_t g_kbs_mod_state        = 0U; /* was IRAM 0xbc */
volatile __xdata uint8_t g_smba_slave_rx_idx    = 0U; /* was IRAM 0xbd */
volatile __xdata uint8_t g_smbb_slave_tx_idx    = 0U; /* was IRAM 0xbe */
volatile __xdata uint8_t g_smbb_slave_rx_idx    = 0U; /* was IRAM 0xbf */
volatile __xdata uint8_t g_smb_slave_io_a       = 0U; /* was IRAM 0x65 (SMBus) */
volatile __xdata uint8_t g_smb_slave_io_b       = 0U; /* was IRAM 0x66 (SMBus) */
volatile __xdata uint8_t g_smb_slave_copy_idx   = 0U; /* was IRAM 0x67 (SMBus) */
