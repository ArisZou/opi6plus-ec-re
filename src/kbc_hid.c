/*
 * kbc_hid.c - IT5570E KBS matrix scanner, scancode FIFO, modifier & Fn hotkey
 * dispatcher, PS/2 channel IRQ bodies, and HID report packet logger.
 *
 * Accounts for all 104 functions mapped to "kbc_hid" in tools/subsystem_map.json:
 *   - KBS matrix scan, debounce & dispatch (bank0):
 *       8bf2, 8cda, 8db9, 8e8e, 8edf, 8fd2, 900d, 9162, 91d1, 9215, 9226,
 *       924b (non-contiguous; absorbs a210..a21f), 93d7, 948e, 94c8, 954b,
 *       959d, 95e6, 9779, 97eb, 97fd, 9a47, 9b0e, 9b37, 9bf6, 9cb4, 9d1d,
 *       9d8d, a220.
 *   - Scancode FIFO & periodic polling (bank0 + common):
 *       bank0:9816, 992a, 9980, 99b6, 99c6, 9a16, 9e02;
 *       common:0c17, 158d, 1b57.
 *   - Fn hotkey handlers (bank0:a03e..a18e, 18 functions).
 *   - PS/2 channel 1/2/3 ISR bodies (common:015c, 01ab, 0371).
 *   - Empty / zero-return hooks (bank0:a1da, a1e3, a1e6, a1ef, a20d, a20e,
 *     a20f, a230, a233).
 *   - Compiler-outlined helper fragments & Keil thunks absorbed below:
 *       bank0:92f5, 9302, 936e, 937b, 937e, 9381, 938a, 93a9, 93b0, 93be,
 *       93c5, 93cd (indirect CODE ptr thunk), 9e6f, 9e84, 9e8f, 9e9e, 9ea5,
 *       9ea9, 9eb1, 9eb8, 9ec6, 9eda, 9edb, 9ee3, 9ee6, 9eed, 9f04, 9f0b,
 *       9f26, 9f2d.
 *   - Keil runtime helper flagged (NOT dropped):
 *       bank0:9e66 (non-contiguous 1-byte C_COPY wrapper referencing 0x7333..0x7339).
 *   - Misclassified functions preserved here with flags:
 *       bank0:c385 (PMC/KBC flash-boot command loop A)
 *       bank0:c80b (BRAM 0x22bf warm-boot KBC status clear)
 *       bank0:f084 (ETWD watchdog reset trigger)
 *       bank0:f14b (PMC/KBC flash-boot command loop B)
 *
 * Cross-file duplicates avoided (already defined elsewhere):
 *   - src/fan_thermal.c: ps2_translate_scancode (common:14cf),
 *     hid_key_buffer_update (common:1453).
 *   - src/host_cmd.c: kbs_read_ksi (bank0:8ffa), kbs_debounce_step (bank0:968a),
 *     kbs_commit_key_event (bank0:9717), kbs_check_debounce_match (bank0:9e40),
 *     kbs_load_matrix_byte (bank0:9e96), kbs_extract_row_nibble (bank0:9ed3).
 *   - src/uart_log.c: calls kbc_periodic_poll, hid_log_packet,
 *     kbc_timer_tick_handler defined below.
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Relocated KBS/FIFO/PS2 globals live in src/ec_globals.c (ec_globals.h) --- */
#define g_kbc_status_b0           g_iram_b0_flags
#define g_kbc_event_bits_26       g_tmr_shared_bits
#define g_kbc_event_bits_27       g_tmr_shared_bits_hi

/* --- Constants --- */
#define KBC_FIFO_SIZE             16U
#define KBC_FIFO_ALMOST_FULL      8U
#define KBS_STD_ROW_COUNT         16U
#define KBS_TOTAL_SCAN_ROWS       19U
#define KBS_KEY_EVT_MAKE          0U
#define KBS_KEY_EVT_BREAK         1U
#define KBS_KEY_EVT_REPEAT        2U

/* --- ROM strings & scancode sequence literals --- */
#define FMT_HID_WIFI_PKT          "HID_Wifi_Packet:0x%bx 0x%bx 0x%bx 0x%bx 0x%bx\n"
#define FMT_HID_MEDIA_PKT         "HID_Media_Packet:0x%bx 0x%bx 0x%bx 0x%bx 0x%bx\n"
#define FMT_HID_KB_PKT            "HID_KB_Packet:0x%bx(ctrl), 0x%bx 0x%bx 0x%bx 0x%bx 0x%bx 0x%bx\n"
#define FMT_KBS_KEY_EVENT         "Ln:%bd, Col:%bd, PS:0x%bx %s.\n"
#define STR_KBS_BREAK             "break"
#define STR_KBS_REPEAT            "repeat"
#define STR_KBS_MAKE              "make"
static const __code uint8_t SEQ_KBC_E0_F0[]         = { 0xe0U, 0xf0U, 0x00U };

static const __code uint8_t SEQ_KBC_E0_F0_LSHIFT[]  = { 0xe0U, 0xf0U, 0x12U, 0x00U };

static const __code uint8_t SEQ_KBC_E0_F0_RSHIFT[]  = { 0xe0U, 0xf0U, 0x59U, 0x00U };

static const __code uint8_t SEQ_KBC_E0_LSHIFT[]     = { 0xe0U, 0x12U, 0x00U };

static const __code uint8_t SEQ_KBC_E0_RSHIFT[]     = { 0xe0U, 0x59U, 0x00U };

static const __code uint8_t SEQ_KBC_E0_WRAP_START[] = { 0xe0U, 0x12U, 0xe0U, 0x00U };

static const __code uint8_t SEQ_KBC_E0_WRAP_END[]   = { 0xe0U, 0xf0U, 0x12U, 0x00U };

static const __code uint8_t s_kbs_ext_row_data[102] = {
    0x3dU, 0xb0U, 0xb0U, 0xb0U, 0x3eU, 0xb1U, 0xb1U, 0xb1U, 0x46U, 0xb2U, 0xb2U, 0xb2U, 0x45U, 0xbeU, 0xbeU, 0xbeU,
    0x3cU, 0xb4U, 0xb4U, 0xb4U, 0x43U, 0xb5U, 0xb5U, 0xb5U, 0x44U, 0xb6U, 0xb6U, 0xb6U, 0x4dU, 0xb3U, 0xb3U, 0xb3U,
    0x3bU, 0xb8U, 0xb8U, 0xb8U, 0x42U, 0xb9U, 0xb9U, 0xb9U, 0x4bU, 0xbaU, 0xbaU, 0xbaU, 0x4cU, 0xb7U, 0xb7U, 0xb7U,
    0x3aU, 0xbcU, 0xbcU, 0xbcU, 0x41U, 0x41U, 0x41U, 0x41U, 0x49U, 0xbdU, 0xbdU, 0xbdU, 0x4aU, 0xbbU, 0xbbU, 0xbbU,
    0x5aU, 0x81U, 0xa0U, 0xd0U, 0xa2U, 0xd1U, 0xa1U, 0xd2U, 0x0cU, 0xd3U, 0x03U, 0xd4U, 0x0bU, 0xd5U, 0x80U, 0xd6U,
    0x0aU, 0xd7U, 0x01U, 0xd8U, 0x09U, 0xd9U, 0x78U, 0xdaU, 0xabU, 0xdbU, 0x76U, 0xdcU, 0x98U, 0xddU, 0x99U, 0xdeU,
    0x9aU, 0xdfU, 0x9bU, 0xcfU, 0x29U, 0xceU
};

typedef struct { uint8_t mod_flags; uint8_t data_off; } kbs_ext_row_desc_t;
static const __code kbs_ext_row_desc_t g_kbs_ext_row_map_tbl[35] = {
    { 0x30U, 0x00U }, { 0x30U, 0x04U }, { 0x30U, 0x08U }, { 0x30U, 0x0cU }, { 0x30U, 0x10U },
    { 0x30U, 0x14U }, { 0x30U, 0x18U }, { 0x30U, 0x1cU }, { 0x30U, 0x20U }, { 0x30U, 0x24U },
    { 0x30U, 0x28U }, { 0x30U, 0x2cU }, { 0x30U, 0x30U }, { 0x30U, 0x34U }, { 0x30U, 0x38U },
    { 0x30U, 0x3cU }, { 0x20U, 0x40U }, { 0x20U, 0x42U }, { 0x20U, 0x44U }, { 0x20U, 0x46U },
    { 0x20U, 0x48U }, { 0x20U, 0x4aU }, { 0x20U, 0x4cU }, { 0x20U, 0x4eU }, { 0x20U, 0x50U },
    { 0x20U, 0x52U }, { 0x20U, 0x54U }, { 0x20U, 0x56U }, { 0x20U, 0x58U }, { 0x20U, 0x5aU },
    { 0x20U, 0x5cU }, { 0x20U, 0x5eU }, { 0x20U, 0x60U }, { 0x20U, 0x62U }, { 0x20U, 0x64U }
};

static const __code uint8_t g_kbs_ext_scancode_tbl[32] = {
    0xc3U, 0xc1U, 0x77U, 0x7eU, 0xc0U, 0xc0U, 0xc2U, 0xc2U, 0x98U, 0xddU, 0x99U, 0xdeU, 0x9aU, 0xdfU, 0x9bU, 0xe0U,
    0x94U, 0x9fU, 0x96U, 0x9eU, 0x97U, 0x9dU, 0x95U, 0x9cU, 0x76U, 0xdcU, 0xbeU, 0xbeU, 0xc4U, 0xc4U, 0xc5U, 0xc5U
};

static const __code uint8_t g_kbs_action_idx_tbl[194] = {
    0x83U, 0x00U, 0x5aU, 0x01U, 0x1fU, 0x01U, 0x27U, 0x01U, 0x2fU, 0x01U, 0x37U, 0x01U, 0x3fU, 0x01U, 0x5eU, 0x01U,
    0x02U, 0x05U, 0x04U, 0x05U, 0x08U, 0x05U, 0x08U, 0x06U, 0x10U, 0x05U, 0x10U, 0x06U, 0x40U, 0x05U, 0x20U, 0x05U,
    0x00U, 0x00U, 0x00U, 0x04U, 0x01U, 0x04U, 0x84U, 0x00U, 0x6cU, 0x01U, 0x69U, 0x01U, 0x7dU, 0x01U, 0x7aU, 0x01U,
    0x75U, 0x01U, 0x72U, 0x01U, 0x6bU, 0x01U, 0x74U, 0x01U, 0x4dU, 0x01U, 0x15U, 0x01U, 0x3bU, 0x01U, 0x34U, 0x01U,
    0x23U, 0x01U, 0x32U, 0x01U, 0x21U, 0x01U, 0x48U, 0x01U, 0x10U, 0x01U, 0x3aU, 0x01U, 0x38U, 0x01U, 0x30U, 0x01U,
    0x28U, 0x01U, 0x20U, 0x01U, 0x18U, 0x01U, 0x2bU, 0x01U, 0x40U, 0x01U, 0x50U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x6cU, 0x00U, 0x75U, 0x00U, 0x7dU, 0x00U, 0x7cU, 0x00U, 0x6bU, 0x00U, 0x73U, 0x00U, 0x74U, 0x00U, 0x7bU, 0x00U,
    0x69U, 0x00U, 0x72U, 0x00U, 0x7aU, 0x00U, 0x79U, 0x00U, 0x70U, 0x00U, 0x71U, 0x00U, 0x4aU, 0x01U, 0x00U, 0x00U,
    0x71U, 0x01U, 0x84U, 0x00U, 0x70U, 0x01U, 0x7cU, 0x01U, 0x41U, 0x01U, 0x49U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x11U, 0x07U, 0x10U, 0x07U, 0x00U, 0x07U, 0x01U, 0x07U, 0x02U, 0x07U, 0x03U, 0x07U, 0x04U, 0x07U, 0x05U, 0x07U,
    0x06U, 0x07U, 0x07U, 0x07U, 0x08U, 0x07U, 0x09U, 0x07U, 0x0aU, 0x07U, 0x0bU, 0x07U, 0x0cU, 0x07U, 0x0dU, 0x07U,
    0x0eU, 0x07U, 0x0fU, 0x07U, 0x10U, 0x07U
};

static const __code uint8_t KBS_TYPEMATIC_RATE_LUT[32] = {
    0x03U, 0x04U, 0x04U, 0x05U, 0x05U, 0x05U, 0x06U, 0x06U, 0x07U, 0x07U, 0x08U, 0x09U, 0x0aU, 0x0bU, 0x0bU, 0x0cU,
    0x0dU, 0x0fU, 0x10U, 0x12U, 0x14U, 0x15U, 0x17U, 0x19U, 0x1bU, 0x1eU, 0x21U, 0x25U, 0x28U, 0x2bU, 0x2fU, 0x32U
};

static const __code uint8_t KBS_TYPEMATIC_DELAY_LUT[4] = {
    0x19U, 0x32U, 0x4bU, 0x64U
};
#define STR_HOTKEY_FN_F1          "HotKey_Fn_F1.\n"
#define STR_HOTKEY_FN_SPACE       "HotKey_Fn_SPACE.\n"
#define STR_HOOK_FN_MAKE          "Hook_Fn_Key_Make.\n"
#define STR_HOOK_FN_BREAK         "Hook_Fn_Key_Break.\n"

/* --- External declarations (functions residing in other modules) --- */
extern void ec_log_printf(uint8_t enable, const char *fmt, ...);
extern void kbs_debounce_step(void);                 /* bank0:968a (in host_cmd.c) */
extern uint8_t ps2_translate_scancode(uint8_t code) BANKED; /* common:14cf (in fan_thermal.c) */
extern void ps2_ch1_irq_handler(void);               /* bank0:eb16 (in ec_stubs.c) */
extern void ps2_ch2_irq_handler(void);               /* bank0:eb15 (in ec_stubs.c) */
extern void ps2_ch3_irq_handler(void);               /* bank0:eb14 (in ec_stubs.c) */
extern void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) BANKED; /* bank2:895b */
extern void flash_boot_jump_entry(void);             /* warm-boot entry in ec_main.c */

void kbs_select_ext_row(uint8_t row);
void kbs_send_ext_shift_key(uint8_t code, uint8_t event);
static void kbs_commit_ext_key_event(void);

/* --- 8051 Timer1 SFR/SBIT definitions for kbc_timer1_hw_arm --- */
SFR_AT(SFR_TL1, 0x8b);
SFR_AT(SFR_TH1, 0x8d);
SBIT_AT(SBIT_TR1, 0x8e);
SBIT_AT(SBIT_TF1, 0x8f);

/* --- Helper definitions rewritten from bank0/common disassembly --- */
#define KBC_KSO_CTRL_HI           XDATA_REG(uint8_t, 0x1d00)
#define KBC_KSO_CTRL_LO           XDATA_REG(uint8_t, 0x1d01)
#define KBC_KSO_CTRL_03           XDATA_REG(uint8_t, 0x1d03)
#define KBC_SCAN_BUF_E0           XDATA_ARR(uint8_t, 0x00e0)
#define KBC_SCAN_CLR_8D           XDATA_REG(uint8_t, 0x008d)
#define KBC_SCAN_CLR_8E           XDATA_REG(uint8_t, 0x008e)
#define KBC_STATUS_FLAG_96AA      XDATA_REG(uint8_t, 0x96aa)
#define KBC_KEY_CODE_24           XDATA_REG(uint8_t, 0x0024)
#define KBC_KEY_CODE_25           XDATA_REG(uint8_t, 0x0025)
#define KBC_AUX_BUF_HEAD_4B       XDATA_REG(uint8_t, 0x004b)
#define KBC_AUX_BUF_TAIL_4C       XDATA_REG(uint8_t, 0x004c)
#define KBC_GPF4_STATUS_REG       XDATA_REG(uint8_t, 0x1606)
#define KBC_KSO_SCAN_200B         XDATA_REG(uint8_t, 0x200b)
#define KBS_EXT_ACTION_ARG_A5     XDATA_REG(uint8_t, 0x96a5)
#define KBS_EXT_ACTION_ARG_A6     XDATA_REG(uint8_t, 0x96a6)
#define KBS_EXT_COL_BITS_BC       g_kbs_mod_state
#define KBS_LED_STATUS_92         g_hid_mod_bitmap

/* Original: bank0:8ccf (11B) — clears 16-byte KBC scan buffer 0x00e0..0x00ef */
void kbc_clear_buf_e0(void)
{
    uint8_t i;
    for (i = 0U; i < 16U; i++) {
        KBC_SCAN_BUF_E0[i] = 0U;
    }
}

void kbc_scan_idle_hook(void)
{
    kbc_clear_buf_e0();
}

/* Original: bank0:9f1c (10B) — clears scan state bytes 0x008d and 0x008e */
void kbc_scan_post_clear(void)
{
    KBC_SCAN_CLR_8D = 0U;
    KBC_SCAN_CLR_8E = 0U;
}

/* Original: bank0:8feb (8B) — saves shift flag to 0x96aa and returns 0 */
uint8_t kbc_status_flag_8feb(void)
{
    KBC_STATUS_FLAG_96AA = 0U;
    return 0U;
}

/* Original: bank0:8ff3 (7B) — strobes KSO scan settle register 0x200b twice */
void kbs_scan_prep_8ff3(void)
{
    KBC_KSO_SCAN_200B = 0U;
    KBC_KSO_SCAN_200B = 0U;
}

/* Original: bank0:9e6d (2B, falls into 9e6f) — returns 3-bit column index from IRAM 0x4d */
uint8_t kbs_get_col_idx_9e6d(void)
{
    return (uint8_t)(g_kbs_row_col_curr & 0x07U);
}

/* Original: bank0:9e79 (11B) — drives KSO high (0xffff) at 0x1d00..0x1d01 */
void kbs_set_col_9e79(void)
{
    KBC_KSO_CTRL_HI = 0xffU;
    KBC_KSO_CTRL_LO = 0xffU;
}

/* Original: bank0:9f12 (10B) — latches key code byte from 0x0024 to 0x0025 */
uint8_t kbs_read_key_code_9f12(void)
{
    KBC_KEY_CODE_25 = KBC_KEY_CODE_24;
    return 0U;
}

/* Original: common:27af (11B) — arms Timer1 for KBC scan reload */
void kbc_timer1_hw_arm(void)
{
    SFR_TL1 = 0x01U;
    SFR_TH1 = 0xfaU;
    SBIT_TF1 = 0;
    SBIT_TR1 = 1;
}

/* Original: common:1a15 (14B) — sets GPF4 and strobes 0x200b twice */
uint8_t kbc_read_status_byte(void) BANKED
{
    KBC_GPF4_STATUS_REG |= 0x10U;
    KBC_KSO_SCAN_200B = 0U;
    KBC_KSO_SCAN_200B = 0U;
    return 0U;
}

/* Original: bank0:930f (95B; absorbs bank0:936e) — emits Right-Alt/Ctrl E0 key and updates modifier state */
void kbs_ext_action_930f(uint8_t arg, uint8_t evt)
{
    KBS_EXT_ACTION_ARG_A5 = arg;
    KBS_EXT_ACTION_ARG_A6 = evt;

    if (evt == 0U || evt == 1U) {
        if ((arg & 0x08U) != 0U) {
            kbs_send_ext_shift_key(0x11U, evt);
            if (evt == 1U) {
                KBS_LED_STATUS_92 &= (uint8_t)~0x40U;
            } else {
                KBS_LED_STATUS_92 |= 0x40U;
            }
        }
        if ((arg & 0x10U) != 0U) {
            kbs_send_ext_shift_key(0x14U, evt);
            if (evt == 1U) {
                KBS_LED_STATUS_92 &= (uint8_t)~0x10U;
            } else {
                KBS_LED_STATUS_92 |= 0x10U;
            }
        }
    }

    if (evt == 0U) {
        KBS_EXT_COL_BITS_BC |= arg;
    } else if (evt == 1U) {
        KBS_EXT_COL_BITS_BC &= (uint8_t)~arg;
    }
}

/* Original: bank0:9c34 (128B) — extended matrix debounce step */
void kbs_ext_debounce_step(void)
{
    uint8_t curr = g_kbs_ext_row_col_curr;
    uint8_t row = (uint8_t)((curr >> 4) & 0x0fU);
    uint8_t col = (uint8_t)(curr & 0x07U);
    uint8_t ksi_inv;
    uint8_t hit;
    uint8_t state;
    uint8_t mat;

    kbs_select_ext_row(row);
    ksi_inv = (uint8_t)(ITE_KBS_KSI ^ 0xffU);
    hit = (uint8_t)(ksi_inv & (uint8_t)(1U << col));
    KBC_KSO_CTRL_03 = 0xffU;

    state = g_kbs_ext_scan_state;
    if (((hit != 0U) && ((state & 0x02U) == 0U)) ||
        ((hit == 0U) && ((state & 0x02U) != 0U))) {
        state |= 0x10U;
    } else {
        state &= (uint8_t)~0x10U;
    }
    g_kbs_ext_scan_state = state;

    if ((state & 0x10U) == 0U) {
        g_kbs_ext_row_col_curr = 0U;
        g_kbs_ext_scan_state = 0U;
        return;
    }

    mat = g_kbs_ext_matrix_rows[row];
    if (((mat & (uint8_t)(1U << col)) != 0U) ||
        (g_kbs_db_row != (uint8_t)(row + 0x10U)) ||
        (g_kbs_db_col != col) ||
        (g_kbs_db_timer == 0U)) {
        kbs_commit_ext_key_event();
    } else {
        g_kbs_ext_row_col_curr = 0U;
        g_kbs_ext_scan_state = 0U;
    }
}

/* --- Local forward declarations --- */
void kbs_matrix_dispatch(uint8_t key_code, uint8_t event);
void kbs_dispatch_mapped_key(uint8_t mapped, uint8_t event);
uint8_t kbs_eval_modifier_flags(uint8_t flags, uint8_t key_code, uint8_t event);
void kbs_send_std_key(uint8_t code, uint8_t event);
void kbs_send_ext_shift_key(uint8_t code, uint8_t event);
void kbs_send_mod_key_a(uint8_t code, uint8_t event);
void kbs_send_mod_key_b(uint8_t code, uint8_t event);
void kbs_send_key_0x85(uint8_t unused, uint8_t event);
void kbs_dispatch_hotkey(uint8_t idx, uint8_t event);
void Hook_Fn_Key_Make(uint8_t mask, uint8_t event);
void Hook_Fn_Key_Break(void);
uint8_t kbc_scancode_fifo_push(uint8_t byte);
uint8_t kbc_scancode_fifo_pop(void) BANKED;
uint8_t kbc_scancode_fifo_push_str(const uint8_t __code *seq);
uint8_t kbc_scancode_fifo_almost_full(void);
void kbs_select_row(uint8_t row);
void kbs_select_ext_row(uint8_t row);
void kbs_process_row_changes(uint8_t ksi_val, uint8_t row);
void kbs_process_ext_row_changes(uint8_t ksi_val, uint8_t row);
void kbs_log_ext_key_event(uint8_t event);
void kbc_schedule_timer1_reload(void);

/* --- Shared Keil overlay storage for row/col event args (0x9699..0x969b) --- */
#define g_kbs_evt_code_arg        XDATA_REG(uint8_t, 0x9699)
#define g_kbs_evt_row_col_arg     XDATA_REG(uint8_t, 0x969a)
#define g_kbs_evt_type_arg        XDATA_REG(uint8_t, 0x969b)

/* --- Shared helper: read ROM matrix byte via pointer stored in XDATA --- */
static uint8_t kbs_read_rom_ptr_byte(uint8_t ptr_hi, uint8_t ptr_lo, uint8_t offset)
{
    const uint8_t __code *tbl = (const uint8_t __code *)(((uint16_t)ptr_hi << 8) | ptr_lo);
    return tbl[offset];
}

/* ==========================================================================
 * PART 1: Scancode Ring Buffer FIFO (bank0:9816, 9980, 99b6, 99c6, 9a16, 9e02)
 * ========================================================================== */

/*
 * kbc_scancode_fifo_almost_full
 * Original: BANK0::9e02 (52 bytes)
 * Returns 1 if 8 or more bytes are queued in the 16-byte FIFO.
 */
uint8_t kbc_scancode_fifo_almost_full(void)
{
    uint8_t tail = (uint8_t)((g_kbc_fifo_idx >> 4) & 0x0fU);
    uint8_t head = (uint8_t)(g_kbc_fifo_idx & 0x0fU);
    uint8_t used;

    if (head > tail) {
        used = (uint8_t)(tail + KBC_FIFO_SIZE - head);
    } else {
        used = (uint8_t)(tail - head);
    }
    return (uint8_t)((used >= KBC_FIFO_ALMOST_FULL) ? 1U : 0U);
}

/*
 * kbc_fifo_save_tail
 * Original: BANK0::99b6 (16 bytes)
 */
void kbc_fifo_save_tail(void)
{
    uint8_t tail = (uint8_t)((g_kbc_fifo_idx >> 4) & 0x0fU);
    g_kbc_fifo_save = (uint8_t)((g_kbc_fifo_save & 0xf0U) | tail);
}

/*
 * kbc_scancode_fifo_pop
 * Original: BANK0::9980 (54 bytes)
 * Pops next scancode byte from 16-byte ring buffer, or returns 0xff if empty.
 * Absorbs outlined fragments bank0:9ea9, 9f26.
 */
uint8_t kbc_scancode_fifo_pop(void) BANKED
{
    uint8_t tail = (uint8_t)((g_kbc_fifo_idx >> 4) & 0x0fU);
    uint8_t head = (uint8_t)(g_kbc_fifo_idx & 0x0fU);
    uint8_t next_head;
    uint8_t byte;

    if (head == tail) {
        return 0xffU;
    }

    next_head = (uint8_t)(head + 1U);
    if (next_head >= KBC_FIFO_SIZE) {
        next_head = 0U;
    }
    g_kbc_fifo_idx = (uint8_t)((g_kbc_fifo_idx & 0xf0U) | next_head);
    byte = g_kbc_clear_buf_a[head];
    return byte;
}

/*
 * kbc_scancode_fifo_push
 * Original: BANK0::99c6 (80 bytes)
 * Pushes a byte into the 16-byte ring buffer. Returns 0 and rolls back tail
 * on overflow, 1 on success.
 * Absorbs outlined fragments bank0:9e8f, 9ea5, 9f26.
 */
uint8_t kbc_scancode_fifo_push(uint8_t byte)
{
    uint8_t tail = (uint8_t)((g_kbc_fifo_idx >> 4) & 0x0fU);
    uint8_t head = (uint8_t)(g_kbc_fifo_idx & 0x0fU);
    uint8_t next_tail;

    g_kbc_clear_buf_a[tail] = byte;
    next_tail = (uint8_t)(tail + 1U);
    if (next_tail >= KBC_FIFO_SIZE) {
        next_tail = 0U;
    }
    g_kbc_fifo_idx = (uint8_t)((next_tail << 4) | head);

    if ((g_kbc_fifo_idx & 0x0fU) == ((g_kbc_fifo_idx >> 4) & 0x0fU)) {
        uint8_t saved_tail = (uint8_t)(g_kbc_fifo_save & 0x0fU);
        g_kbc_fifo_idx = (uint8_t)((saved_tail << 4) | (g_kbc_fifo_idx & 0x0fU));
        g_kbc_clear_buf_a[saved_tail] = 0U;
        return 0U;
    }
    return 1U;
}

/*
 * kbc_scancode_fifo_push_str
 * Original: BANK0::9a16 (49 bytes)
 * Pushes a NUL-terminated sequence of scancodes. Returns 0 on success, 0x80 on full.
 */
uint8_t kbc_scancode_fifo_push_str(const uint8_t __code *seq)
{
    while (*seq != 0U) {
        if (kbc_scancode_fifo_push(*seq++) == 0U) {
            return 0x80U;
        }
    }
    return 0U;
}

/*
 * kbc_has_pending_scancode
 * Original: BANK0::9816 (40 bytes)
 */
uint8_t kbc_has_pending_scancode(void)
{
    uint8_t tail;
    uint8_t head;

    if (((g_kbc_status_b0 & 0x80U) != 0U) || ((g_kbc_status_b2 & 0x01U) != 0U)) {
        return 0U;
    }
    tail = (uint8_t)((g_kbc_fifo_idx >> 4) & 0x0fU);
    head = (uint8_t)(g_kbc_fifo_idx & 0x0fU);
    return (uint8_t)((tail != head) ? 1U : 0U);
}

/* ==========================================================================
 * PART 2: KBS Matrix Select, Debounce, Ghost Detection & Event Logging
 * ========================================================================== */

/*
 * kbc_schedule_timer1_reload
 * Original: COMMON::0c17 (7 bytes)
 */
void kbc_schedule_timer1_reload(void)
{
    kbc_timer1_hw_arm();
    g_tmr1_ctrl_flags |= 0x10U;
}

/*
 * kbs_clear_kso_idle
 * Original: BANK0::97eb (18 bytes)
 * Absorbs outlined fragments bank0:9eda, 9edb, a20e, a20f.
 */
void kbs_clear_kso_idle(void)
{
    ITE_KBS_KSOL = 0U;
    ITE_KBS_KSOH1 = 0U;
    if ((g_intc_override_byte & 0x02U) != 0U) {
        ITE_KBS_KSOH2 = 0U;
    }
}

/*
 * kbs_clear_kso_and_enable_irq
 * Original: BANK0::97fd (22 bytes)
 * Absorbs outlined fragments bank0:9eda, 9edb, a20e.
 */
void kbs_clear_kso_and_enable_irq(void)
{
    ITE_KBS_KSOL = 0U;
    ITE_KBS_KSOH1 = 0U;
    if ((g_intc_override_byte & 0x02U) != 0U) {
        ITE_KBS_KSOH2 = 0U;
    }
    ITE_INTC_IER1 |= 0x08U;
}

/*
 * kbs_select_row
 * Original: BANK0::948e (58 bytes)
 * Externally declared in src/host_cmd.c.
 * Absorbs outlined fragments bank0:9edb, 9f04, 9f0b, a20d.
 */
void kbs_select_row(uint8_t row)
{
    if (row < 8U) {
        ITE_KBS_KSOL = (uint8_t)~(1U << row);
        ITE_KBS_KSOH1 = 0xffU;
    } else {
        ITE_KBS_KSOL = 0xffU;
        ITE_KBS_KSOH1 = (uint8_t)~(1U << (row - 8U));
    }
    if ((g_intc_override_byte & 0x02U) != 0U) {
        ITE_KBS_KSOH2 = 0xffU;
    }
}

/*
 * kbs_select_ext_row
 * Original: BANK0::9b0e (41 bytes)
 * Absorbs outlined fragments bank0:9f04, a20d, a20e.
 */
void kbs_select_ext_row(uint8_t row)
{
    kbs_set_col_9e79();
    if (row < 2U) {
        ITE_KBS_KSOH2 = (uint8_t)~(1U << row);
    } else {
        ITE_KBS_KSOH2 = 0xffU;
    }
    kbs_scan_prep_8ff3();
}

/*
 * kbs_detect_ghost_key
 * Original: BANK0::95e6 (164 bytes)
 * Returns 1 if pressing bits in `new_mask` on `row` would cause a 3-corner
 * ghost key with another row in the 19-row matrix.
 */
uint8_t kbs_detect_ghost_key(uint8_t new_mask, uint8_t row)
{
    volatile __xdata uint8_t *rows = g_kbs_matrix_rows;
    uint8_t ign_inv = (uint8_t)~g_kbc_state_0026;
    uint8_t delta = (uint8_t)(new_mask & ign_inv);
    uint8_t combined;
    uint8_t scan_row = row;

    if (delta == 0U) {
        return 0U;
    }
    combined = (uint8_t)((rows[row] | delta) & ign_inv);
    if (combined == 0U) {
        return 0U;
    }

    for (;;) {
        uint8_t other;
        uint8_t overlap;
        uint8_t tmp;
        uint8_t bits_seen = 0U;

        scan_row++;
        if (scan_row >= KBS_TOTAL_SCAN_ROWS) {
            scan_row = 0U;
        }
        if (scan_row == row) {
            return 0U;
        }

        other = (uint8_t)(rows[scan_row] & ign_inv);
        if (other == 0U) {
            continue;
        }
        overlap = (uint8_t)(other & combined);
        if (overlap == 0U) {
            continue;
        }
        if (overlap != delta) {
            return 1U;
        }

        tmp = combined;
        while ((tmp & 0x01U) == 0U) {
            tmp >>= 1;
            if (tmp == 0U) {
                break;
            }
        }
        if (tmp != 0U) {
            bits_seen = 1U;
        }
        if (bits_seen != 0U && (tmp >> 1) != 0U) {
            return 1U;
        }
    }
}

/*
 * kbs_arm_std_debounce
 * Original: BANK0::959d (73 bytes)
 */
static void kbs_arm_std_debounce(uint8_t col, uint8_t row, uint8_t is_make)
{
    g_kbs_row_col_curr = (uint8_t)(((row & 0x0fU) << 4) | (col & 0x07U) | 0x08U);
    g_kbs_scan_state &= (uint8_t)~0x11U;

    if (is_make != 0U) {
        g_kbs_scan_state |= 0x02U;
        g_kbs_scan_state = (uint8_t)((g_kbs_scan_state & 0x1fU) | (g_kbs_repeat_meta & 0xe0U));
    } else {
        g_kbs_scan_state &= (uint8_t)~0x02U;
        g_kbs_scan_state = (uint8_t)((g_kbs_scan_state & 0x1fU) | ((g_kbs_repeat_meta & 0x0eU) << 4));
    }
}

/*
 * kbs_handle_matrix_bit
 * Original: BANK0::954b (82 bytes)
 * Absorbs outlined fragment bank0:9e9e.
 */
static void kbs_handle_matrix_bit(uint8_t col, uint8_t row)
{
    volatile __xdata uint8_t *rows = g_kbs_matrix_rows;
    uint8_t bit_mask = (uint8_t)(1U << col);

    if ((rows[row] & bit_mask) != 0U) {
        if ((g_kbs_row_active & 0x20U) == 0U) {
            g_kbs_row_active |= 0x20U;
            kbs_arm_std_debounce(col, row, 1U);
        }
    } else {
        if ((g_kbs_row_active & 0x10U) == 0U) {
            g_kbs_row_active |= 0x10U;
            kbs_arm_std_debounce(col, row, 0U);
        }
    }
}

/*
 * kbs_process_row_changes
 * Original: BANK0::94c8 (131 bytes)
 */
void kbs_process_row_changes(uint8_t ksi_diff, uint8_t row)
{
    volatile __xdata uint8_t *rows = g_kbs_matrix_rows;
    uint8_t pending = 0U;
    uint8_t col = 0U;

    if ((g_kbs_scan_state & 0x08U) != 0U) {
        pending = 1U;
    } else {
        uint8_t pressed_new = (uint8_t)(ksi_diff & (uint8_t)~rows[row]);
        if (pressed_new != 0U && kbs_detect_ghost_key(pressed_new, row) != 0U) {
            pending = 1U;
        }
    }

    if (pending != 0U) {
        g_kbs_scan_state |= 0x08U;
        ksi_diff &= (uint8_t)(rows[row] | g_kbc_state_0026);
    }

    while (ksi_diff != 0U) {
        if ((ksi_diff & 0x01U) != 0U) {
            kbs_handle_matrix_bit(col, row);
        }
        col++;
        ksi_diff >>= 1;
    }
}

/*
 * kbs_arm_ext_debounce
 * Original: BANK0::9bf6 (62 bytes)
 */
static void kbs_arm_ext_debounce(uint8_t col, uint8_t row, uint8_t is_make)
{
    g_kbs_ext_row_col_curr = (uint8_t)((((row - 16U) & 0x0fU) << 4) | (col & 0x07U) | 0x08U);
    g_kbs_ext_scan_state &= (uint8_t)~0x11U;
    if (is_make != 0U) {
        g_kbs_ext_scan_state |= 0x02U;
    } else {
        g_kbs_ext_scan_state &= (uint8_t)~0x02U;
    }
    g_kbs_ext_scan_state = (uint8_t)((g_kbs_ext_scan_state & 0x1fU) | 0x20U);
}

/*
 * kbs_process_ext_row_changes
 * Original: BANK0::9b37 (191 bytes)
 * Absorbs outlined fragments bank0:9ee3, 9ee6.
 */
void kbs_process_ext_row_changes(uint8_t ksi_diff, uint8_t row)
{
    volatile __xdata uint8_t *rows = g_kbs_matrix_rows;
    uint8_t pending = 0U;
    uint8_t col = 0U;

    if ((g_kbs_ext_scan_state & 0x08U) != 0U) {
        pending = 1U;
    } else {
        uint8_t pressed_new = (uint8_t)(ksi_diff & (uint8_t)~rows[row]);
        if (pressed_new != 0U && kbs_detect_ghost_key(pressed_new, row) != 0U) {
            pending = 1U;
        }
    }

    if (pending != 0U) {
        g_kbs_ext_scan_state |= 0x08U;
        ksi_diff &= (uint8_t)(rows[row] | g_kbc_state_0026);
    }

    while (ksi_diff != 0U) {
        if ((ksi_diff & 0x01U) != 0U) {
            uint8_t bit_mask = (uint8_t)(1U << col);
            if ((rows[row] & bit_mask) != 0U) {
                if ((g_kbs_ext_row_active & 0x20U) == 0U) {
                    g_kbs_ext_row_active |= 0x20U;
                    kbs_arm_ext_debounce(col, row, 1U);
                }
            } else {
                if ((g_kbs_ext_row_active & 0x10U) == 0U) {
                    g_kbs_ext_row_active |= 0x10U;
                    kbs_arm_ext_debounce(col, row, 0U);
                }
            }
        }
        col++;
        ksi_diff >>= 1;
    }
}

/*
 * kbs_log_key_event
 * Original: BANK0::8bf2 (221 bytes)
 * Externally declared in src/host_cmd.c (reads g_kbs_evt_row_col_arg and
 * g_kbs_evt_type_arg from shared overlay slots 0x969a..0x969b).
 * Absorbs outlined fragment bank0:93be.
 */
void kbs_log_key_event(void)
{
    uint8_t col = (uint8_t)(g_kbs_evt_row_col_arg & 0x07U);
    uint8_t row = (uint8_t)((g_kbs_evt_row_col_arg >> 4) & 0x0fU);
    uint8_t evt = g_kbs_evt_type_arg;
    uint8_t tbl_idx;
    uint8_t key_code;
    const char *evt_str;

    if ((g_kbs_cap_mode & 0x40U) != 0U) {
        if (g_kbs_cap_status == 0xffU && evt == KBS_KEY_EVT_MAKE) {
            g_kbs_cap_col = col;
            g_kbs_cap_row = row;
            g_kbs_cap_status = 0x33U;
        }
        return;
    }

    tbl_idx = (uint8_t)((col << 4) | row);
    key_code = kbs_read_rom_ptr_byte(g_kbs_std_tbl_ptr_hi, g_kbs_std_tbl_ptr_lo, tbl_idx);
    g_kbs_matrix_byte = key_code;
    g_kbs_col_mask = tbl_idx;

    if (evt == KBS_KEY_EVT_MAKE) {
        evt_str = STR_KBS_MAKE;
    } else if (evt == KBS_KEY_EVT_BREAK) {
        evt_str = STR_KBS_BREAK;
    } else {
        evt_str = STR_KBS_REPEAT;
    }

    ec_log_printf(1U, FMT_KBS_KEY_EVENT, col, row, key_code, evt_str);

    /* Fn + key 0xc2 make toggles GPDRM.4 (debug/LED pin) */
    if (key_code == 0xc2U && evt == KBS_KEY_EVT_MAKE && g_kbs_fn_held == 1U) {
        if ((ITE_GPIO_GPDRM & 0x10U) != 0U) {
            ITE_GPIO_GPDRM &= (uint8_t)~0x10U;
        } else {
            ITE_GPIO_GPDRM |= 0x10U;
        }
    }

    kbs_matrix_dispatch(key_code, evt);
}

/*
 * kbs_log_ext_key_event
 * Original: BANK0::9d1d (104 bytes)
 * Absorbs outlined fragment bank0:9f2d.
 */
void kbs_log_ext_key_event(uint8_t event)
{
    uint8_t col = (uint8_t)(g_kbs_evt_code_arg & 0x07U);
    uint8_t row = (uint8_t)((g_kbs_evt_code_arg >> 4) & 0x0fU);
    uint8_t tbl_idx;
    uint8_t key_code;

    if ((g_kbs_cap_mode & 0x40U) != 0U) {
        if (g_kbs_cap_status == 0xffU && event == KBS_KEY_EVT_MAKE) {
            g_kbs_cap_col = col;
            g_kbs_cap_row = row;
            g_kbs_cap_status = 0x44U;
        }
        return;
    }

    tbl_idx = (uint8_t)((col * 3U) + row);
    key_code = kbs_read_rom_ptr_byte(g_kbs_ext_tbl_ptr_hi, g_kbs_ext_tbl_ptr_lo, tbl_idx);
    kbs_matrix_dispatch(key_code, event);
}

/*
 * kbs_key_repeat_std
 * Original: BANK0::9779 (114 bytes)
 * Note: References Keil runtime bank0:9e5a (C_COPY wrapper) via direct assignment.
 */
static void kbs_key_repeat_std(void)
{
    uint8_t col = (uint8_t)(g_kbs_evt_code_arg & 0x07U);
    uint8_t row = (uint8_t)((g_kbs_evt_code_arg >> 4) & 0x0fU);
    volatile __xdata uint8_t *rows = g_kbs_matrix_rows;

    if ((rows[row] & (uint8_t)(1U << col)) == 0U) {
        g_kbs_row_col_last = 0U;
        return;
    }

    {
        uint8_t prescale = (uint8_t)((((g_kbc_fifo_save >> 4) & 0x0fU) - 1U) & 0x0fU);
        g_kbc_fifo_save = (uint8_t)((prescale << 4) | (g_kbc_fifo_save & 0x0fU));
        if (prescale != 0U) {
            return;
        }
    }

    g_kbc_fifo_save = (uint8_t)((g_kbc_fifo_save & 0x0fU) | 0x20U);
    g_kbs_repeat_cnt--;
    if (g_kbs_repeat_cnt != 0U) {
        return;
    }

    g_kbs_repeat_cnt = g_kbc_timer_reload_lo;
    g_kbs_evt_row_col_arg = g_kbs_evt_code_arg;
    g_kbs_evt_type_arg = KBS_KEY_EVT_REPEAT;
    kbs_log_key_event();
}

/*
 * kbs_key_repeat_ext
 * Original: BANK0::9d8d (117 bytes)
 * Note: Absorbs outlined fragments bank0:9e6f, 9e84, 9eed.
 */
static void kbs_key_repeat_ext(void)
{
    uint8_t col = (uint8_t)(g_kbs_evt_code_arg & 0x07U);
    uint8_t row = (uint8_t)((g_kbs_evt_code_arg >> 4) & 0x0fU);
    volatile __xdata uint8_t *ext_rows = g_kbs_ext_matrix_rows;

    if ((ext_rows[row] & (uint8_t)(1U << col)) == 0U) {
        g_kbs_last_code = 0U;
        return;
    }

    {
        uint8_t prescale = (uint8_t)((((g_kbs_ext_scan_ctrl >> 4) & 0x0fU) - 1U) & 0x0fU);
        g_kbs_ext_scan_ctrl = (uint8_t)((prescale << 4) | (g_kbs_ext_scan_ctrl & 0x0fU));
        if (prescale != 0U) {
            return;
        }
    }

    g_kbs_ext_scan_ctrl = (uint8_t)((g_kbs_ext_scan_ctrl & 0x0fU) | 0x20U);
    g_kbs_repeat_cnt--;
    if (g_kbs_repeat_cnt != 0U) {
        return;
    }

    g_kbs_repeat_cnt = g_kbc_timer_reload_lo;
    kbs_log_ext_key_event(KBS_KEY_EVT_REPEAT);
}

/*
 * kbs_commit_ext_key_event
 * Original: BANK0::9cb4 (105 bytes)
 * Absorbs outlined fragments bank0:9eb1, 9eed.
 */
static void kbs_commit_ext_key_event(void)
{
    uint8_t col = (uint8_t)(g_kbs_ext_row_col_curr & 0x07U);
    uint8_t row = (uint8_t)((g_kbs_ext_row_col_curr >> 4) & 0x0fU);
    volatile __xdata uint8_t *ext_rows = g_kbs_ext_matrix_rows;
    uint8_t mask = (uint8_t)(1U << col);
    uint8_t evt;

    ext_rows[row] ^= mask;
    if ((ext_rows[row] & mask) != 0U) {
        evt = KBS_KEY_EVT_MAKE;
        g_kbs_last_code = g_kbs_ext_row_col_curr;
        g_kbs_ext_scan_ctrl = (uint8_t)((g_kbs_ext_scan_ctrl & 0x0fU) | 0x20U);
        g_kbs_row_col_last = kbs_read_key_code_9f12();
        g_kbs_db_timer = 0x32U;
        g_kbs_db_row = (uint8_t)(row + 16U);
        g_kbs_db_col = col;
    } else {
        evt = KBS_KEY_EVT_BREAK;
    }

    g_kbs_evt_code_arg = g_kbs_ext_row_col_curr;
    kbs_log_ext_key_event(evt);
    g_kbs_ext_row_col_curr = 0U;
    g_kbs_ext_scan_state = 0U;
}

/*
 * kbs_scan_std_rows
 * Original: BANK0::93d7 (183 bytes)
 * Absorbs outlined fragments bank0:9eb8, 9ec6.
 * Calls kbs_debounce_step (bank0:968a, placed in src/host_cmd.c).
 */
static uint8_t kbs_scan_std_rows(void)
{
    volatile __xdata uint8_t *rows = g_kbs_matrix_rows;
    uint8_t active = 0U;
    uint8_t row;

    if (kbc_scancode_fifo_almost_full() != 0U) {
        return 1U;
    }

    g_kbs_row_active &= (uint8_t)~0x70U;

    if (g_kbs_row_col_last != 0U) {
        g_kbs_evt_code_arg = g_kbs_row_col_last;
        kbs_key_repeat_std();
    }

    if (g_kbs_row_col_curr != 0U) {
        g_kbs_row_active |= 0x10U;
        kbs_debounce_step();
        active = 1U;
    }

    if (active == 0U) {
        for (row = 0U; row < KBS_STD_ROW_COUNT; row++) {
            uint8_t ksi_val;
            uint8_t diff;

            kbs_select_row(row);
            kbs_scan_prep_8ff3();
            ksi_val = ITE_KBS_KSI;
            diff = (uint8_t)((uint8_t)~ksi_val ^ rows[row]);
            if (diff != 0U) {
                kbs_process_row_changes(diff, row);
            }
            if (rows[row] != 0U) {
                g_kbs_row_active |= 0x40U;
            }
            kbs_set_col_9e79();
        }
    }

    if ((g_kbs_scan_state & 0x08U) != 0U) {
        g_kbs_scan_state &= (uint8_t)~0x08U;
        if ((g_kbs_scan_state & 0x07U) == 0U) {
            uint8_t mask = (uint8_t)(1U << kbs_get_col_idx_9e6d());
            if ((g_kbc_state_0026 & mask) == 0U) {
                g_kbs_row_col_curr = 0U;
                g_kbs_scan_state = 0U;
            }
        }
    }

    return (uint8_t)(((g_kbs_row_active >> 5) & 0x01U) +
                     ((g_kbs_row_active >> 4) & 0x01U) +
                     ((g_kbs_row_active >> 6) & 0x01U));
}

/*
 * kbs_scan_ext_rows
 * Original: BANK0::9a47 (199 bytes)
 * Scans up to g_kbs_ext_row_count (XDATA 0x0081) extended KSOH2 rows.
 * Absorbs outlined fragments bank0:9e6f, 9eb8, 9ec6, 9f0b, a20d.
 */
static uint8_t kbs_scan_ext_rows(void)
{
    volatile __xdata uint8_t *ext_rows = g_kbs_ext_matrix_rows;
    uint8_t active = 0U;
    uint8_t row;

    if (kbc_scancode_fifo_almost_full() != 0U) {
        return 1U;
    }

    g_kbs_ext_row_active &= (uint8_t)~0x70U;

    if (g_kbs_last_code != 0U) {
        g_kbs_evt_code_arg = g_kbs_last_code;
        kbs_key_repeat_ext();
    }

    if (g_kbs_ext_row_col_curr != 0U) {
        g_kbs_ext_row_active |= 0x10U;
        kbs_ext_debounce_step();
        active = 1U;
    }

    if (active == 0U) {
        for (row = 0U; row < g_kbs_ext_row_count; row++) {
            uint8_t ksi_val;
            uint8_t diff;

            kbs_select_ext_row(row);
            ksi_val = ITE_KBS_KSI;
            diff = (uint8_t)((uint8_t)~ksi_val ^ ext_rows[row]);
            if (diff != 0U) {
                kbs_process_ext_row_changes(diff, (uint8_t)(row + 16U));
            }
            if (ext_rows[row] != 0U) {
                g_kbs_ext_row_active |= 0x40U;
            }
            ITE_KBS_KSOH2 = 0xffU;
        }
    }

    if ((g_kbs_ext_scan_state & 0x08U) != 0U) {
        g_kbs_ext_scan_state &= (uint8_t)~0x08U;
        if ((g_kbs_ext_scan_state & 0x07U) == 0U) {
            uint8_t mask = (uint8_t)(1U << (g_kbs_ext_row_col_curr & 0x07U));
            if ((g_kbc_state_0026 & mask) == 0U) {
                g_kbs_ext_row_col_curr = 0U;
                g_kbs_ext_scan_state = 0U;
            }
        }
    }

    return (uint8_t)(((g_kbs_ext_row_active >> 5) & 0x01U) +
                     ((g_kbs_ext_row_active >> 4) & 0x01U) +
                     ((g_kbs_ext_row_active >> 6) & 0x01U));
}

/*
 * kbc_timer_tick_handler
 * Original: BANK0::992a (86 bytes)
 * Externally declared in src/uart_log.c.
 */
void kbc_timer_tick_handler(void) BANKED
{
    uint8_t any_active;

    if ((g_hid_mode_flags & 0x10U) == 0U) {
        g_hid_mode_flags |= 0x10U;
    }

    if ((g_intc_override_byte & 0x02U) != 0U) {
        any_active = kbs_scan_ext_rows();
        any_active |= kbs_scan_std_rows();
    } else {
        any_active = kbs_scan_std_rows();
    }

    if (any_active != 0U) {
        if (g_hid_timeout_cnt != 0U) {
            g_hid_timeout_cnt = 0x96U;
        }
    } else {
        g_hid_mode_flags &= (uint8_t)~0x10U;
        g_kbc_event_bits_26 &= (uint8_t)~0x80U;
        kbs_clear_kso_and_enable_irq();
        kbc_scan_post_clear();
        kbc_scan_idle_hook();
    }

    if ((g_tmr1_ctrl_flags & 0x10U) == 0U && kbc_has_pending_scancode() != 0U) {
        kbc_schedule_timer1_reload();
    }
}

/* ==========================================================================
 * PART 3: Key State Bitmap, Modifier Eval, Scancode Dispatch & Hotkeys
 * ========================================================================== */

/*
 * kbs_key_state_bitmap_update
 * Original: BANK0::8cda (223 bytes)
 * Absorbs outlined fragments bank0:9381, 938a, 93b0, 93c5.
 */
uint8_t kbs_key_state_bitmap_update(uint8_t key_code, uint8_t event)
{
    uint8_t idx;
    uint8_t byte_idx;
    uint8_t bit_mask;
    uint8_t result = 0U;

    if (key_code < 0x9cU) {
        return 0U;
    }

    idx = (uint8_t)(key_code - 0x90U);
    byte_idx = (uint8_t)(idx >> 3);
    bit_mask = (uint8_t)(1U << (idx & 0x07U));

    if (event == KBS_KEY_EVT_BREAK) {
        result = (uint8_t)(((g_kbs_fn_bitmap[byte_idx] & bit_mask) != 0U) ? 1U : 0U);
        g_kbs_fn_bitmap[byte_idx] &= (uint8_t)~bit_mask;
    } else {
        if ((g_kbs_mod_state & 0x40U) != 0U && event == KBS_KEY_EVT_MAKE) {
            g_kbs_fn_bitmap[byte_idx] |= bit_mask;
        }
        if (((g_kbs_mod_state & 0x40U) != 0U) ||
            ((g_kbs_fn_bitmap[byte_idx] & bit_mask) != 0U)) {
            result = 1U;
        }
    }
    return result;
}

/*
 * kbs_eval_modifier_flags
 * Original: BANK0::8edf (243 bytes)
 * Absorbs outlined fragments bank0:937b, 937e, 93a9, a230, a233.
 */
uint8_t kbs_eval_modifier_flags(uint8_t flags, uint8_t key_code, uint8_t event)
{
    uint8_t out_idx = 0U;
    uint8_t shift_pos = 0U;

    if ((flags & 0x02U) != 0U) {
        uint8_t shift_held = (uint8_t)(((g_kbs_mod_state >> 2) & 0x01U) |
                                       ((g_kbs_mod_state >> 1) & 0x01U));
        if (shift_held != 0U) {
            out_idx |= (uint8_t)(1U << shift_pos);
        }
        shift_pos++;
    }
    if ((flags & 0x04U) != 0U) {
        if ((g_kbs_mod_state & 0x08U) != 0U) {
            out_idx |= (uint8_t)(1U << shift_pos);
        }
        shift_pos++;
    }
    if ((flags & 0x08U) != 0U) {
        if ((g_kbs_mod_state & 0x10U) != 0U) {
            out_idx |= (uint8_t)(1U << shift_pos);
        }
        shift_pos++;
    }
    if ((flags & 0x10U) != 0U) {
        if ((g_kbs_mod_state & 0x01U) != 0U) {
            out_idx |= (uint8_t)(1U << shift_pos);
        }
        shift_pos++;
    }
    if ((flags & 0x20U) != 0U) {
        if (kbs_key_state_bitmap_update(key_code, event) == 1U) {
            out_idx |= (uint8_t)(1U << shift_pos);
        }
        shift_pos++;
    }
    /* flags & 0x40 and flags & 0x80 call bank0:a230 / a233 (both return 0) */
    (void)shift_pos;
    return out_idx;
}

/*
 * kbs_send_std_key
 * Original: BANK0::8fd2 (25 bytes)
 */
void kbs_send_std_key(uint8_t code, uint8_t event)
{
    if (event == KBS_KEY_EVT_BREAK) {
        kbc_scancode_fifo_push(0xf0U);
    }
    kbc_scancode_fifo_push(code);
}

/*
 * kbs_send_ext_shift_key
 * Original: BANK0::900d (341 bytes)
 * Emits an E0-prefixed key wrapped with synthetic Shift break/make as needed.
 */
void kbs_send_ext_shift_key(uint8_t code, uint8_t event)
{
    uint8_t shift_mode = kbc_status_flag_8feb();

    if (event != KBS_KEY_EVT_BREAK) {
        if (shift_mode == 1U) {
            if ((g_kbc_mod_bits_29 & 0x01U) != 0U) {
                if ((g_kbc_mod_bits_29 & 0x06U) == 0U) {
                    kbc_scancode_fifo_push(0xe0U);
                    kbc_scancode_fifo_push(0x12U);
                }
            } else if ((g_kbc_mod_bits_29 & 0x06U) == 0x06U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x12U);
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x59U);
            } else if ((g_kbc_mod_bits_29 & 0x02U) != 0U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x12U);
            } else if ((g_kbc_mod_bits_29 & 0x04U) != 0U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x59U);
            }
        } else if (shift_mode == 2U) {
            if ((g_kbc_mod_bits_29 & 0x06U) == 0x06U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x12U);
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x59U);
            } else if ((g_kbc_mod_bits_29 & 0x02U) != 0U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x12U);
            } else if ((g_kbc_mod_bits_29 & 0x04U) != 0U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x59U);
            }
        }
    }

    if (event == KBS_KEY_EVT_BREAK) {
        if (code == 0x1fU) {
            g_hid_mod_bitmap &= (uint8_t)~0x08U;
        } else if (code == 0x27U) {
            g_hid_mod_bitmap &= (uint8_t)~0x80U;
        }
    } else {
        if (code == 0x1fU) {
            g_hid_mod_bitmap |= 0x08U;
        } else if (code == 0x27U) {
            g_hid_mod_bitmap |= 0x80U;
        }
    }

    kbc_scancode_fifo_push(0xe0U);
    if (event == KBS_KEY_EVT_BREAK) {
        kbc_scancode_fifo_push(0xf0U);
    }
    kbc_scancode_fifo_push(code);

    if (event != KBS_KEY_EVT_BREAK) {
        return;
    }

    if (shift_mode == 1U) {
        if ((g_kbc_mod_bits_29 & 0x01U) != 0U) {
            if ((g_kbc_mod_bits_29 & 0x06U) == 0U) {
                kbc_scancode_fifo_push(0xe0U);
                kbc_scancode_fifo_push(0xf0U);
                kbc_scancode_fifo_push(0x12U);
            }
        } else if ((g_kbc_mod_bits_29 & 0x06U) == 0x06U) {
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x59U);
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x12U);
        } else if ((g_kbc_mod_bits_29 & 0x02U) != 0U) {
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x12U);
        } else if ((g_kbc_mod_bits_29 & 0x04U) != 0U) {
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x59U);
        }
    } else if (shift_mode == 2U) {
        if ((g_kbc_mod_bits_29 & 0x06U) == 0x06U) {
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x59U);
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x12U);
        } else if ((g_kbc_mod_bits_29 & 0x02U) != 0U) {
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x12U);
        } else if ((g_kbc_mod_bits_29 & 0x04U) != 0U) {
            kbc_scancode_fifo_push(0xe0U);
            kbc_scancode_fifo_push(0x59U);
        }
    }
}

/*
 * kbs_send_mod_key_a
 * Original: BANK0::9162 (111 bytes)
 */
void kbs_send_mod_key_a(uint8_t code, uint8_t event)
{
    if (event == KBS_KEY_EVT_BREAK) {
        kbc_scancode_fifo_push_str(SEQ_KBC_E0_F0);
        kbc_scancode_fifo_push(code);
        if ((g_kbs_mod_state & 0x02U) != 0U) {
            kbc_scancode_fifo_push_str(SEQ_KBC_E0_LSHIFT);
        }
        if ((g_kbs_mod_state & 0x04U) != 0U) {
            kbc_scancode_fifo_push_str(SEQ_KBC_E0_RSHIFT);
        }
    } else {
        if (event == KBS_KEY_EVT_MAKE) {
            if ((g_kbs_mod_state & 0x02U) != 0U) {
                kbc_scancode_fifo_push_str(SEQ_KBC_E0_F0_LSHIFT);
            }
            if ((g_kbs_mod_state & 0x04U) != 0U) {
                kbc_scancode_fifo_push_str(SEQ_KBC_E0_F0_RSHIFT);
            }
        }
        kbc_scancode_fifo_push(0xe0U);
        kbc_scancode_fifo_push(code);
    }
}

/*
 * kbs_send_mod_key_b
 * Original: BANK0::91d1 (68 bytes)
 */
void kbs_send_mod_key_b(uint8_t code, uint8_t event)
{
    if (event == KBS_KEY_EVT_BREAK) {
        kbc_scancode_fifo_push_str(SEQ_KBC_E0_F0);
        kbc_scancode_fifo_push(code);
        kbc_scancode_fifo_push_str(SEQ_KBC_E0_WRAP_END);
    } else {
        if (event == KBS_KEY_EVT_MAKE) {
            kbc_scancode_fifo_push_str(SEQ_KBC_E0_WRAP_START);
        } else {
            kbc_scancode_fifo_push(0xe0U);
        }
        kbc_scancode_fifo_push(code);
    }
}

/*
 * kbs_send_key_0x85
 * Original: BANK0::9215 (17 bytes)
 */
void kbs_send_key_0x85(uint8_t code, uint8_t event)
{
    if (code == 0U || code == 1U) {
        kbs_send_std_key(0x85U, event);
    }
}

/*
 * Hook_Fn_Key_Break
 * Original: BANK0::a220 (16 bytes)
 */
void Hook_Fn_Key_Break(void)
{
    g_kbs_fn_held = 0U;
    ec_log_printf(1U, STR_HOOK_FN_BREAK);
}

/*
 * Hook_Fn_Key_Make
 * Original: BANK0::924b (186 bytes, non-contiguous; absorbs bank0:a210..a21f)
 * Also absorbs outlined helpers bank0:92f5, 9302 (and 936e helper pattern).
 */
void Hook_Fn_Key_Make(uint8_t mask, uint8_t event)
{
    if (event == KBS_KEY_EVT_MAKE || event == KBS_KEY_EVT_BREAK) {
        if ((mask & 0x02U) != 0U) {
            kbs_send_std_key(0x12U, event);
            if (event == KBS_KEY_EVT_BREAK) {
                g_hid_mod_bitmap &= (uint8_t)~0x02U;
            } else {
                g_hid_mod_bitmap |= 0x02U;
            }
        } else if ((mask & 0x08U) != 0U) {
            kbs_send_std_key(0x11U, event);
            if (event == KBS_KEY_EVT_BREAK) {
                g_hid_mod_bitmap &= (uint8_t)~0x04U;
            } else {
                g_hid_mod_bitmap |= 0x04U;
            }
        } else if ((mask & 0x10U) != 0U) {
            kbs_send_std_key(0x14U, event);
            if (event == KBS_KEY_EVT_BREAK) {
                g_hid_mod_bitmap &= (uint8_t)~0x01U;
            } else {
                g_hid_mod_bitmap |= 0x01U;
            }
        } else if ((mask & 0x04U) != 0U) {
            kbs_send_std_key(0x59U, event);
            if (event == KBS_KEY_EVT_BREAK) {
                g_hid_mod_bitmap &= (uint8_t)~0x20U;
            } else {
                g_hid_mod_bitmap |= 0x20U;
            }
        }
    }

    if (event == KBS_KEY_EVT_MAKE) {
        g_kbs_mod_state |= mask;
        if ((mask & 0x40U) != 0U) {
            g_kbs_fn_held = 1U;
            ec_log_printf(1U, STR_HOOK_FN_MAKE);
        }
    } else if (event == KBS_KEY_EVT_BREAK) {
        if ((mask & 0x40U) != 0U) {
            Hook_Fn_Key_Break();
        }
        g_kbs_mod_state &= (uint8_t)~mask;
    }
}

/* --- Fn Hotkey handlers (bank0:a03e..a18e, 18 functions) --- */
static void hotkey_send_std(uint8_t scancode, uint8_t event)
{
    if (event == KBS_KEY_EVT_BREAK) {
        kbc_scancode_fifo_push(0xf0U);
    }
    kbc_scancode_fifo_push(scancode);
}

static void hotkey_send_ext(uint8_t scancode, uint8_t event)
{
    kbc_scancode_fifo_push(0xe0U);
    if (event == KBS_KEY_EVT_BREAK) {
        kbc_scancode_fifo_push(0xf0U);
    }
    kbc_scancode_fifo_push(scancode);
}

/* Original: BANK0::a03e */
void HotKey_Fn_F1(uint8_t event)
{
    ec_log_printf(1U, STR_HOTKEY_FN_F1);
    hotkey_send_std(0x05U, event);
}

/* Original: BANK0::a05f..a0eb */
void HotKey_Fn_F2(uint8_t event)  { hotkey_send_std(0x06U, event); }
void HotKey_Fn_F3(uint8_t event)  { hotkey_send_std(0x04U, event); }
void HotKey_Fn_F4(uint8_t event)  { hotkey_send_std(0x0cU, event); }
void HotKey_Fn_F5(uint8_t event)  { hotkey_send_std(0x03U, event); }
void HotKey_Fn_F6(uint8_t event)  { hotkey_send_std(0x0bU, event); }
void HotKey_Fn_F7(uint8_t event)  { hotkey_send_std(0x83U, event); }
void HotKey_Fn_F8(uint8_t event)  { hotkey_send_std(0x0aU, event); }
void HotKey_Fn_F9(uint8_t event)  { hotkey_send_std(0x01U, event); }
void HotKey_Fn_F10(uint8_t event) { hotkey_send_std(0x09U, event); }
void HotKey_Fn_F11(uint8_t event) { hotkey_send_std(0x78U, event); }
void HotKey_Fn_F12(uint8_t event) { hotkey_send_std(0x07U, event); }

/* Original: BANK0::a0f9 */
void HotKey_Fn_Esc(uint8_t event)
{
    if (event == KBS_KEY_EVT_MAKE && g_kbs_fn_held == 1U) {
        g_kbs_fn_lock = (uint8_t)((g_kbs_fn_lock == 0U) ? 1U : 0U);
        return;
    }
    hotkey_send_std(0x76U, event);
}

/* Original: BANK0::a122..a173 */
void HotKey_Fn_PgUp(uint8_t event) { hotkey_send_ext(0x7dU, event); }
void HotKey_Fn_PgDn(uint8_t event) { hotkey_send_ext(0x7aU, event); }
void HotKey_Fn_Home(uint8_t event) { hotkey_send_ext(0x6cU, event); }
void HotKey_Fn_End(uint8_t event)  { hotkey_send_ext(0x69U, event); }

/* Original: BANK0::a18e */
void HotKey_Fn_SPACE(uint8_t event)
{
    if (event != KBS_KEY_EVT_BREAK) {
        return;
    }
    ec_log_printf(1U, STR_HOTKEY_FN_SPACE);
    g_pwr_flags ^= 0x04U;
    if ((g_pwr_flags & 0x04U) != 0U) {
        pwm_set_duty_pct(0U, 100U);
    } else {
        pwm_set_duty_pct(0U, 0U);
    }
}

/*
 * kbs_dispatch_hotkey
 * Original: BANK0::9226 (37 bytes)
 * Dispatches Fn hotkey table (g_kbs_hotkey_fn_tbl @ 0x382b, 18 entries).
 */
void kbs_dispatch_hotkey(uint8_t idx, uint8_t event)
{
    switch (idx) {
    case 0U:  HotKey_Fn_F1(event);    break;
    case 1U:  HotKey_Fn_F2(event);    break;
    case 2U:  HotKey_Fn_F3(event);    break;
    case 3U:  HotKey_Fn_F4(event);    break;
    case 4U:  HotKey_Fn_F5(event);    break;
    case 5U:  HotKey_Fn_F6(event);    break;
    case 6U:  HotKey_Fn_F7(event);    break;
    case 7U:  HotKey_Fn_F8(event);    break;
    case 8U:  HotKey_Fn_F9(event);    break;
    case 9U:  HotKey_Fn_F10(event);   break;
    case 10U: HotKey_Fn_F11(event);   break;
    case 11U: HotKey_Fn_F12(event);   break;
    case 12U: HotKey_Fn_Esc(event);   break;
    case 13U: HotKey_Fn_PgUp(event);  break;
    case 14U: HotKey_Fn_PgDn(event);  break;
    case 15U: HotKey_Fn_Home(event);  break;
    case 16U: HotKey_Fn_End(event);   break;
    case 17U: HotKey_Fn_SPACE(event); break;
    default:  break;
    }

    if (((g_kbc_fifo_idx >> 4) & 0x0fU) != (g_kbc_fifo_idx & 0x0fU)) {
        kbc_schedule_timer1_reload();
    }
}

/*
 * kbs_dispatch_mapped_key
 * Original: BANK0::8e8e (81 bytes)
 * Absorbs Keil indirect code-pointer call thunk bank0:93cd.
 */
void kbs_dispatch_mapped_key(uint8_t mapped, uint8_t event)
{
    uint8_t pair_off;
    uint8_t arg;
    uint8_t fn_idx;

    if (mapped == 0U) {
        return;
    }
    if ((mapped & 0x80U) == 0U) {
        kbs_send_std_key(mapped, event);
        return;
    }

    pair_off = (uint8_t)((mapped & 0x7fU) * 2U);
    arg = g_kbs_action_idx_tbl[pair_off];
    fn_idx = g_kbs_action_idx_tbl[pair_off + 1U];

    switch (fn_idx) {
    case 0U: kbs_send_std_key(arg, event);        break;
    case 1U: kbs_send_ext_shift_key(arg, event);  break;
    case 2U: kbs_send_mod_key_a(arg, event);      break;
    case 3U: kbs_send_mod_key_b(arg, event);      break;
    case 4U: kbs_send_key_0x85(arg, event);       break;
    case 5U: Hook_Fn_Key_Make(arg, event);        break;
    case 6U: kbs_ext_action_930f(arg, event);     break;
    case 7U: kbs_dispatch_hotkey(arg, event);     break;
    default: break;
    }
}

/*
 * kbs_matrix_dispatch
 * Original: BANK0::8db9 (212 bytes)
 * Absorbs stub hooks bank0:a1da, a1e3 (returns 0), a1e6, a1ef.
 */
void kbs_matrix_dispatch(uint8_t key_code, uint8_t event)
{
    uint8_t raw_key = key_code;
    uint8_t mapped = key_code;

    kbc_fifo_save_tail();
    g_kbs_mod_state = g_kbc_mod_bits_29;
    if (g_kbs_fn_lock == 1U) {
        g_kbs_mod_state |= 0x40U;
    }

    if (key_code >= 0xe0U) {
        uint8_t idx = (uint8_t)((key_code - 0xe0U) * 2U);
        if (kbs_key_state_bitmap_update(raw_key, event) == 1U) {
            idx++;
        }
        mapped = g_kbs_ext_scancode_tbl[idx];
    } else if (key_code >= 0x9cU) {
        uint8_t desc_idx = (uint8_t)(key_code - 0x9cU);
        uint8_t mod_flags = g_kbs_ext_row_map_tbl[desc_idx].mod_flags;
        uint8_t data_off = g_kbs_ext_row_map_tbl[desc_idx].data_off;
        uint8_t mod_idx = kbs_eval_modifier_flags(mod_flags, key_code, event);
        mapped = s_kbs_ext_row_data[(uint8_t)(data_off + mod_idx)];
    }

    kbs_dispatch_mapped_key(mapped, event);
    g_kbc_mod_bits_29 = g_kbs_mod_state;
}

/* ==========================================================================
 * PART 4: Periodic Poll, HID Report Packet Builder & PS/2 ISR Bodies
 * ========================================================================== */

/*
 * kbc_periodic_poll
 * Original: COMMON::1b57 (57 bytes)
 * Externally declared in src/uart_log.c.
 */
void kbc_periodic_poll(void) BANKED
{
    uint8_t tail = (uint8_t)((g_kbc_fifo_idx >> 4) & 0x0fU);
    uint8_t head = (uint8_t)(g_kbc_fifo_idx & 0x0fU);

    if ((KBC_AUX_BUF_HEAD_4B != KBC_AUX_BUF_TAIL_4C) || (tail != head)) {
        kbc_schedule_timer1_reload();
    }

    if ((ITE_KBC_KBHISR & 0x02U) != 0U) {
        g_kbc_event_bits_26 |= 0x01U;
    }
    if ((ITE_PMC_PM1STS & 0x02U) != 0U) {
        g_kbc_event_bits_26 |= 0x40U;
    }
    if ((ITE_PMC_PM2STS & 0x02U) != 0U) {
        g_kbc_event_bits_27 |= 0x02U;
    }
}

/*
 * hid_log_packet
 * Original: COMMON::158d (360 bytes)
 * Externally declared in src/uart_log.c.
 */
void hid_log_packet(void) BANKED
{
    uint8_t changed = 0U;
    uint8_t scancode;

    if ((ITE_GPIO_GPDRF & 0x10U) == 0U) {
        (void)g_hid_pkt_buf[0];
    }

    while ((scancode = kbc_scancode_fifo_pop()) != 0xffU) {
        uint8_t cls = ps2_translate_scancode(scancode);
        if (cls == 0x07U) {
            changed = 1U;
            break;
        }
        if (cls == 0x0cU) {
            g_hid_pending_evt = 0x0cU;
            break;
        }
        if (cls == 0x0fU) {
            g_hid_pending_evt = 0x0fU;
            break;
        }
    }

    if (g_hid_pending_evt == 0x0fU) {
        g_hid_pending_evt = 0U;
        g_hid_pkt_buf[0] = 0x05U;
        g_hid_pkt_buf[1] = 0x00U;
        g_hid_pkt_buf[2] = 0x34U;
        g_hid_pkt_buf[3] = 0x01U;
        g_hid_pkt_buf[4] = 0x00U;
        ec_log_printf(1U, FMT_HID_WIFI_PKT,
                      g_hid_pkt_buf[0], g_hid_pkt_buf[1], g_hid_pkt_buf[2],
                      g_hid_pkt_buf[3], g_hid_pkt_buf[4]);
        return;
    }

    if (g_hid_pending_evt == 0x0cU) {
        g_hid_pending_evt = 0U;
        g_hid_pkt_buf[0] = 0x05U;
        g_hid_pkt_buf[1] = 0x00U;
        g_hid_pkt_buf[2] = 0x33U;
        g_hid_pkt_buf[3] = g_hid_ext_key_usage;
        g_hid_pkt_buf[4] = g_hid_ext_key_meta;
        ec_log_printf(1U, FMT_HID_MEDIA_PKT,
                      g_hid_pkt_buf[0], g_hid_pkt_buf[1], g_hid_pkt_buf[2],
                      g_hid_pkt_buf[3], g_hid_pkt_buf[4]);
        return;
    }

    if (g_hid_prev_mod_byte != g_hid_mod_bitmap) {
        g_hid_prev_mod_byte = g_hid_mod_bitmap;
        changed = 1U;
    }

    if (changed == 0U) {
        g_hid_pending_evt = 0U;
        return;
    }

    g_hid_pkt_buf[0] = 0x0bU;
    g_hid_pkt_buf[1] = 0x00U;
    g_hid_pkt_buf[2] = 0x32U;
    g_hid_pkt_buf[3] = g_hid_prev_mod_byte;
    g_hid_pkt_buf[4] = 0x00U;
    g_hid_pkt_buf[5] = g_hid_key_buffer[0];
    g_hid_pkt_buf[6] = g_hid_key_buffer[1];
    g_hid_pkt_buf[7] = g_hid_key_buffer[2];
    g_hid_pkt_buf[8] = g_hid_key_buffer[3];
    g_hid_pkt_buf[9] = g_hid_key_buffer[4];
    g_hid_pkt_buf[10] = g_hid_key_buffer[5];

    ec_log_printf(1U, FMT_HID_KB_PKT,
                  g_hid_pkt_buf[3],
                  g_hid_key_buffer[0], g_hid_key_buffer[1], g_hid_key_buffer[2],
                  g_hid_key_buffer[3], g_hid_key_buffer[4], g_hid_key_buffer[5]);
}

/*
 * ps2_ch3_isr_body
 * Original: COMMON::015c (79 bytes)
 */
void ps2_ch3_isr_body(void) BANKED
{
    ITE_INTC_IER2 &= (uint8_t)~0x04U;
    ITE_INTC_ISR2 = 0x04U;
    if ((g_ps2_mode_bits_2c & 0x01U) != 0U) {
        for (g_ps2_irq_retry_cnt = 0U; g_ps2_irq_retry_cnt < 5U; g_ps2_irq_retry_cnt++) {
            if ((ITE_GPIO_GPDRF & 0x20U) != 0U) {
                break;
            }
            ITE_GCTRL_BADDRSEL = 0U;
        }
    }
    ITE_PS2_PSCTL1 = 0x11U;
    ITE_PS2_PSCTL2 = 0x11U;
    ITE_PS2_PSCTL3 = 0x11U;
    g_ps2_active_ch = 2U;
    g_kbc_event_bits_26 |= 0x10U;
    g_kbc_irq_bits_23 &= (uint8_t)~0x01U;
    g_ps2_rx_timeout = 0xffU;
    g_ps2_ch3_data = ITE_PS2_PSSTS3;
    ps2_ch3_irq_handler();
}

/*
 * ps2_ch2_isr_body
 * Original: COMMON::01ab (79 bytes)
 */
void ps2_ch2_isr_body(void) BANKED
{
    ITE_INTC_IER2 &= (uint8_t)~0x08U;
    ITE_INTC_ISR2 = 0x08U;
    if ((g_ps2_mode_bits_2c & 0x01U) != 0U) {
        for (g_ps2_irq_retry_cnt = 0U; g_ps2_irq_retry_cnt < 5U; g_ps2_irq_retry_cnt++) {
            if ((ITE_GPIO_GPDRF & 0x08U) != 0U) {
                break;
            }
            ITE_GCTRL_BADDRSEL = 0U;
        }
    }
    ITE_PS2_PSCTL1 = 0x11U;
    ITE_PS2_PSCTL2 = 0x11U;
    ITE_PS2_PSCTL3 = 0x11U;
    g_ps2_active_ch = 1U;
    g_kbc_event_bits_26 |= 0x10U;
    g_kbc_irq_bits_23 &= (uint8_t)~0x01U;
    g_ps2_rx_timeout = 0xffU;
    g_ps2_ch2_data = ITE_PS2_PSSTS2;
    ps2_ch2_irq_handler();
}

/*
 * ps2_ch1_isr_body
 * Original: COMMON::0371 (79 bytes)
 */
void ps2_ch1_isr_body(void) BANKED
{
    ITE_INTC_IER2 &= (uint8_t)~0x10U;
    ITE_INTC_ISR2 = 0x10U;
    if ((g_ps2_mode_bits_2c & 0x01U) != 0U) {
        for (g_ps2_irq_retry_cnt = 0U; g_ps2_irq_retry_cnt < 5U; g_ps2_irq_retry_cnt++) {
            if ((ITE_GPIO_GPDRF & 0x02U) != 0U) {
                break;
            }
            ITE_GCTRL_BADDRSEL = 0U;
        }
    }
    ITE_PS2_PSCTL1 = 0x11U;
    ITE_PS2_PSCTL2 = 0x11U;
    ITE_PS2_PSCTL3 = 0x11U;
    g_ps2_active_ch = 0U;
    g_kbc_event_bits_26 |= 0x10U;
    g_kbc_irq_bits_23 &= (uint8_t)~0x01U;
    g_ps2_rx_timeout = 0xffU;
    g_ps2_ch1_data = ITE_PS2_PSSTS1;
    ps2_ch1_irq_handler();
}

/* ==========================================================================
 * PART 5: Misclassified Non-KBC Helpers Preserved for Completeness
 * ========================================================================== */

/*
 * etwd_trigger_watchdog_reset  [MISCLASSIFIED: ETWD watchdog, not kbc_hid]
 * Original: BANK0::f084 (13 bytes)
 */
void etwd_trigger_watchdog_reset(void)
{
    ITE_ETWD_ETWCFG = 0x20U;
    ITE_ETWD_EWDKEYR = 0xffU;
}

/*
 * kbc_clear_warm_boot_flag  [MISCLASSIFIED: BRAM warm-boot check, not kbc_hid]
 * Original: BANK0::c80b (19 bytes)
 */
void kbc_clear_warm_boot_flag(void)
{
    if (ITE_BRAM_22bf == 0x55U) {
        ITE_BRAM_22bf = 0U;
        ITE_KBC_KBHISR &= (uint8_t)~0x04U;
        g_kbc_misc_bits_20 &= (uint8_t)~0x04U;
    }
}

/*
 * kbc_flash_boot_cmd_loop_a  [MISCLASSIFIED: SMFI flash-boot loop, not kbc_hid]
 * Original: BANK0::c385 (187 bytes)
 */
void kbc_flash_boot_cmd_loop_a(void)
{
    g_pmc_flash_cmd = 0U;
    ITE_SMFI_1020 |= 0x20U;

    if (g_kbc_boot_port_sel == 0x64U) {
        ITE_KBC_KBHIKDOR = 0xfaU;
    } else if (g_kbc_boot_port_sel == 0x66U) {
        ITE_PMC_PM1DO = 0xfaU;
    } else if (g_kbc_boot_port_sel == 0x6cU) {
        ITE_PMC_PM2DO = 0xfaU;
    }

    for (;;) {
        if (g_kbc_boot_port_sel == 0x64U) {
            if ((ITE_KBC_KBHISR & 0x0aU) != 0x0aU) {
                continue;
            }
            g_pmc_flash_cmd = ITE_KBC_KBHIDIR;
        } else if (g_kbc_boot_port_sel == 0x66U) {
            if ((ITE_PMC_PM1STS & 0x0aU) != 0x0aU) {
                continue;
            }
            g_pmc_flash_cmd = ITE_PMC_PM1DI;
        } else if (g_kbc_boot_port_sel == 0x6cU) {
            if ((ITE_PMC_PM2STS & 0x0aU) != 0x0aU) {
                continue;
            }
            g_pmc_flash_cmd = ITE_PMC_PM2DI;
        }

        if (g_pmc_flash_cmd == 0x55U) {
            g_flash_boot_sig = 0x33U;
            ITE_SMFI_1020 &= (uint8_t)~0x20U;
            NOP();
            ITE_GPIO_GPCRH0 = 0U;
            flash_boot_jump_entry();
            return;
        }
        if (g_pmc_flash_cmd == 0xafU) {
            etwd_trigger_watchdog_reset();
            for (;;) {
            }
        }
        if (g_pmc_flash_cmd == 0xd7U) {
            ITE_SMFI_1020 &= (uint8_t)~0x20U;
            NOP();
            NOP();
            ITE_SMFI_1020 |= 0x20U;
        }
    }
}

/*
 * kbc_host_irq_poll  [MISCLASSIFIED: SMFI flash-boot loop, not kbc_hid]
 * Original: BANK0::f14b (215 bytes)
 */
void kbc_host_irq_poll(void)
{
    g_pmc_flash_cmd = 0U;

    if (g_kbc_boot_port_sel == 0x64U) {
        ITE_KBC_KBHIKDOR = 0xfaU;
    } else if (g_kbc_boot_port_sel == 0x66U) {
        ITE_PMC_PM1DO = 0xfaU;
    } else if (g_kbc_boot_port_sel == 0x6cU) {
        ITE_PMC_PM2DO = 0xfaU;
    }

    for (;;) {
        uint8_t is_cmd;

        if (g_kbc_boot_port_sel == 0x64U) {
            if ((ITE_KBC_KBHISR & 0x02U) == 0U) {
                continue;
            }
            is_cmd = (uint8_t)(ITE_KBC_KBHISR & 0x08U);
            g_pmc_flash_cmd = ITE_KBC_KBHIDIR;
            if (is_cmd == 0U) {
                continue;
            }
        } else if (g_kbc_boot_port_sel == 0x66U) {
            if ((ITE_PMC_PM1STS & 0x02U) == 0U) {
                continue;
            }
            is_cmd = (uint8_t)(ITE_PMC_PM1STS & 0x08U);
            g_pmc_flash_cmd = ITE_PMC_PM1DI;
            if (is_cmd == 0U) {
                continue;
            }
        } else if (g_kbc_boot_port_sel == 0x6cU) {
            if ((ITE_PMC_PM2STS & 0x02U) == 0U) {
                continue;
            }
            is_cmd = (uint8_t)(ITE_PMC_PM2STS & 0x08U);
            g_pmc_flash_cmd = ITE_PMC_PM2DI;
            if (is_cmd == 0U) {
                continue;
            }
        }

        if (g_pmc_flash_cmd == 0x55U) {
            g_flash_boot_sig = 0x33U;
            NOP();
            ITE_GPIO_GPCRH0 = 0U;
            flash_boot_jump_entry();
            return;
        }
        if (g_pmc_flash_cmd == 0xafU) {
            ITE_SMFI_1036 = 0U;
            ITE_INTC_IER7 &= (uint8_t)~0x08U;
            ITE_INTC_ISR7 = 0x08U;
            ITE_GPIO_GPCRH3 = 0x80U;
            ITE_GPIO_GPCRH4 = 0x80U;
            ITE_GPIO_GPCRH5 = 0x80U;
            ITE_GPIO_GPCRH6 = 0x80U;
            ITE_GCTRL_SPCTRL2 |= 0x01U;
            etwd_trigger_watchdog_reset();
            for (;;) {
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * kbs_set_typematic_rate
 * Original: bank0:98de (76B)
 * Decodes 16-bit typematic parameter into reload timers 0x0023 (rate, 5-bit
 * LUT at CODE 0x344e) and 0x0024 (delay, 2-bit LUT at CODE 0x346e).
 * -------------------------------------------------------------------------- */
#define IRAM_TYPEMATIC_LO         g_kbs_typematic_lo

void kbs_set_typematic_rate(uint16_t raw_param)
{
    uint8_t lo = (uint8_t)(raw_param & 0xffU);

    g_kbs_typematic_raw = raw_param;
    IRAM_TYPEMATIC_LO = lo;
    g_kbc_timer_reload_lo = KBS_TYPEMATIC_RATE_LUT[lo & 0x1fU];
    g_kbc_timer_reload_hi = KBS_TYPEMATIC_DELAY_LUT[(raw_param >> 5) & 0x03U];
}

/*
 * Note on Keil runtime wrapper flagged (NOT dropped):
 *   - bank0:9e66 (14B, non-contiguous with 0x7333..0x7339): 1-byte generic-ptr
 *     C_COPY wrapper used by kbs_key_repeat_std, kbs_key_repeat_ext,
 *     kbs_commit_ext_key_event, and kbs_scan_std_rows.
 */
