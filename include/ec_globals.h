#pragma once
// Verified XDATA globals & COMMON data tables (Orange Pi 6 Plus EC)
// Full ?C_INITSEG initializer values: include/c_initseg.h (0x0736..0x09e1, 683B, 81 entries)

#include "sdcc_compat.h"

// Fan operating modes (matches g_fan_mode_names @ 0x93e4)
typedef enum {
    FAN_MODE_MANUAL      = 0,
    FAN_MODE_AUTO        = 1,
    FAN_MODE_MUTE        = 2,
    FAN_MODE_NORMAL      = 3,
    FAN_MODE_PERFORMANCE = 4,
    FAN_MODE_COUNT       = 5
} fan_mode_t;

// Row layout of g_tstate_table_7x3 @ 0x93ce
typedef struct {
    uint8_t state;
    uint8_t duty_pct;
    uint8_t rpm_scaled;
} tstate_entry_t;

// Row layout of g_fan_mode_names @ 0x93e4
typedef char fan_mode_name_t[12];

// Row layout of g_pwr_reason_names @ 0x924d
typedef char pwr_reason_name_t[8];

// Row layout of g_pwr_state_names @ 0x3f25 (COMMON ROM)
typedef char pwr_state_name_t[5];

// {mmio_addr, value} init record for COMMON ROM register init tables
typedef struct {
    uint8_t addr_hi;
    uint8_t addr_lo;
    uint8_t value;
} reg_init_entry_t;

// Callback type for software timer (g_sw_timer_cb @ 0x94cc)
typedef void (*sw_timer_cb_t)(void);

// SMBus channel control descriptor (0x25aa, stride 21, explicit byte fields)
typedef struct {
    uint8_t hoctl_hi;
    uint8_t hoctl_lo;
    uint8_t hosaddr_hi;
    uint8_t hosaddr_lo;
    uint8_t hocmd_hi;
    uint8_t hocmd_lo;
    uint8_t hosta_hi;
    uint8_t hosta_lo;
    uint8_t d0reg_hi;
    uint8_t d0reg_lo;
    uint8_t d1reg_hi;
    uint8_t d1reg_lo;
    uint8_t hobdb_hi;
    uint8_t hobdb_lo;
    uint8_t ier_hi;
    uint8_t ier_lo;
    uint8_t isr_hi;
    uint8_t isr_lo;
    uint8_t irq_mask;
    uint8_t hoctl2_hi;
    uint8_t hoctl2_lo;
} smbus_ctl_desc_t;

// SMBus pin/channel register descriptor (0x2628, stride 15, explicit byte fields)
typedef struct {
    uint8_t hosta_hi;
    uint8_t hosta_lo;
    uint8_t hctl2_hi;
    uint8_t hctl2_lo;
    uint8_t srst_hi;
    uint8_t srst_lo;
    uint8_t gpcra_hi;
    uint8_t gpcra_lo;
    uint8_t gpcrb_hi;
    uint8_t gpcrb_lo;
    uint8_t gpdr_hi;
    uint8_t gpdr_lo;
    uint8_t pin_mask;
    uint8_t flags;
    uint8_t chan_id;
} smbus_chan_reg_desc_t;

// SMBus periodic poll completion callback IDs (was 0x3082/0x3088 -> bank0:a937/a93d)
typedef enum {
    SMBUS_POLL_CB_NONE = 0,
    SMBUS_POLL_CB_OK   = 1,
    SMBUS_POLL_CB_ERR  = 2
} smbus_poll_cb_id_t;

// SMBus periodic poll descriptor (was ROM 0x3afa)
typedef struct {
    uint8_t flags;
    uint8_t mask;
    uint8_t cmd;
    uint8_t target_hi;
    uint8_t target_lo;
    uint8_t len;
    uint8_t buf_hi;
    uint8_t buf_lo;
    uint8_t ok_cb_id;   // smbus_poll_cb_id_t
    uint8_t err_cb_id;  // smbus_poll_cb_id_t
    uint8_t status_bit;
} smbus_poll_desc_t;

// SMBus per-channel completion callback IDs (was 0x308e..0x30ac -> smba..smbf_slave_irq_handler)
typedef enum {
    SMBUS_CH_CB_NONE = 0,
    SMBUS_CH_CB_A    = 1,
    SMBUS_CH_CB_B    = 2,
    SMBUS_CH_CB_C    = 3,
    SMBUS_CH_CB_D    = 4,
    SMBUS_CH_CB_E    = 5,
    SMBUS_CH_CB_F    = 6
} smbus_ch_cb_id_t;

// SMBus per-channel state pointers & callback ID (was ROM 0x3b48)
typedef struct {
    uint8_t poll_idx_hi;
    uint8_t poll_idx_lo;
    uint8_t state_hi;
    uint8_t state_lo;
    uint8_t flag_hi;
    uint8_t flag_lo;
    uint8_t active_hi;
    uint8_t active_lo;
    uint8_t count_hi;
    uint8_t count_lo;
    uint8_t busy_hi;
    uint8_t busy_lo;
    uint8_t cb_id;      // smbus_ch_cb_id_t
} smbus_state_desc_t;

// Charger register init step (0x3a72 / 0x3ad2, stride 4)
typedef struct {
    uint8_t reg_cmd;
    uint8_t sub_idx;
    uint8_t dst_hi;
    uint8_t dst_lo;
} charger_init_step_t;

// PMIC register/value pair entry (stride 2, ROM tables at 0x4bac..0x4e90)
typedef struct {
    uint8_t reg;
    uint8_t val;
} pmic_cfg_entry_t;

// Power sequence step IDs (decoded from ROM tables 0x3f43, 0x3fc7, 0x4015)
typedef enum {
    PWR_STEP_A1 = 0,          // bank0:cd62 -> power_seq_step_a1 (COMMON)
    PWR_STEP_A2,              // bank0:cd6b -> power_seq_step_a2 (COMMON)
    PWR_STEP_A3,              // bank0:cd74 -> power_seq_step_a3 (COMMON)
    PWR_STEP_ALW_PG_A4,       // bank0:cd7d -> gpio_stage_check_alw_pg_a4 (BANK1)
    PWR_STEP_BOARD_ID_A5,     // bank0:cd93 -> gpio_stage_board_id_check_a5 (BANK1)
    PWR_STEP_ENTER_CHARGE,    // bank0:cddc -> enter_charge_mode (BANK2)
    PWR_STEP_MARK_A7,         // bank0:ce66 -> gpio_stage_mark_a7 (BANK1)
    PWR_STEP_SLP_A8,          // bank0:ce6c -> gpio_stage_check_slp3_slp5_a8 (BANK1)
    PWR_STEP_A9,              // bank0:ce89 -> power_seq_step_a9 (COMMON)
    PWR_STEP_AA,              // bank0:ce92 -> power_seq_step_aa (COMMON)
    PWR_STEP_PMIC_AB,         // bank0:ce98 -> pmic_set_stage_ab (BANK2)
    PWR_STEP_PMIC_ENTER_S0,   // bank0:ce9e -> pmic_update_sku_enter_s0 (BANK2)
    PWR_STEP_S0_PG_AD,        // bank0:cf10 -> gpio_stage_check_s0_pg_ad (BANK1)
    PWR_STEP_MARK_B0,         // bank0:cf4f -> gpio_stage_mark_b0 (BANK1)
    PWR_STEP_DC_ON_CHECK,     // bank0:cf5b -> dc_power_on_check (COMMON)
    PWR_STEP_D1,              // bank0:cfc2 -> power_seq_step_d1 (COMMON)
    PWR_STEP_D2,              // bank0:cfcb -> power_seq_step_d2 (COMMON)
    PWR_STEP_D3,              // bank0:cfd4 -> power_seq_step_d3 (COMMON)
    PWR_STEP_ALW_PG_D4,       // bank0:cfdd -> gpio_stage_check_alw_pg_d4 (BANK1)
    PWR_STEP_D5,              // bank0:cff3 -> power_seq_step_d5 (COMMON)
    PWR_STEP_BOARD_ID_D6,     // bank0:cff9 -> gpio_stage_board_id_check_d6 (BANK1)
    PWR_STEP_PULSE_D7,        // bank0:d02a -> gpio_stage_pulse_seq_d7 (BANK1)
    PWR_STEP_SLP_D8,          // bank0:d03d -> gpio_stage_check_slp3_slp5_d8 (BANK1)
    PWR_STEP_ASSERT_D9,       // bank0:d05a -> gpio_stage_assert_j7_d0_d9 (BANK1)
    PWR_STEP_DRAM_PWR_OK,     // bank0:d063 -> check_dram_pwr_ok (COMMON)
    PWR_STEP_PMIC_EXIT_S0,    // bank0:d086 -> pmic_update_sku_exit_s0 (BANK2)
    PWR_STEP_PMIC_RAILS_OK,   // bank0:d13a -> pmic_enable_rails_ok_d13a (BANK2)
    PWR_STEP_S0_PG_DC         // bank0:d0f8 -> gpio_stage_check_s0_pg_dc (BANK1)
} pwr_seq_step_id_t;

// Step descriptor for power sequence tables (enum ID + delay + check flag)
typedef struct {
    uint8_t  step_id;   // pwr_seq_step_id_t
    uint16_t delay_ms;  // Post/pre-step delay in ms
    uint8_t  is_check;  // 0 = action step, non-zero = wait/check step
} pwr_seq_entry_t;

// SMFI RAM-resident SPI flash operation IDs (replaces hardcoded ROM addr args to spi_rom_call_tramp)
typedef enum {
    SPI_OP_WRITE_STATUS        = 0,  // was bank0:8044 -> smfi_flash_write_status
    SPI_OP_READ_JEDEC_ID       = 1,  // was bank0:80f1 -> smfi_flash_read_jedec_id
    SPI_OP_ERASE_ADDR          = 2,  // was bank0:825c -> smfi_flash_erase_addr
    SPI_OP_WRITE_ENABLE        = 3,  // was bank0:82f2 -> smfi_flash_write_enable
    SPI_OP_WRITE_DISABLE_WAIT  = 4,  // was bank0:8393 -> smfi_flash_write_disable_wait
    SPI_OP_PAGE_PROG_256       = 5,  // was bank0:8423 -> smfi_flash_page_program_256
    SPI_OP_PROG_ONE_BYTE       = 6,  // was bank0:84d2 / 8781 -> smfi_flash_program_one_byte
    SPI_OP_AAI_WORD_PROG       = 7,  // was bank0:8584 -> smfi_flash_aai_word_program
    SPI_OP_AAI_BYTE_PROG       = 8,  // was bank0:8675 -> smfi_flash_aai_byte_program
    SPI_OP_FAST_READ_256       = 9,  // was bank0:8788 -> smfi_flash_fast_read_256
    SPI_OP_INT_WRITE_ENABLE    = 10, // was bank0:89f7 -> smfi_int_flash_write_enable
    SPI_OP_INT_WRITE_DISABLE   = 11, // was bank0:8a8e -> smfi_int_flash_write_disable
    SPI_OP_INT_PROG_BYTE       = 12, // was bank0:8b05 -> smfi_int_flash_program_byte
    SPI_OP_CHECKSUM_RANGE      = 13, // was bank0:c4a4 -> smfi_flash_checksum_range
    SPI_OP_SUM_ENDPOINTS       = 14  // was bank0:c5a9 -> smfi_flash_sum_endpoints
} spi_flash_op_t;

// System power states (matches g_pwr_state_names @ 0x3f25)
typedef enum {
    PWR_STATE_S0   = 0,
    PWR_STATE_STR  = 1,
    PWR_STATE_SD   = 2,
    PWR_STATE_G3   = 3,
    PWR_STATE_G3P  = 4,
    PWR_STATE_G3PP = 5
} sys_power_state_t;

// Power-on reason codes (matches g_pwr_reason_names @ 0x924d)
typedef enum {
    PWR_REASON_AC      = 0,
    PWR_REASON_DC      = 1,
    PWR_REASON_AC_LID  = 2,
    PWR_REASON_DC_LID  = 3,
    PWR_REASON_AC_DC   = 4,
    PWR_REASON_UNKNOWN = 5
} pwr_on_reason_t;

// Verified persistent XDATA globals (fan_thermal subsystem & shared state)
#define g_fan_temp_hi_thresh      XDATA_ARR(uint8_t, 0x93c0)        // uint8_t[7]: {0,40,50,60,65,72,200}
#define g_fan_temp_lo_thresh      XDATA_ARR(uint8_t, 0x93c7)        // uint8_t[7]: {0,25,46,56,62,67,200}
#define g_tstate_table_7x3        XDATA_ARR(tstate_entry_t, 0x93ce) // tstate_entry_t[7]
#define g_fan_mode_names          XDATA_ARR(fan_mode_name_t, 0x93e4)// char[5][12]: manual,auto,mute,normal,performance

#define g_fan_ctrl_tick_div       XDATA_REG(uint8_t, 0x9239)        // Fan PID tick divider (/11)
#define g_fan_div5                XDATA_REG(uint8_t, 0x923a)        // Fan tick divider (/5)
#define g_fan_div12               XDATA_REG(uint8_t, 0x923b)        // Fan tick divider (/12)
#define g_fan_target_rpm          XDATA_REG(uint32_t, 0x9311)       // Fan PID target RPM
#define g_fan_measured_rpm_u32    XDATA_REG(uint32_t, 0x9315)       // Fan PID measured RPM (32-bit copy)
#define g_thermal_prev_temp       XDATA_REG(uint8_t, 0x93a3)        // Previous temperature in T-state hysteresis
#define g_thermal_next_tstate     XDATA_REG(uint8_t, 0x93a4)        // Pending/current T-state in hysteresis
#define g_thermal_prev_tstate     XDATA_REG(uint8_t, 0x93a5)        // Previous T-state in hysteresis
#define g_fan_mode_prev           XDATA_REG(uint8_t, 0x93a6)        // Previous fan mode (init 1)
#define g_fan_mode_curr           XDATA_REG(uint8_t, 0x93a7)        // Current fan mode (init 1)
#define g_temp_sensor_filtered    XDATA_ARR(float, 0x93a8)          // float[6]: per-channel filtered temperatures
#define g_tstate_curr             XDATA_REG(uint8_t, 0x93e3)        // Active thermal T-state (init 0)
#define g_charge_mode_flag        XDATA_REG(uint8_t, 0x9585)        // Charge mode active flag
#define g_fan_pid_enable          XDATA_REG(uint8_t, 0x958f)        // Fan PID closed-loop enable flag
#define g_pvt_temp_cached         XDATA_REG(uint16_t, 0x9590)       // Cached PVT temperature (Q8.8, init 25.0)
#define g_pvt_temp_raw            XDATA_REG(uint16_t, 0x9592)       // Raw PVT temperature (Q8.8)

#define g_temp_channel_c          XDATA_ARR(uint8_t, 0x8410)        // uint8_t[6]: integer deg C per ADC channel
#define g_pvt_temp_deg_c          XDATA_REG(uint8_t, 0x8416)        // Latest PVT temperature (integer deg C)
#define g_fan_active_duty_pct     XDATA_REG(uint8_t, 0x8417)        // Active fan PWM duty percent
#define g_fan_last_rpm            XDATA_REG(uint16_t, 0x8418)       // Last sampled fan tach RPM
#define g_fan_active_tstate       XDATA_REG(uint8_t, 0x841a)        // Last computed thermal T-state
#define g_fan_manual_override_en  XDATA_REG(uint8_t, 0x841b)        // Manual PWM duty override enable (1=on)
#define g_fan_manual_override_pct XDATA_REG(uint8_t, 0x841c)        // Manual PWM duty override percentage
#define g_temp_override_deg_c     XDATA_REG(uint8_t, 0x841d)        // Debug temperature override (deg C, 0=off)
#define g_sys_power_state         XDATA_REG(uint8_t, 0x84f0)        // System power state (0=S0,1=STR,2=SD,3=G3,4=G3P,5=G3PP)

// Verified persistent XDATA globals (power & timers subsystems)
#define g_pwr_btn_hold_ticks      XDATA_REG(uint16_t, 0x9100)       // Long power-button hold tick counter (1ms)
#define g_ec_version_tag          XDATA_ARR(char, 0x916a)           // Short EC version tag ("0.1")
#define g_ac_remove_cnt           XDATA_REG(uint8_t, 0x923f)        // Debounce counter for AC removal in SD
#define g_dc_shutdown_cnt         XDATA_REG(uint8_t, 0x9240)        // Debounce counter for auto-shutdown in G3
#define g_pwr_state_prev          XDATA_REG(uint8_t, 0x9241)        // Previous system power state (init 5)
#define g_lid_debounce_cnt        XDATA_REG(uint8_t, 0x9244)        // Lid event debounce counter (ms)
#define g_pwr_btn_debounce_cnt    XDATA_REG(uint8_t, 0x9245)        // Power button debounce counter (ms)
#define g_pwr_btn_release_flag    XDATA_REG(uint8_t, 0x9246)        // Power button latch cleared on G3PP shutdown
#define g_tmr0_countdown_a        XDATA_REG(uint16_t, 0x9248)       // 1ms software countdown timer A
#define g_tmr0_countdown_b        XDATA_REG(uint16_t, 0x924b)       // 1ms software countdown timer B
#define g_pwr_reason_names        XDATA_ARR(pwr_reason_name_t, 0x924d) // char[6][8]: AC,DC,AC_LID,DC_LID,AC_DC,unknow
#define g_pwr_init_state          XDATA_REG(uint8_t, 0x9324)        // Power/charger init state byte
#define g_pwr_init_elapsed        XDATA_REG(uint32_t, 0x9325)       // Power/charger init timestamp/elapsed
#define g_pwr_init_flags          XDATA_REG(uint8_t, 0x935e)        // Boot AC/DC presence bitmask (bit0=AC,bit1=DC)
#define g_charger_ic_name         XDATA_ARR(char, 0x936c)           // Charger/PD tag string ("SC8886\0PD\0\0")
#define g_ac_present_flag         XDATA_REG(uint8_t, 0x9376)        // AC adapter present flag at boot
#define g_led_state_curr          XDATA_REG(uint8_t, 0x9420)        // Current power LED blink state
#define g_led_state_prev          XDATA_REG(uint8_t, 0x9421)        // Previous power LED blink state
#define g_sw_timer_target_arg     XDATA_REG(uint16_t, 0x94ca)       // Staged target count for sw_timer_start_cb
#define g_sw_timer_cb             XDATA_REG(sw_timer_cb_t, 0x94cc) // Software timer callback pointer
#define g_sw_timer_active         XDATA_REG(uint8_t, 0x94cf)        // Software timer active flag
#define g_sw_timer_cnt            XDATA_REG(uint16_t, 0x94d0)       // Software timer tick count
#define g_sw_timer_target         XDATA_REG(uint16_t, 0x94d2)       // Software timer target count
#define g_ec_reset_delay_sec      XDATA_REG(uint16_t, 0x953e)       // Watchdog reset delay (seconds)
#define g_charge_tick_flag        XDATA_REG(uint8_t, 0x9584)        // Charge mode 10ms tick flag
#define g_backup_auto_pwr_on      XDATA_REG(uint8_t, 0x9586)        // Flash backup: AutoPwrOnFlg (0x01fcfb)
#define g_backup_pwr_off_reason   XDATA_REG(uint32_t, 0x9587)       // Flash backup: POffR (0x01fcfc..0x01fcff)
#define g_backup_pwr_off_cached   XDATA_REG(uint32_t, 0x958b)       // Cached copy of g_backup_pwr_off_reason
#define g_pwr_seq_stage           XDATA_REG(uint8_t, 0x8301)        // Last power-sequence stage code
#define g_pwr_seq_hold_copy       XDATA_REG(uint16_t, 0x8312)       // Mirror of g_pwr_seq_hold_cnt
#define g_pwr_seq_poll_cnt        XDATA_REG(uint16_t, 0x8316)       // Power sequence LED poll divider (/50)
#define g_pwr_seq_hold_cnt        XDATA_REG(uint16_t, 0x8318)       // Power sequence active hold counter
#define g_ec_fw_ver_major         XDATA_REG(uint8_t, 0x8400)        // EC version major (1)
#define g_ec_fw_ver_minor         XDATA_REG(uint8_t, 0x8401)        // EC version minor (13)
#define g_ec_fw_ver_patch         XDATA_REG(uint8_t, 0x8402)        // EC version patch (5)
#define g_bat_soc_cache           XDATA_REG(uint16_t, 0x8528)       // Cached battery SoC / pack voltage
#define g_charger_timeout_reg     XDATA_REG(uint16_t, 0x8580)       // SC8886 charger option/timeout word
#define g_charger_mode_reg        XDATA_REG(uint16_t, 0x858e)       // SC8886 charger mode word
#define g_boot_zero_block_a       XDATA_REG(uint8_t, 0x0056)        // Cleared during early power init
#define g_boot_zero_block_b       XDATA_ARR(uint8_t, 0x0059)        // uint8_t[3]: cleared during early power init
#define g_boot_zero_block_c       XDATA_ARR(uint8_t, 0x007c)        // uint8_t[2]: cleared during early power init
#define g_boot_mode_flag          XDATA_REG(uint8_t, 0x0081)        // Boot mode byte read by early power init
#define g_boot_zero_block_d       XDATA_ARR(uint8_t, 0x00a2)        // uint8_t[3]: cleared during early power init

// SDCC-allocated software globals relocated from fixed 8051 IRAM (defined in src/ec_globals.c)
extern volatile __data uint8_t g_pwr_irq_flags_a;        // was IRAM 0x09
extern volatile __data uint8_t g_pwr_irq_flags_b;        // was IRAM 0x0a
extern volatile __data uint8_t g_pwr_flags;              // was IRAM 0x18: bit0=boot_done,bit1=g3_resume,bit2=str,bit5=btn_db,bit6=lid_db
extern volatile __data uint8_t g_pwr_init_mask_19;       // was IRAM 0x19
extern volatile __data uint8_t g_pwr_init_mask_1a;       // was IRAM 0x1a
extern volatile __data uint8_t g_pwr_wake_mask;          // was IRAM 0x1b: Wake/event mask cleared on S0 entry
extern volatile __data uint8_t g_sys_event_flags;        // was IRAM 0x1c: bit4=pwr_hold_en,bit5=lid_event
extern volatile __data uint8_t g_pwr_init_mask_1d;       // was IRAM 0x1d
extern volatile __data uint8_t g_pwr_init_mask_1e;       // was IRAM 0x1e
extern volatile __data uint8_t g_btn_event_flags;        // was IRAM 0x1f: bit0=pwr_btn_event
extern volatile __data uint8_t g_tmr_shared_bits;        // was IRAM 0x26: bit2=tmr1_done, bit5=tmr0_tick
extern volatile __data uint8_t g_tmr_shared_bits_hi;     // was IRAM 0x27: Event flags byte (bits 0x38..0x3f)
extern volatile __data uint8_t g_intc_override_byte;     // was IRAM 0x2d: bit1=kbc_ctrl, bit6=intc_override
extern volatile __data uint8_t g_tmr1_ctrl_flags;        // was IRAM 0x41: bit4=tmr1_reload_req
extern volatile __data uint8_t g_kbs_db_timer;           // was IRAM 0x64: 1ms debounce countdown

extern volatile __xdata uint8_t g_iram_early_slot_08;    // was IRAM 0x08
extern volatile __xdata uint8_t g_kbc_misc_bits_20;      // was IRAM 0x20
extern volatile __xdata uint8_t g_iram_early_22;         // was IRAM 0x22
extern volatile __xdata uint8_t g_kbc_irq_bits_23;       // was IRAM 0x23
extern volatile __xdata uint8_t g_iram_early_25;         // was IRAM 0x25
extern volatile __xdata uint8_t g_iram_early_28;         // was IRAM 0x28
extern volatile __xdata uint8_t g_kbc_mod_bits_29;       // was IRAM 0x29
extern volatile __xdata uint8_t g_iram_early_2a;         // was IRAM 0x2a
extern volatile __xdata uint8_t g_ec_state_reg;          // was IRAM 0x2b
extern volatile __xdata uint8_t g_ps2_mode_bits_2c;      // was IRAM 0x2c
extern volatile __xdata uint8_t g_hid_mode_flags;        // was IRAM 0x40
extern volatile __xdata uint8_t g_tick_div10;            // was IRAM 0x43
extern volatile __xdata uint8_t g_tick_phase;            // was IRAM 0x44
extern volatile __xdata uint8_t g_tick_outer;            // was IRAM 0x45
extern volatile __xdata uint8_t g_tick_toggle;           // was IRAM 0x46
extern volatile __xdata uint8_t g_kbs_scan_state;        // was IRAM 0x49
extern volatile __xdata uint8_t g_kbc_fifo_idx;          // was IRAM 0x4a
extern volatile __xdata uint8_t g_kbc_fifo_save;         // was IRAM 0x4b
extern volatile __xdata uint8_t g_kbs_row_active;        // was IRAM 0x4c
extern volatile __xdata uint8_t g_kbs_row_col_curr;      // was IRAM 0x4d
extern volatile __xdata uint8_t g_kbs_row_col_last;      // was IRAM 0x4e
extern volatile __xdata uint8_t g_kbs_ext_row_col_curr;  // was IRAM 0x4f
extern volatile __xdata uint8_t g_kbs_ext_scan_ctrl;     // was IRAM 0x51
extern volatile __xdata uint8_t g_kbs_ext_row_active;    // was IRAM 0x52
extern volatile __xdata uint8_t g_kbs_ext_scan_state;    // was IRAM 0x53
extern volatile __xdata uint8_t g_kbs_last_code;         // was IRAM 0x54
extern volatile __xdata uint8_t g_kbs_db_row;            // was IRAM 0x62
extern volatile __xdata uint8_t g_kbs_db_col;            // was IRAM 0x63
extern volatile __xdata uint8_t g_kbs_ksi_inv;           // was IRAM 0x65 (KBS)
extern volatile __xdata uint8_t g_kbs_ksi_hit;           // was IRAM 0x66 (KBS)
extern volatile __xdata uint8_t g_kbs_matrix_byte;       // was IRAM 0x67 (KBS)
extern volatile __xdata uint8_t g_kbs_col_mask;          // was IRAM 0x68
extern volatile __xdata uint8_t g_kbs_key_released;      // was IRAM 0x69
extern volatile __xdata uint8_t g_kbs_ext_loop_flag;     // was IRAM 0x6a
extern volatile __xdata uint8_t g_kbs_matrix_all_rows[19]; // was IRAM 0x6d..0x7f (16 std + 3 ext)
extern volatile __xdata uint8_t g_ps2_active_ch;         // was IRAM 0x84
extern volatile __xdata uint8_t g_hid_mod_bitmap;        // was IRAM 0x92
extern volatile __xdata uint8_t g_kbs_typematic_lo;      // was IRAM 0x96
extern volatile __xdata uint8_t g_ps2_ch1_data;          // was IRAM 0x97
extern volatile __xdata uint8_t g_ps2_ch2_data;          // was IRAM 0x98
extern volatile __xdata uint8_t g_ps2_ch3_data;          // was IRAM 0x99
extern volatile __xdata uint8_t g_ps2_rx_timeout;        // was IRAM 0xaa
extern volatile __xdata uint8_t g_smb_pec_acc;           // was IRAM 0xaf
extern volatile __xdata uint8_t g_iram_b0_flags;         // was IRAM 0xb0
extern volatile __xdata uint8_t g_iram_early_b1;         // was IRAM 0xb1
extern volatile __xdata uint8_t g_kbc_status_b2;         // was IRAM 0xb2
extern volatile __xdata uint8_t g_kbs_repeat_meta;       // was IRAM 0xb4
extern volatile __xdata uint8_t g_iram_early_b5;         // was IRAM 0xb5
extern volatile __xdata uint8_t g_smba_slave_tx_idx;     // was IRAM 0xb6
extern volatile __xdata uint8_t g_smb_rx_tmp_b7;         // was IRAM 0xb7
extern volatile __xdata uint8_t g_smba_slave_rd_ptr_hi;  // was IRAM 0xb9
extern volatile __xdata uint8_t g_smba_slave_rd_ptr_lo;  // was IRAM 0xba
extern volatile __xdata uint8_t g_kbs_mod_state;         // was IRAM 0xbc
extern volatile __xdata uint8_t g_smba_slave_rx_idx;     // was IRAM 0xbd
extern volatile __xdata uint8_t g_smbb_slave_tx_idx;     // was IRAM 0xbe
extern volatile __xdata uint8_t g_smbb_slave_rx_idx;     // was IRAM 0xbf
extern volatile __xdata uint8_t g_smb_slave_io_a;        // was IRAM 0x65 (SMBus)
extern volatile __xdata uint8_t g_smb_slave_io_b;        // was IRAM 0x66 (SMBus)
extern volatile __xdata uint8_t g_smb_slave_copy_idx;    // was IRAM 0x67 (SMBus)

#define g_delay_flag_lo           g_kbs_db_row
#define g_delay_flag_hi           g_kbs_db_col
#define g_delay_ms_cnt            g_kbs_db_timer
#define g_kbs_matrix_rows         g_kbs_matrix_all_rows
#define g_kbs_ext_matrix_rows     (&g_kbs_matrix_all_rows[16])

// Shared COMMON ROM tables (defined in src/ec_rom_tables.c)
extern const __code pwr_state_name_t      g_pwr_state_names[6];
extern const __code smbus_ctl_desc_t      g_smbus_ctl_tbl[6];
extern const __code smbus_chan_reg_desc_t g_smbus_chan_reg_tbl[6];
extern const __code smbus_poll_desc_t     g_smbus_poll_desc_tbl[6];
extern const __code smbus_state_desc_t    g_smbus_state_desc_tbl[6];
extern const __code uint8_t               g_adc_chan_desc_tbl[136];
extern const __code uint8_t               g_kbs_std_keymap[384];
extern const __code uint8_t               g_kbs_ext_keymap[176];
#define g_smbus_chan_desc_tbl             (&((const __code uint8_t *)g_smbus_chan_reg_tbl)[2])

#define g_hid_ext_key_usage       XDATA_REG(uint8_t, 0x010b)        // Last extended HID consumer/media usage
#define g_hid_ext_key_meta        XDATA_REG(uint8_t, 0x010c)        // Last extended HID report metadata nibble
#define g_hid_pending_evt         XDATA_REG(uint8_t, 0x010d)        // Pending extended HID report class (0x0c/0x0f)
#define g_hid_prev_mod_byte       XDATA_REG(uint8_t, 0x010a)        // Last logged HID modifier bitmap
#define g_hid_key_buffer          XDATA_ARR(uint8_t, 0x0112)        // uint8_t[6]: active HID 6KRO key usages
#define g_hid_timeout_cnt         XDATA_REG(uint8_t, 0x0118)        // Active HID scan keepalive countdown
#define g_hid_pkt_buf             XDATA_ARR(uint8_t, 0x0120)        // uint8_t[12]: staged HID report packet

// Verified persistent XDATA globals (kbc_hid subsystem)
#define g_kbs_repeat_cnt          XDATA_REG(uint8_t, 0x0025)        // Active typematic/repeat countdown
#define g_kbs_std_tbl_ptr_hi      XDATA_REG(uint8_t, 0x0027)        // High byte of std KBS keymap CODE ptr
#define g_kbs_std_tbl_ptr_lo      XDATA_REG(uint8_t, 0x0028)        // Low byte of std KBS keymap CODE ptr
#define g_kbs_ext_tbl_ptr_hi      XDATA_REG(uint8_t, 0x0029)        // High byte of ext KBS keymap CODE ptr
#define g_kbs_ext_tbl_ptr_lo      XDATA_REG(uint8_t, 0x002a)        // Low byte of ext KBS keymap CODE ptr
#define g_ps2_irq_retry_cnt       XDATA_REG(uint8_t, 0x0043)        // PS/2 ISR line-settle poll counter
#define g_kbc_boot_port_sel       XDATA_REG(uint8_t, 0x0046)        // Active flash-boot host port (0x64/0x66/0x6c)
#define g_kbs_ext_row_count       XDATA_REG(uint8_t, 0x0081)        // Extended KBS row count (alias of g_boot_mode_flag)
#define g_kbs_fn_bitmap           XDATA_ARR(uint8_t, 0x00e0)        // Fn-latched extended key state bitmap
#define g_kbs_cap_col             XDATA_REG(uint8_t, 0x00fa)        // Factory capture mode column index
#define g_kbs_cap_row             XDATA_REG(uint8_t, 0x00fb)        // Factory capture mode row index
#define g_kbs_cap_status          XDATA_REG(uint8_t, 0x00fc)        // Factory capture mode status (0xff/0x33/0x44)
#define g_kbs_cap_mode            XDATA_REG(uint8_t, 0x00ff)        // Bit 6 enables factory key capture
#define g_kbs_fn_held             XDATA_REG(uint8_t, 0x9141)        // 1 while Fn modifier key is held
#define g_kbs_fn_lock             XDATA_REG(uint8_t, 0x9142)        // Fn-lock / NumLock mode toggle

// KBS action & hotkey tables (was 0x29ce / 0x382b) are switch-dispatched in src/kbc_hid.c

// Verified persistent XDATA globals (uart_log subsystem)
#define g_uart_ring_buf           XDATA_ARR(uint8_t, 0x9000)        // uint8_t[255]: debug trace ring buffer
#define g_uart_ring_idx           XDATA_REG(uint8_t, 0x90ff)        // Ring buffer write index (wraps at 0xff)
#define g_uart_pkt_hdr            XDATA_REG(uint8_t, 0x9232)        // Pending framed packet header byte
#define g_uart_pkt_trl            XDATA_REG(uint8_t, 0x9233)        // Pending framed packet trailer byte
#define g_uart_pkt_len            XDATA_REG(uint8_t, 0x9237)        // Pending framed packet payload length
#define g_uart_pkt_idx            XDATA_REG(uint8_t, 0x9238)        // Pending framed packet byte cursor
#define g_uart_heartbeat_cnt      XDATA_REG(uint8_t, 0x923c)        // Periodic debug trace counter
#define g_uart_debug_val          XDATA_REG(uint8_t, 0x923d)        // Normal debug info payload byte
#define g_uart2_rx_state          XDATA_REG(uint8_t, 0x9422)        // UART2 'E'..<'C' frame parser state
#define g_sanity_cmd_buf          XDATA_ARR(uint8_t, 0x953c)        // uint8_t[7]: UART2 sanity command bytes
#define g_log_printf_buf          XDATA_ARR(char, 0x96e9)           // Formatted output buffer for ec_log_printf

// Verified persistent XDATA globals (intc_gctrl subsystem)
#define g_gctrl_rsts_saved        XDATA_REG(uint8_t, 0x0082)        // Snapshot of ITE_GCTRL_RSTS at boot
#define g_delay_spin_idx          XDATA_REG(uint8_t, 0x9143)        // Busy-wait loop counter in delay_1ms_spin
#define g_delay_ms_rem            XDATA_REG(uint16_t, 0x9144)       // Remaining ms in delay_ms_busy
#define g_intc_isr2_bit0_flag     XDATA_REG(uint8_t, 0x91bb)        // Set by INTC ISR2.0 handler
#define g_intc_isr0_bit4_flag     XDATA_REG(uint8_t, 0x91bc)        // Set by INTC ISR0.4 handler
#define g_intc_isr20_bit0_flag    XDATA_REG(uint8_t, 0x91bd)        // Set by INTC ISR20.0 handler
#define g_intc_isr20_bit1_flag    XDATA_REG(uint8_t, 0x91be)        // Set by INTC ISR20.1 handler
#define g_main_loop_flag_91ee     XDATA_REG(uint8_t, 0x91ee)        // Cleared each main-loop iteration
// INTC vector table (was 0x09c1 / 0x09e1..0x0b40) is switch-dispatched in src/intc_gctrl.c

// Verified persistent XDATA globals (host_cmd subsystem)
#define g_pd_fw_rx_buf            XDATA_ARR(uint8_t, 0x8900)        // PD FW update staging buffer (len at +4)
#define g_ec_cmd_ver_str          XDATA_ARR(char, 0x910c)           // 19-byte version slice ("V1.13-...")
#define g_ec_cmd_unpack_a         XDATA_REG(uint32_t, 0x9157)       // Unpack helper input word A
#define g_ec_cmd_unpack_b         XDATA_REG(uint32_t, 0x915b)       // Unpack helper input word B
#define g_ec_cmd_unpack_mode      XDATA_REG(uint8_t, 0x915f)        // Unpack helper mode flag
#define g_ec_cmd_unpack_out_b     XDATA_ARR(uint8_t, 0x9160)        // Unpacked bytes of word B (LE order)
#define g_ec_cmd_unpack_out_a     XDATA_ARR(uint8_t, 0x9164)        // Unpacked bytes of word A (LE order)
#define g_ec_cmd_id               XDATA_REG(uint16_t, 0x9168)       // Active 16-bit host command ID (BE)
#define g_ec_mirror_cnt           XDATA_REG(uint8_t, 0x927d)        // Countdown ticks before EC mirror reset
#define g_ec_cmd_req_payload      XDATA_ARR(uint8_t, 0x927e)        // uint8_t[64]: host command request payload
#define g_ec_cmd_resp_payload     XDATA_ARR(uint8_t, 0x92be)        // uint8_t[64]: host command response payload
#define g_ec_cmd_req_hdr          XDATA_ARR(uint8_t, 0x92fe)        // uint8_t[9]: host command request header
#define g_ec_cmd_resp_hdr         XDATA_ARR(uint8_t, 0x9307)        // uint8_t[10]: host command response header
#define g_ec_cmd_resp_len         XDATA_REG(uint16_t, 0x930d)       // Response payload length (big-endian)
#define g_ec_cmd_param_9319       XDATA_ARR(uint8_t, 0x9319)        // uint8_t[5]: cmd 0x0032 response block
#define g_ec_cmd_param_931e       XDATA_ARR(uint8_t, 0x931e)        // uint8_t[5]: cmd 0x0031 request block
#define g_ec_cmd_ctrl_9323        XDATA_REG(uint8_t, 0x9323)        // Written by cmd 0x3e21 (init 1)
#define g_os_wgpio_args           XDATA_ARR(uint8_t, 0x9329)        // uint8_t[2]: {pin_id, value} for OS_WGPIO
#define g_os_rgpio_pin            XDATA_REG(uint8_t, 0x932b)        // Pin argument for OS_RGPIO
#define g_os_rgpio_val            XDATA_REG(uint8_t, 0x932c)        // Readback value from OS_RGPIO
#define g_bat_info_cache          XDATA_ARR(uint8_t, 0x932d)        // uint8_t[40]: smart battery static cache
#define g_bat_ext_cache           XDATA_ARR(uint8_t, 0x9355)        // uint8_t[14]: smart battery ext cache
#define g_ec_cmd_ctrl_9363        XDATA_REG(uint8_t, 0x9363)        // Written by cmd 0x3e22
#define g_ec_cmd_info_9364        XDATA_ARR(uint8_t, 0x9364)        // uint8_t[8]: cmd 0x3e14 response block
#define g_pd_fw_upd_buf           XDATA_ARR(uint8_t, 0x9377)        // uint8_t[10]: cmd 0x3e0d payload
#define g_pd_fw_upd_size          XDATA_REG(uint32_t, 0x937b)       // PD FW update image size (bytes)
#define g_pd_fw_upd_index         XDATA_REG(uint8_t, 0x937f)        // PD FW update index (0 or 1)
#define g_pd_fw_upd_flags         XDATA_REG(uint8_t, 0x9380)        // PD FW update trigger flags [1:0]
#define g_host_evt_suppress_a     XDATA_REG(uint8_t, 0x9381)        // Host event suppress flag A
#define g_host_evt_suppress_b     XDATA_REG(uint8_t, 0x9382)        // Host event suppress flag B
#define g_ec_cmd_state_9383       XDATA_ARR(uint8_t, 0x9383)        // uint8_t[3]: cmd 0x3e03 response bytes
#define g_ec_cmd_state_9386       XDATA_REG(uint8_t, 0x9386)        // cmd 0x3e06 response byte
#define g_ec_cmd_pair_9387        XDATA_ARR(uint8_t, 0x9387)        // uint8_t[4]: cmd 0x3e07 response bytes
#define g_ec_cmd_arg_938b         XDATA_REG(uint8_t, 0x938b)        // cmd 0x3e0b argument byte
#define g_ec_cmd_gpio_cmd         XDATA_REG(uint8_t, 0x938c)        // cmd 0x3e0f target selector
#define g_ec_cmd_gpio_val         XDATA_REG(uint8_t, 0x938d)        // cmd 0x3e0f value byte
#define g_ec_cmd_err_code         XDATA_REG(uint8_t, 0x938e)        // Host command dispatch error code
#define g_ec_cmd_resp_tag         XDATA_REG(uint8_t, 0x938f)        // Response header byte 0
#define g_ec_cmd_caps_9390        XDATA_ARR(uint8_t, 0x9390)        // uint8_t[12]: cmd 0x000b response struct
#define g_ec_cmd_fan1_pct         XDATA_REG(uint16_t, 0x939c)       // Cached fan1 duty percent (BE uint16)
#define g_ec_cmd_fan0_pct         XDATA_REG(uint8_t, 0x93a0)        // Cached fan0 duty percent
#define g_ec_cmd_echo_93a2        XDATA_REG(uint8_t, 0x93a2)        // Written by cmd 0x002c
#define g_sanity_gpio_val         XDATA_REG(uint8_t, 0x952c)        // Sanity GPIO value accumulator
#define g_sanity_gpio_dir         XDATA_REG(uint8_t, 0x952d)        // Sanity GPIO bit target (0/1)
#define g_sanity_gpio_pin         XDATA_REG(uint8_t, 0x952e)        // Sanity GPIO pin index (0..7)
#define g_sanity_gpio_meta        XDATA_ARR(uint8_t, 0x952f)        // uint8_t[2]: sanity GPIO metadata
#define g_ec_cmd_status_9557      XDATA_ARR(uint8_t, 0x9557)        // uint8_t[2]: cmd 0x3e01 response bytes
#define g_ec_cmd_loop_idx         XDATA_REG(uint8_t, 0x97ee)        // Shared loop index in host_cmd handlers
#define g_ec_cmd_hdr_csum         XDATA_REG(uint8_t, 0x97f3)        // Checksum accumulator for host commands

// Shared Keil overlay arg slot used before ec_log_printf calls
#define g_log_printf_arg0         XDATA_REG(uint8_t, 0x96c1)
#define g_log_printf_arg1         XDATA_REG(uint8_t, 0x96c2)
#define g_log_printf_arg2         XDATA_REG(uint8_t, 0x96c3)
#define g_log_printf_arg3         XDATA_REG(uint8_t, 0x96c4)

// Verified persistent XDATA globals (flash_smfi subsystem)
#define g_flash_boot_sig          XDATA_REG(uint8_t, 0x0045)        // Written 0x33 before jumping to 0x0200
#define g_pmc_flash_cmd           XDATA_REG(uint8_t, 0x0083)        // PMC1/KBC flash boot loop command byte
#define g_pmc_flash_data_state    XDATA_REG(uint8_t, 0x0084)        // PMC1 flash boot loop data-follow flag
#define g_smfi_flash_id           XDATA_ARR(uint8_t, 0x0090)        // uint8_t[4]: RDID/RES flash ID buffer
#define g_smfi_loop_idx           XDATA_REG(uint8_t, 0x0094)        // Byte loop cursor inside RAM flash ops
#define g_smfi_flash_addr         XDATA_ARR(uint8_t, 0x0095)        // uint8_t[3]: 24-bit SPI flash addr (BE)
#define g_smfi_erase_cmd          XDATA_REG(uint8_t, 0x0098)        // SPI flash erase opcode
#define g_smfi_sr_val             XDATA_REG(uint8_t, 0x009a)        // SPI flash status register write value
#define g_smfi_buf_ptr_hi         XDATA_REG(uint8_t, 0x009b)        // XDATA buffer pointer high byte
#define g_smfi_buf_ptr_lo         XDATA_REG(uint8_t, 0x009c)        // XDATA buffer pointer low byte
#define g_smfi_jedec_mfr          XDATA_REG(uint8_t, 0x009d)        // JEDEC manufacturer ID (0xbf = SST)
#define g_smfi_cmd_mode           XDATA_REG(uint8_t, 0x009f)        // ECINDAR3 mode (0x0f=ext, 0x4f=int)
#define g_flash_page_buf          XDATA_ARR(uint8_t, 0x8200)        // uint8_t[256]: SPI flash page buffer
#define g_board_id_straps         XDATA_REG(uint8_t, 0x8300)        // Raw GPDRJ/GPDRF board-ID strap bits
#define g_board_id_upd_flag       XDATA_REG(uint8_t, 0x8302)        // Board ID updated flag (0x0a / 0x05)
#define g_board_id_dbg_stage      XDATA_REG(uint8_t, 0x8303)        // Board ID debug trace stage (0xe2..0xe7 / 0x0d)
#define g_flash_dbg_stage         XDATA_REG(uint8_t, 0x8304)        // Flash write/wait debug stage (1..9)
#define g_board_id_dbg_flash      XDATA_REG(uint8_t, 0x8305)        // Boot snapshot of g_board_id_in_flash
#define g_board_id_dbg_mem_cfg    XDATA_REG(uint8_t, 0x8306)        // Boot snapshot of g_mem_cfg_found
#define g_board_id_dbg_checked    XDATA_REG(uint8_t, 0x8307)        // Boot snapshot of g_board_id_checked
#define g_board_id_upd_marker     XDATA_REG(uint8_t, 0x8308)        // Boot board-ID update marker (0x00 / 0xaa)
#define g_board_id_encoded        XDATA_REG(uint8_t, 0x830d)        // Encoded strap board ID byte
#define g_ec_version_str          XDATA_ARR(char, 0x9109)           // char[22]: "EC V1.13-0123456789AB"
#define g_smfi_addr_lo_9129       XDATA_REG(uint8_t, 0x9129)        // Latched low byte for ROM flash handler 0x875f
#define g_kbs_typematic_raw       XDATA_REG(uint16_t, 0x9134)       // Raw typematic parameter (rate[4:0], delay[6:5])
#define g_ecind_mode              XDATA_REG(uint8_t, 0x912d)        // 0=internal flash, 1=external flash
#define g_ecind_len               XDATA_REG(uint16_t, 0x912e)       // Byte count for smfi_ecind_read_buf
#define g_ecind_dst_addr          XDATA_REG(uint16_t, 0x9130)       // Dest XDATA addr for smfi_ecind_read_buf
#define g_ecind_saved_ar3         XDATA_REG(uint8_t, 0x9132)        // Saved ITE_SMFI_ECINDAR3
#define g_ecind_saved_flhctrl3    XDATA_REG(uint8_t, 0x9133)        // Saved ITE_SMFI_FLHCTRL3
#define g_flash_range_ar3         XDATA_REG(uint8_t, 0x9148)        // Saved ECINDAR3 nibble in range checksum
#define g_flash_end_lo            XDATA_REG(uint8_t, 0x9149)        // End low byte in range checksum
#define g_flash_checksum          XDATA_REG(uint16_t, 0x914a)       // 16-bit two's-complement checksum
#define g_flash_endpoint_sum      XDATA_REG(uint16_t, 0x914c)       // Sum of start/end bytes
#define g_flash_arg_start         XDATA_REG(uint32_t, 0x914e)       // Verify range start address
#define g_flash_arg_end           XDATA_REG(uint32_t, 0x9152)       // Verify range end address
#define g_flash_arg_mode          XDATA_REG(uint8_t, 0x9156)        // Verify range mode (0=int, 1=ext)
#define g_flash_start_bytes       XDATA_ARR(uint8_t, 0x9160)        // uint8_t[4]: start address (LE order)
#define g_flash_end_bytes         XDATA_ARR(uint8_t, 0x9164)        // uint8_t[4]: end address (LE order)
#define g_smfi_update_t1_cnt      XDATA_REG(uint8_t, 0x91e7)        // Timer1 tick count during update wait
#define g_board_id_word           XDATA_REG(uint16_t, 0x9557)       // Board ID word {0, encoded}
#define g_board_id_cur            XDATA_REG(uint8_t, 0x9558)        // Current strapped board ID
#define g_board_id_in_flash       XDATA_REG(uint8_t, 0x9559)        // Board ID read from external flash
#define g_board_id_method         XDATA_REG(uint8_t, 0x955a)        // Board ID method byte from flash
#define g_mem_cfg_found           XDATA_REG(uint8_t, 0x955b)        // 1 if external flash mem cfg valid
#define g_board_id_checked        XDATA_REG(uint8_t, 0x955c)        // 1 after boot board ID check runs
#define g_ext_flash_hdr_addr      XDATA_REG(uint32_t, 0x955d)       // External flash FW header search addr
#define g_ext_flash_mem_cfg_addr  XDATA_REG(uint32_t, 0x9561)       // Found memory config area address

// Verified persistent XDATA globals (gpio / PCA9535 / misclassified SMBus & charger)
#define g_kbc_clear_buf_a         XDATA_ARR(uint8_t, 0x0000)        // uint8_t[16]: cleared by KBC init
#define g_kbc_timer_reload_lo     XDATA_REG(uint8_t, 0x0023)        // Init 0x03 in KBC init helper
#define g_kbc_timer_reload_hi     XDATA_REG(uint8_t, 0x0024)        // Init 0x3c in KBC init helper
#define g_kbc_state_0026          XDATA_REG(uint8_t, 0x0026)        // Cleared by KBC init helper
#define g_kbc_mask_0027           XDATA_ARR(uint8_t, 0x0027)        // uint8_t[2]: init {0x35, 0xfb}
#define g_kbc_mask_0029           XDATA_ARR(uint8_t, 0x0029)        // uint8_t[2]: init {0x37, 0x7b}
#define g_smb_rx_word_a           XDATA_ARR(uint8_t, 0x0050)        // uint8_t[2]: SMBus ch0 word staging
#define g_smb_rx_word_b           XDATA_ARR(uint8_t, 0x0052)        // uint8_t[2]: SMBus ch1 word staging
#define g_smb_rx_word_c           XDATA_ARR(uint8_t, 0x0054)        // uint8_t[2]: SMBus ch2 word staging
#define g_smb_rx_word_d           XDATA_ARR(uint8_t, 0x00a5)        // uint8_t[2]: SMBus ch3 word staging
#define g_smb_rx_word_e           XDATA_ARR(uint8_t, 0x00a7)        // uint8_t[2]: SMBus ch4 word staging
#define g_smb_rx_word_f           XDATA_ARR(uint8_t, 0x00a9)        // uint8_t[2]: SMBus ch5 word staging
#define g_chg_target_pct          XDATA_REG(uint8_t, 0x830e)        // Computed charger input/rate percent
#define g_chg_rate_override       XDATA_REG(uint8_t, 0x830f)        // Override byte (bit7=force)
#define g_chg_mode_override       XDATA_REG(uint16_t, 0x8310)       // Manual charger mode override word
#define g_chg_idle_tick_div       XDATA_REG(uint8_t, 0x8314)        // Divider (/20) for hold counter
#define g_pd_pwr_budget_a         XDATA_REG(uint16_t, 0x8330)       // PD/adapter power word A
#define g_pd_pwr_budget_p1        XDATA_REG(uint16_t, 0x8340)       // PD port 1 power word
#define g_pd_p1_volt_mv           XDATA_REG(uint16_t, 0x8342)       // PD port 1 voltage
#define g_pd_p1_curr_ma           XDATA_REG(uint16_t, 0x8344)       // PD port 1 current
#define g_pd_pwr_budget_p2        XDATA_REG(uint16_t, 0x8350)       // PD port 2 power word
#define g_pd_p2_volt_mv           XDATA_REG(uint16_t, 0x8352)       // PD port 2 voltage
#define g_pd_p2_curr_ma           XDATA_REG(uint16_t, 0x8354)       // PD port 2 current
#define g_pd_pwr_budget_sel       XDATA_REG(uint16_t, 0x8360)       // Selected PD power budget
#define g_chg_shadow_regs         XDATA_ARR(uint16_t, 0x8380)       // uint16_t[9]: swapped copy of 0x8580..0x8590
#define g_chg_cmd_byte            XDATA_REG(uint8_t, 0x8482)        // Active SC8886 SMBus cmd byte
#define g_chg_cmd_sub             XDATA_REG(uint8_t, 0x8483)        // Active SC8886 sub-index / len byte
#define g_chg_cmd_word            XDATA_REG(uint16_t, 0x8484)       // Active SC8886 16-bit data word
#define g_chg_init_flags          XDATA_REG(uint8_t, 0x8490)        // SC8886 init state bits
#define g_chg_init_step           XDATA_REG(uint8_t, 0x8491)        // SC8886 init step index
#define g_bat_rsoc_raw            XDATA_REG(uint8_t, 0x850e)        // Battery relative state of charge (%)
#define g_chg_reg_base_w          XDATA_ARR(uint16_t, 0x8500)       // SC8886 telemetry words 0x8500..0x8528
#define g_chg_reg_word_8504       XDATA_REG(uint16_t, 0x8504)       // SC8886/battery word used for rate
#define g_chg_reg_word_8514       XDATA_REG(uint16_t, 0x8514)       // Battery/charger presence word
#define g_chg_reg_word_8518       XDATA_REG(uint16_t, 0x8518)       // Charger max voltage word
#define g_chg_reg_word_8520       XDATA_REG(uint16_t, 0x8520)       // Charger enable/demand word
#define g_chg_opt_regs            XDATA_ARR(uint16_t, 0x8580)       // uint16_t[9]: 0x8580..0x8590
#define g_chg_input_limit_reg     XDATA_REG(uint16_t, 0x858c)       // SC8886 input current limit word
#define g_chg_max_volt_reg        XDATA_REG(uint16_t, 0x8590)       // SC8886 charge voltage word
#define g_smb_quick_ch            XDATA_REG(uint8_t, 0x911f)        // Active channel in smbus_quick_cmd
#define g_smb_quick_addr          XDATA_REG(uint8_t, 0x9120)        // Slave addr in smbus_quick_cmd
#define g_smb_quick_cmd           XDATA_REG(uint8_t, 0x9121)        // Command byte in smbus_quick_cmd
#define g_smb_quick_err           XDATA_REG(uint8_t, 0x9122)        // Return status (0=ok, 1=err)
#define g_smb_quick_sts           XDATA_REG(uint8_t, 0x9123)        // Last HOSTA status byte
#define g_smb_poll_chan           XDATA_REG(uint8_t, 0x91b8)        // Round-robin channel (0..5)
#define g_prochot_status          XDATA_REG(uint16_t, 0x9366)       // Cached PROCHOT status word
#define g_pd_p1_extra_94fc        XDATA_REG(uint16_t, 0x94fc)       // Cleared on PD1/PD2 detach
#define g_pd_p1_extra_94fe        XDATA_REG(uint16_t, 0x94fe)       // Cleared on PD1/PD2 detach
#define g_pca9535_op_args         XDATA_ARR(uint8_t, 0x954b)        // uint8_t[5]: {port,pin,val,reg,data}
#define g_pca9535_dump_byte       XDATA_REG(uint8_t, 0x9555)        // Scratch byte for PCA9535 register dump
#define g_pca9535_port1_cfg       XDATA_REG(uint8_t, 0x9566)        // Default PCA9535 output port 1 value
#define g_pwr_btn_clear_9570      XDATA_REG(uint8_t, 0x9570)        // Cleared on battery plug event
#define g_gpdrb_log_cnt           XDATA_REG(uint8_t, 0x9594)        // Toggle counter in log_gpdrb_helper
#define g_os_wgpio_allowlist      XDATA_ARR(uint8_t, 0x9595)        // uint8_t[7]: allowed OS_WGPIO pin IDs

// Unused vendor table at 0x6cb0 (actually 3x GPIO GPCR pointer pairs, unreferenced) removed

// Verified persistent XDATA globals (smbus_i2c subsystem)
#define g_smb_bus_err_limit       XDATA_REG(uint8_t, 0x008f)        // Retry threshold before SMBus channel reset
#define g_smb_slave_cmd_id        XDATA_REG(uint16_t, 0x0100)       // SMBA slave active 16-bit HID-over-I2C cmd
#define g_smb_slave_feature_id    XDATA_REG(uint8_t, 0x0102)        // SMBA slave last feature ID byte
#define g_smb_slave_rpt_type      XDATA_REG(uint8_t, 0x0103)        // SMBA slave report sub-type nibble
#define g_smb_slave_req_cmd       XDATA_REG(uint8_t, 0x0106)        // SMBA slave last request byte (0xec = reset)
#define g_smb_slave_req_zero      XDATA_REG(uint8_t, 0x0107)        // SMBA slave request high byte
#define g_smb_slave_req_arg       XDATA_REG(uint8_t, 0x0108)        // SMBA slave request arg byte
#define g_smb_slave_pwr_mode      XDATA_REG(uint8_t, 0x010e)        // SMBA slave selected report/power mode (0..2)
#define g_smb_slave_mode_bb       XDATA_REG(uint8_t, 0x010f)        // SMBA slave byte saved by sub-cmd 0xbb
#define g_smb_slave_resp_hdr      XDATA_ARR(uint8_t, 0x011c)        // SMBA slave staged response header
#define g_smb_slave_rx_buf        XDATA_ARR(uint8_t, 0x0160)        // uint8_t[75]: SMBA slave RX frame buffer
#define g_smb_last_xfer_len       XDATA_REG(uint8_t, 0x9146)        // Last clamped SMBus block length (<= 0x20)
#define g_smb_last_rx_cnt         XDATA_REG(uint8_t, 0x9147)        // Last SMBus block-read byte count
#define g_smb_irq_pending         XDATA_ARR(uint8_t, 0x91b9)        // uint8_t[6]: per-channel SMBus IRQ pending flags
#define g_smb_slave_blk_len       XDATA_ARR(uint8_t, 0x91bf)        // uint8_t[6]: per-channel SMBus block length
#define g_smb_poll_idx            XDATA_ARR(uint8_t, 0x91cb)        // uint8_t[6]: per-channel active poll entry index
#define g_smb_ch_active           XDATA_ARR(uint8_t, 0x91d1)        // uint8_t[6]: per-channel async busy flags
#define g_smb_ad_irq_state        XDATA_REG(uint8_t, 0x91dd)        // SMBus A..D completion state bits (2b/ch)
#define g_smb_ef_irq_state        XDATA_REG(uint8_t, 0x91de)        // SMBus E..F completion state bits (2b/ch)
#define g_greenpak_probe_mode     XDATA_REG(uint8_t, 0x9450)        // Active I2C bus for GreenPAK slave probe
#define g_i2c_ch5_tx_byte         XDATA_REG(uint8_t, 0x9571)        // Staging byte for I2C ch5 write helper
#define g_i2c_ch5_rx_ptr          XDATA_REG(uint16_t, 0x9572)       // Saved XDATA pointer for I2C ch5 read helper
#define g_chg_staged_val_hi       XDATA_REG(uint8_t, 0x8600)        // SC8886 staged register high byte
#define g_chg_staged_val_lo       XDATA_REG(uint8_t, 0x8601)        // SC8886 staged register low byte
#define g_smb_ext_buf_96b8        XDATA_ARR(uint8_t, 0x96b8)        // Extended SMBus scratch/receive buffer
#define g_smb_ext_buf_96c1        XDATA_ARR(uint8_t, 0x96c1)        // Extended SMBus PEC/data scratch buffer

// Verified persistent XDATA globals (pmic subsystem)
#define g_ren_wr_reg              XDATA_REG(uint8_t, 0x942a)        // Renesas write register address
#define g_ren_wr_val              XDATA_REG(uint8_t, 0x942b)        // Renesas write value byte
#define g_ren_wr_status           XDATA_REG(uint8_t, 0x942c)        // Renesas write transfer status
#define g_ren_wr_err_code         XDATA_REG(uint8_t, 0x942d)        // Renesas write error byte for logging
#define g_pmic2_rmw_shift         XDATA_REG(uint8_t, 0x947f)        // Bit-field shift for PMIC2 RMW helper
#define g_pmic1_rmw_shift         XDATA_REG(uint8_t, 0x9487)        // Bit-field shift for PMIC1 RMW helper
#define g_pmic1_upd_flag          XDATA_REG(uint8_t, 0x94c7)        // PMIC1 update pending/fail flag
#define g_pmic2_upd_flag          XDATA_REG(uint8_t, 0x94c8)        // PMIC2 update pending/fail flag
#define g_pmic3_upd_flag          XDATA_REG(uint8_t, 0x94c9)        // PMIC3 update pending/fail flag

// Verified persistent XDATA globals (battery subsystem)
#define g_charge_mode_init_done   XDATA_REG(uint8_t, 0x923e)        // Charge-mode PD init latch
#define g_scm3218_last_raw        XDATA_REG(uint32_t, 0x931a)       // Sign-extended last SCM3218 raw word
#define g_bat_design_cap_mah      XDATA_REG(uint16_t, 0x932d)       // Smart battery design capacity (BE mAh)
#define g_bat_design_volt_mv      XDATA_REG(uint16_t, 0x932f)       // Smart battery design voltage (BE mV)
#define g_bat_mfr_name            XDATA_ARR(char, 0x9331)           // char[8]: battery manufacturer ("CIX")
#define g_bat_dev_name            XDATA_ARR(char, 0x9339)           // char[8]: battery device name ("ABC")
#define g_bat_serial_str          XDATA_ARR(char, 0x9341)           // char[8]: battery serial ("123")
#define g_bat_chemistry_str       XDATA_ARR(char, 0x9349)           // char[8]: battery chemistry ("Lion")
#define g_bat_info_reserved_9351  XDATA_REG(uint32_t, 0x9351)       // Zeroed in bat_refresh_static_info
#define g_bat_volt_mv             XDATA_REG(uint16_t, 0x9355)       // Cached battery voltage (BE mV)
#define g_bat_curr_ma             XDATA_REG(uint16_t, 0x9357)       // Cached battery |current| (BE mA)
#define g_bat_rem_cap_mah         XDATA_REG(uint16_t, 0x9359)       // Cached remaining capacity (BE mAh)
#define g_bat_full_cap_mah        XDATA_REG(uint16_t, 0x935b)       // Cached full-charge capacity (BE mAh)
#define g_bat_temp_status         XDATA_REG(uint16_t, 0x935d)       // Cleared in bat_refresh_static_info
#define g_bat_exp_volt_mv         XDATA_REG(uint16_t, 0x935f)       // Expected charging voltage (BE mV)
#define g_bat_exp_curr_ma         XDATA_REG(uint16_t, 0x9361)       // Expected charging current (BE mA)
#define g_bat_prev_status_word    XDATA_REG(uint16_t, 0x9364)       // Previous battery status word (BE)
#define g_bat_prev_status_lo      XDATA_REG(uint8_t, 0x9365)        // Previous battery status low byte
#define g_bat_rsoc_prev           XDATA_REG(uint8_t, 0x9567)        // Previous RSOC (%)
#define g_bat_rsoc_curr           XDATA_REG(uint8_t, 0x9568)        // Current RSOC (%)
#define g_bat_low_alert_sent      XDATA_REG(uint8_t, 0x9569)        // Low-battery (<5%) OS event sent latch
#define g_bat_chg_timeout_cnt     XDATA_REG(uint16_t, 0x956a)       // Charge protection tick counter (BE)
#define g_bat_prechg_timeout_cnt  XDATA_REG(uint16_t, 0x956c)       // Pre-charge protection tick counter (BE)
#define g_bat_quit_shdn_tries     XDATA_REG(uint8_t, 0x956e)        // Retry counter: quit shutdown mode
#define g_bat_quit_ship_tries     XDATA_REG(uint8_t, 0x956f)        // Retry counter: quit shipping mode
#define g_bat_full_chg_latch      XDATA_REG(uint8_t, 0x9570)        // Full-charge (100%) notification latch

// PMIC lookup tables now live as static const __code arrays in src/pmic.c (BANK2)

// Verified persistent XDATA globals (pd subsystem: Realtek RTS54xx over I2C ch5)
// Note: 0x8330/8340/8350 hold current (mA), 0x8332/8342/8352 hold voltage (mV),
//       0x8334/8344/8354 hold power (W), and 0x8360 holds selected current (mA).
//       Existing gpio.c aliases (g_pd_pwr_budget_*, g_pd_p*_volt_mv, g_pd_p*_curr_ma,
//       g_pd_p1_extra_94fc/94fe) are preserved unchanged for cross-file compatibility.
#define g_pd_tmp_curr_a           XDATA_REG(uint16_t, 0x8320)       // Truncated PDO current (A)
#define g_pd_tmp_volt_v           XDATA_REG(uint16_t, 0x8322)       // Truncated PDO voltage (V)
#define g_pd_tmp_power_w          XDATA_REG(uint16_t, 0x8324)       // Truncated PDO power (W)
#define g_pd_active_volt_mv       XDATA_REG(uint16_t, 0x8332)       // Active port voltage (mV)
#define g_pd_active_power_w       XDATA_REG(uint16_t, 0x8334)       // Active port power (W)
#define g_pd_tx_buf               XDATA_ARR(uint8_t, 0x8e00)        // uint8_t[36]: RTK command TX buffer
#define g_pd_rx_buf               XDATA_ARR(uint8_t, 0x8e24)        // uint8_t[36]: RTK response RX buffer
#define g_pd_fw_ver_p1            XDATA_REG(uint16_t, 0x9387)       // Port 1 PD FW version (alias in g_ec_cmd_pair_9387)
#define g_pd_fw_ver_p2            XDATA_REG(uint16_t, 0x9389)       // Port 2 PD FW version (alias in g_ec_cmd_pair_9387)
#define g_pd_p1_max_curr_raw      XDATA_REG(uint16_t, 0x9500)       // Port 1 max PDO current (10 mA units)
#define g_pd_p1_max_volt_raw      XDATA_REG(uint16_t, 0x9502)       // Port 1 max PDO voltage (50 mV units)
#define g_pd_p2_max_curr_raw      XDATA_REG(uint16_t, 0x9504)       // Port 2 max PDO current (10 mA units)
#define g_pd_p2_max_volt_raw      XDATA_REG(uint16_t, 0x9506)       // Port 2 max PDO voltage (50 mV units)
#define g_pd_rtk_status_buf       XDATA_ARR(uint8_t, 0x9508)        // uint8_t[4]: cached RTK_STATUS bytes 0..3
#define g_pd_pdo_curr_raw         XDATA_REG(uint16_t, 0x950c)       // Parsed PDO current raw (10 mA units)
#define g_pd_pdo_min_volt_raw     XDATA_REG(uint16_t, 0x950e)       // Parsed PDO min voltage raw (50 mV units)
#define g_pd_pdo_max_volt_raw     XDATA_REG(uint16_t, 0x9510)       // Parsed PDO max voltage raw (50 mV units)
#define g_pd_pdo_type_tmp         XDATA_REG(uint8_t, 0x9512)        // Parsed PDO type field [1:0]
#define g_pd_src_curr_raw         XDATA_REG(uint16_t, 0x9513)       // Parsed SrcPDO current raw (10 mA units)
#define g_pd_src_volt_raw         XDATA_REG(uint16_t, 0x9515)       // Parsed SrcPDO voltage raw (50 mV units)
#define g_pd_apdo_curr_raw        XDATA_REG(uint8_t, 0x951f)        // Parsed APDO current raw (50 mA units)
#define g_pd_apdo_min_volt_raw    XDATA_REG(uint8_t, 0x9521)        // Parsed APDO min voltage raw (100 mV units)
#define g_pd_apdo_max_volt_raw    XDATA_REG(uint8_t, 0x9523)        // Parsed APDO max voltage raw (100 mV units)
#define g_pd_fw_code_type         XDATA_REG(uint8_t, 0x9527)        // 0=ROM code, 1=Flash code (active bank)
#define g_pd_fw_bank_id           XDATA_REG(uint8_t, 0x9528)        // Running bank index (0 or 1)
#define g_pd_fw_target_addr       XDATA_REG(uint8_t, 0x9529)        // Active PD FW update slave address

// Verified persistent XDATA globals
// 0x9109  char[22]       g_ec_version_str         // "EC V1.13-0123456789AB"
// 0x91bf  uint8_t        g_smba_slave_cmd         // SMBus Ch A last slave cmd
// 0x91c0  uint8_t        g_smbb_slave_cmd         // SMBus Ch B last slave cmd
// 0x91c1  uint8_t        g_smbc_slave_cmd         // SMBus Ch C last slave cmd
// 0x91c2  uint8_t        g_smbd_slave_cmd         // SMBus Ch D last slave cmd
// 0x91c3  uint8_t        g_smbe_slave_cmd         // SMBus Ch E last slave cmd
// 0x91c4  uint8_t        g_smbf_slave_cmd         // SMBus Ch F last slave cmd
// 0x91dd  uint8_t        g_smb_ad_irq_state       // SMBus A..D IRQ state
// 0x91de  uint8_t        g_smb_ef_irq_state       // SMBus E..F IRQ state
// 0x923a  uint8_t        g_fan_div5               // Fan tick divider (/5)
// 0x923b  uint8_t        g_fan_div12              // Fan tick divider (/12)
// 0x924d  char[6][8]     g_pwr_reason_names       // AC, DC, AC_LID, DC_LID, AC_DC, unknow
// 0x930d  uint8_t        g_ec_cmd_status          // EC host cmd dispatch status
// 0x930e  uint8_t        g_ec_cmd_resp_len        // EC host cmd response length
// 0x932d  uint8_t[]      g_bat_info_cache         // Smart battery static info cache
// 0x93a6  uint8_t        g_fan_mode_prev          // Previous fan mode
// 0x93a7  uint8_t        g_fan_mode_curr          // Current fan mode (init 1)
// 0x93c0  uint8_t[7]     g_fan_temp_hi_thresh     // {0,40,50,60,65,72,200}
// 0x93c7  uint8_t[7]     g_fan_temp_lo_thresh     // {0,25,46,56,62,67,200}
// 0x93ce  uint8_t[7][3]  g_tstate_table_7x3       // Thermal T-state table
// 0x93e3  uint8_t        g_tstate_curr            // Current thermal T-state
// 0x93e4  char[5][12]    g_fan_mode_names         // manual, auto, mute, normal, performance
// 0x94c7  uint8_t        g_pmic1_upd_flag         // PMIC1 update flag
// 0x94c8  uint8_t        g_pmic2_upd_flag         // PMIC2 update flag
// 0x94c9  uint8_t        g_pmic3_upd_flag         // PMIC3 update flag
// 0x94cc  void*          g_sw_timer_cb            // Software timer callback ptr
// 0x94cf  uint8_t        g_sw_timer_active        // Software timer active flag
// 0x94d0  uint16_t       g_sw_timer_cnt           // Software timer tick count
// 0x94d2  uint16_t       g_sw_timer_target        // Software timer target count
// 0x9531  char[11]       g_gpio_port_letters      // "ABCDEFGHIJM"
// 0x954b  uint8_t[]      g_pca9535_state          // PCA9535 IO expander state
// 0x9582  uint16_t       g_tsl_vis_cache          // TSL ALS visible light cache
// 0x9584  uint8_t        g_charge_tick_flag       // Charge mode tick flag
// 0x9585  uint8_t        g_charge_mode_flag       // Charge mode active flag
// 0x9590  uint16_t       g_pvt_temp_cached        // Cached PVT temperature (init 25)
// 0x9592  uint16_t       g_pvt_temp_raw           // Raw PVT temperature
// 0x9595  uint8_t[7]     g_os_wgpio_allowlist     // {0x13,0x16,0x23,0x24,0x48,0x4a,0x55}
// 0x95ab  uint8_t[23][4] g_pmic_init_table_95ab   // 92-byte PMIC/reg init tuples (long tag 0x60 0x5c)
// 0x97eb  uint8_t[3]     g_ec_cmd_arg_buf         // EC cmd dispatch arg buffer
// 0x97ee  uint8_t        g_ec_cmd_idx             // EC cmd loop/buffer index

// Note: 0x9697..0x96cc is the Keil C51 shared overlay parameter/local pool (_XDATA_GROUP_).

// COMMON ROM data tables
// 0x0040..0x0050  ITE_FW_SIG_0040              // 16-byte ITE EC hardware signature
// 0x0050..0x0070  ITE_FW_BANNER_0050           // "ITE EC-V00.1   " / "ITE 128K       "
// 0x0736..0x09e1  C_INITSEG                    // Keil ?C_INITSEG (683B, 81 entries; MOV DPTR,#0x0736 @ 0x00ed)
// 0x1794..0x18bc  tbl_hid_report_desc_1794     // USB HID keyboard/media report descriptor & scancode map
// 0x25aa..0x2682  tbl_smbus_chan_desc_25aa     // SMBus channel descriptor table (stride 0x15)
// 0x344e..0x35b3  tbl_fan_gpio_init_344e       // Fan/thermal LUT & GPCR GPIO init pairs
// 0x3793..0x39ec  tbl_kbs_matrix_pad_3793      // 0x55 fill padding & keyboard matrix table
// 0x39ec..0x3a12  tbl_kbs_idx_39ec             // 19x 16-bit table (0x0711, 0x0710, 0x0700..0x0710)
// 0x3a12..0x3afc  tbl_reg_map_3a12             // 4-byte register/feature mapping entries
// 0x3afc..0x3cdf  tbl_hid_ec_desc_3afc         // EC/HID/keyboard descriptor & keymap table
// 0x3f44..0x4057  tbl_pmic_cfg_3f44            // PMIC / thermal configuration table
// 0x6367..0x6cc0  tbl_ite_wuc_intc_desc_6367   // ITE IT5570 PWM/GPIO/WUC/INTC generic-ptr descriptor table
// 0x7227..0x7257  tbl_float_pow10_7227         // IEEE-754 float powers-of-10 LUT for printf (1e0..1e32)
// 0xd9d0..0xda64  sw_host_cmd_d9d0             // BANK0 ?C?ICASE 36-case switch table (default 0xe06b)
