# Verified Vendor Bugs & Quirks (`ec_fw.bin` V1.13)

This file tracks defects and quirks **confirmed to exist in the stock vendor firmware (`ec_fw.bin`)**.
During the 1:1 reverse-engineering audit phase, these behaviors are **preserved verbatim** to match the oracle binary.

> Do **not** mix C-vs-ASM translation bugs here—fix those directly in `src/*.c`.

## Preserved Stock Bugs / Quirks

### `src/host_cmd.c`

- **#1** — `cmd 0x002c` · `bank0:db1d` · *preserved (1:1)*
  - **Behavior:** Copies `g_ec_cmd_resp_payload[0]` (`0x92be`) instead of `g_ec_cmd_req_payload[0]`.
  - **Impact:** Returns stale response byte instead of request byte.
- **#2** — `ec_cmd_case_3e10_pd_fw_chunk` (line 523) · TBD · *preserved (1:1)*
  - **Behavior:** `uint8_t i` vs `(uint16_t)g_pd_fw_rx_buf[4] + 5U` wraps if malformed request sends length `251..255`.
  - **Impact:** Potential infinite loop/wrap on malformed PD chunk (normal chunks are smaller).
- **#37** — `ec_cmd_case_0023_set_fan0_pct` / `ec_cmd_case_0025_set_fan1_pct` / `ec_cmd_case_0026_get_fan1_pct` (and `src/fan_thermal.c` `pwm_set_duty_pct`) · `bank0:daf4`, `bank0:dbcd`, `bank0:dbf9`, `bank2:895b` · *fixed in SDCC port*
  - **Behavior:** Converts fan duty percentage to/from 8-bit PWM register via truncating float casts (`* 2.55f` and `* 100.0f / 255.0f`), and `pwm_set_duty_pct` uses truncating integer division. Setting fan1 (`0x0025`) to `50%` or `10%` writes `127` / `25`, which `0x0026` reads back as `49%` / `9%` (`fan0` `0x0022` masks the bug by returning cached `g_ec_cmd_fan0_pct`).
  - **Impact:** Off-by-one (`-1%`) fan1 duty readback in EDK2/OS (which forward raw percentages over `0x0025`/`0x0026`). Fixed in the SDCC port using clamped half-up integer rounding (`+ 50U / 100U` and `+ 127U / 255U`), which round-trips `0..100%` exactly and eliminates float library calls.

### `src/pmic.c`

- **#3** — `check_board_id_sku` · `bank1:8fcf` · *preserved (1:1)*
  - **Behavior:** Leaves `pmic3_tbl` NULL for SKU 4/5/6 and all three tables NULL for SKU 7; `err` is never set so it always returns `0`.
  - **Impact:** Missing SKU guard / dead error return.

### `src/battery.c`

- **#4** — `bat_read_cycles` · `bank1:b58a` · *preserved (1:1)*
  - **Behavior:** Reads SMBus register `0x19` (`DesignVoltage`) instead of `0x17` (`CycleCount`).
  - **Impact:** Reports wrong SBS register for battery cycle count.
- **#5** — `wSCM3218_word` · `bank1:bd8e` · *preserved (1:1)*
  - **Behavior:** Computes low byte via `val % 0x00ffU` instead of `val & 0x00ffU`.
  - **Impact:** Off-by-1 per 256 on SCM3218 ALS word writes.
- **#38** — `bat_poll_status_and_protect` (`FMT_BAT_LOW_ALERT`) · *fixed in SDCC port (`ec_vformat`)*
  - **Behavior:** Format string `"Send bat less than 5% event to OS.\n"` contains an unescaped `%` followed by space and `e`. Keil C51 `printf` interprets `% e` as the space-sign flag + `%e` scientific float specifier, printing uninitialized vararg garbage (`Send bat less than 5 1.655977e-26vent to OS.`), confirmed in `ec_stock_v1.13_events.log`.
  - **Impact:** Garbled low-battery UART log line on stock V1.13; SDCC `ec_vformat` preserves literal `%` on non-specifiers.

### `src/intc_gctrl.c`

- **#6** — `WUESR*` handlers · `bank0:eaac..ee6c` · *preserved (1:1)*
  - **Behavior:** Uses `ORL` (RMW) on write-1-to-clear wake-up status registers.
  - **Impact:** Can clear sibling pending wake flags. (Separately verify `gctrl_save_and_clear_rsts` at `a91f`, which uses `ORL` to preserve `RSTS[7:6]` `VCCDO` bits.)

### `src/power.c`

- **#7** — `ec_reset` · TBD · *preserved (1:1)*
  - **Behavior:** `(uint32_t)(uint16_t)(delay_sec * 1000U)` wraps at `delay_sec >= 66` s (Keil 16-bit `C_IMUL`).
  - **Impact:** Truncated delay for values >= 66 s.

### `src/smbus_i2c.c`

- **#8** — `ite_smbus_ext_xfer` · `bank2:8299..82bc` · *preserved (1:1)*
  - **Behavior:** When `rem == 1U`, sets `*hoctl |= SMBUS_HOCTL_LAST_BYTE` immediately before overwriting `*hoctl = 0x5cU`.
  - **Impact:** Harmless dead write.
- **#9** — `i2c_master_write_read` · `common:2130..2154` · *preserved (1:1)*
  - **Behavior:** If a slave returns block length `0` in `D0`, `rem--` wraps to `0xff` (no clamp).
  - **Impact:** Over-reads/loops on zero-length SMBus block reply.
- **#10** — `ite_smbus_ext_xfer` / `ite_smbus_ext_poll` · `bank2:8356..836c`, `8679..868f` · *preserved (1:1)*
  - **Behavior:** Only subtracts `2` when the 16-bit LE header length is strictly `> 2`.
  - **Impact:** Edge-case quirk for lengths `0..2`.
- **#11** — `smbd_slave_irq_handler` · `bank0:ba35` · *preserved (1:1)*
  - **Behavior:** Channel 3 block-read continue (`flags == 0x07`) ORs `IER0` (`0x1104`) with `0x01` instead of ch3 `irq_mask` (`0x10`, used on block write `ba76`).
  - **Impact:** Enables wrong channel IRQ on ch3 block-read continue.
- **#12** — `smba_slave_protocol_poll` · `common:11ba`, `11e4` · *preserved (1:1)*
  - **Behavior:** Overflow path (`rx_idx >= 0x4b`) still increments `rx_idx` without storing to `rx_buf`.
  - **Impact:** `rx_idx` can wrap past 255 on oversized frame.
- **#13** — `charger_sc8886_init` · `bank0:a30a` · *preserved (1:1)*
  - **Behavior:** Redundant `g_chg_input_limit_reg = 0x0c00U;` immediately overwritten by `0x0c80U;`.
  - **Impact:** Harmless dead write.
- **#14** — `greenpak_probe_and_read` · `bank1:84e4` · *preserved (1:1)*
  - **Behavior:** Unconditionally truncates `i2c_check_slave_addr()` return to `uint8_t` (including `0x0100U -> 0x00U`) before calling `rGreenPakChip(..., 2U)`.
  - **Impact:** Error sentinel `0x0100U` aliases to address `0x00U`.

### `src/flash_smfi.c`

- **#15** — `smfi_flash_checksum_range` · `bank0:c4ab..c4bc` · *preserved (1:1)*
  - **Behavior:** Computes `(g_smfi_cmd_mode & 0xf0) | (g_flash_start_bytes[3] & 0x0f)` into XDATA `g_flash_range_ar3` (`0x9148`) instead of `ITE_SMFI_ECINDAR3` (`0x103e`), leaving `ECINDAR3` unwritten until cleared to `0x00` at `c58b`.
  - **Impact:** Checksum loop uses stale `ECINDAR3` (never selects internal flash `0x40`).
- **#16** — `smfi_flash_sum_endpoints` · `bank0:c5e5..c5ec` · *preserved (1:1)*
  - **Behavior:** Masks `(g_smfi_cmd_mode & 0xf0) | (g_flash_end_bytes[3] & 0x0f)` for the end-address read (`c5b0..c5c1`), but writes raw `g_flash_start_bytes[3]` directly to `ITE_SMFI_ECINDAR3` for the start-address read.
  - **Impact:** Drops internal/external flash select nibble (`0x40`) on the start-address read.
- **#17** — `ext_flash_parse_fw_header` · `bank1:b010..b016` / `common:5944` · *preserved (1:1)*
  - **Behavior:** Mismatch log string uses 16-bit `%x` (`"Firmware header(%x) is not match: %bx %bx %bx %bx.\n"`) while passing 32-bit `uint32_t addr` via shared log helper `bank1:b136`.
  - **Impact:** Varargs misaligned by 2 bytes on firmware header mismatch log output.

### `src/pd.c`

- **#18** — `rPDTransProtocol` / `rPDTransProtocol_Alt` · `bank1:949e..94af`, `bank1:9528..9539` · *preserved (1:1)*
  - **Behavior:** When ping status `(status & 0x03) != 0x01`, skips the `0x80` block read and returns stale `g_smb_last_rx_cnt` (`0x9147`) instead of `0`.
  - **Impact:** Callers iterate over zeroed/stale `g_pd_rx_buf` using the previous transfer's byte count on PD read error.
- **#19** — `pd_parse_pdo_list` · `bank1:96ce..96d5`, `bank1:96e6..96ff` · *preserved (1:1)*
  - **Behavior:** In APDO (PPS, `pdo_type == 3`) decoding, shifts MaxCurrent right by 1 (`(b0 & 0x7f) >> 1` instead of `b0 & 0x7f`) and discards `b3 & 0x01` when storing `(b2 & 0xfe) >> 1` into `g_pd_apdo_max_volt_raw` (`0x9523`).
  - **Impact:** Halves logged APDO max current and drops bit 7 of APDO max voltage (truncates voltages >= 12.8 V).
- **#20** — `pd_parse_src_pdo` · `bank1:99a4..99b5`, `bank1:9a17..9b2c` · *preserved (1:1)*
  - **Behavior:** Compares max-power PDOs via wrapping 16-bit `C_IMUL` (`(uint16_t)(curr_raw * volt_raw)`, overflowing above 32.77 W), and computes the exported `0x8320..0x8360` globals from the last PDO (`g_pd_src_curr_raw`/`g_pd_src_volt_raw`) rather than the tracked max PDO (`g_pd_p1_extra_94fc`/`94fe`).
  - **Impact:** High-wattage PDOs (>32.77 W) wrap in max-capacity comparison; exported budget reflects the final PDO in the list rather than the max.

### `src/gpio.c`

- **#21** — `OS_RGPIO` / `OS_WGPIO` (`pca9535_read_pin` / `pca9535_write_pin_stub`) · `bank1:abd7`, `bank1:abe3`, `bank1:ac8f` · *preserved (1:1)*
  - **Behavior:** `OS_WGPIO` (`0xc8..0xd7`) calls `bank1:abd7`, a stub that only spills args to `0x96ac..0x96ae` and returns (leaving `pca9535_write_pin` at `bank1:ac8f` unreferenced); `OS_RGPIO` (`0xc8..0xd7`) calls `bank1:abe3`, which omits `CixPCA9535Read` and tests `0 & (1 << pin)` (always returning `0`).
  - **Impact:** IO-expander pins `0xc8..0xd7` accessed via `OS_WGPIO`/`OS_RGPIO` (including `0xcd`/`0xd6` at boot/suspend/resume) are silent no-ops with no I2C traffic.
- **#22** — `pca9535_read_board_id` · `bank1:aec5..aee1` · *preserved (1:1)*
  - **Behavior:** Reads PCA9535 input registers `0x00` and `0x01` over I2C into `0x96a4..0x96a5` and immediately zeroes both bytes, computing the board ID solely from `GPDRJ[1:0]`/`GPDRF[1:0]` GPIO straps.
  - **Impact:** Unnecessary PCA9535 I2C reads whose results are discarded.
- **#23** — `charger_secondary_poll` · `bank0:a3e6..a428` · *preserved (1:1)*
  - **Behavior:** When `cnt >= 15` (`0x8481`) in phase 0 and `XDATA[0x8594..0x8595] != 0`, resets `cnt = 0` and sets `0x8480 |= 0x01`, then still executes phase-0 table entry `[0]` (`0x3a12`) once more and increments `cnt` to `1`.
  - **Impact:** First pass of phase 1 (`0x3a4e`) starts at entry `[1]`, skipping entry `[0]` (`0x8c, 0x12, 0x8380`) until the next wrap at `cnt == 9`.
- **#24** — `gpio_poll_port_a_pd_int` · `bank1:c975..c9c4` · *preserved (1:1)*
  - **Behavior:** On `INT_PD2` (`g_gpio_evt_1a & 0x02`), cable detach (`attached != 1`) only clears `g_pd_p1_extra_94fe`/`g_pd_p1_extra_94fc` (`d235`), omitting the `0x8340..0x8345` / `0x8350..0x8355` power-budget clears performed by the `INT_PD1` path (`c8fb..c90f`, `c937..c94b`).
  - **Impact:** Detach serviced via `INT_PD2` leaves stale exported PD budget/voltage/current words in `0x8340..0x8355`.
- **#25** — `charger_budget_and_rate_update` · `bank0:a555..a5de` · *preserved (1:1)*
  - **Behavior:** Initializes `g_chg_max_volt_reg` (`0x8590`) from `g_chg_reg_word_8518` (raw battery `ChargingVoltage`, copied without byte-swap in Keil) and `g_charger_mode_reg` (`0x858e`) to `0x0bb8`, but the following `g_chg_target_pct` temperature ladder (`0..4`, `5..15`, `16..45`, `46..60`, `>=61`) exhaustively covers all 256 `uint8_t` values and unconditionally overwrites both (`0x8590 = 0x3390` via `a8f4`, `0x858e = 0x0000`/`0x035c`/`0x10cc`).
  - **Impact:** Battery-reported `ChargingVoltage` (`0x8518`) and default `0x0bb8` charge current are dead writes; hardcoded `0x3390` (13.2 V) always wins.
- **#26** — `smbus_poll_channel_advance` · `bank0:aeb4..b002` · *preserved (1:1)*
  - **Behavior:** When a triggered poll descriptor has protocol opcode `0x00` (`case 0x00 -> b002`), returns without clearing `g_smb_ch_active[ch]` (`0x91d1+ch`, set to `1` at `abeb`), unlike `default` (`affa..b002`) which clears `g_smb_ch_active[ch] = 0`.
  - **Impact:** A `proto == 0` descriptor leaves the channel marked active until the 51-tick timeout aborts it.

### `src/fan_thermal.c`

- **#27** — `fan_pid_set_duty` · `bank1:c562..c577` · *preserved (1:1)*
  - **Behavior:** In the decrease branch (`g_fan_target_rpm <= cur_rpm`), after stepping `duty` down by `1` (`c555`), only subtracts `prop_term` when `duty - prop_term > 0` (`SETB CY; SUBB #0; JNC c571`); when `duty <= prop_term`, writes `duty` back unchanged (`c56d..c56e`) instead of clamping to `0`.
  - **Impact:** Large downward RPM errors only step PWM duty down by 1 per tick once `duty <= prop_term`, slowing spin-down at low duty.

### `src/adc_sensors.c`

- **#28** — `adc_post_enable_init` · `bank2:81b3..81c8` · *preserved (1:1)*
  - **Behavior:** Clears channel data-valid flag in `ITE_ADC_SCAN_MASK` (`0x1944`, W1C) via read-modify-write `ORL` (`ITE_ADC_SCAN_MASK |= bit`) instead of a direct `= bit` write.
  - **Impact:** Writing back already-set sibling bits can clear data-valid flags for other pending ADC channels before they are sampled. (Uncalled in stock `ec_fw.bin`.)
- **#29** — `tsl_read_and_update` · `bank1:c0f4..c0f8`, `c13a..c148` · *preserved (1:1)*
  - **Behavior:** Uses `vis >= 0x20` (`CLR CY`) to program the bright-ambient ALS threshold window (`0x84=0x10, 0x86=0xff, 0x87=0xff`), but `vis > 0x20` (`SETB CY`) to set backlight PWM channel 0 to `0%` (`vis <= 0x20` sets `100%`).
  - **Impact:** At exact boundary `vis == 0x20`, arms the bright-ambient interrupt thresholds while leaving backlight duty at `100%`.
- **#30** — `tsl_poll_ir_and_vis` · `bank1:c163..c16d` · *preserved (1:1)*
  - **Behavior:** Tests `vis > 0` (`SETB CY; SUBB vis, #0`) after `tsl_read_visdata()`, discards the carry result, and unconditionally calls `pwm_set_duty_pct(0, 0)`.
  - **Impact:** Dead comparison (both branches call `pwm_set_duty_pct(0, 0)`).

### `src/greenpak.c`

- **#31** — `rGreenPakChip` · `bank1:81f0..8210` · *preserved (1:1)*
  - **Behavior:** Pre-read clear loop only zeroes 2 bytes (`g_gp_dump_buf[0..1]`, `0x9462..0x9463`, exiting on `i == 0x0002`) instead of all 16 bytes of the page receive buffer (`0x9462..0x9471`).
  - **Impact:** Likely a `sizeof(ptr)` bug; leaves bytes `2..15` unzeroed prior to the first block read (overwritten on success, unused on failure).
- **#32** — `greenpak_verify_regs` · `bank1:815f..8162` · *preserved (1:1)*
  - **Behavior:** Ignores the return status of `rRenByte` (`bank1:8001`). Because `rRenByte` leaves `*out_val` (`0x9435`) untouched on read failure and `actual` is only initialized to `0` once before the loop, a failed read compares stale data (or `0` at offset `0`) against `expected[offset + (offset >> 4) + 1]`.
  - **Impact:** Silent false-pass possible if a failed I2C read happens to match the expected byte (e.g. `0x00` or repeated adjacent byte).

### `src/uart_log.c`

- **#33** — `uart2_rx_cmd_parser` · `bank0:eb8f..eb98` · *preserved (1:1)*
  - **Behavior:** On an invalid sanity-command frame terminator (`g_uart2_rx_state == 8 && rx != 'C'`), loops 7 times (`R6 = 0..6`) writing `0x00` to fixed `DPTR = #0x953c` (`g_sanity_cmd_buf[0]`) without indexing by `R6`, leaving `g_sanity_cmd_buf[1..6]` untouched.
  - **Impact:** Intended to clear the 7-byte sanity command buffer on framing error; leaves stale bytes in indices `1..6` (overwritten on the next valid frame).
- **#34** — `uart_ring_push_byte` · `bank0:f294..f2d6` · *preserved (1:1)*
  - **Behavior:** Saves `write_pos = g_uart_ring_idx` (`0x90ff`), increments `g_uart_ring_idx`, and when it hits `0xff` resets `g_uart_ring_idx = 0` and zeroes `g_uart_ring_buf[0..254]` *before* storing `g_uart_ring_buf[write_pos] = ch` (`[254]`).
  - **Impact:** On wrap, the 255th byte lands at `g_uart_ring_buf[254]` while `g_uart_ring_idx` is `0`, so the next push writes to `[0]` while `[254]` retains the wrap-triggering byte.

### `src/kbc_hid.c`

- **#35** — `kbs_arm_std_debounce` / `kbs_arm_ext_debounce` · `bank0:95cb..95e3`, `bank0:9c2b..9c31` · *preserved (1:1)*
  - **Behavior:** Loads multi-tick debounce counts into `g_kbs_scan_state[7:5]` (`0x49`, from `g_kbs_repeat_meta` `0xb4`) and `g_kbs_ext_scan_state[7:5]` (`0x53`, hardcoded `0x20`), but neither `kbs_debounce_step` (`bank0:968a`) nor `kbs_ext_debounce_step` (`bank0:9c34`) nor any ISR ever reads or decrements bits `[7:5]`.
  - **Impact:** Dead debounce-counter writes; key events commit on the first matching debounce tick (relying solely on `g_kbs_db_timer` `0x64` for same-key 50 ms suppression).
- **#36** — `kbs_matrix_dispatch` · `bank0:8e1c..8e35` · *preserved (1:1)*
  - **Behavior:** Checks `key_code >= 0xe0` then `else if (key_code >= 0x9c)` with no upper bound `<= 0xbe` before indexing the 35-entry descriptor table `0x38c7[35]` (`0x38c7..0x392f`). Active `g_kbs_std_keymap` (`0x35fb`) contains `0xc2` (`row=5, col=0`) and `0xc3` (`row=10, col=6`), which index out-of-bounds into `g_kbs_ext_scancode_tbl` (`0x3939` / `0x393c`), reading `{mod_flags=0xdd, ptr=0x99de}` and `{mod_flags=0x9a, ptr=0xdf9b}` instead of dispatching directly to `kbs_dispatch_mapped_key`.
  - **Impact:** Matrix keys mapped to `0xc2` (Insert) and `0xc3` (PrintScreen) in `g_kbs_std_keymap` dereference garbage ROM addresses instead of sending `E0 70` / `E0 7C`.


## Deferred / Hardware / Reversing Notes (Not Vendor Bugs)

- **`src/flash_smfi.c` (`SCAR0` 1 KiB mirror):** `spi_rom_call_setup` writes the full 16-bit `fn_ptr` (likely byte-granular on IT5570E), though 5 `_smfi_*` symbols cross a `0x400` page boundary (`_smfi_flash_read_jedec_id`, `_smfi_flash_program_one_byte`, `_smfi_int_flash_write_enable`, `_smfi_rom_op_dispatch`, `_smfi_pmc1_flash_boot_loop`). Bench-verify internal flash self-writes on silicon.
- **`src/smbus_i2c.c:1109–1156`:** Three `smbus_async_*` wrapper names are inverted relative to their actual R/W mask/behavior (`smbus_async_send_byte_tail`, `smbus_async_write_byte`, `smbus_async_read_word_data`); masks match stock ASM.
- **`src/gpio.c:502` (`swap_u16_bytes`):** Unused helper (0 callers left); harmless, removable later to save `BANK0` space.
- **`src/pmic.c:47`:** Stale comment claiming `src/smbus_i2c.c` declares a 3-arg `rRenByte` (fixed at `src/smbus_i2c.c:163`).
- **`g_adc_chan_desc_tbl[136]` (already fixed in SDCC port):** Stock trailing CODE pointers caused a latent `*(uint16_t __xdata *)0xff63` write; replaced with `s_adc_chan_val[8]`.
- **`src/adc_sensors.c` — `adc_hw_chip_setup` (`bank2:8033..803e`, fixed in SDCC port):** On `CHIP_ID_HI == 0x85 || 0x82` and `CHIP_VER[3:0] <= 6` (not hit on IT5570E `0x55`), stock loads generic pointer `R3=0x00, R2=0x19, R1=0x32` (Keil IDATA tag `0x00` instead of XDATA `0x01`), OR-ing `0x0e` into IDATA `0x32` instead of `ITE_ADC_CFG32` (`0x1932`). SDCC port writes `ITE_ADC_CFG32 |= 0x0eU` to avoid corrupting SDCC's SSEG stack at IDATA `0x32`.
- **Stock UART2 `printf` mid-line interleaving / splicing (live observation):** Live stock IT5570E UART captures occasionally showed crisp ASCII mid-line splicing (e.g., `rBatRegrBatReg fail(9)`, `rBATChargin6.713(33.2 C)`), likely from unguarded concurrent/re-entrant `printf` calls in stock firmware (or host/USB-UART RX FIFO drops during burst TX). In the SDCC rewrite, `ec_log_printf` is statically verified non-ISR-reachable via `tools/stack_audit.py`.
- **Verified 10-Pin `DEBUG` Header Pinout (Orange Pi 6 Plus V1.1, Pin 1 = square pad):**
  - `Pin 1`: `UART2_TXD` (verified live, 115200 8N1 — BL2/BL31/UEFI/kernel log; UEFI `TerminalDxe` emits ANSI cursor/clear codes, so capture with `picocom --log` and strip ANSI sequences), `Pin 3`: `UART2_RXD`
  - `Pin 5`, `Pin 6`: `GND`
  - `Pin 2`: `UART4_TXD`, `Pin 4`: `UART4_RXD` (PM log — silent in retail build)
  - `Pin 7`: `UART6_TXD`, `Pin 9`: `UART6_RXD` (Post code log — silent in retail build)
  - `Pin 8`: `UART5_TXD`, `Pin 10`: `UART5_RXD` (SE log — silent in retail build)
