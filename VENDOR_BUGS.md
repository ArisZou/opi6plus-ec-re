# Verified Vendor Bugs & Quirks (`ec_fw.bin` V1.13)

This file tracks defects and quirks **confirmed to exist in the stock vendor firmware (`ec_fw.bin`)**.
During the 1:1 reverse-engineering audit phase, these behaviors are **preserved verbatim** to match the oracle binary.
Review this list post-audit before deciding which ones to fix for real hardware.

> Do **not** mix C-vs-ASM translation bugs here—fix those directly in `src/*.c`.

## Preserved Stock Bugs / Quirks

| # | Module / Function | Stock ROM Addr | Behavior in `ec_fw.bin` | Likely Intent / Impact | Status |
|---|---|---|---|---|---|
| 1 | `src/host_cmd.c` — `cmd 0x002c` | `bank0:db1d` | Copies `g_ec_cmd_resp_payload[0]` (`0x92be`) instead of `g_ec_cmd_req_payload[0]`. | Returns stale response byte instead of request byte. | preserved (1:1) |
| 2 | `src/host_cmd.c:523` — `ec_cmd_case_3e10_pd_fw_chunk` | TBD | `uint8_t i` vs `(uint16_t)g_pd_fw_rx_buf[4] + 5U` wraps if malformed request sends length `251..255`. | Potential infinite loop/wrap on malformed PD chunk (normal chunks are smaller). | preserved (1:1) |
| 3 | `src/pmic.c` — `check_board_id_sku` | `bank1:8fcf` | Leaves `pmic3_tbl` NULL for SKU 4/5/6 and all three tables NULL for SKU 7; `err` is never set so it always returns `0`. | Missing SKU guard / dead error return. | preserved (1:1) |
| 4 | `src/battery.c` — `bat_read_cycles` | `bank1:b58a` | Reads SMBus register `0x19` (`DesignVoltage`) instead of `0x17` (`CycleCount`). | Reports wrong SBS register for battery cycle count. | preserved (1:1) |
| 5 | `src/battery.c` — `wSCM3218_word` | `bank1:bd8e` | Computes low byte via `val % 0x00ffU` instead of `val & 0x00ffU`. | Off-by-1 per 256 on SCM3218 ALS word writes. | preserved (1:1) |
| 6 | `src/intc_gctrl.c` — `WUESR*` handlers | `bank0:eaac..ee6c` | Uses `ORL` (RMW) on write-1-to-clear wake-up status registers. | Can clear sibling pending wake flags. (Separately verify `gctrl_save_and_clear_rsts` at `a91f`, which uses `ORL` to preserve `RSTS[7:6]` `VCCDO` bits.) | preserved (1:1) |
| 7 | `src/power.c` — `ec_reset` | TBD | `(uint32_t)(uint16_t)(delay_sec * 1000U)` wraps at `delay_sec >= 66` s (Keil 16-bit `C_IMUL`). | Truncated delay for values >= 66 s. | preserved (1:1) |
| 8 | `src/smbus_i2c.c` — `ite_smbus_ext_xfer` | `bank2:8299..82bc` | When `rem == 1U`, sets `*hoctl |= SMBUS_HOCTL_LAST_BYTE` immediately before overwriting `*hoctl = 0x5cU`. | Harmless dead write. | preserved (1:1) |
| 9 | `src/smbus_i2c.c` — `i2c_master_write_read` | `common:2130..2154` | If a slave returns block length `0` in `D0`, `rem--` wraps to `0xff` (no clamp). | Over-reads/loops on zero-length SMBus block reply. | preserved (1:1) |
| 10 | `src/smbus_i2c.c` — `ite_smbus_ext_xfer` / `ite_smbus_ext_poll` | `bank2:8356..836c`, `8679..868f` | Only subtracts `2` when the 16-bit LE header length is strictly `> 2`. | Edge-case quirk for lengths `0..2`. | preserved (1:1) |
| 11 | `src/smbus_i2c.c` — `smbd_slave_irq_handler` | `bank0:ba35` | Channel 3 block-read continue (`flags == 0x07`) ORs `IER0` (`0x1104`) with `0x01` instead of ch3 `irq_mask` (`0x10`, used on block write `ba76`). | Enables wrong channel IRQ on ch3 block-read continue. | preserved (1:1) |
| 12 | `src/smbus_i2c.c` — `smba_slave_protocol_poll` | `common:11ba`, `11e4` | Overflow path (`rx_idx >= 0x4b`) still increments `rx_idx` without storing to `rx_buf`. | `rx_idx` can wrap past 255 on oversized frame. | preserved (1:1) |
| 13 | `src/smbus_i2c.c` — `charger_sc8886_init` | `bank0:a30a` | Redundant `g_chg_input_limit_reg = 0x0c00U;` immediately overwritten by `0x0c80U;`. | Harmless dead write. | preserved (1:1) |
| 14 | `src/smbus_i2c.c` — `greenpak_probe_and_read` | `bank1:84e4` | Unconditionally truncates `i2c_check_slave_addr()` return to `uint8_t` (including `0x0100U -> 0x00U`) before calling `rGreenPakChip(..., 2U)`. | Error sentinel `0x0100U` aliases to address `0x00U`. | preserved (1:1) |
| 15 | `src/flash_smfi.c` — `smfi_flash_checksum_range` | `bank0:c4ab..c4bc` | Computes `(g_smfi_cmd_mode & 0xf0) \| (g_flash_start_bytes[3] & 0x0f)` into XDATA `g_flash_range_ar3` (`0x9148`) instead of `ITE_SMFI_ECINDAR3` (`0x103e`), leaving `ECINDAR3` unwritten until cleared to `0x00` at `c58b`. | Checksum loop uses stale `ECINDAR3` (never selects internal flash `0x40`). | preserved (1:1) |
| 16 | `src/flash_smfi.c` — `smfi_flash_sum_endpoints` | `bank0:c5e5..c5ec` | Masks `(g_smfi_cmd_mode & 0xf0) \| (g_flash_end_bytes[3] & 0x0f)` for the end-address read (`c5b0..c5c1`), but writes raw `g_flash_start_bytes[3]` directly to `ITE_SMFI_ECINDAR3` for the start-address read. | Drops internal/external flash select nibble (`0x40`) on the start-address read. | preserved (1:1) |
| 17 | `src/flash_smfi.c` — `ext_flash_parse_fw_header` | `bank1:b010..b016` / `common:5944` | Mismatch log string uses 16-bit `%x` (`"Firmware header(%x) is not match: %bx %bx %bx %bx.\n"`) while passing 32-bit `uint32_t addr` via shared log helper `bank1:b136`. | Varargs misaligned by 2 bytes on firmware header mismatch log output. | preserved (1:1) |
| 18 | `src/pd.c` — `rPDTransProtocol` / `rPDTransProtocol_Alt` | `bank1:949e..94af`, `bank1:9528..9539` | When ping status `(status & 0x03) != 0x01`, skips the `0x80` block read and returns stale `g_smb_last_rx_cnt` (`0x9147`) instead of `0`. | Callers iterate over zeroed/stale `g_pd_rx_buf` using the previous transfer's byte count on PD read error. | preserved (1:1) |
| 19 | `src/pd.c` — `pd_parse_pdo_list` | `bank1:96ce..96d5`, `bank1:96e6..96ff` | In APDO (PPS, `pdo_type == 3`) decoding, shifts MaxCurrent right by 1 (`(b0 & 0x7f) >> 1` instead of `b0 & 0x7f`) and discards `b3 & 0x01` when storing `(b2 & 0xfe) >> 1` into `g_pd_apdo_max_volt_raw` (`0x9523`). | Halves logged APDO max current and drops bit 7 of APDO max voltage (truncates voltages >= 12.8 V). | preserved (1:1) |
| 20 | `src/pd.c` — `pd_parse_src_pdo` | `bank1:99a4..99b5`, `bank1:9a17..9b2c` | Compares max-power PDOs via wrapping 16-bit `C_IMUL` (`(uint16_t)(curr_raw * volt_raw)`, overflowing above 32.77 W), and computes the exported `0x8320..0x8360` globals from the last PDO (`g_pd_src_curr_raw`/`g_pd_src_volt_raw`) rather than the tracked max PDO (`g_pd_p1_extra_94fc`/`94fe`). | High-wattage PDOs (>32.77 W) wrap in max-capacity comparison; exported budget reflects the final PDO in the list rather than the max. | preserved (1:1) |

## Deferred / Hardware / Reversing Notes (Not Vendor Bugs)

- **`src/flash_smfi.c` (`SCAR0` 1 KiB mirror):** `spi_rom_call_setup` writes the full 16-bit `fn_ptr` (likely byte-granular on IT5570E), though 5 `_smfi_*` symbols cross a `0x400` page boundary (`_smfi_flash_read_jedec_id`, `_smfi_flash_program_one_byte`, `_smfi_int_flash_write_enable`, `_smfi_rom_op_dispatch`, `_smfi_pmc1_flash_boot_loop`). Bench-verify internal flash self-writes on silicon.
- **`src/smbus_i2c.c:1109–1156`:** Three `smbus_async_*` wrapper names are inverted relative to their actual R/W mask/behavior (`smbus_async_send_byte_tail`, `smbus_async_write_byte`, `smbus_async_read_word_data`); masks match stock ASM.
- **`src/gpio.c:502` (`swap_u16_bytes`):** Unused helper (0 callers left); harmless, removable later to save `BANK0` space.
- **`src/pmic.c:47`:** Stale comment claiming `src/smbus_i2c.c` declares a 3-arg `rRenByte` (fixed at `src/smbus_i2c.c:163`).
- **`g_adc_chan_desc_tbl[136]` (already fixed in SDCC port):** Stock trailing CODE pointers caused a latent `*(uint16_t __xdata *)0xff63` write; replaced with `s_adc_chan_val[8]`.
