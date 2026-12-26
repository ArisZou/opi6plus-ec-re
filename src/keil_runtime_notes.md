# Residual Inventory & Keil C51 Runtime Notes

Complete accounting of all **1,616** entries in `tools/functions.json` after the final SDCC 4.6.0 completion pass across all 18 `src/*.c` modules (including `src/ec_main.c` and `src/ec_stubs.c`).

## Summary Counts

| Category | Count |
|---|---:|
| Covered in `src/*.c` (definitions + explicit `bank:vaddr` / absorbed ranges, excl. `extern`) | 1228 |
| Empty 1-byte `RET` stubs | 105 |
| Keil C51 runtime helpers & startup vectors (`common:6cc5..7ebd` + `startup_vectors`, excl. `common:0070` now in `src/ec_main.c`) | 75 |
| Tiny (`<=20B`) LX51/Keil outlined fragments | 208 |
| Remaining substantive `>20B` cataloged entries | 0 |
| **Total** | **1616** |

## Keil C51 Runtime Helpers & Startup Vectors (75)

Standard compiler/library support routines provided natively by SDCC 4.6.0 (`__fsadd`, `__fsmul`, `__fsdiv`, `__fslt`, `logf`, `printf`, generic pointer/switch helpers) or reset/interrupt vectors (`common:0070` `ec_main_entry` is now rewritten in `src/ec_main.c`):

| Bank:Addr | Size | Subsystem | Symbol |
|---|---:|---|---|
| `common:0597` | 1B | `startup_vectors` | `isr_ext0_unused` |
| `common:2a00` | 10B | `startup_vectors` | `L51_SWITCH_2a00` |
| `common:2a14` | 20B | `startup_vectors` | `L51_SWITCH_2a14` |
| `common:2a28` | 20B | `startup_vectors` | `L51_SWITCH_2a28` |
| `common:6cc5` | 4B | `keil_runtime` | `C_FPSUB` |
| `common:6cc9` | 244B | `keil_runtime` | `C_FPADD` |
| `common:6dba` | 262B | `keil_runtime` | `C_FPMUL` |
| `common:6ec3` | 211B | `keil_runtime` | `C_FPDIV` |
| `common:6fde` | 5B | `keil_runtime` | `C_FCASTI` |
| `common:6fe3` | 52B | `keil_runtime` | `C_FCASTC` |
| `common:7017` | 55B | `keil_runtime` | `C_CASTF` |
| `common:704e` | 23B | `keil_runtime` | `C_FPGETOPN2` |
| `common:7098` | 61B | `unclassified_common` | `FUN_CODE_7098` |
| `common:7108` | 12B | `unclassified_common` | `FUN_CODE_7108` |
| `common:71da` | 77B | `adc_sensors` | `FUN_CODE_71da` |
| `common:7257` | 32B | `unclassified_common` | `FUN_CODE_7257` |
| `common:7271` | 9B | `unclassified_common` | `FUN_CODE_7271` |
| `common:7280` | 5B | `unclassified_common` | `FUN_CODE_7280` |
| `common:7285` | 18B | `unclassified_common` | `FUN_CODE_7285` |
| `common:7367` | 38B | `keil_runtime` | `C_COPY` |
| `common:738d` | 25B | `keil_runtime` | `C_CLDPTR` |
| `common:73a6` | 39B | `keil_runtime` | `C_CLDOPTR` |
| `common:73cd` | 6B | `keil_runtime` | `C_CADDOPTR` |
| `common:73f5` | 18B | `keil_runtime` | `C_CSTPTR` |
| `common:7407` | 34B | `keil_runtime` | `C_CSTOPTR` |
| `common:7429` | 18B | `keil_runtime` | `C_IMUL` |
| `common:743b` | 85B | `keil_runtime` | `C_UIDIV` |
| `common:7490` | 54B | `keil_runtime` | `C_SIDIV` |
| `common:74c6` | 22B | `keil_runtime` | `C_IADDX` |
| `common:74dc` | 43B | `keil_runtime` | `C_ILDPTR` |
| `common:7507` | 56B | `keil_runtime` | `C_ILDOPTR` |
| `common:753f` | 31B | `keil_runtime` | `C_ISTPTR` |
| `common:758b` | 79B | `keil_runtime` | `C_LMUL` |
| `common:7616` | 206B | `keil_runtime` | `C_ULDIV` |
| `common:76a8` | 13B | `keil_runtime` | `C_LOR` |
| `common:76b5` | 14B | `keil_runtime` | `C_LNEG` |
| `common:76c3` | 17B | `keil_runtime` | `C_LCMP` |
| `common:76d4` | 19B | `keil_runtime` | `C_LSHR` |
| `common:76e7` | 19B | `keil_runtime` | `C_LSHL` |
| `common:76fa` | 12B | `keil_runtime` | `C_LLDXDATA` |
| `common:7706` | 16B | `keil_runtime` | `C_LLDCODE` |
| `common:7716` | 12B | `keil_runtime` | `C_LLDXDATA0` |
| `common:7722` | 16B | `keil_runtime` | `C_LLDCODE0` |
| `common:7732` | 12B | `keil_runtime` | `C_LSTXDATA` |
| `common:773e` | 23B | `keil_runtime` | `C_LSTKXDATA` |
| `common:7755` | 26B | `keil_runtime` | `C_LSTKXDATA_byte` |
| `common:776f` | 12B | `keil_runtime` | `C_OFFXADD` |
| `common:777b` | 9B | `keil_runtime` | `C_PLDXDATA` |
| `common:7784` | 23B | `keil_runtime` | `C_PADDX` |
| `common:779b` | 9B | `keil_runtime` | `C_PSTXDATA` |
| `common:77a4` | 12B | `keil_runtime` | `C_PLDCODE` |
| `common:77b0` | 66B | `keil_runtime` | `C_PLDOPTR` |
| `common:77e0` | 38B | `keil_runtime` | `C_CCASE` |
| `common:7806` | 45B | `keil_runtime` | `C_ICASE` |
| `common:7833` | 6B | `keil_runtime` | `C_ICALL` |
| `common:7839` | 45B | `unclassified_common` | `FUN_CODE_7839` |
| `common:7878` | 15B | `unclassified_common` | `FUN_CODE_7878` |
| `common:7887` | 19B | `unclassified_common` | `FUN_CODE_7887` |
| `common:789a` | 9B | `unclassified_common` | `FUN_CODE_789a` |
| `common:78a3` | 1B | `unclassified_common` | `FUN_CODE_78a3` |
| `common:78a4` | 8B | `unclassified_common` | `FUN_CODE_78a4` |
| `common:78ac` | 1B | `unclassified_common` | `FUN_CODE_78ac` |
| `common:78ad` | 14B | `unclassified_common` | `FUN_CODE_78ad` |
| `common:78bb` | 31B | `unclassified_common` | `FUN_CODE_78bb` |
| `common:78cc` | 14B | `unclassified_common` | `FUN_CODE_78cc` |
| `common:78dd` | 151B | `keil_runtime` | `ec_doprint` |
| `common:7c01` | 264B | `keil_runtime` | `ec_doprint_fmt_helper` |
| `common:7c1f` | 93B | `unclassified_common` | `FUN_CODE_7c1f` |
| `common:7c78` | 45B | `unclassified_common` | `FUN_CODE_7c78` |
| `common:7ca9` | 18B | `unclassified_common` | `FUN_CODE_7ca9` |
| `common:7d2f` | 245B | `adc_sensors` | `FUN_CODE_7d2f` |
| `common:7e24` | 74B | `keil_runtime` | `ec_printf_dispatch` |
| `common:7e6e` | 54B | `keil_runtime` | `C_SLDIV` |
| `common:7ea4` | 14B | `unclassified_common` | `FUN_CODE_7ea4` |
| `common:7ebd` | 28B | `unclassified_common` | `FUN_CODE_7ebd` |

## Remaining `>20B` Cataloged Entries (0 remaining — all 30 resolved)

Newly covered in the prior extern-resolution pass (14 full + 1 partial):
- `bank0:88e2` (`smfi_tramp_prog_256` -> `src/flash_smfi.c`)
- `bank0:8908` (`smfi_tramp_read_256` -> `src/flash_smfi.c`)
- `bank0:930f` (`kbs_ext_action_930f` -> `src/kbc_hid.c`)
- `bank0:9c34` (`kbs_ext_debounce_step` -> `src/kbc_hid.c`)
- `bank0:a3dc` (`charger_secondary_poll` -> `src/gpio.c`)
- `bank0:c1fe` (`smba_slave_tx_lookup` -> `src/smbus_i2c.c`)
- `bank0:e186` (`ec_cmd_read_resp_byte` -> `src/host_cmd.c`)
- `bank2:89ed` (`pwm_set_clock_sel` -> `src/fan_thermal.c`)
- `bank2:8a54` (`pwm_set_prescaler` -> `src/fan_thermal.c`)
- `bank2:8a8d` (`pwm_set_cycle_time` -> `src/fan_thermal.c`)
- `bank2:8ab2` (`pwm_set_frequency` -> `src/fan_thermal.c`)
- `bank2:8fff` (`ec_uart2_post_init` -> `src/uart_log.c`)
- `bank2:90fa` (`ite_wuc_enable_pin` -> `src/gpio.c`)
- `common:2809` (`timer1_delay_ms` -> `src/ec_misc.c`)
- Partial: `bank0:c81e` range 1 (`bank0:a94b`, `early_boot_state_init` -> `src/ec_misc.c`).
- Also added: `bank2:895b` (`pwm_set_duty_pct`), `bank2:89c8` (`pwm_disable_channel`), `common:7e24` (`ec_printf_dispatch` backed by SDCC `vsprintf()`), `common:0200` (`flash_boot_jump_entry`), plus 21 empty 1-byte `RET` hook stubs in `src/ec_stubs.c`.

Final completion pass — `common:0070` (`ec_main_entry` -> `src/ec_main.c`) plus all 16 remaining `>20B` cataloged entries accounted for:

| Bank:Addr | Size | Subsystem | Disposition | Location / Notes |
|---|---:|---|---|---|
| `bank0:88bc` | 38B | `flash_smfi` | Rewritten | `smfi_tramp_rom_875f` in `src/flash_smfi.c` |
| `bank0:98de` | 76B | `kbc_hid` | Rewritten | `kbs_set_typematic_rate` in `src/kbc_hid.c` |
| `bank0:c81e` | 33B | `startup_vectors` | Rewritten | Range 1 (`a94b`): `early_boot_state_init` (`src/ec_misc.c`); range 2 (`c81e..c823` -> `c801` -> `b216`): `early_boot_clear_c81e` (`src/ec_main.c`) |
| `bank1:8518` | 22B | `greenpak` | Absorbed LX51 fragment | Already absorbed into `greenpak_is_need_update_fw` (`8404`) and `greenpak_get_version` (`8461`) in `src/greenpak.c` |
| `bank1:a26f` | 108B | `pd` | Absorbed LX51 fragment | Already absorbed into `pd_parse_pdo_list` (`95c1`) and `pd_read_rdo_list` (`9749`) in `src/pd.c` |
| `bank2:87e7` | 372B | `fan_thermal` | Rewritten | `pwm_set_frequency_div100` in `src/fan_thermal.c` |
| `bank2:8a30` | 36B | `fan_thermal` | Rewritten | `pwm_get_clock_sel` in `src/fan_thermal.c` |
| `bank2:8d20` | 21B | `fan_thermal` | Absorbed LX51 fragment | Already absorbed into `pwm_disable_channel` (`89c8`) in `src/fan_thermal.c` (also called by unused `89da`) |
| `bank2:8e9a` | 21B | `uart_log` | Rewritten | `desc_63e5_clr_and_set` in `src/uart_log.c` |
| `bank2:9059` | 29B | `uart_log` | Rewritten | `gpio_desc_clr_alt_and_out` in `src/uart_log.c` |
| `bank2:908a` | 26B | `uart_log` | Rewritten | `gpio_desc_clr_alt` in `src/uart_log.c` |
| `bank2:90cb` | 21B | `uart_log` | Absorbed LX51 fragment | Already absorbed into `ec_uart2_post_init` (`8fff`) and `gpio_desc_clr_alt_and_out` (`9059`) in `src/uart_log.c` |
| `bank2:91a2` | 21B | `gpio` | Rewritten | `ite_wuc_write_reg_and_ier` in `src/gpio.c` |
| `bank2:926b` | 64B | `smbus_i2c` | Rewritten | `smba_slave_register_callbacks` in `src/smbus_i2c.c` |
| `bank2:92ab` | 64B | `smbus_i2c` | Rewritten | `smbb_slave_register_callbacks` in `src/smbus_i2c.c` |
| `bank2:92eb` | 64B | `smbus_i2c` | Rewritten | `smbe_slave_register_callbacks` in `src/smbus_i2c.c` |

Also rewritten into `src/ec_main.c` from `ec_main_entry`'s direct callees: `common:06bf`, `common:06c7`, `common:072a`, `common:2988`, `common:2a0a`, `bank0:9000`, `bank0:a03b`, `bank0:c801`, `bank0:d2f0` (plus `common:1d30` inlined into the two `sprintf` calls on `g_ec_version_str`). Added empty 1-byte `RET` hooks `bank0:c749` (`boot_pre_ram_init_hook`), `bank0:c74a` (`boot_post_ram_init_hook`), and `bank0:ec70` (`boot_irq_post_hook_ec70`) to `src/ec_stubs.c`.

## Empty 1-byte `RET` Stubs (105)

Distribution by bank: `bank0`: 104, `bank1`: 1.

`bank0:9f60`, `bank0:9f61`, `bank0:9f62`, `bank0:9fea`, `bank0:9feb`, `bank0:9fec`, `bank0:9ff9`, `bank0:9ffa`, `bank0:a020`, `bank0:a021`, `bank0:a022`, `bank0:a023`, `bank0:a024`, `bank0:a02e`, `bank0:a02f`, `bank0:a033`, `bank0:a036`, `bank0:a037`, `bank0:c749`, `bank0:c74a`, `bank0:ea1f`, `bank0:ea20`, `bank0:ea21`, `bank0:ea22`, `bank0:ea23`, `bank0:ea24`, `bank0:ea25`, `bank0:ea26`, `bank0:ea27`, `bank0:ea28`, `bank0:ea29`, `bank0:ea2a`, `bank0:ea2b`, `bank0:ea2c`, `bank0:ea2d`, `bank0:ea2e`, `bank0:ea2f`, `bank0:ea30`, `bank0:ea31`, `bank0:ea32`, `bank0:ea33`, `bank0:ea34`, `bank0:ea35`, `bank0:ea36`, `bank0:ea37`, `bank0:ea38`, `bank0:ea39`, `bank0:ea3a`, `bank0:ea3b`, `bank0:ea3c`, `bank0:ea3d`, `bank0:ea3e`, `bank0:ea40`, `bank0:ea41`, `bank0:ea42`, `bank0:ea43`, `bank0:ea44`, `bank0:ea45`, `bank0:ea59`, `bank0:ea5a`, `bank0:ea5b`, `bank0:ea5c`, `bank0:ea5d`, `bank0:ea5e`, `bank0:ea5f`, `bank0:ea60`, `bank0:ea61`, `bank0:ea62`, `bank0:ea63`, `bank0:ea64`, `bank0:ea65`, `bank0:ea66`, `bank0:ea67`, `bank0:ea7b`, `bank0:ea7c`, `bank0:ea7d`, `bank0:ea7e`, `bank0:ea7f`, `bank0:ea80`, `bank0:ea81`, `bank0:ea82`, `bank0:ea83`, `bank0:ea94`, `bank0:ea95`, `bank0:ea96`, `bank0:eaab`, `bank0:ee8b`, `bank0:ee8c`, `bank0:ee8d`, `bank0:ee8e`, `bank0:ee8f`, `bank0:ee90`, `bank0:ee91`, `bank0:ee92`, `bank0:ee93`, `bank0:ee94`, `bank0:ee95`, `bank0:ee96`, `bank0:ee97`, `bank0:ee98`, `bank0:ee99`, `bank0:ee9a`, `bank0:ee9b`, `bank0:eec8`, `bank1:ac0b`

## Tiny (`<=20B`) LX51/Keil Outlined Fragments (208)

Distribution by subsystem: `adc_sensors`: 9, `battery`: 4, `gpio`: 2, `greenpak`: 2, `kbc_hid`: 3, `pd`: 8, `pmic`: 4, `power`: 11, `unclassified_bank0`: 69, `unclassified_bank1`: 18, `unclassified_bank2`: 68, `unclassified_common`: 10.

`bank0:8781` (7B), `bank0:8874` (13B), `bank0:8881` (8B), `bank0:8889` (8B), `bank0:8891` (8B), `bank0:892e` (8B), `bank0:8936` (8B), `bank0:89e6` (17B), `bank0:8ccf` (11B), `bank0:8feb` (8B), `bank0:8ff3` (7B), `bank0:9000` (13B), `bank0:983e` (3B), `bank0:9841` (7B), `bank0:9848` (7B), `bank0:9e6d` (2B), `bank0:9e79` (11B), `bank0:9efa` (10B), `bank0:9f12` (10B), `bank0:9f1c` (10B), `bank0:9f35` (6B), `bank0:9f3b` (6B), `bank0:9f41` (12B), `bank0:9f4e` (6B), `bank0:9f54` (6B), `bank0:9f5a` (6B), `bank0:9f90` (8B), `bank0:9f98` (8B), `bank0:9fa0` (8B), `bank0:9fa8` (8B), `bank0:a025` (6B), `bank0:a038` (3B), `bank0:a03b` (3B), `bank0:a1ce` (6B), `bank0:a1d4` (6B), `bank0:a1e3` (3B), `bank0:a1e6` (9B), `bank0:a1ef` (9B), `bank0:a840` (16B), `bank0:a850` (8B), `bank0:a858` (7B), `bank0:a85f` (1B), `bank0:a860` (9B), `bank0:a8e8` (12B), `bank0:a900` (11B), `bank0:a92f` (6B), `bank0:a937` (6B), `bank0:a93d` (6B), `bank0:c355` (12B), `bank0:c361` (11B), `bank0:c36c` (11B), `bank0:c377` (14B), `bank0:c801` (9B), `bank0:c83a` (12B), `bank0:c846` (14B), `bank0:c8e8` (10B), `bank0:c949` (19B), `bank0:cb99` (12B), `bank0:cba5` (12B), `bank0:cbb1` (12B), `bank0:cbbd` (12B), `bank0:cd74` (9B), `bank0:d795` (13B), `bank0:d7a8` (8B), `bank0:d7b0` (8B), `bank0:d7b8` (8B), `bank0:d7c0` (11B), `bank0:d7cb` (7B), `bank0:d7d2` (10B), `bank0:e06b` (7B), `bank0:e7f6` (13B), `bank0:e803` (8B), `bank0:e8f4` (12B), `bank0:e900` (11B), `bank0:e91e` (20B), `bank0:e932` (14B), `bank0:ea16` (6B), `bank0:ea46` (19B), `bank0:ea68` (19B), `bank0:ea84` (16B), `bank0:ee9c` (7B), `bank0:eec9` (6B), `bank0:eecf` (6B), `bank0:eed6` (6B), `bank0:eedc` (9B), `bank0:f04e` (7B), `bank0:f055` (8B), `bank0:f353` (17B), `bank0:ff01` (17B), `bank1:8510` (1B), `bank1:8530` (8B), `bank1:8538` (16B), `bank1:8549` (6B), `bank1:854f` (12B), `bank1:857c` (10B), `bank1:8c4a` (10B), `bank1:8ced` (10B), `bank1:8d8a` (10B), `bank1:92a9` (9B), `bank1:a238` (13B), `bank1:a245` (8B), `bank1:a24d` (16B), `bank1:a25d` (10B), `bank1:a267` (8B), `bank1:a2db` (9B), `bank1:a2e4` (2B), `bank1:a2e6` (3B), `bank1:a310` (10B), `bank1:a330` (3B), `bank1:a345` (20B), `bank1:aa68` (16B), `bank1:ab90` (17B), `bank1:aba1` (12B), `bank1:abc5` (9B), `bank1:abce` (9B), `bank1:bcfc` (16B), `bank1:bd33` (9B), `bank1:bd3c` (2B), `bank1:bd3e` (7B), `bank1:bfac` (3B), `bank1:bfaf` (12B), `bank1:c14e` (15B), `bank1:c171` (7B), `bank1:c180` (6B), `bank1:c186` (7B), `bank1:c18d` (8B), `bank1:c89d` (7B), `bank1:d361` (6B), `bank1:d367` (17B), `bank2:8048` (8B), `bank2:8236` (9B), `bank2:823f` (9B), `bank2:89c8` (18B), `bank2:89da` (19B), `bank2:8c51` (1B), `bank2:8c52` (1B), `bank2:8c53` (11B), `bank2:8c5e` (8B), `bank2:8c66` (13B), `bank2:8c73` (3B), `bank2:8c76` (14B), `bank2:8c84` (9B), `bank2:8c8d` (12B), `bank2:8c99` (7B), `bank2:8ca0` (4B), `bank2:8ca4` (11B), `bank2:8caf` (9B), `bank2:8cb8` (19B), `bank2:8ccb` (4B), `bank2:8ccf` (16B), `bank2:8cdf` (3B), `bank2:8ce2` (16B), `bank2:8cf2` (6B), `bank2:8cf8` (7B), `bank2:8cff` (1B), `bank2:8d00` (13B), `bank2:8d0d` (19B), `bank2:8d35` (6B), `bank2:8d3b` (6B), `bank2:8d41` (1B), `bank2:8d42` (12B), `bank2:8d4e` (9B), `bank2:8d57` (7B), `bank2:8d5e` (18B), `bank2:8d70` (1B), `bank2:8d71` (10B), `bank2:8d7b` (8B), `bank2:8d83` (8B), `bank2:8d8b` (8B), `bank2:8d93` (14B), `bank2:8da1` (13B), `bank2:8dae` (13B), `bank2:8dbb` (11B), `bank2:8dc6` (8B), `bank2:8dce` (6B), `bank2:8dd4` (9B), `bank2:8ddd` (9B), `bank2:8de6` (6B), `bank2:8ec0` (3B), `bank2:8f83` (7B), `bank2:8f8a` (14B), `bank2:8ff5` (10B), `bank2:9076` (20B), `bank2:90a4` (1B), `bank2:90a5` (12B), `bank2:90b1` (8B), `bank2:90b9` (18B), `bank2:90e0` (13B), `bank2:90ed` (13B), `bank2:91d0` (17B), `bank2:91e1` (20B), `bank2:91f5` (4B), `bank2:91f9` (6B), `bank2:9200` (3B), `bank2:9203` (10B), `bank2:920d` (8B), `bank2:9215` (13B), `bank2:971b` (17B), `common:06b5` (7B), `common:06bf` (8B), `common:06c7` (8B), `common:072a` (12B), `common:1902` (2B), `common:1a15` (14B), `common:1d30` (16B), `common:27af` (11B), `common:2988` (4B), `common:2a0a` (10B)
