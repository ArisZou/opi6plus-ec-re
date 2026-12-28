# opi6plus-ec-re

Clean, human-readable C rewrite of the Orange Pi 6 Plus ITE IT5570E 8051 Embedded Controller (EC) firmware (`ec_fw.bin`, V1.13, 128 KiB / 4x 32 KiB banks), targeting **SDCC 4.6.0**.

> **Status:** All 20 C modules plus `src/ite_bank.asm` build and link cleanly (`make link`) into a 128 KiB (`131,072`-byte) 4-bank IT5570E firmware image (`build/ec_fw_sdcc.bin`) with 0 errors, 0 warnings, 100% Tier 1–3 cleanliness, 0 hardcoded vendor ROM addresses, 0 unbanked cross-bank call/data violations, a validated IVT (`0x0000..0x003F`) + 48-byte ITE mirror header (`0x0040..0x006F`), statically verified `--stack-auto` stack safety (`151 B / 208 B` SSEG, `57 B` margin via `make check-stack`), and passing `ucsim_51` boot + unit regression checks (**480/480** assertions across 17 suites via `make test-sim`). All **20 of 20 C modules** plus `src/ite_bank.asm`, `include/c_initseg.h`, and `include/ec_globals.h` have been audited line-by-line against `ec_fw.bin` (bank usage: `COMMON` 68.9%, `BANK0` 85.6%, `BANK1` 93.2%, `BANK2` 91.5%; 36 confirmed stock vendor quirks preserved 1:1 and tracked in `VENDOR_BUGS.md`).
>
> **HARDWARE WARNING:** `build/ec_fw_sdcc.bin` has **NOT yet been tested on real Orange Pi 6 Plus / IT5570E silicon**. Flashing untested EC firmware can brick the board (including power sequencing, charging, and host communication). **Always keep an external SPI flasher and a verified backup dump of your full 8 MB SPI flash / stock `ec_fw.bin` on hand for recovery**, and note that internal SPI flash self-update / backup-flash write paths (`SCAR0` RAM-mirrored execution) and runtime timing still require bring-up verification on hardware.
>

## What's Inside

- `src/` — Rewritten C implementations across 20 modules, IT5570E bank-switching assembly, and runtime notes (`keil_runtime_notes.md`):
  - `ite_bank.asm` — IT5570E `P1[2:0]` hardware bank-switching trampolines (`__sdcc_banked_call` / `_ret` / `_jump`) and 48-byte ITE mirror header (`0x0040..0x006F`)
  - `ec_main.c` — Reset startup (`ec_main_entry`), warm-boot re-entry (`ec_warm_boot_entry`), XDATA defaults init, board-ID/PD boot init, and main superloop
  - `ec_globals.c` — SDCC-allocated software globals relocated out of fixed 8051 IRAM (`__data` / `__xdata`)
  - `ec_rom_tables.c` — Shared COMMON `const __code` lookup tables (power state labels, SMBus descriptors, ADC descriptors, KBS keymaps)
  - `ec_stubs.c` — Verified empty 1-byte `RET` hook stubs referenced across modules
  - `ec_misc.c` — Early init, RAM zeroing, warm-boot jump helper, SMFI trampoline wrapper, and backup flash helpers
  - `intc_gctrl.c` — INTC/WUC interrupt dispatcher (`isr_ext1_intc` switch over all 39 active IVECT slots), GCTRL/EC2I, and power-down entry
  - `power.c` — Power sequencing (AC/DC/G3→S0 enum+switch tables), S0/Sx state machine, reset, and backup registers
  - `timers.c` — Hardware Timer 0/1/2 ISRs, software timers, and ETWD watchdog
  - `uart_log.c` — UART2 logging ring buffer, lean Keil-compatible formatter (`ec_vformat` / `ec_log_printf` supporting `%bx`/`%bd` without SDCC `stdio`), and ITE SSPI/UART1 helpers
  - `smbus_i2c.c` — Multi-channel SMBus/I2C master/slave engines and PEC CRC-8 *(BANK0)*
  - `pd.c` — Realtek RTS54xx USB-C PD controller (PDO/RDO parsing, role/path switching, FW update) *(BANK0)*
  - `greenpak.c` — GreenPAK NVM/firmware update helpers *(BANK0)*
  - `gpio.c` — Port polling, `OS_RGPIO`/`OS_WGPIO`, power-stage checks, and PCA9535 I2C IO expander *(BANK1)*
  - `kbc_hid.c` — Scancode FIFO, KBS matrix scan/debounce, hotkeys, and PS/2 ISRs *(BANK1)*
  - `host_cmd.c` — Host command protocol dispatcher and sanity command handlers *(BANK1)*
  - `pmic.c` — RT5475 PMIC1/2/3 config/dump, Renesas I2C helpers, and CSU power telemetry *(BANK2)*
  - `fan_thermal.c` — PWM fan control, tach RPM calculation, thermal hysteresis, and T-state table *(BANK2)*
  - `flash_smfi.c` — SMFI indirect SPI flash operations, HRAM windowing, mirror control, and `smfi_rom_op_dispatch` *(BANK2)*
  - `battery.c` — Smart battery SMBus accessors, charge mode, and SCM3218 ALS sensor *(BANK2)*
  - `adc_sensors.c` — ADC channel init/reads, NTC temp calculation, and TSL ALS driver *(BANK2)*
- `include/` — Shared headers (`sdcc_compat.h`, `it5570_mmio.h`, `ec_globals.h`, `ec_funcs.h`, `c_initseg.h`)
- `Makefile` — SDCC 4.6.0 4-bank build, link, and stack-audit rules (`COMMON`, `BANK0`, `BANK1`, `BANK2`)
- `tools/` — Banked IHX packer/validator (`ihx2ecbin.py`), automated `ucsim_51` boot & unit test harness (`sim_test.py`), static stack analyzer (`stack_audit.py`), oracle verifier (`verify.py`), cleanliness tracker (`progress.py`), and function/layout metadata
- `VENDOR_BUGS.md` — Tracker of 36 confirmed stock `ec_fw.bin` bugs/quirks preserved 1:1 during the audit (plus deferred hardware bring-up notes)

## Building & Testing

Requires **SDCC 4.6.0** (`sdcc`, `sdas8051`, `sdld`) and **Python 3**. Running the automated simulation suite also requires **`ucsim_51`** (bundled with SDCC).

~~~bash
make clean-build
make link
make check-stack
make test-sim
~~~

- `make link` compiles all 20 C modules with per-bank `--codeseg`/`--constseg` placement, assembles `src/ite_bank.asm`, links `build/ec_fw_sdcc.ihx` via `sdld` (`-Wl-r`), and packs/validates the 128 KiB banked image `build/ec_fw_sdcc.bin` using `tools/ihx2ecbin.py`.
- `make check-stack` runs `tools/stack_audit.py` across `build/*.asm` and `build/ec_fw_sdcc.mem`, reporting the top main-thread call chains, ISR-reachable functions, and worst-case `main + worst_isr` stack depth against `SSEG` (fails if safety margin `< 32 B`).
- `make test-sim` runs `tools/sim_test.py` under `ucsim_51` to verify the boot smoke test and unit regression suites (currently 480 assertions across 17 suites).

To compile object files only, check Tier 1–3 cleanliness across `src/*.c`, or verify the stock oracle binary (if you supply your own `ec_fw.bin`):

~~~bash
make compile-c
python3 tools/progress.py
python3 tools/verify.py --check-oracle
~~~

## Legal / Firmware Blobs

No proprietary firmware binaries (`ec_fw.bin`), vendor ROM dumps, Ghidra project databases, or generated disassembly splits (`asm/`, `out/`, `clean_out/`) are included in this repository. To run local verification or regenerate disassembly splits, supply your own dumped `ec_fw.bin` (V1.13).

## License

GNU General Public License v3.0 — see `LICENSE` for details.
