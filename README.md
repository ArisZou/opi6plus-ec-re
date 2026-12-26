# opi6plus-ec-re

Clean, human-readable C rewrite of the Orange Pi 6 Plus ITE IT5570 8051 Embedded Controller (EC) firmware (`ec_fw.bin`, V1.13, 128 KiB / 4x 32 KiB banks), targeting **SDCC 4.6.0**.

> **Status:** All 18 modules (including the real `ec_main_entry` reset/startup entry point and `ec_stubs.c` hook stubs) are rewritten (15,381 lines of C, compiling to `.rel` object files with 0 errors and 0 warnings at 100% Tier 1–3 cleanliness, 0 remaining substantive `>20B` functions, and 0 undefined externs). This repository is currently for **reverse engineering, auditing, and documentation**—it is **not** a linked, flashable drop-in replacement binary.

## What's Inside

- `src/` — Rewritten C implementations across 18 modules + `keil_runtime_notes.md`:
  - `ec_main.c` — Reset startup, Keil `?C_INITSEG` unpack loop, board-ID/PD boot init, and main superloop (`common:0070`)
  - `ec_stubs.c` — Dedicated definitions for verified empty 1-byte `RET` hook stubs referenced across modules
  - `fan_thermal.c` — PWM fan control, tach RPM calculation, thermal hysteresis, and T-state table
  - `power.c` — Power sequencing, S0/Sx state machine, reset, and backup registers
  - `timers.c` — Hardware Timer 0/1/2 ISRs, software timers, and ETWD watchdog
  - `uart_log.c` — UART2 logging ring buffer and ITE SSPI/UART1 helpers
  - `intc_gctrl.c` — INTC/WUC interrupt handlers, GCTRL/EC2I, and power-down entry
  - `host_cmd.c` — Host command protocol dispatcher and sanity command handlers
  - `flash_smfi.c` — SMFI indirect SPI flash operations, HRAM windowing, and mirror control
  - `gpio.c` — Port polling, `OS_RGPIO`/`OS_WGPIO`, and PCA9535 I2C IO expander
  - `kbc_hid.c` — Scancode FIFO, KBS matrix scan/debounce, hotkeys, and PS/2 ISRs
  - `smbus_i2c.c` — Multi-channel SMBus/I2C master/slave engines and PEC CRC-8
  - `pmic.c` — RT5475 PMIC1/2/3 config/dump, Renesas I2C helpers, and CSU power telemetry
  - `battery.c` — Smart battery SMBus accessors, charge mode, and SCM3218 ALS sensor
  - `pd.c` — Realtek RTS54xx USB-C PD controller (PDO/RDO parsing, role/path switching, FW update)
  - `greenpak.c` — GreenPAK NVM/firmware update helpers
  - `adc_sensors.c` — ADC channel init/reads, NTC temp calculation, and TSL ALS driver
  - `ec_misc.c` — Early init, RAM zeroing, SPI ROM-dispatch wrappers, and backup flash helpers
- `include/` — Shared headers (`sdcc_compat.h`, `it5570_mmio.h`, `ec_globals.h`, `ec_funcs.h`, `c_initseg.h`)
- `tools/` — Verification (`verify.py`), cleanliness tracking (`progress.py`), function/layout metadata, and toolchain config
- `Makefile` — SDCC 4.6.0 build rules

## Building

Requires **SDCC 4.6.0** (`sdcc`, `sdas8051`, `sdld`).

~~~bash
make clean-build
make compile-c
~~~

To check Tier 1–3 cleanliness across `src/*.c`:

~~~bash
python3 tools/progress.py
~~~

## Legal / Firmware Blobs

No proprietary firmware binaries (`ec_fw.bin`), vendor ROM dumps, Ghidra project databases, or generated disassembly splits (`asm/`, `out/`, `clean_out/`) are included in this repository. To run local verification or regenerate disassembly splits, supply your own dumped `ec_fw.bin` (V1.13).

## License

GNU General Public License v3.0 — see `LICENSE` for details.
