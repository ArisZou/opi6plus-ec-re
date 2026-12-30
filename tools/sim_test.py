#!/usr/bin/env python3
"""Automated headless ucsim_51 (8052) simulation & unit test harness.

Runs with Python 3 stdlib + /usr/bin/ucsim_51 (no external dependencies):
  1. Full-firmware boot smoke test on build/ec_fw_sdcc.ihx:
       - Parses symbol addresses dynamically from build/ec_fw_sdcc.map.
       - Verifies reset reaches _main, _ec_main_entry, and _ec_warm_boot_entry.
       - Asserts SP == __start__stack + 1 at each entry point.
       - Verifies ec_init_xdata_defaults() unpacked key XRAM defaults
         (g_ec_version_str, g_pwr_state_prev, g_pwr_reason_names, fan/LED
         defaults, g_pd_pdo_*, g_ext_flash_hdr_addr, g_pvt_temp_cached,
         g_os_wgpio_allowlist, and PMIC init table bounds).
       - Traces cold boot until the first banked call (__sdcc_banked_call),
         reporting the exact target symbol where flat 8052 simulation stops.
  2. Standalone SDCC-compiled 8052 unit test suites under build/sim_tests/:
       - ec_vformat (src/uart_log.c): %bx, %bd, %C, %.2f, %dmV, ROM 0x5690,
         fallback '%', and buffer-truncation edge cases.
       - pwm_solve_and_apply (src/fan_thermal.c): both clock bases (3276800UL
         in 0.01 Hz via pwm_set_frequency and 9200000UL in Hz via
         pwm_set_frequency_div100), verifying return values and all IT5570E
         PWM registers (CTR, CPRS_LO/HI, PCFSR, PCSSG, CLK_GATE).
       - adc_read_temp_channel (src/adc_sensors.c): raw=0 (-inf), raw=1 (div0),
         raw>=2 (NaN), and fan_control_update()'s IEEE-754 exponent-bit guard
         ((fbits & 0x7f800000UL) == 0x7f800000UL).
       - ite_bank (src/ite_bank.asm): __sdcc_banked_call, __sdcc_banked_ret,
         and __sdcc_banked_jump checks for P1[2:0] switching, P1[7:3]
         preservation, EA=0/EA=1 preservation, nested calls, and full
         register/CY/SP integrity.
       - power (src/power.c): log_ac_dc_status, dc_power_on_check,
         check_power_on_reason, ec_power_state_handler (SD/G3/G3PP/S0,
         G3 resume gating, OS_Resume/OS_Suspend), power_seq_sx_to_s0 hold
         reset polarity, cix_function_init, led_blink_update LE bit-6 check,
         ec_reset BE delay, and ec_read/write_backup_reg BE flash layout.
       - intc_gctrl (src/intc_gctrl.c + src/ite_bank.asm): ite_intc_init,
         gctrl_save_and_clear_rsts, WUC edge/clear handlers, INTC W1C vs RMW,
         and real hardware INT1 ISR register/P1[2:0]/SP preservation across
         unbanked and __sdcc_banked_call handlers.
       - wuc_enable (src/gpio.c): ite_wuc_enable_pin WUBEMR null-pointer guard,
         edge_mode/intc_en polarity, direct W1C ISR clear, and IER enable.
       - timers (src/timers.c + src/ec_misc.c): Timer 0/1/2 init/reload/stop,
         real hardware TF0/TF1/TF2 ISRs, timer1_delay_ms 1ms reload timing,
         sw_timer_* expiry/reload/cancel boundaries, ite_etwd_watchdog_init &
         ite_etwd_ext_timer1_init math/boundaries, and busy_wait_nop_loops
         (0, 1, 10, 50) cycle scaling.
       - pmic (src/pmic.c): rRenByte/wRenByte framing & 0xe3 NACK-as-success
         polarity, rPMIC*/wPMIC* channels/stack-auto pointer safety/0x52 log
         suppression/failure preservation, pmic1/2_rmw_bits (0x9487 vs 0x947f),
         pmic2_set_rail_volt/en scaling & masks, pmic_compare_table_log copy &
         log order, update_i2c1/2/3 cfg_tbl.reg + reg 0x43 0xbf mask + GPDRM,
         wPMIC*_byte 4-attempt retry loop, wCsuPM/rCsuPM BE/LE + 0x08 addr,
         wPM_reg float encoding, and CheckPMICVersion/check_board_id_sku.
       - host_cmd (src/host_cmd.c): framing/magic/proto/checksum validation,
         BE resp_len & ec_cmd_read_resp_byte bounds, caps[6..7], BE multi-byte
         serialization across 0x0020/21/32/55/0600/0601/3e07/3e0c/3e0d/3e14,
         0x3e10 dynamic PD chunk length, ACPI S0/STR/SD gating & logs, EC
         mirror >100 tick boundary, sanity_cmd_dump_gpio_port() GPCR/GPDR
         outputs, PMC2 W1C ISR, and KBS event-type staging.
       - battery (src/battery.c): SMBus LE word parsing, failed-read buffer
         preservation (rBatReg/rSCM3218_word), static info cycle capture &
         ROM 0x5ae7 %mV string, bat_quit_low_power_mode retry preservation,
         bat_poll_status_and_protect LE FULLY_CHARGED/DISCHARGING flags,
         RSOC <=95 hysteresis, DC-vs-AC low-SOC shutdown polarity, SCM3218
         rSCM3218_reg (ID + 0..7) & >0x8000 ALS threshold, and charge mode.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

ROOT_DIR = Path(__file__).resolve().parent.parent
BUILD_DIR = ROOT_DIR / "build"
SIM_TEST_DIR = BUILD_DIR / "sim_tests"
FW_IHX = BUILD_DIR / "ec_fw_sdcc.ihx"
FW_MAP = BUILD_DIR / "ec_fw_sdcc.map"

SDCC_BIN = os.environ.get("SDCC", "sdcc")
SDAS_BIN = os.environ.get("SDAS", "sdas8051")
UCSIM_BIN = os.environ.get("UCSIM", "ucsim_51")

SDCC_UNIT_CFLAGS = [
    "-mmcs51",
    "--model-large",
    "--stack-auto",
    "--norestartseqatomics",
    "--std-c99",
    "--opt-code-size",
    f"-I{ROOT_DIR / 'include'}",
    "-DBANKED=",
]

SDCC_UNIT_LDFLAGS = [
    "-mmcs51",
    "--model-large",
    "--stack-auto",
    "--xram-loc", "0x0200",
    "--xram-size", "0x0e00",
]

# Telemetry window in upper XRAM (above XSEG 0x0200..0x0FFF, MMIO 0x1000..0x2FFF,
# and EC globals 0x8000..0x97FF).
SIM_TELEM_BASE = 0xDF00
SIM_LOG_BASE = 0xE000
SIM_LOG_MAX = 0x1000  # 4096 bytes
SIM_MAGIC_HI = 0xA5
SIM_MAGIC_LO = 0x5A


# ---------------------------------------------------------------------------
# Map parsing and ucsim_51 helpers
# ---------------------------------------------------------------------------

def parse_map_file(map_path: Path) -> Dict[str, int]:
    """Parse SDCC/sdld .map file and return {symbol_name: address}."""
    if not map_path.is_file():
        raise FileNotFoundError(f"Map file not found: {map_path}")
    syms: Dict[str, int] = {}
    with map_path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            # Matches both:
            #   "C:   00000556  _main                              ec_main"
            #   "     00000030  __start__stack                     ec_main"
            m = re.match(r"^\s*(?:C:\s+)?([0-9A-Fa-f]{8})\s+([A-Za-z_][A-Za-z0-9_$]*)\b", line)
            if m:
                addr = int(m.group(1), 16)
                name = m.group(2)
                syms[name] = addr
    return syms


def run_ucsim(ihx_path: Path, commands: List[str], timeout: float = 15.0) -> str:
    """Run ucsim_51 -t 8052 -q headlessly with the given command script."""
    script = "\n".join(commands) + "\nquit\n"
    try:
        proc = subprocess.run(
            [UCSIM_BIN, "-t", "8052", "-q", str(ihx_path)],
            input=script,
            text=True,
            capture_output=True,
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        out = exc.stdout.decode("utf-8", errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
        raise RuntimeError(f"ucsim_51 timed out after {timeout:.1f}s on {ihx_path}\n{out[-800:]}") from exc

    if proc.returncode != 0:
        raise RuntimeError(
            f"ucsim_51 exited with code {proc.returncode} on {ihx_path}\n"
            f"STDERR: {proc.stderr}\nSTDOUT: {proc.stdout[-800:]}"
        )
    return proc.stdout


def parse_stops_and_regs(output: str) -> List[Dict[str, int]]:
    """Extract ordered stop snapshots (PC, SP, R0..R7) from ucsim_51 output."""
    stops: List[Dict[str, int]] = []
    # Each "Stop at 0xXXXXXX: ..." block prints R0..R7 and SP 0xXX immediately after.
    stop_pattern = re.compile(
        r"Stop at 0x([0-9A-Fa-f]+):.*?"
        r"R0 R1 R2 R3 R4 R5 R6 R7\s+"
        r"([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+"
        r"([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2}).*?"
        r"SP\s+0x([0-9A-Fa-f]{2})\b",
        re.DOTALL,
    )
    for m in stop_pattern.finditer(output):
        stops.append({
            "pc": int(m.group(1), 16),
            "r0": int(m.group(2), 16),
            "r1": int(m.group(3), 16),
            "r2": int(m.group(4), 16),
            "r3": int(m.group(5), 16),
            "r4": int(m.group(6), 16),
            "r5": int(m.group(7), 16),
            "r6": int(m.group(8), 16),
            "r7": int(m.group(9), 16),
            "sp": int(m.group(10), 16),
        })
    return stops


def parse_xram_dump(output: str, start_addr: int, length: int) -> bytes:
    """Parse `dump xram 0xSTART 0xEND` hex bytes from ucsim_51 output."""
    mem: Dict[int, int] = {}
    end_addr = start_addr + length - 1
    for line in output.splitlines():
        # ucsim_51 dump lines show 0xXXXX followed by wide spacing (10+ spaces)
        # and up to 8 hex bytes before the ASCII gutter. Avoid matching echoed
        # command prefixes that may be interleaved right before 0xXXXX.
        m = re.search(r"0x([0-9A-Fa-f]{4,6})\s{4,}((?:[0-9a-fA-F]{2}\s+){1,8})", line)
        if not m:
            continue
        base = int(m.group(1), 16)
        if base < (start_addr - 7) or base > end_addr:
            continue
        byte_strs = m.group(2).split()
        for idx, bstr in enumerate(byte_strs):
            mem[base + idx] = int(bstr, 16)

    missing = [a for a in range(start_addr, start_addr + length) if a not in mem]
    if missing:
        raise RuntimeError(
            f"Incomplete XRAM dump for 0x{start_addr:04x}..0x{end_addr:04x}: "
            f"missing {len(missing)} byte(s), first=0x{missing[0]:04x}"
        )
    return bytes(mem[a] for a in range(start_addr, start_addr + length))


# ---------------------------------------------------------------------------
# Suite 0: Full firmware reset/boot smoke test
# ---------------------------------------------------------------------------

def test_firmware_boot(timeout: float = 15.0) -> Tuple[bool, List[str]]:
    """Run build/ec_fw_sdcc.ihx from reset and verify startup invariants."""
    notes: List[str] = []
    if not FW_IHX.is_file() or not FW_MAP.is_file():
        return False, [f"Missing {FW_IHX} or {FW_MAP}; run `make link` first."]

    syms = parse_map_file(FW_MAP)
    required = ["__start__stack", "_main", "_ec_main_entry", "_ec_warm_boot_entry", "__sdcc_banked_call"]
    for name in required:
        if name not in syms:
            return False, [f"Required symbol `{name}` missing from {FW_MAP}"]

    stack_start = syms["__start__stack"]
    expected_sp = stack_start + 1
    addr_main = syms["_main"]
    addr_entry = syms["_ec_main_entry"]
    addr_warm = syms["_ec_warm_boot_entry"]
    addr_bank = syms["__sdcc_banked_call"]

    # Build reverse lookup for banked symbols to identify first banked call target.
    rev_syms: Dict[int, str] = {addr: name for name, addr in syms.items()}

    cmds = [
        f"break 0x{addr_main:04x}",
        f"break 0x{addr_entry:04x}",
        f"break 0x{addr_warm:04x}",
        f"break 0x{addr_bank:04x}",
        "run",                         # stop 0: _main
        "run",                         # stop 1: _ec_main_entry
        "run",                         # stop 2: _ec_warm_boot_entry
        "dump xram 0x9109 0x9606",     # full ec_init_xdata_defaults() span
        "run",                         # stop 3: first __sdcc_banked_call
    ]
    out = run_ucsim(FW_IHX, cmds, timeout=timeout)
    stops = parse_stops_and_regs(out)

    if len(stops) < 3:
        return False, [f"Expected >= 3 breakpoint stops (_main, _ec_main_entry, _ec_warm_boot_entry), got {len(stops)}"]

    checks = [
        ("_main", addr_main, stops[0]),
        ("_ec_main_entry", addr_entry, stops[1]),
        ("_ec_warm_boot_entry", addr_warm, stops[2]),
    ]
    ok = True
    for label, exp_pc, snap in checks:
        pc_ok = (snap["pc"] == exp_pc)
        sp_ok = (snap["sp"] == expected_sp)
        status = "PASS" if (pc_ok and sp_ok) else "FAIL"
        if not (pc_ok and sp_ok):
            ok = False
        notes.append(
            f"  [{status}] {label:<20s} PC=0x{snap['pc']:04x} (exp 0x{exp_pc:04x}), "
            f"SP=0x{snap['sp']:02x} (exp __start__stack+1 = 0x{expected_sp:02x})"
        )

    # Verify ec_init_xdata_defaults() unpacked key XDATA defaults
    xdata_checks = [
        ("XDATA 0x9109 g_ec_version_str", 0x9109, b"EC V1.13-0123456789AB\x00"),
        ("XDATA 0x9241 g_pwr_state_prev", 0x9241, bytes([0x05])),
        ("XDATA 0x924d g_pwr_reason_names[0,5]", 0x924d, b"AC\x00\x00\x00\x00\x00\x00DC\x00\x00\x00\x00\x00\x00"),
        ("XDATA 0x9275 g_pwr_reason_names[5]", 0x9275, b"unknow\x00\x00"),
        ("XDATA 0x9322 cmd_param4/ctrl", 0x9322, bytes([0x64, 0x01])),
        ("XDATA 0x93a6 fan_mode prev/curr", 0x93a6, bytes([0x01, 0x01])),
        ("XDATA 0x93c0 fan_temp_hi/lo", 0x93c0, bytes([0x00, 0x28, 0x32, 0x3c, 0x41, 0x48, 0xc8, 0x00, 0x19, 0x2e, 0x38, 0x3e, 0x43, 0xc8])),
        ("XDATA 0x9420 led_state curr/prev", 0x9420, bytes([0xff, 0xff])),
        # Multi-byte LE fields fixed for SDCC:
        ("XDATA 0x950c g_pd_pdo_* (SDCC LE)", 0x950c, bytes([0x2c, 0x00, 0x91, 0x00, 0x11, 0x00, 0x37])),
        ("XDATA 0x9559 board_id_in_flash/method", 0x9559, bytes([0xff, 0xff])),
        ("XDATA 0x955d g_ext_flash_hdr_addr (0x00100000 LE)", 0x955d, bytes([0x00, 0x00, 0x10, 0x00])),
        ("XDATA 0x9565..9567 cfg/rsoc defaults", 0x9565, bytes([0x3f, 0x06, 0xff])),
        ("XDATA 0x9590 g_pvt_temp_cached (0x1900 LE = 25.0C)", 0x9590, bytes([0x00, 0x19])),
        ("XDATA 0x9595 g_os_wgpio_allowlist", 0x9595, bytes([0x13, 0x16, 0x23, 0x24, 0x48, 0x4a, 0x55])),
        ("XDATA 0x95ab pmic_tbl first tuple", 0x95ab, bytes([0x00, 0x0f, 0x0f, 0x0e])),
        ("XDATA 0x9603 pmic_tbl last tuple", 0x9603, bytes([0x39, 0x81, 0x81, 0x81])),
    ]
    for label, addr, exp_bytes in xdata_checks:
        got = parse_xram_dump(out, addr, len(exp_bytes))
        if got == exp_bytes:
            notes.append(f"  [PASS] {label}")
        else:
            ok = False
            notes.append(f"  [FAIL] {label}  got={got.hex(' ')} exp={exp_bytes.hex(' ')}")

    # Report how far cold boot gets inside _ec_warm_boot_entry before unmodeled banking
    if len(stops) >= 4 and stops[3]["pc"] == addr_bank:
        s3 = stops[3]
        linear_target = (s3["r2"] << 16) | (s3["r1"] << 8) | s3["r0"]
        target_name = rev_syms.get(linear_target, "<unknown>")
        notes.append(
            f"  [INFO] Cold boot progressed past _ec_warm_boot_entry -> first __sdcc_banked_call "
            f"at PC=0x{addr_bank:04x}, SP=0x{s3['sp']:02x}, target=0x{linear_target:05x} ({target_name})"
        )
    else:
        notes.append("  [INFO] Did not hit __sdcc_banked_call stop after _ec_warm_boot_entry")

    return ok, notes


# ---------------------------------------------------------------------------
# Shared C harness header for standalone SDCC unit tests
# ---------------------------------------------------------------------------

SIM_HARNESS_H = r"""
#ifndef SIM_HARNESS_H
#define SIM_HARNESS_H

#include <stdint.h>

#define SIM_MAGIC_HI_REG   (*(__xdata volatile uint8_t *)0xdf00)
#define SIM_MAGIC_LO_REG   (*(__xdata volatile uint8_t *)0xdf01)
#define SIM_PASS_HI_REG    (*(__xdata volatile uint8_t *)0xdf02)
#define SIM_PASS_LO_REG    (*(__xdata volatile uint8_t *)0xdf03)
#define SIM_FAIL_HI_REG    (*(__xdata volatile uint8_t *)0xdf04)
#define SIM_FAIL_LO_REG    (*(__xdata volatile uint8_t *)0xdf05)
#define SIM_LOGLEN_HI_REG  (*(__xdata volatile uint8_t *)0xdf06)
#define SIM_LOGLEN_LO_REG  (*(__xdata volatile uint8_t *)0xdf07)
#define SIM_LOG_BUF        ((__xdata volatile uint8_t *)0xe000)
#define SIM_LOG_CAP        4096U

static __xdata uint16_t s_sim_pass = 0U;
static __xdata uint16_t s_sim_fail = 0U;
static __xdata uint16_t s_sim_log_len = 0U;

static void sim_putc(char c)
{
    if (s_sim_log_len < SIM_LOG_CAP) {
        SIM_LOG_BUF[s_sim_log_len++] = (uint8_t)c;
    }
}

static void sim_puts(const char *s)
{
    while (*s != '\0') {
        sim_putc(*s++);
    }
}

static void sim_put_hex32(uint32_t v)
{
    static const __code char hex[] = "0123456789abcdef";
    int8_t i;
    sim_puts("0x");
    for (i = 28; i >= 0; i -= 4) {
        sim_putc(hex[(v >> i) & 0x0fUL]);
    }
}

static void sim_put_dec(int32_t v)
{
    char buf[12];
    uint8_t n = 0U;
    uint32_t u;
    if (v < 0) {
        sim_putc('-');
        u = (uint32_t)(0UL - (uint32_t)v);
    } else {
        u = (uint32_t)v;
    }
    if (u == 0UL) {
        sim_putc('0');
        return;
    }
    while (u != 0UL) {
        buf[n++] = (char)('0' + (u % 10UL));
        u /= 10UL;
    }
    while (n > 0U) {
        sim_putc(buf[--n]);
    }
}

static void sim_record(uint8_t cond, const char *name)
{
    if (cond) {
        s_sim_pass++;
        sim_puts("  [PASS] ");
    } else {
        s_sim_fail++;
        sim_puts("  [FAIL] ");
    }
    sim_puts(name);
    sim_putc('\n');
}

static uint8_t sim_streq(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (*a != *b) {
            return 0U;
        }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0') ? 1U : 0U;
}

void sim_done(void)
{
    SIM_PASS_HI_REG   = (uint8_t)(s_sim_pass >> 8);
    SIM_PASS_LO_REG   = (uint8_t)(s_sim_pass & 0xffU);
    SIM_FAIL_HI_REG   = (uint8_t)(s_sim_fail >> 8);
    SIM_FAIL_LO_REG   = (uint8_t)(s_sim_fail & 0xffU);
    SIM_LOGLEN_HI_REG = (uint8_t)(s_sim_log_len >> 8);
    SIM_LOGLEN_LO_REG = (uint8_t)(s_sim_log_len & 0xffU);
    SIM_MAGIC_HI_REG  = 0xa5U;
    SIM_MAGIC_LO_REG  = 0x5aU;
    for (;;) {
    }
}

#endif
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 1: ec_vformat (src/uart_log.c)
# ---------------------------------------------------------------------------

TEST_VFORMAT_C = r"""
#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

extern int ec_vformat(char *dst, uint8_t max_len, const char *fmt, va_list ap);
extern int ec_format_str(char *dst, uint8_t max_len, const char *fmt, ...);
extern void ec_uart2_post_init(uint8_t arg0, uint8_t arg1);
extern void gpio_desc_clr_alt_and_out(uint8_t pin);
extern void gpio_desc_clr_alt(uint8_t pin);
extern void uart2_init(void);
extern void uart2_rx_cmd_parser(void);
extern void uart_ring_push_byte(uint8_t ch);
extern void sspi_uart1_init(uint8_t mode, uint8_t alt_en);
extern void sspi_uart1_transfer_byte(uint8_t byte0, uint8_t byte1, uint8_t cs_sel);
extern void gpio_gpf4_clear_after_read(void);
extern void periodic_1ms_subtask(uint8_t skip_sub);
extern void ec_main_loop_dispatch(void);

static volatile __xdata uint8_t m_kbc_read_cnt = 0U;
static volatile __xdata uint8_t m_fan_ctrl_cnt = 0U;
static volatile __xdata uint8_t m_fan_rpm_cnt  = 0U;
static volatile __xdata uint8_t m_led_blink_cnt = 0U;
static volatile __xdata uint8_t m_outer2_cnt   = 0U;
static volatile __xdata uint8_t m_outer4_cnt   = 0U;

/* Minimal stubs for unrelated externs referenced by other functions in src/uart_log.c */
void gpio_poll_port_j_alw_pg(void) {}
void os_host_cmd_handler(void) {}
void sanity_cmd_handler(void) {}
void kbc_periodic_poll(void) {}
void hid_log_packet(void) {}
uint8_t kbc_read_status_byte(void)
{
    m_kbc_read_cnt++;
    ITE_GPIO_GPDRF |= 0x10U;
    ITE_GCTRL_BADDRSEL = 0U;
    return 0U;
}
void kbc_dispatch_pending_byte(uint8_t val) { (void)val; }
void kbc_timer_tick_handler(void) {}
void smfi_spi_flash_update_wait(void) {}
void main_loop_hook_a033(void) {}
void main_loop_hook_a037(void) {}
void tick_pre_hook_9f61(void) {}
void smbus_poll_channel_advance(uint8_t arg) { (void)arg; }
void tick_even_preamble_9fec(void) {}
void charger_budget_and_rate_update(void) {}
void tick_phase4_handler(void) {}
void tick_phase6_handler(void) {}
void ec_state_flag_tick(void) {}
void tick_phase8_even_handler(void) {}
void tick_odd_handler_9f60(void) {}
void tick_outer_handler_a021(void) {}
void tick_outer_case2_a022(void) { m_outer2_cnt++; }
void tick_outer_case4_a024(void) { m_outer4_cnt++; }
void tick_hid_hook_9fea(void) {}
void fan_control_tick(void) { m_fan_ctrl_cnt++; }
void fan_rpm_poll_tick(void) { m_fan_rpm_cnt++; }
void led_blink_update(void) { m_led_blink_cnt++; }

static __xdata char s_buf[96];

static void check_str(const char *label, int ret, const char *got, const char *exp)
{
    uint8_t exp_len = 0U;
    while (exp[exp_len] != '\0') {
        exp_len++;
    }
    if (sim_streq(got, exp) && ret == (int)exp_len) {
        sim_record(1U, label);
    } else {
        sim_record(0U, label);
        sim_puts("         got='");
        sim_puts(got);
        sim_puts("' (len=");
        sim_put_dec(ret);
        sim_puts(") exp='");
        sim_puts(exp);
        sim_puts("'\n");
    }
}

static float make_float_bits(uint32_t bits)
{
    static volatile __xdata uint32_t raw;
    raw = bits;
    return *(volatile __xdata float *)&raw;
}

void main(void)
{
    int n;

    /* 1. %bx: 8-bit hex, zero-pad, and high-byte truncation */
    n = ec_format_str(s_buf, sizeof(s_buf), "%bx,%bx,%bx,%02bx,%bx",
                      (int)0x00U, (int)0x0aU, (int)0xffU, (int)0x05U, (int)0x1234U);
    check_str("%bx hex + %02bx + low-byte mask", n, s_buf, "0,a,ff,05,34");

    /* 2. %bd: 8-bit signed decimal including negative extremes */
    n = ec_format_str(s_buf, sizeof(s_buf), "%bd,%bd,%bd,%bd",
                      (int)0, (int)127, (int)0xffU, (int)0x80U);
    check_str("%bd signed 8-bit (0,127,-1,-128)", n, s_buf, "0,127,-1,-128");

    /* 3. %C: uppercase char specifier used by GPCR logs */
    n = ec_format_str(s_buf, sizeof(s_buf), "GPCR%C%bd:%bx", (int)'A', (int)7, (int)0x44U);
    check_str("%C + %bd + %bx (GPCR prefix)", n, s_buf, "GPCRA7:44");

    /* 4. Exact ROM 0x5690 GPCR format string with 3 %s fields */
    n = ec_format_str(s_buf, sizeof(s_buf), "GPCR%C%bd:%bx %s %s %s\t\tval:%bd.\n",
                      (int)'B', (int)3, (int)0x44U, "OUTPUT", "PU", "  ", (int)1);
    check_str("ROM 0x5690 GPCR%C%bd:%bx %s %s %s", n, s_buf,
              "GPCRB3:44 OUTPUT PU   \t\tval:1.\n");

    /* 5. %.2f normal positive, negative, rounding carry, zero, and %.3f */
    n = ec_format_str(s_buf, sizeof(s_buf), "%.2f,%.2f,%.2f,%.2f",
                      0.0f, 3.14159f, -12.345f, 0.996f);
    check_str("%.2f (0, 3.14, -12.35, 1.00 carry)", n, s_buf, "0.00,3.14,-12.35,1.00");

    /* 6. %.2f non-finite (NaN / +inf / -inf) -> "nan" */
    n = ec_format_str(s_buf, sizeof(s_buf), "%.2f,%.2f,%.2f",
                      make_float_bits(0x7fc00000UL),
                      make_float_bits(0x7f800000UL),
                      make_float_bits(0xff800000UL));
    check_str("%.2f NaN/+inf/-inf -> nan", n, s_buf, "nan,nan,nan");

    /* 7. %dmV and literal %mV fallback */
    n = ec_format_str(s_buf, sizeof(s_buf), "%dmV,%dmV,%mV", 3300, -50);
    check_str("%dmV signed + literal %mV fallback", n, s_buf, "3300mV,-50mV,%mV");

    /* 8. Prose '%' (e.g. "5%.") and %% and trailing '%' */
    n = ec_format_str(s_buf, sizeof(s_buf), "soc:%bd less than 5%. 100%% end%", (int)4);
    check_str("prose 5%. + %% + trailing %", n, s_buf, "soc:4 less than 5%. 100% end%");

    /* 9. %04x, %X, %lx, %ld, %u, NULL %s */
    n = ec_format_str(s_buf, sizeof(s_buf), "%04x,%X,%lx,%ld,%u,%s",
                      0x2aU, 0xabU, 0x007e90edUL, -123456L, 65000U, (const char *)0);
    check_str("%04x/%X/%lx/%ld/%u/NULL %s", n, s_buf, "002a,AB,7e90ed,-123456,65000,(null)");

    /* 10. Truncation edge cases: max_len=6 with guard canary, max_len=1, max_len=0 */
    s_buf[0] = 'X'; s_buf[1] = 'X'; s_buf[2] = 'X'; s_buf[3] = 'X';
    s_buf[4] = 'X'; s_buf[5] = 'X'; s_buf[6] = 'Z';
    n = ec_format_str(s_buf, 6U, "abcdefghi");
    sim_record((n == 5) && sim_streq(s_buf, "abcde") && (s_buf[6] == 'Z'),
               "truncation max_len=6 preserves canary");

    s_buf[0] = 'Q'; s_buf[1] = 'W';
    n = ec_format_str(s_buf, 1U, "hello");
    sim_record((n == 0) && (s_buf[0] == '\0') && (s_buf[1] == 'W'),
               "truncation max_len=1 writes NUL only");

    s_buf[0] = 'K';
    n = ec_format_str(s_buf, 0U, "hello");
    sim_record((n == 0) && (s_buf[0] == 'K'),
               "truncation max_len=0 untouched");

    /* 11. ec_uart2_post_init (bank2:8fff): W1C ISR4 clear + IER4 enable */
    XDATA_REG(uint8_t, 0x1115U) = 0x05U; /* IER4 pre-existing bits */
    XDATA_REG(uint8_t, 0x1114U) = 0xaaU; /* ISR4 */
    XDATA_REG(uint8_t, 0x1116U) = 0x00U; /* IELMR4 */
    XDATA_REG(uint8_t, 0x1117U) = 0x00U; /* IPOLR4 */
    ec_uart2_post_init(0x26U, 0x81U);
    sim_record((XDATA_REG(uint8_t, 0x1116U) == 0x40U) &&
               (XDATA_REG(uint8_t, 0x1117U) == 0x40U) &&
               (XDATA_REG(uint8_t, 0x1114U) == 0x40U) &&
               (XDATA_REG(uint8_t, 0x1115U) == 0x45U),
               "ec_uart2_post_init(0x26,0x81) sets IELMR4/IPOLR4, W1C ISR4, enables IER4.6");

    /* 12. 0x97 boundary (SETB CY; SUBB #0x97; JNC ret): 0x97 accepted, 0x98 rejected */
    XDATA_REG(uint8_t, 0x114dU) = 0x01U; /* port 18 IER */
    XDATA_REG(uint8_t, 0x114cU) = 0x00U; /* port 18 ISR */
    XDATA_REG(uint8_t, 0x114eU) = 0xffU; /* port 18 IELMR */
    XDATA_REG(uint8_t, 0x114fU) = 0xffU; /* port 18 IPOLR */
    ec_uart2_post_init(0x98U, 0x00U);
    sim_record((XDATA_REG(uint8_t, 0x114dU) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x114eU) == 0xffU),
               "ec_uart2_post_init rejects pin 0x98");

    ec_uart2_post_init(0x97U, 0x00U);
    sim_record((XDATA_REG(uint8_t, 0x114eU) == 0x7fU) &&
               (XDATA_REG(uint8_t, 0x114fU) == 0x7fU) &&
               (XDATA_REG(uint8_t, 0x114cU) == 0x80U) &&
               (XDATA_REG(uint8_t, 0x114dU) == 0x81U),
               "ec_uart2_post_init accepts pin 0x97 (port 18 bit 7)");

    XDATA_REG(uint8_t, 0x114cU) = 0x00U;
    gpio_desc_clr_alt_and_out(0x97U);
    sim_record((XDATA_REG(uint8_t, 0x114dU) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x114cU) == 0x80U),
               "gpio_desc_clr_alt_and_out accepts pin 0x97");

    XDATA_REG(uint8_t, 0x114dU) = 0x83U;
    gpio_desc_clr_alt(0x98U);
    sim_record(XDATA_REG(uint8_t, 0x114dU) == 0x83U,
               "gpio_desc_clr_alt rejects pin 0x98");
    gpio_desc_clr_alt(0x97U);
    sim_record(XDATA_REG(uint8_t, 0x114dU) == 0x03U,
               "gpio_desc_clr_alt accepts pin 0x97");

    /* 13. uart2_init configures UART2 regs + enables INT38 (IER4.6) */
    ITE_GPIO_GCR = 0xa0U;
    ITE_GPIO_GCR7 = 0x50U;
    ITE_GCTRL_SPCTRL2 = 0x10U;
    XDATA_REG(uint8_t, 0x1115U) = 0x00U;
    uart2_init();
    sim_record((ITE_ECPM_CGCTRL2 == 0x00U) &&
               (ITE_GPIO_GCR == 0xa6U) &&
               (ITE_GPIO_GCR5 == 0x0fU) &&
               (ITE_GPIO_GCR7 == 0x56U) &&
               (ITE_GCTRL_SPCTRL1 == 0x1fU) &&
               (ITE_GCTRL_SPCTRL2 == 0x16U) &&
               (ITE_UART2_PRESCALE == 0x02U) &&
               (ITE_UART2_LCR == 0x03U) &&
               (ITE_UART2_MCR == 0x08U) &&
               (ITE_UART2_FCR == 0xc7U) &&
               (ITE_UART2_IER == 0x01U) &&
               (XDATA_REG(uint8_t, 0x1115U) == 0x40U),
               "uart2_init programs UART2/GCR/GPIO and enables IER4.6");

    /* 14. uart2_rx_cmd_parser: valid frame + Vendor Bug #33 on bad terminator */
    {
        static const __code uint8_t frame_ok[9] = { 'E', 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 'C' };
        static const __code uint8_t frame_bad[9] = { 'E', 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 'X' };
        uint8_t k;

        g_uart2_rx_state = 0U;
        g_pwr_init_mask_19 = 0U;
        for (k = 0U; k < 9U; k++) {
            ITE_UART2_RBR = frame_ok[k];
            uart2_rx_cmd_parser();
        }
        sim_record((g_uart2_rx_state == 0U) &&
                   ((g_pwr_init_mask_19 & 0x40U) == 0x40U) &&
                   (g_sanity_cmd_buf[0] == 0x11U) &&
                   (g_sanity_cmd_buf[6] == 0x77U),
                   "uart2_rx_cmd_parser valid E+7B+C frame sets flag 0x40");

        g_pwr_init_mask_19 = 0U;
        for (k = 0U; k < 9U; k++) {
            ITE_UART2_RBR = frame_bad[k];
            uart2_rx_cmd_parser();
        }
        sim_record((g_uart2_rx_state == 0U) &&
                   ((g_pwr_init_mask_19 & 0x40U) == 0U) &&
                   (g_sanity_cmd_buf[0] == 0x00U) &&
                   (g_sanity_cmd_buf[1] == 0xa2U) &&
                   (g_sanity_cmd_buf[6] == 0xa7U),
                   "uart2_rx_cmd_parser bad terminator preserves VENDOR_BUGS #33 ([0]=0, [1..6] stale)");
    }

    /* 15. uart_ring_push_byte wrap at 0xfe preserves VENDOR_BUGS #34 */
    g_uart_ring_buf[0] = 0x55U;
    g_uart_ring_buf[253] = 0x66U;
    g_uart_ring_buf[254] = 0x77U;
    g_uart_ring_idx = 0xfeU;
    uart_ring_push_byte(0x99U);
    sim_record((g_uart_ring_idx == 0x00U) &&
               (g_uart_ring_buf[0] == 0x00U) &&
               (g_uart_ring_buf[253] == 0x00U) &&
               (g_uart_ring_buf[254] == 0x99U),
               "uart_ring_push_byte wrap clears [0..254] then stores ch at [254] (VENDOR_BUGS #34)");

    /* 16. sspi_uart1_init(mode, alt_en) parameter order & invalid mode */
    ITE_GPIO_GCR = 0x00U;
    ITE_GPIO_GPCRG0 = 0xaaU;
    ITE_GPIO_GPCRG2 = 0xbbU;
    ITE_UART1_2601 = 0x01U;
    sspi_uart1_init(1U, 0U);
    sim_record((ITE_GPIO_GCR == 0x20U) &&
               (ITE_GPIO_GPCRG0 == 0x00U) &&
               (ITE_GPIO_GPCRG2 == 0xbbU) &&
               (ITE_UART1_2601 == 0x71U),
               "sspi_uart1_init(mode=1, alt_en=0) sets GCR.5 + GPCRG0=0 without GCR.6");

    ITE_GPIO_GCR = 0x00U;
    sspi_uart1_init(0U, 1U);
    sim_record((ITE_GPIO_GCR == 0x50U) && (ITE_GPIO_GPCRG2 == 0x00U),
               "sspi_uart1_init(mode=0, alt_en=1) sets GCR.4 + GCR.6");

    ITE_GPIO_GCR = 0x33U;
    ITE_UART1_2601 = 0x02U;
    sspi_uart1_init(3U, 1U);
    sim_record((ITE_GPIO_GCR == 0x03U) && (ITE_UART1_2601 == 0x02U),
               "sspi_uart1_init(mode=3, alt_en=1) clears GCR[5:4] and skips pin/ctrl setup");

    /* 17. sspi_uart1_transfer_byte(byte0, byte1, cs_sel) */
    ITE_UART1_2600 = 0x00U;
    ITE_UART1_2602 = 0x05U;
    ITE_UART1_2603 = 0x00U;
    sspi_uart1_transfer_byte(0x12U, 0x34U, 0U);
    sim_record((ITE_UART1_2602 == 0x03U) &&
               (ITE_UART1_2600 == 0x34U) &&
               (ITE_UART1_2603 == 0x10U),
               "sspi_uart1_transfer_byte cs0 clears 2602.2, sends byte1, sets 2603.4");

    ITE_UART1_2600 = 0x00U;
    ITE_UART1_2602 = 0x04U;
    ITE_UART1_2603 = 0x00U;
    sspi_uart1_transfer_byte(0x56U, 0x78U, 1U);
    sim_record((ITE_UART1_2602 == 0x02U) &&
               (ITE_UART1_2600 == 0x78U) &&
               (ITE_UART1_2603 == 0x08U),
               "sspi_uart1_transfer_byte cs1 clears 2602.2, sends byte1, sets 2603.3");

    /* 18. gpio_gpf4_clear_after_read + ec_main_loop_dispatch preserves XDATA 0x0120 */
    XDATA_REG(uint8_t, 0x0120U) = 0x08U;
    XDATA_REG(uint8_t, 0x0106U) = 0x00U;
    ITE_GPIO_GPDRF = 0x20U;
    ITE_GCTRL_BADDRSEL = 0xffU;
    m_kbc_read_cnt = 0U;
    g_tmr_shared_bits = 0x08U; /* bit 0x33 -> cleared in 1 iteration */
    g_tmr_shared_bits_hi = 0x00U;
    g_pwr_irq_flags_a = 0U;
    g_pwr_irq_flags_b = 0U;
    g_pwr_init_elapsed = 0UL;
    g_pwr_init_mask_19 = 0U;
    g_pwr_flags = 0U;
    ec_main_loop_dispatch();
    sim_record((XDATA_REG(uint8_t, 0x0120U) == 0x08U) &&
               (XDATA_REG(uint8_t, 0x0106U) == 0xecU) &&
               (ITE_GCTRL_BADDRSEL == 0x00U) &&
               ((ITE_GPIO_GPDRF & 0x10U) == 0U) &&
               (m_kbc_read_cnt == 1U),
               "ec_main_loop_dispatch pulses GPF4/0x200b without zeroing g_hid_pkt_buf[0] (0x0120)");

    /* 19. periodic_1ms_subtask outer switch: case 8 (fan_ctrl+led), case 10 (fan_rpm), wrap at 20 */
    m_fan_ctrl_cnt = 0U;
    m_fan_rpm_cnt = 0U;
    m_led_blink_cnt = 0U;
    m_outer2_cnt = 0U;
    m_outer4_cnt = 0U;
    /* Set div10=4 -> becomes 5 (%5==0), phase=9 -> becomes 10 -> default resets phase=0,
     * outer=7 -> becomes 8 -> invokes fan_control_tick + led_blink_update */
    g_tick_div10 = 4U;
    g_tick_phase = 9U;
    g_tick_outer = 7U;
    periodic_1ms_subtask(0U);
    sim_record((g_tick_outer == 8U) &&
               (m_fan_ctrl_cnt == 1U) &&
               (m_led_blink_cnt == 1U) &&
               (m_fan_rpm_cnt == 0U),
               "periodic_1ms_subtask outer==8 calls fan_control_tick + led_blink_update");

    g_tick_div10 = 4U;
    g_tick_phase = 9U;
    g_tick_outer = 9U;
    periodic_1ms_subtask(0U);
    sim_record((g_tick_outer == 10U) &&
               (m_fan_rpm_cnt == 1U) &&
               (m_fan_ctrl_cnt == 1U),
               "periodic_1ms_subtask outer==10 calls fan_rpm_poll_tick");

    g_tick_div10 = 4U;
    g_tick_phase = 9U;
    g_tick_outer = 19U;
    periodic_1ms_subtask(0U);
    sim_record(g_tick_outer == 0U,
               "periodic_1ms_subtask outer==20 resets g_tick_outer to 0");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 2: pwm_solve_and_apply (src/fan_thermal.c)
# ---------------------------------------------------------------------------

TEST_PWM_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

extern uint32_t pwm_set_frequency(uint8_t channel, uint8_t group, uint32_t freq_centihz);
extern uint32_t pwm_set_frequency_div100(uint8_t channel, uint8_t group, uint32_t freq_hz);
extern uint8_t pwm_get_clock_sel(uint8_t channel);
extern void fan_pid_set_duty(void);
extern void fan_rpm_poll_tick(void);
extern uint8_t thermal_update_tstate(uint8_t temp_c);
extern uint16_t rPVT_TEMP(void);

static volatile __xdata uint8_t m_bat_poll_cnt = 0U;
static volatile __xdata uint8_t m_als_poll_cnt = 0U;
static volatile __xdata uint8_t m_wpm_reg_arg  = 0xffU;
static volatile __xdata uint8_t m_rcsupm_ret   = 0U;
static volatile __xdata uint16_t m_rcsupm_val  = 0U;

/* Minimal stubs for unrelated externs in src/fan_thermal.c */
void ec_log_printf(uint8_t enable, const char *fmt, ...) { (void)enable; (void)fmt; }
void busy_wait_nop_loops(uint16_t loops) { (void)loops; }
uint8_t smbus_csu_write_cmd(uint8_t ch, uint8_t addr, const uint8_t *buf, uint16_t len)
{
    (void)ch; (void)addr; (void)buf; (void)len; return 1U;
}
uint8_t rCsuPM(uint16_t *out_value) { *out_value = m_rcsupm_val; return m_rcsupm_ret; }
float adc_read_temp_channel(uint8_t channel) { (void)channel; return 0.0f; }
void ec_backup_regs_sync(uint32_t code_value) { (void)code_value; }
void ite_etwd_watchdog_init(uint32_t timeout_ms) { (void)timeout_ms; }
void ec_power_state_handler(void) {}
void bat_poll_status_and_protect(void) { m_bat_poll_cnt++; }
void bat_scm3218_als_poll(void) { m_als_poll_cnt++; }
void wPM_reg(uint8_t reg_addr) { m_wpm_reg_arg = reg_addr; }
uint8_t kbc_scancode_fifo_pop(void) { return 0U; }

/* IT5570E PWM MMIO registers verified against s_pwm_grp_desc_tbl / s_pwm_chan_desc_tbl */
#define REG_PCFSR       XDATA_REG(uint8_t, 0x180b)
#define REG_PCSSGL      XDATA_REG(uint8_t, 0x180c)
#define REG_PCSSGH      XDATA_REG(uint8_t, 0x180d)
#define REG_CLK_GATE    XDATA_REG(uint8_t, 0x1823)
#define REG_CPRS0_LO    XDATA_REG(uint8_t, 0x1827)
#define REG_CPRS0_HI    XDATA_REG(uint8_t, 0x1828)
#define REG_CPRS1_LO    XDATA_REG(uint8_t, 0x182b)
#define REG_CPRS1_HI    XDATA_REG(uint8_t, 0x182c)
#define REG_CPRS2_LO    XDATA_REG(uint8_t, 0x182d)
#define REG_CPRS2_HI    XDATA_REG(uint8_t, 0x182e)
#define REG_CTR0        XDATA_REG(uint8_t, 0x1841)
#define REG_CTR1        XDATA_REG(uint8_t, 0x1842)
#define REG_CTR2        XDATA_REG(uint8_t, 0x1843)

static void reset_pwm_regs(void)
{
    REG_PCFSR = 0x0eU;    /* pre-set all EC-clk bits to prove 32.768kHz path clears them */
    REG_PCSSGL = 0x00U;
    REG_PCSSGH = 0x00U;
    REG_CLK_GATE = 0x00U;
    REG_CPRS0_LO = 0U; REG_CPRS0_HI = 0U; REG_CTR0 = 0U;
    REG_CPRS1_LO = 0U; REG_CPRS1_HI = 0U; REG_CTR1 = 0U;
    REG_CPRS2_LO = 0U; REG_CPRS2_HI = 0U; REG_CTR2 = 0U;
}

void main(void)
{
    uint32_t act;

    /* --- Clock base 1: 32.768 kHz (3276800UL in 0.01 Hz units, use_ec_clk=0) --- */

    /* Case 1: ch=0, grp=0, 100.00 Hz (10000 centiHz) -> actual=10051, ctr=162, cprs=1 */
    reset_pwm_regs();
    REG_PCSSGL = 0xfcU; /* non-ch0 bits must remain untouched */
    act = pwm_set_frequency(0U, 0U, 10000UL);
    sim_record(
        (act == 10051UL) &&
        (REG_CTR0 == 162U) &&
        (REG_CPRS0_HI == 0x00U) && (REG_CPRS0_LO == 0x01U) &&
        ((REG_PCFSR & 0x02U) == 0U) && ((REG_PCFSR & 0x0cU) == 0x0cU) &&
        (REG_PCSSGL == 0xfdU) &&
        (pwm_get_clock_sel(0U) == 1U) &&
        ((REG_CLK_GATE & 0x02U) == 0x02U),
        "32.768kHz ch0 grp0 100.00Hz (ctr=162,cprs=1,act=10051,PCFSR clr)"
    );

    /* Case 2: ch=1, grp=1, 50.00 Hz (5000 centiHz) -> actual=5010, ctr=217, cprs=2 */
    reset_pwm_regs();
    act = pwm_set_frequency(1U, 1U, 5000UL);
    sim_record(
        (act == 5010UL) &&
        (REG_CTR1 == 217U) &&
        (REG_CPRS1_HI == 0x00U) && (REG_CPRS1_LO == 0x02U) &&
        ((REG_PCFSR & 0x04U) == 0U) &&
        (REG_PCSSGL == 0x08U) && /* (grp+1)=2 << 2 */
        (pwm_get_clock_sel(1U) == 2U) &&
        ((REG_CLK_GATE & 0x02U) == 0x02U),
        "32.768kHz ch1 grp1 50.00Hz (ctr=217,cprs=2,act=5010)"
    );

    /* Case 3: ch=4, grp=2, 1.00 Hz (100 centiHz) -> actual=100, ctr=255, cprs=127 */
    reset_pwm_regs();
    act = pwm_set_frequency(4U, 2U, 100UL);
    sim_record(
        (act == 100UL) &&
        (REG_CTR2 == 255U) &&
        (REG_CPRS2_HI == 0x00U) && (REG_CPRS2_LO == 127U) &&
        ((REG_PCFSR & 0x08U) == 0U) &&
        (REG_PCSSGH == 0x03U) && /* (grp+1)=3 << 0 on ch4..7 reg */
        (pwm_get_clock_sel(4U) == 3U),
        "32.768kHz ch4 grp2 1.00Hz (ctr=255,cprs=127,PCSSGH)"
    );

    /* --- Clock base 2: 9.2 MHz EC clock (9200000UL in Hz, use_ec_clk=1) --- */

    /* Case 4: ch=2, grp=1, 25000 Hz -> actual=25000, ctr=183, cprs=1, PCFSR bit2 SET */
    reset_pwm_regs();
    REG_PCFSR = 0x00U;
    act = pwm_set_frequency_div100(2U, 1U, 25000UL);
    sim_record(
        (act == 25000UL) &&
        (REG_CTR1 == 183U) &&
        (REG_CPRS1_HI == 0x00U) && (REG_CPRS1_LO == 0x01U) &&
        (REG_PCFSR == 0x04U) &&
        (REG_PCSSGL == 0x20U) && /* (grp+1)=2 << 4 */
        (pwm_get_clock_sel(2U) == 2U) &&
        ((REG_CLK_GATE & 0x02U) == 0x02U),
        "9.2MHz ch2 grp1 25000Hz (ctr=183,cprs=1,act=25000,PCFSR set)"
    );

    /* Case 5: ch=5, grp=2, 1000 Hz -> actual=1002, ctr=254, cprs=35, PCFSR bit3 SET */
    reset_pwm_regs();
    REG_PCFSR = 0x00U;
    act = pwm_set_frequency_div100(5U, 2U, 1000UL);
    sim_record(
        (act == 1002UL) &&
        (REG_CTR2 == 254U) &&
        (REG_CPRS2_HI == 0x00U) && (REG_CPRS2_LO == 35U) &&
        (REG_PCFSR == 0x08U) &&
        (REG_PCSSGH == 0x0cU) && /* (grp+1)=3 << 2 */
        (pwm_get_clock_sel(5U) == 3U),
        "9.2MHz ch5 grp2 1000Hz (ctr=254,cprs=35,act=1002,PCSSGH)"
    );

    /* Case 6: ch=0, grp=0, 100 Hz -> actual=100, ctr=255, cprs=358 (0x0166: tests CPRS_HI!=0) */
    reset_pwm_regs();
    REG_PCFSR = 0x00U;
    act = pwm_set_frequency_div100(0U, 0U, 100UL);
    sim_record(
        (act == 100UL) &&
        (REG_CTR0 == 255U) &&
        (REG_CPRS0_HI == 0x01U) && (REG_CPRS0_LO == 0x66U) &&
        (REG_PCFSR == 0x02U) &&
        (REG_PCSSGL == 0x01U),
        "9.2MHz ch0 grp0 100Hz (ctr=255,cprs=0x0166,CPRS_HI=1)"
    );

    /* Case 7: Out-of-range guards return 0x0000ffffUL without touching regs */
    reset_pwm_regs();
    sim_record(
        (pwm_set_frequency(0U, 0U, 0UL) == 0x0000ffffUL) &&
        (pwm_set_frequency(0U, 0U, 10001UL) == 0x0000ffffUL) &&
        (pwm_set_frequency(8U, 0U, 100UL) == 0x0000ffffUL) &&
        (pwm_set_frequency(0U, 3U, 100UL) == 0x0000ffffUL) &&
        (pwm_set_frequency_div100(0U, 0U, 0UL) == 0x0000ffffUL) &&
        (pwm_set_frequency_div100(8U, 0U, 1000UL) == 0x0000ffffUL) &&
        (pwm_set_frequency_div100(0U, 3U, 1000UL) == 0x0000ffffUL) &&
        (REG_CTR0 == 0U),
        "Out-of-range guards (freq=0/>10000, ch>=8, grp>=3) -> 0xffff"
    );

    /* Case 8: fan_pid_set_duty target==cur_rpm returns early; target==0 ramps down */
    /* tach = 718 -> rpm = 2156250 / 718 = 3003 */
    ITE_PWM_F1TMRR = 0x02U;
    ITE_PWM_F1TLRR = 0xceU;
    g_fan_pid_enable = 1U;
    ITE_PWM_DCR2 = 0x50U;
    g_fan_target_rpm = 3003UL;
    fan_pid_set_duty();
    {
        uint8_t duty_eq = ITE_PWM_DCR2;
        uint32_t meas = g_fan_measured_rpm_u32;
        /* Now target=0 with cur_rpm=3003: err=-3003, prop=60; duty 0x50 -> -1=79 -> 79-60=19 (>0) */
        g_fan_target_rpm = 0UL;
        fan_pid_set_duty();
        sim_record(
            (meas == 3003UL) && (duty_eq == 0x50U) && (ITE_PWM_DCR2 == 19U),
            "fan_pid_set_duty: target==cur returns; target==0 ramps duty down"
        );
    }

    /* Case 9: fan_pid_set_duty decrease boundary (duty-prop == 0 stays unchanged; >0 subtracts) */
    /* cur_rpm=3003, target=2500 -> err=-503, prop=10.
     * Start duty=11 -> -1 = 10 -> 10-10 = 0 (not > 0) -> stays 10.
     * Start duty=12 -> -1 = 11 -> 11-10 = 1 (> 0)     -> becomes 1. */
    g_fan_pid_enable = 1U;
    g_fan_target_rpm = 2500UL;
    ITE_PWM_DCR2 = 11U;
    fan_pid_set_duty();
    {
        uint8_t d_eq = ITE_PWM_DCR2;
        ITE_PWM_DCR2 = 12U;
        fan_pid_set_duty();
        sim_record(
            (d_eq == 10U) && (ITE_PWM_DCR2 == 1U),
            "fan_pid_set_duty: decrease boundary (duty-prop==0 keeps duty, >0 subtracts)"
        );
    }

    /* Case 10: fan_pid_set_duty unsigned prop_term >= 128 saturates to 0xff (not negative int8) */
    /* cur_rpm=3003, target=10003 -> err=7000, prop=140 (0x8c, unsigned!).
     * Start duty=150 -> +1=151 -> 151+140=291 >= 255 -> clamps to 0xff. */
    g_fan_target_rpm = 10003UL;
    ITE_PWM_DCR2 = 150U;
    fan_pid_set_duty();
    sim_record(
        (ITE_PWM_DCR2 == 0xffU),
        "fan_pid_set_duty: unsigned prop_term=140 saturates duty to 0xff"
    );

    /* Case 10b: fan_pid_set_duty updates live g_fan_measured_rpm_u32 even when g_fan_pid_enable==0 */
    /* tach = 500 (0x01f4) -> rpm = 2156250 / 500 = 4312; duty must remain untouched */
    ITE_PWM_F1TMRR = 0x01U;
    ITE_PWM_F1TLRR = 0xf4U;
    g_fan_pid_enable = 0U;
    g_fan_measured_rpm_u32 = 0UL;
    g_fan_target_rpm = 1000UL;
    ITE_PWM_DCR2 = 0x42U;
    fan_pid_set_duty();
    sim_record(
        (g_fan_measured_rpm_u32 == 4312UL) && (ITE_PWM_DCR2 == 0x42U),
        "fan_pid_set_duty: updates live g_fan_measured_rpm_u32 when g_fan_pid_enable==0 without altering duty"
    );

    /* Case 11: fan_rpm_poll_tick div12==4 calls bat_scm3218_als_poll() + wPM_reg(6) */
    g_fan_div5 = 4U;
    g_fan_div12 = 3U;
    g_fan_mode_curr = FAN_MODE_MANUAL;
    g_fan_mode_prev = FAN_MODE_MANUAL;
    g_fan_manual_override_en = 0U;
    g_temp_override_deg_c = 0U;
    m_bat_poll_cnt = 0U;
    m_als_poll_cnt = 0U;
    m_wpm_reg_arg = 0xffU;
    m_rcsupm_ret = 0U;
    g_pvt_temp_cached = 0x1900U;
    fan_rpm_poll_tick();
    sim_record(
        (m_bat_poll_cnt == 1U) && (m_als_poll_cnt == 1U) && (m_wpm_reg_arg == 6U),
        "fan_rpm_poll_tick: div12==4 calls bat_scm3218_als_poll + wPM_reg(6)"
    );

    /* Case 12: rPVT_TEMP preserves cached on read fail / zero hi-byte, updates on valid */
    g_pvt_temp_cached = 0x2280U;
    g_pvt_temp_raw = 0x1111U;
    m_rcsupm_ret = 0U;
    m_rcsupm_val = 0x3344U;
    {
        uint16_t r_fail = rPVT_TEMP();
        uint16_t raw_after_fail = g_pvt_temp_raw;
        m_rcsupm_ret = 1U;
        m_rcsupm_val = 0x0055U; /* hi==0 -> updates raw, returns cached */
        {
            uint16_t r_zero = rPVT_TEMP();
            uint16_t raw_after_zero = g_pvt_temp_raw;
            m_rcsupm_val = 0x2d00U; /* 45.0 C -> updates raw & cached */
            {
                uint16_t r_ok = rPVT_TEMP();
                sim_record(
                    (r_fail == 0x2280U) && (raw_after_fail == 0x1111U) &&
                    (r_zero == 0x2280U) && (raw_after_zero == 0x0055U) &&
                    (r_ok == 0x2d00U) && (g_pvt_temp_cached == 0x2d00U),
                    "rPVT_TEMP: preserves cached on fail/hi==0, updates on valid"
                );
            }
        }
    }

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 3: adc_read_temp_channel (src/adc_sensors.c)
# ---------------------------------------------------------------------------

TEST_ADC_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

extern uint16_t adc_read_raw_channel(uint8_t ch);
extern float adc_read_temp_channel(uint8_t channel);
extern void adc_hw_chip_setup(void);
extern void adc_post_enable_init(void);
extern uint16_t adc_table_read_word(uint8_t idx);
extern uint16_t tsl_read_irdata(void);
extern void tsl_dump_regs_84_86(void);
extern uint8_t tsl_read_and_update(void);

static volatile __xdata uint8_t m_log_cnt = 0U;
static volatile __xdata uint8_t m_last_pwm_pct = 0xffU;
static volatile __xdata uint8_t m_tsl_rd_mask = 0U;
static volatile __xdata uint8_t m_tsl_wr_reg[8];
static volatile __xdata uint8_t m_tsl_wr_val[8];
static volatile __xdata uint8_t m_tsl_wr_cnt = 0U;
static volatile __xdata uint8_t m_tsl_vis_hi = 0U;
static volatile __xdata uint8_t m_tsl_vis_lo = 0U;

/* Minimal stubs for unrelated externs in src/adc_sensors.c */
void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    (void)enable; (void)fmt;
    m_log_cnt++;
}
void adc_channels_enable_mask(uint8_t mask) { (void)mask; }
uint8_t i2c_ch5_write_byte(uint8_t reg, uint8_t value)
{
    if (m_tsl_wr_cnt < 8U) {
        m_tsl_wr_reg[m_tsl_wr_cnt] = reg;
        m_tsl_wr_val[m_tsl_wr_cnt] = value;
        m_tsl_wr_cnt++;
    }
    return 1U;
}
uint8_t i2c_ch5_read_byte(uint8_t reg, __xdata uint8_t *out_val)
{
    if (reg >= 0x84U && reg <= 0x87U) {
        m_tsl_rd_mask |= (uint8_t)(1U << (reg - 0x84U));
    }
    if (reg == 0x95U) { *out_val = m_tsl_vis_hi; }
    else if (reg == 0x94U) { *out_val = m_tsl_vis_lo; }
    else if (reg == 0x97U) { *out_val = 0x12U; }
    else if (reg == 0x96U) { *out_val = 0x34U; }
    else { *out_val = 0x55U; }
    return 1U;
}
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct)
{
    if (channel == 0U) {
        m_last_pwm_pct = duty_pct;
    }
}

#define ITE_ADC_VCH1DATM  XDATA_REG(uint8_t, 0x1908)
#define ITE_ADC_VCH1DATL  XDATA_REG(uint8_t, 0x1907)
#define ITE_ADC_VCH2DATM  XDATA_REG(uint8_t, 0x190b)
#define ITE_ADC_VCH2DATL  XDATA_REG(uint8_t, 0x190a)
#define ITE_ADC_VCH3DATM  XDATA_REG(uint8_t, 0x190e)
#define ITE_ADC_VCH3DATL  XDATA_REG(uint8_t, 0x190d)
#define ITE_ADC_CFG03     XDATA_REG(uint8_t, 0x1903)
#define ITE_ADC_CFG32     XDATA_REG(uint8_t, 0x1932)
#define ITE_ADC_SCAN_MASK XDATA_REG(uint8_t, 0x1944)
#define ITE_EC_CHIP_ID_HI XDATA_REG(uint8_t, 0x2000)
#define ITE_EC_CHIP_VER   XDATA_REG(uint8_t, 0x2002)
#define g_adc_init_idx    XDATA_REG(uint8_t, 0x960b)
#define g_adc_init_mask   XDATA_REG(uint8_t, 0x960c)
#define g_adc_raw_cache   XDATA_REG(uint16_t, 0x96ac)

/* Exact exponent-bit guard used in src/fan_thermal.c::fan_control_update() */
static int16_t fan_guard_temp(float t)
{
    static volatile __xdata float f;
    uint32_t fbits;
    f = t;
    fbits = *(volatile __xdata uint32_t *)&f;
    return ((fbits & 0x7f800000UL) == 0x7f800000UL) ? 0 : (int16_t)f;
}

static uint32_t float_to_bits(float t)
{
    static volatile __xdata float f;
    f = t;
    return *(volatile __xdata uint32_t *)&f;
}

static float bits_to_float(uint32_t b)
{
    static volatile __xdata uint32_t raw;
    raw = b;
    return *(volatile __xdata float *)&raw;
}

static void log_sample(const char *tag, float t, uint32_t bits, int16_t guarded)
{
    (void)t;
    sim_puts("         ");
    sim_puts(tag);
    sim_puts(" bits=");
    sim_put_hex32(bits);
    sim_puts(" guarded=");
    sim_put_dec((int32_t)guarded);
    sim_putc('\n');
}

void main(void)
{
    float t;
    uint32_t bits;
    int16_t g;

    /* Note on SDCC 4.6.0 --model-large --stack-auto libm:
     *   With stock e8f4->e900 normalization (norm = raw / 1023.0f), real
     *   samples 1..1022 produce valid NTC temperatures (e.g. raw=825 -> 25.0C,
     *   raw=512 -> 58.2C). At boundary raw=0 (r_ntc=0) and raw>=1024 (r_ntc<0),
     *   SDCC logf(x<=0) returns 0.0f -> 25.0f (0x41c80000); at raw=1023
     *   (1.0f-norm==0.0f), ___fsdiv saturates to FLT_MAX -> temp_c ~= -230C. */

    /* 1. ch=6 (invalid channel -> raw=0 even when VCH0 is non-zero): logf(0) */
    ITE_ADC_VCH0DATM = 0x03U;
    ITE_ADC_VCH0DATL = 0x39U; /* 825 on ch0 */
    t = adc_read_temp_channel(6U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 0U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=6 (invalid -> raw=0, r_ntc=0 -> logf(0)): no thermtrip");
    log_sample("ch6_inv", t, bits, g);

    /* 2. ch=0 reads VCH0DATM/L (0x1919/0x1918): raw=825 -> Rntc=100k -> ~25.0 C */
    t = adc_read_temp_channel(0U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 825U) && (g >= 24) && (g <= 26),
               "ch=0 VCH0 raw=825 (100k NTC calibration point -> ~25 C)");
    log_sample("ch0_825", t, bits, g);

    /* 3. ch=1, raw=0x0000: r_ntc=0 -> logf(0) -> guarded safe */
    ITE_ADC_VCH1DATM = 0x00U;
    ITE_ADC_VCH1DATL = 0x00U;
    t = adc_read_temp_channel(1U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 0U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=1 raw=0x0000: g_adc_raw_cache=0, guarded safe");
    log_sample("ch1_raw0", t, bits, g);

    /* 4. ch=2, raw=0x0200 (mid-scale 512): Rntc=24.05k -> ~58.2 C */
    ITE_ADC_VCH2DATM = 0x02U;
    ITE_ADC_VCH2DATL = 0x00U;
    t = adc_read_temp_channel(2U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 512U) && (g >= 57) && (g <= 59),
               "ch=2 raw=0x0200 (512 -> ~58 C NTC curve)");
    log_sample("ch2_512", t, bits, g);

    /* 5. ch=3, raw=0x03ff (1023 -> 1.0f - norm == 0.0f div0 -> FLT_MAX or +inf) */
    ITE_ADC_VCH3DATM = 0x03U;
    ITE_ADC_VCH3DATL = 0xffU;
    t = adc_read_temp_channel(3U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 1023U) && (g <= 0) && (g < 85),
               "ch=3 raw=0x03ff (1023 -> div0): guarded <= 0, no thermtrip");
    log_sample("ch3_1023", t, bits, g);

    /* 6. ch=3, raw=0x0400 (1024 -> norm > 1.0 -> neg r_ntc -> logf(<0)) */
    ITE_ADC_VCH3DATM = 0x04U;
    ITE_ADC_VCH3DATL = 0x00U;
    t = adc_read_temp_channel(3U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 1024U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=3 raw=0x0400 (1024 -> neg r_ntc -> logf(<0)): guarded safe");
    log_sample("ch3_1024", t, bits, g);

    /* 7. Explicit IEEE-754 exponent-bit guard matching fan_control_update():
     *    proves NaN/+inf/-inf all clamp to 0 (while unguarded cast of +qNaN/+inf >= 85). */
    sim_record(
        ((int16_t)bits_to_float(0x7fc00000UL) >= 85) &&         /* unguarded qNaN would trip! */
        (fan_guard_temp(bits_to_float(0x7fc00000UL)) == 0) &&   /* +qNaN -> 0 */
        (fan_guard_temp(bits_to_float(0xffc00001UL)) == 0) &&   /* -qNaN -> 0 */
        (fan_guard_temp(bits_to_float(0x7f800000UL)) == 0) &&   /* +inf  -> 0 */
        (fan_guard_temp(bits_to_float(0xff800000UL)) == 0) &&   /* -inf  -> 0 */
        (fan_guard_temp(42.7f) == 42) &&                        /* normal + */
        (fan_guard_temp(-10.2f) == -10) &&                      /* normal - */
        (fan_guard_temp(85.0f) == 85),                          /* thermtrip threshold */
        "fan_control_update exponent guard (+qNaN/-qNaN/+inf/-inf/finite)"
    );

    /* 8. adc_hw_chip_setup: <= 6 boundary sets CFG03/CFG32; rev 7 skips tuning */
    ITE_EC_CHIP_ID_HI = 0x85U;
    ITE_EC_CHIP_VER = 0x16U; /* low nibble == 6 -> must tune */
    ITE_ADC_CFG03 = 0x00U;
    ITE_ADC_CFG32 = 0x00U;
    ITE_ADC_ADCCFG = 0x00U;
    adc_hw_chip_setup();
    {
        uint8_t c03_6 = ITE_ADC_CFG03;
        uint8_t c32_6 = ITE_ADC_CFG32;
        uint8_t cfg_6 = ITE_ADC_ADCCFG;
        ITE_EC_CHIP_VER = 0x17U; /* low nibble == 7 -> must NOT tune */
        ITE_ADC_CFG03 = 0x00U;
        ITE_ADC_CFG32 = 0x00U;
        ITE_ADC_ADCCFG = 0x00U;
        adc_hw_chip_setup();
        sim_record(
            (c03_6 == 0x07U) && (c32_6 == 0x0eU) && (cfg_6 == 0x21U) &&
            (ITE_ADC_CFG03 == 0x00U) && (ITE_ADC_CFG32 == 0x00U) && (ITE_ADC_ADCCFG == 0x21U),
            "adc_hw_chip_setup: rev<=6 tunes CFG03/32, rev==7 skips, ADCCFG=0x21"
        );
    }

    /* 9. adc_post_enable_init: reads DATM as high byte, DATL as low byte via g_adc_init_mask */
    ITE_ADC_ADCCFG = 0x21U;
    ITE_ADC_VCH1DATM = 0x02U;
    ITE_ADC_VCH1DATL = 0xabU;
    ITE_ADC_SCAN_MASK = 0x02U;
    g_adc_init_idx = 0U;
    g_adc_init_mask = 0x02U;
    adc_post_enable_init();
    sim_record(
        (adc_table_read_word(1U) == 0x02abU) && (g_adc_init_idx == 2U),
        "adc_post_enable_init: ch1 DATM=0x02/DATL=0xab -> 0x02ab (not swapped)"
    );

    /* 10. tsl_read_irdata logs FMT_TSL_IR and tsl_dump_regs_84_86 reads 0x84..0x87 */
    m_log_cnt = 0U;
    m_tsl_rd_mask = 0U;
    {
        uint16_t ir = tsl_read_irdata();
        tsl_dump_regs_84_86();
        sim_record(
            (ir == 0x1234U) && (m_log_cnt == 1U) && (m_tsl_rd_mask == 0x0fU),
            "tsl_read_irdata logs IRdata + tsl_dump_regs_84_86 reads 0x84..0x87"
        );
    }

    /* 11. tsl_read_and_update boundaries: vis==0x10 (<=0x10), vis==0x20 (>=0x20 thresh, <=0x20 PWM), vis==0x21 (PWM=0) */
    m_tsl_vis_hi = 0x00U;
    m_tsl_vis_lo = 0x10U;
    m_tsl_wr_cnt = 0U;
    m_last_pwm_pct = 0xffU;
    (void)tsl_read_and_update();
    {
        uint8_t ok10 = (m_tsl_wr_cnt == 4U) && (m_tsl_wr_val[0] == 0x00U) &&
                       (m_tsl_wr_val[2] == 0x10U) && (m_last_pwm_pct == 100U);
        m_tsl_vis_lo = 0x20U;
        m_tsl_wr_cnt = 0U;
        m_last_pwm_pct = 0xffU;
        (void)tsl_read_and_update();
        {
            uint8_t ok20 = (m_tsl_wr_cnt == 4U) && (m_tsl_wr_val[0] == 0x10U) &&
                           (m_tsl_wr_val[2] == 0xffU) && (m_tsl_wr_val[3] == 0xffU) &&
                           (m_last_pwm_pct == 100U);
            m_tsl_vis_lo = 0x21U;
            m_tsl_wr_cnt = 0U;
            m_last_pwm_pct = 0xffU;
            (void)tsl_read_and_update();
            sim_record(
                ok10 && ok20 && (m_last_pwm_pct == 0U),
                "tsl_read_and_update: vis==0x10 (<=), vis==0x20 (thresh>=/PWM<=), vis==0x21 (PWM 0)"
            );
        }
    }

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 4: ite_bank.asm trampolines (__sdcc_banked_call/ret/jump)
# ---------------------------------------------------------------------------

TEST_ITE_BANK_C = r"""
#include "sdcc_compat.h"
#include "sim_harness.h"

/* Assembly helper probes compiled in bank_probe.asm against real src/ite_bank.asm */
extern uint8_t probe_banked_call_ea0(void);
extern uint8_t probe_banked_call_ea1_p1hi(void);
extern uint8_t probe_banked_nested(void);
extern uint8_t probe_banked_jump_ea0(void);
extern uint8_t probe_banked_jump_ea1(void);

/* Shared XDATA inspection slots filled by bank_probe.asm */
__xdata volatile uint8_t g_bk_callee_p1  = 0U;
__xdata volatile uint8_t g_bk_callee_ie  = 0U;
__xdata volatile uint8_t g_bk_callee_cy  = 0U;
__xdata volatile uint8_t g_bk_callee_sp  = 0U;
__xdata volatile uint8_t g_bk_ret_p1     = 0U;
__xdata volatile uint8_t g_bk_ret_ie     = 0U;
__xdata volatile uint8_t g_bk_ret_cy     = 0U;
__xdata volatile uint8_t g_bk_sp_before  = 0U;
__xdata volatile uint8_t g_bk_sp_after   = 0U;
__xdata volatile uint8_t g_bk_nested_p1a = 0U;
__xdata volatile uint8_t g_bk_nested_p1b = 0U;
__xdata volatile uint8_t g_bk_nested_p1c = 0U;
__xdata volatile uint8_t g_bk_nested_p1d = 0U;

void main(void)
{
    uint8_t ok;

    /* 1. __sdcc_banked_call + __sdcc_banked_ret with EA=0, P1[7:3]=0xa8,
     *    R2=0xf2 (masked to bank 2), 32-bit arg/ret in DPL:DPH:B:A, CY, R1..R7, SP. */
    ok = probe_banked_call_ea0();
    sim_record(
        (ok == 1U) &&
        (g_bk_callee_p1 == 0xaaU) &&
        (g_bk_callee_ie == 0x0aU) &&
        (g_bk_callee_cy == 1U) &&
        (g_bk_callee_sp == (uint8_t)(g_bk_sp_before + 3U)) &&
        (g_bk_ret_p1 == 0xa9U) &&
        (g_bk_ret_ie == 0x0aU) &&
        (g_bk_ret_cy == 0U) &&
        (g_bk_sp_after == g_bk_sp_before),
        "ite_bank call+ret EA=0: P1[2:0] switch/restore, P1[7:3] intact, EA=0 kept, regs+CY+SP intact"
    );

    /* 2. __sdcc_banked_call + __sdcc_banked_ret with EA=1 AND callee mutating P1[7:3]:
     *    verifies EA=1 restored, CY=1 return value preserved, and callee's P1[7:3] not clobbered. */
    ok = probe_banked_call_ea1_p1hi();
    sim_record(
        (ok == 1U) &&
        (g_bk_callee_p1 == 0x53U) &&
        (g_bk_callee_ie == 0x82U) &&
        (g_bk_callee_cy == 0U) &&
        (g_bk_ret_p1 == 0xc1U) &&
        (g_bk_ret_ie == 0x82U) &&
        (g_bk_ret_cy == 1U) &&
        (g_bk_sp_after == g_bk_sp_before),
        "ite_bank call+ret EA=1: callee P1[7:3] mutation preserved, EA=1 & CY=1 & 32b ret intact"
    );

    /* 3. Nested banked calls: BANK0 (1) -> BANK1 (2) -> BANK2 (3) -> BANK1 (2) -> BANK0 (1) */
    ok = probe_banked_nested();
    sim_record(
        (ok == 1U) &&
        (g_bk_nested_p1a == 0x72U) &&
        (g_bk_nested_p1b == 0x73U) &&
        (g_bk_nested_p1c == 0x72U) &&
        (g_bk_nested_p1d == 0x71U) &&
        (g_bk_sp_after == g_bk_sp_before),
        "ite_bank nested call+ret: BANK0->BANK1->BANK2->BANK1->BANK0 P1[7:3]+SP intact"
    );

    /* 4. __sdcc_banked_jump with EA=0: tail-call BANK1 -> BANK2 -> direct ret to BANK0 */
    ok = probe_banked_jump_ea0();
    sim_record(
        (ok == 1U) &&
        (g_bk_callee_p1 == 0x33U) &&
        (g_bk_callee_ie == 0x05U) &&
        (g_bk_callee_cy == 1U) &&
        (g_bk_callee_sp == (uint8_t)(g_bk_sp_before + 3U)) &&
        (g_bk_ret_p1 == 0x31U) &&
        (g_bk_ret_ie == 0x05U) &&
        (g_bk_ret_cy == 0U) &&
        (g_bk_sp_after == g_bk_sp_before),
        "ite_bank jump EA=0: tail-switch BANK1->BANK2, no extra P1 push, ret->BANK0, EA=0 kept"
    );

    /* 5. __sdcc_banked_jump with EA=1: verifies EA=1, P1[7:3], CY=1, regs, SP preserved */
    ok = probe_banked_jump_ea1();
    sim_record(
        (ok == 1U) &&
        (g_bk_callee_p1 == 0xe3U) &&
        (g_bk_callee_ie == 0x84U) &&
        (g_bk_callee_cy == 0U) &&
        (g_bk_callee_sp == (uint8_t)(g_bk_sp_before + 3U)) &&
        (g_bk_ret_p1 == 0xe1U) &&
        (g_bk_ret_ie == 0x84U) &&
        (g_bk_ret_cy == 1U) &&
        (g_bk_sp_after == g_bk_sp_before),
        "ite_bank jump EA=1: tail-switch preserves EA=1, P1[7:3], CY, regs, and SP"
    );

    sim_done();
}
"""

TEST_ITE_BANK_PROBE_ASM = r"""
	.module bank_probe

_P1	= 0x90
_IE	= 0xa8
_SP	= 0x81
_PSW	= 0xd0

	.globl __sdcc_banked_call
	.globl __sdcc_banked_ret
	.globl __sdcc_banked_jump

	.globl _g_bk_callee_p1
	.globl _g_bk_callee_ie
	.globl _g_bk_callee_cy
	.globl _g_bk_callee_sp
	.globl _g_bk_ret_p1
	.globl _g_bk_ret_ie
	.globl _g_bk_ret_cy
	.globl _g_bk_sp_before
	.globl _g_bk_sp_after
	.globl _g_bk_nested_p1a
	.globl _g_bk_nested_p1b
	.globl _g_bk_nested_p1c
	.globl _g_bk_nested_p1d

	.globl _probe_banked_call_ea0
	.globl _probe_banked_call_ea1_p1hi
	.globl _probe_banked_nested
	.globl _probe_banked_jump_ea0
	.globl _probe_banked_jump_ea1

	.area CSEG (CODE)

;--------------------------------------------------------------------------
; Helper: probe_banked_call_ea0
;   Tests __sdcc_banked_call + __sdcc_banked_ret with EA=0, P1=0xa9, IE=0x0a,
;   R2=0xf2 (bank 2 with upper garbage bits), DPL:DPH:B:A = 11:22:33:44,
;   CY=1, R3..R7 = 0x33..0x77; callee returns DPL:DPH:B:A = de:ad:be:ef,
;   CY=0, R1..R7 = 0x11..0x77.
;--------------------------------------------------------------------------
_probe_banked_call_ea0::
	mov	_IE, #0x0a
	mov	_P1, #0xa9
	mov	dptr, #_g_bk_sp_before
	mov	a, _SP
	movx	@dptr, a

	mov	r3, #0x33
	mov	r4, #0x44
	mov	r5, #0x55
	mov	r6, #0x66
	mov	r7, #0x77
	mov	dpl, #0x11
	mov	dph, #0x22
	mov	b, #0x33
	mov	a, #0x44
	setb	c
	mov	r0, #callee_ea0
	mov	r1, #(callee_ea0 >> 8)
	mov	r2, #0xf2
	lcall	__sdcc_banked_call

	; Check returned registers + CY before touching them
	jc	ea0_fail
	cjne	a, #0xef, ea0_fail
	mov	a, b
	cjne	a, #0xbe, ea0_fail
	mov	a, dpl
	cjne	a, #0xde, ea0_fail
	mov	a, dph
	cjne	a, #0xad, ea0_fail
	cjne	r1, #0x11, ea0_fail
	cjne	r2, #0x22, ea0_fail
	cjne	r3, #0x33, ea0_fail
	cjne	r4, #0x44, ea0_fail
	cjne	r5, #0x55, ea0_fail
	cjne	r6, #0x66, ea0_fail
	cjne	r7, #0x77, ea0_fail

	mov	dptr, #_g_bk_ret_cy
	clr	a
	rlc	a
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_sp_after
	mov	a, _SP
	movx	@dptr, a
	mov	dpl, #0x01
	ret

ea0_fail:
	mov	dpl, #0x00
	ret

callee_ea0:
	jnc	callee_ea0_bad
	cjne	a, #0x44, callee_ea0_bad
	mov	a, b
	cjne	a, #0x33, callee_ea0_bad
	mov	a, dpl
	cjne	a, #0x11, callee_ea0_bad
	mov	a, dph
	cjne	a, #0x22, callee_ea0_bad
	cjne	r3, #0x33, callee_ea0_bad
	cjne	r4, #0x44, callee_ea0_bad
	cjne	r5, #0x55, callee_ea0_bad
	cjne	r6, #0x66, callee_ea0_bad
	cjne	r7, #0x77, callee_ea0_bad

	mov	dptr, #_g_bk_callee_cy
	mov	a, #0x01
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_sp
	mov	a, _SP
	movx	@dptr, a

	mov	r1, #0x11
	mov	r2, #0x22
	mov	r3, #0x33
	mov	r4, #0x44
	mov	r5, #0x55
	mov	r6, #0x66
	mov	r7, #0x77
	mov	dpl, #0xde
	mov	dph, #0xad
	mov	b, #0xbe
	mov	a, #0xef
	clr	c
	ljmp	__sdcc_banked_ret

callee_ea0_bad:
	mov	dpl, #0x00
	ljmp	__sdcc_banked_ret

;--------------------------------------------------------------------------
; Helper: probe_banked_call_ea1_p1hi
;   EA=1 (IE=0x82, Timer0 disabled so no IRQ fires), P1=0x51 -> bank 3 (0x53),
;   callee mutates P1[7:3] to 0xc0 (P1=0xc3), returns CY=1 + 55:66:77:88.
;--------------------------------------------------------------------------
_probe_banked_call_ea1_p1hi::
	mov	_IE, #0x82
	mov	_P1, #0x51
	mov	dptr, #_g_bk_sp_before
	mov	a, _SP
	movx	@dptr, a

	mov	dpl, #0x01
	mov	dph, #0x02
	mov	b, #0x03
	mov	a, #0x04
	clr	c
	mov	r0, #callee_ea1
	mov	r1, #(callee_ea1 >> 8)
	mov	r2, #0x03
	lcall	__sdcc_banked_call

	jnc	ea1_fail
	cjne	a, #0x88, ea1_fail
	mov	a, b
	cjne	a, #0x77, ea1_fail
	mov	a, dpl
	cjne	a, #0x55, ea1_fail
	mov	a, dph
	cjne	a, #0x66, ea1_fail

	mov	dptr, #_g_bk_ret_cy
	mov	a, #0x01
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_sp_after
	mov	a, _SP
	movx	@dptr, a
	mov	_IE, #0x00
	mov	dpl, #0x01
	ret

ea1_fail:
	mov	_IE, #0x00
	mov	dpl, #0x00
	ret

callee_ea1:
	jc	callee_ea1_bad
	mov	dptr, #_g_bk_callee_cy
	clr	a
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_ie
	mov	a, _IE
	movx	@dptr, a
	; Mutate P1[7:3] to 0xc0 while keeping bank 3
	mov	_P1, #0xc3
	mov	dpl, #0x55
	mov	dph, #0x66
	mov	b, #0x77
	mov	a, #0x88
	setb	c
	ljmp	__sdcc_banked_ret

callee_ea1_bad:
	clr	c
	ljmp	__sdcc_banked_ret

;--------------------------------------------------------------------------
; Helper: probe_banked_nested
;   BANK0 (0x71) -> BANK1 (0x72) -> BANK2 (0x73) -> BANK1 (0x72) -> BANK0 (0x71)
;--------------------------------------------------------------------------
_probe_banked_nested::
	mov	_IE, #0x00
	mov	_P1, #0x71
	mov	dptr, #_g_bk_sp_before
	mov	a, _SP
	movx	@dptr, a

	mov	r0, #nested_b1
	mov	r1, #(nested_b1 >> 8)
	mov	r2, #0x02
	lcall	__sdcc_banked_call

	mov	dptr, #_g_bk_nested_p1d
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_sp_after
	mov	a, _SP
	movx	@dptr, a
	mov	dpl, #0x01
	ret

nested_b1:
	mov	dptr, #_g_bk_nested_p1a
	mov	a, _P1
	movx	@dptr, a
	mov	r0, #nested_b2
	mov	r1, #(nested_b2 >> 8)
	mov	r2, #0x03
	lcall	__sdcc_banked_call
	mov	dptr, #_g_bk_nested_p1c
	mov	a, _P1
	movx	@dptr, a
	ljmp	__sdcc_banked_ret

nested_b2:
	mov	dptr, #_g_bk_nested_p1b
	mov	a, _P1
	movx	@dptr, a
	ljmp	__sdcc_banked_ret

;--------------------------------------------------------------------------
; Helper: probe_banked_jump_ea0
;   BANK0 (0x31, EA=0, IE=0x05) -> banked_call BANK1 -> banked_jump BANK2 ->
;   banked_ret directly back to BANK0 (0x31).
;--------------------------------------------------------------------------
_probe_banked_jump_ea0::
	mov	_IE, #0x05
	mov	_P1, #0x31
	mov	dptr, #_g_bk_sp_before
	mov	a, _SP
	movx	@dptr, a

	mov	r0, #jmp_b1_ea0
	mov	r1, #(jmp_b1_ea0 >> 8)
	mov	r2, #0x02
	lcall	__sdcc_banked_call

	jc	jea0_fail
	cjne	a, #0xaa, jea0_fail
	mov	a, b
	cjne	a, #0xbb, jea0_fail
	mov	a, dpl
	cjne	a, #0xcc, jea0_fail
	mov	a, dph
	cjne	a, #0xdd, jea0_fail

	mov	dptr, #_g_bk_ret_cy
	clr	a
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_sp_after
	mov	a, _SP
	movx	@dptr, a
	mov	dpl, #0x01
	ret

jea0_fail:
	mov	dpl, #0x00
	ret

jmp_b1_ea0:
	mov	r3, #0x93
	mov	r4, #0x94
	mov	r5, #0x95
	mov	r6, #0x96
	mov	r7, #0x97
	mov	dpl, #0x12
	mov	dph, #0x34
	mov	b, #0x56
	mov	a, #0x78
	setb	c
	mov	r0, #jmp_b2_ea0
	mov	r1, #(jmp_b2_ea0 >> 8)
	mov	r2, #0x03
	ljmp	__sdcc_banked_jump

jmp_b2_ea0:
	jnc	jmp_b2_ea0_bad
	cjne	a, #0x78, jmp_b2_ea0_bad
	mov	a, b
	cjne	a, #0x56, jmp_b2_ea0_bad
	mov	a, dpl
	cjne	a, #0x12, jmp_b2_ea0_bad
	mov	a, dph
	cjne	a, #0x34, jmp_b2_ea0_bad
	cjne	r3, #0x93, jmp_b2_ea0_bad
	cjne	r4, #0x94, jmp_b2_ea0_bad
	cjne	r5, #0x95, jmp_b2_ea0_bad
	cjne	r6, #0x96, jmp_b2_ea0_bad
	cjne	r7, #0x97, jmp_b2_ea0_bad

	mov	dptr, #_g_bk_callee_cy
	mov	a, #0x01
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_sp
	mov	a, _SP
	movx	@dptr, a

	mov	dpl, #0xcc
	mov	dph, #0xdd
	mov	b, #0xbb
	mov	a, #0xaa
	clr	c
	ljmp	__sdcc_banked_ret

jmp_b2_ea0_bad:
	mov	a, #0x00
	ljmp	__sdcc_banked_ret

;--------------------------------------------------------------------------
; Helper: probe_banked_jump_ea1
;   BANK0 (0xe1, EA=1, IE=0x84) -> banked_call BANK1 -> banked_jump BANK2 ->
;   banked_ret directly back to BANK0 (0xe1).
;--------------------------------------------------------------------------
_probe_banked_jump_ea1::
	mov	_IE, #0x84
	mov	_P1, #0xe1
	mov	dptr, #_g_bk_sp_before
	mov	a, _SP
	movx	@dptr, a

	mov	r0, #jmp_b1_ea1
	mov	r1, #(jmp_b1_ea1 >> 8)
	mov	r2, #0x02
	lcall	__sdcc_banked_call

	jnc	jea1_fail
	cjne	a, #0x42, jea1_fail

	mov	dptr, #_g_bk_ret_cy
	mov	a, #0x01
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_ret_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_sp_after
	mov	a, _SP
	movx	@dptr, a
	mov	_IE, #0x00
	mov	dpl, #0x01
	ret

jea1_fail:
	mov	_IE, #0x00
	mov	dpl, #0x00
	ret

jmp_b1_ea1:
	clr	c
	mov	a, #0x24
	mov	r0, #jmp_b2_ea1
	mov	r1, #(jmp_b2_ea1 >> 8)
	mov	r2, #0x03
	ljmp	__sdcc_banked_jump

jmp_b2_ea1:
	jc	jmp_b2_ea1_bad
	cjne	a, #0x24, jmp_b2_ea1_bad
	mov	dptr, #_g_bk_callee_cy
	clr	a
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_p1
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_ie
	mov	a, _IE
	movx	@dptr, a
	mov	dptr, #_g_bk_callee_sp
	mov	a, _SP
	movx	@dptr, a
	mov	a, #0x42
	setb	c
	ljmp	__sdcc_banked_ret

jmp_b2_ea1_bad:
	clr	c
	ljmp	__sdcc_banked_ret
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 5: power.c state machine, polarity, init, reset & backup
# ---------------------------------------------------------------------------

TEST_POWER_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Functions under test from src/power.c */
extern void cix_function_init(void);
extern uint8_t dc_power_on_check(void);
extern uint8_t log_ac_dc_status(void);
extern void check_power_on_reason(void);
extern void ec_power_state_handler(void);
extern void led_blink_update(void);
extern void ec_reset(void);
extern void ec_read_backup_regs(void);
extern void ec_write_backup_reg(void);
extern void ec_backup_regs_sync(uint32_t power_off_reason);
extern uint32_t ec_backup_get_power_off_reason(void);
extern void power_seq_sx_to_s0(const __code pwr_seq_entry_t *table, uint8_t step_count, const char *label);

/* 8051 Timer 0 SFRs for simulating async button release during dc_power_on_check() */
SFR_AT(SFR_TCON, 0x88);
SFR_AT(SFR_TMOD, 0x89);
SFR_AT(SFR_TL0,  0x8a);
SFR_AT(SFR_TH0,  0x8c);
SFR_AT(SFR_IE,   0xa8);

/* --- Mock state & telemetry counters --- */
static __xdata uint8_t  m_uart2_init_cnt = 0U;
static __xdata uint8_t  m_smbus_ab_cnt = 0U;
static __xdata uint8_t  m_pmic1_rd_cnt = 0U;
static __xdata uint8_t  m_pmic2_rd_cnt = 0U;
static __xdata uint8_t  m_pmic1_val = 0U;
static __xdata uint8_t  m_pmic2_val = 0U;
static __xdata uint8_t  m_wuc_cnt = 0U;
static __xdata uint8_t  m_timer2_stop_cnt = 0U;
static __xdata uint8_t  m_delay_ms_cnt = 0U;
static __xdata uint8_t  m_rsoc_calls = 0U;
static __xdata uint8_t  m_rsoc_seq[4] = { 3U, 3U, 10U, 10U };
static __xdata uint8_t  m_btn_release_mode = 0U; /* 1=release during debounce, 2=release via T0 ISR */
static __xdata uint8_t  m_wgpio_cnt = 0U;
static __xdata uint8_t  m_wgpio_last_pin = 0U;
static __xdata uint8_t  m_wgpio_last_val = 0U;
static __xdata uint8_t  m_pwm_cnt = 0U;
static __xdata uint8_t  m_pwm_last_duty = 0xffU;
static __xdata uint8_t  m_fan_upd_cnt = 0U;
static __xdata uint8_t  m_g3_step_cnt = 0U;
static __xdata uint8_t  m_ac_step_cnt = 0U;
static __xdata uint8_t  m_dc_step_cnt = 0U;
static __xdata uint32_t m_wdt_timeout_ms = 0UL;
static __xdata uint8_t  m_backup_flash[5] = { 0U, 0U, 0U, 0U, 0U };
static __xdata uint8_t  m_erase_cnt = 0U;
static __xdata uint8_t  m_irq_dis_cnt = 0U;
static __xdata uint8_t  m_irq_en_cnt = 0U;
static __xdata uint8_t  m_step_wait_ticks = 0U;
static __xdata uint8_t  m_log_resume_seen = 0U;
static __xdata uint8_t  m_t0_mode = 0U; /* 1=release PWR_BTN_N, 2=clear g_tmr0_countdown_a */

void isr_test_t0(void) INTERRUPT(1)
{
    if (m_t0_mode == 1U) {
        SFR_TCON &= (uint8_t)~0x10U; /* stop TR0 */
        ITE_GPIO_GPDRB |= 0x08U;     /* release PWR_BTN_N */
    } else if (m_t0_mode == 2U) {
        g_tmr0_countdown_a = 0U;
        SFR_TH0 = 0xffU;
        SFR_TL0 = 0x80U;
    }
}

static void start_t0_countdown_tick(void)
{
    m_t0_mode = 2U;
    SFR_TMOD = 0x01U;
    SFR_TH0 = 0xffU;
    SFR_TL0 = 0x80U;
    SFR_TCON = 0x10U; /* TR0 = 1 */
    SFR_IE = 0x82U;   /* EA = 1, ET0 = 1 */
}

static void stop_t0(void)
{
    SFR_IE = 0x00U;
    SFR_TCON = 0x00U;
    m_t0_mode = 0U;
}

/* --- Stubs for external functions referenced by src/power.c --- */
void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    (void)enable;
    /* Detect OS_Resume log banner ("OS resume...") */
    if (fmt[0] == 'O' && fmt[1] == 'S' && fmt[2] == ' ' && fmt[3] == 'r') {
        m_log_resume_seen++;
    }
}
void disable_global_irqs(void) { m_irq_dis_cnt++; }
void enable_global_irqs(void) { m_irq_en_cnt++; }
void timer1_delay_ms(uint16_t ms) { (void)ms; m_delay_ms_cnt++; }
void busy_wait_nop_loops(uint16_t loops)
{
    if (loops == 200U) {
        if (m_btn_release_mode == 1U) {
            /* Simulate early release before debounce completes */
            ITE_GPIO_GPDRB |= 0x08U;
        } else if (m_btn_release_mode == 2U) {
            /* Keep button held across debounce, then release via T0 ISR in while loop */
            m_t0_mode = 1U;
            SFR_TMOD = 0x01U;
            SFR_TH0 = 0xffU;
            SFR_TL0 = 0xc0U;
            SFR_TCON = 0x10U; /* TR0 = 1 */
            SFR_IE = 0x82U;   /* EA = 1, ET0 = 1 */
        }
    }
}

void ite_wuc_enable_pin(uint8_t pin_idx, uint8_t edge_mode, uint8_t intc_en)
{
    (void)pin_idx; (void)edge_mode; (void)intc_en;
    m_wuc_cnt++;
}
void smbus_slave_ab_init(uint8_t sub_a, uint8_t sub_b,
                         uint8_t addr_a1, uint8_t addr_a2,
                         uint8_t addr_b1, uint8_t addr_b2)
{
    (void)sub_a; (void)sub_b;
    (void)addr_a1; (void)addr_a2; (void)addr_b1; (void)addr_b2;
    m_smbus_ab_cnt++;
}
void uart2_init(void) { m_uart2_init_cnt++; }
void ite_adc_init(void) {}
void fan0_pwm_init(void) {}
void fan1_pwm_init(void) {}
void fan_control_update(void) { m_fan_upd_cnt++; }
void gpio_config_gcr_mux_cbc9(void) {}
void charger_sc8886_init(void) {}
void bat_poll_status_and_protect(void) {}
void bat_refresh_static_info(void) {}
uint8_t bat_read_rsoc(void)
{
    uint8_t idx = (m_rsoc_calls < 3U) ? m_rsoc_calls : 3U;
    m_rsoc_calls++;
    return m_rsoc_seq[idx];
}
uint8_t rPMIC15475_byte(uint8_t reg, uint8_t *out_val)
{
    (void)reg;
    m_pmic1_rd_cnt++;
    *out_val = 0xa1U;
    m_pmic1_val = *out_val;
    return 1U;
}
uint8_t rPMIC25475_byte(uint8_t reg, uint8_t *out_val)
{
    (void)reg;
    m_pmic2_rd_cnt++;
    *out_val = 0xb2U;
    m_pmic2_val = *out_val;
    return 1U;
}
void charge_mode_periodic(void) {}
void timer2_hw_stop(void) { m_timer2_stop_cnt++; }
void ite_etwd_watchdog_init(uint32_t timeout_ms) { m_wdt_timeout_ms = timeout_ms; }
void smfi_set_mode_flag(uint8_t mode) { (void)mode; }
uint8_t flash_backup_read_byte(uint8_t bank, uint8_t mid, uint8_t low)
{
    (void)bank; (void)mid;
    return (low >= 0xfbU) ? m_backup_flash[(uint8_t)(low - 0xfbU)] : 0xffU;
}
void flash_backup_write_byte(uint8_t bank, uint8_t mid, uint8_t low, uint8_t val)
{
    (void)bank; (void)mid;
    if (low >= 0xfbU) {
        m_backup_flash[(uint8_t)(low - 0xfbU)] = val;
    }
}
uint8_t flash_backup_erase_sector(uint8_t bank, uint8_t mid, uint8_t low)
{
    uint8_t i;
    (void)bank; (void)mid; (void)low;
    m_erase_cnt++;
    for (i = 0U; i < 5U; i++) {
        m_backup_flash[i] = 0xffU;
    }
    return 1U;
}
void early_boot_state_init(void) {}
void OS_WGPIO(uint8_t pin_id, uint8_t value)
{
    m_wgpio_cnt++;
    m_wgpio_last_pin = pin_id;
    m_wgpio_last_val = value;
}
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct)
{
    (void)channel;
    m_pwm_cnt++;
    m_pwm_last_duty = duty_pct;
}

/* Power sequence step mocks: clear g_tmr0_countdown_a so single-threaded sim advances */
static uint8_t step_ok_ac(void) { g_tmr0_countdown_a = 0U; m_ac_step_cnt++; return 1U; }
static uint8_t step_ok_dc(void) { g_tmr0_countdown_a = 0U; m_dc_step_cnt++; return 1U; }

uint8_t gpio_stage_check_alw_pg_a4(void) { return step_ok_ac(); }
uint8_t gpio_stage_board_id_check_a5(void) { return step_ok_ac(); }
uint8_t enter_charge_mode(void) { return step_ok_ac(); }
uint8_t gpio_stage_mark_a7(void) { return step_ok_ac(); }
uint8_t gpio_stage_check_slp3_slp5_a8(void) { return step_ok_ac(); }
uint8_t pmic_set_stage_ab(void) { return step_ok_ac(); }
uint8_t pmic_update_sku_enter_s0(void) { return step_ok_ac(); }
uint8_t gpio_stage_check_s0_pg_ad(void) { return step_ok_ac(); }
uint8_t gpio_stage_mark_b0(void) { return step_ok_ac(); }

uint8_t gpio_stage_check_alw_pg_d4(void) { return step_ok_dc(); }
uint8_t gpio_stage_board_id_check_d6(void) { return step_ok_dc(); }
uint8_t gpio_stage_pulse_seq_d7(void) { return step_ok_dc(); }
uint8_t gpio_stage_check_slp3_slp5_d8(void)
{
    g_tmr0_countdown_a = 0U;
    if (m_step_wait_ticks > 0U) {
        m_step_wait_ticks--;
        g_charge_tick_flag = 1U;
        return 0U;
    }
    m_dc_step_cnt++;
    return 1U;
}
uint8_t gpio_stage_assert_j7_d0_d9(void) { return step_ok_dc(); }
uint8_t pmic_update_sku_exit_s0(void) { return step_ok_dc(); }
uint8_t pmic_enable_rails_ok_d13a(void) { g_tmr0_countdown_a = 0U; m_g3_step_cnt++; return 1U; }
uint8_t gpio_stage_check_s0_pg_dc(void) { return step_ok_dc(); }

static const __code pwr_seq_entry_t s_hold_test_tbl[1] = {
    { PWR_STEP_SLP_D8, 0U, 1U }
};

/* Helper: reset power-seq countdown inside check_power_on_reason via Timer 0 ISR */
void main(void)
{
    uint8_t r;
    uint8_t i;

    /* 1. log_ac_dc_status(): active-low GPDRB bit0 (AC_IN_N) and bit2 (DC_IN_N) */
    ITE_GPIO_GPDRB = 0x04U; /* AC in (0), DC out (1) */
    r = log_ac_dc_status();
    sim_record(r == PWR_REASON_AC, "log_ac_dc_status: AC=0,DC=1 -> PWR_REASON_AC");

    ITE_GPIO_GPDRB = 0x00U; /* AC in (0), DC in (0) */
    r = log_ac_dc_status();
    sim_record(r == PWR_REASON_AC, "log_ac_dc_status: AC=0,DC=0 -> PWR_REASON_AC (priority)");

    ITE_GPIO_GPDRB = 0x01U; /* AC out (1), DC in (0) */
    r = log_ac_dc_status();
    sim_record(r == PWR_REASON_DC, "log_ac_dc_status: AC=1,DC=0 -> PWR_REASON_DC");

    ITE_GPIO_GPDRB = 0x05U; /* AC out (1), DC out (1) */
    r = log_ac_dc_status();
    sim_record(r == PWR_REASON_UNKNOWN, "log_ac_dc_status: AC=1,DC=1 -> PWR_REASON_UNKNOWN");

    /* 2. dc_power_on_check(): auto-on, not pressed, early release, valid hold+release */
    g_backup_auto_pwr_on = 1U;
    ITE_GPIO_GPDRJ = 0x00U;
    r = dc_power_on_check();
    sim_record((r == 1U) && (g_pwr_seq_stage == 0x30U) && ((ITE_GPIO_GPDRJ & 0x10U) == 0U),
               "dc_power_on_check: auto_pwr_on=1 -> stage 0x30, ret 1");

    g_backup_auto_pwr_on = 0U;
    ITE_GPIO_GPCRB4 = 0x00U;
    ITE_GPIO_GPDRB = 0x18U; /* bit3=1 (not pressed), bit4=1 (power hold high) */
    r = dc_power_on_check();
    sim_record((r == 0U) && (g_pwr_seq_stage == 0x40U) &&
               (ITE_GPIO_GPCRB4 == 0x40U) && ((ITE_GPIO_GPDRB & 0x10U) == 0U),
               "dc_power_on_check: btn not pressed -> self-shutdown, stage 0x40, ret 0");

    m_btn_release_mode = 1U;
    m_timer2_stop_cnt = 0U;
    ITE_GPIO_GPDRB = 0x10U; /* bit3=0 (pressed); mock releases during debounce */
    r = dc_power_on_check();
    sim_record((r == 0U) && (m_timer2_stop_cnt == 1U),
               "dc_power_on_check: early release during debounce -> ret 0");

    m_btn_release_mode = 2U;
    m_timer2_stop_cnt = 0U;
    ITE_GPIO_GPDRB = 0x10U; /* bit3=0 held across debounce, T0 ISR releases in while loop */
    r = dc_power_on_check();
    SFR_IE = 0x00U;
    m_btn_release_mode = 0U;
    sim_record((r == 1U) && (g_pwr_seq_stage == 0xd0U) && (m_timer2_stop_cnt == 1U),
               "dc_power_on_check: held across debounce + released -> stage 0xd0, ret 1");

    /* 3. cix_function_init(): uart2_init called, GPCRB3=0x80, WUC x20, PMIC stack-local ptrs */
    ITE_GPIO_GPCRB3 = 0x00U;
    cix_function_init();
    sim_record((m_uart2_init_cnt == 1U) && (m_smbus_ab_cnt == 1U) &&
               (ITE_GPIO_GPCRB3 == 0x80U) && (m_wuc_cnt == 20U) &&
               (g_ec_version_tag[0] == '0') && (g_ec_version_tag[1] == '.') && (g_ec_version_tag[2] == '1') &&
               (m_pmic1_rd_cnt == 1U) && (m_pmic2_rd_cnt == 1U) &&
               (m_pmic1_val == 0xa1U) && (m_pmic2_val == 0xb2U),
               "cix_function_init: uart2_init, GPCRB3=0x80, 20 WUC pins, PMIC local ptrs");

    /* 4. ec_power_state_handler(): SD -> G3 -> G3PP, G3 -> SD (AC plug), G3 -> S0 resume */
    g_sys_power_state = PWR_STATE_SD;
    g_pwr_state_prev = PWR_STATE_SD;
    g_ac_remove_cnt = 0U;
    ITE_GPIO_GPDRH = 0xa0U; /* bit7=SLP_STATE=1, bit5=RAIL_EN=1 */
    ITE_GPIO_GPDRD = 0x80U; /* bit7=RAIL_EN=1 */
    ITE_GPIO_GPDRB = 0x00U; /* AC=0 (present), DC=0 (present) */
    ec_power_state_handler();
    sim_record((g_sys_power_state == PWR_STATE_SD) && (g_ac_remove_cnt == 0U),
               "ec_power_state_handler: SD with AC present stays SD");

    ITE_GPIO_GPDRB = 0x01U; /* AC=1 (absent), DC=0 (present) */
    ec_power_state_handler();
    sim_record((g_sys_power_state == PWR_STATE_SD) && (g_ac_remove_cnt == 1U),
               "ec_power_state_handler: SD AC removed tick 1 -> ac_remove_cnt=1");

    ec_power_state_handler();
    sim_record((g_sys_power_state == PWR_STATE_G3) && (g_pwr_state_prev == PWR_STATE_G3) &&
               (g_ac_remove_cnt == 0U) &&
               ((ITE_GPIO_GPDRH & 0x20U) == 0U) && ((ITE_GPIO_GPDRD & 0x80U) == 0U),
               "ec_power_state_handler: SD AC removed tick 2 -> rails off, SD->G3");

    /* G3 -> G3PP after 30 ticks with AC=1, DC=0 */
    g_dc_shutdown_cnt = 0U;
    g_pwr_btn_release_flag = 1U;
    ITE_GPIO_GPDRB = 0x11U; /* AC=1, DC=0, SELF_SHDN=1 */
    ITE_GPIO_GPCRB4 = 0x00U;
    for (i = 0U; i < 29U; i++) {
        ec_power_state_handler();
    }
    sim_record((g_sys_power_state == PWR_STATE_G3) && (g_dc_shutdown_cnt == 29U),
               "ec_power_state_handler: G3 DC-only 29 ticks stays G3");

    ec_power_state_handler();
    sim_record((g_sys_power_state == PWR_STATE_G3PP) && (g_pwr_state_prev == PWR_STATE_G3PP) &&
               (g_dc_shutdown_cnt == 0U) && (g_pwr_btn_release_flag == 0U) &&
               (ITE_GPIO_GPCRB4 == 0x40U) && ((ITE_GPIO_GPDRB & 0x10U) == 0U),
               "ec_power_state_handler: G3 DC-only tick 30 -> self-shutdown, G3->G3PP");

    /* G3PP re-asserts self-shutdown only when AC=1 & DC=0 */
    ITE_GPIO_GPCRB4 = 0x00U;
    ITE_GPIO_GPDRB = 0x10U; /* AC=0 (present), DC=0 */
    ec_power_state_handler();
    sim_record((ITE_GPIO_GPCRB4 == 0x00U) && ((ITE_GPIO_GPDRB & 0x10U) == 0x10U),
               "ec_power_state_handler: G3PP with AC present skips self-shutdown");

    ITE_GPIO_GPDRB = 0x11U; /* AC=1 (absent), DC=0 (present) */
    ec_power_state_handler();
    sim_record((ITE_GPIO_GPCRB4 == 0x40U) && ((ITE_GPIO_GPDRB & 0x10U) == 0U),
               "ec_power_state_handler: G3PP with AC absent+DC present self-shutdowns again");

    /* G3 + AC plug-in -> SD (re-enables rails, clears g_dc_shutdown_cnt) */
    g_sys_power_state = PWR_STATE_G3;
    g_pwr_state_prev = PWR_STATE_G3;
    g_dc_shutdown_cnt = 17U;
    ITE_GPIO_GPDRH = 0x00U;
    ITE_GPIO_GPDRD = 0x00U;
    ITE_GPIO_GPDRB = 0x00U; /* AC=0 (plugged in!) */
    ec_power_state_handler();
    sim_record((g_sys_power_state == PWR_STATE_SD) && (g_pwr_state_prev == PWR_STATE_SD) &&
               (g_dc_shutdown_cnt == 0U) &&
               ((ITE_GPIO_GPDRH & 0x20U) == 0x20U) && ((ITE_GPIO_GPDRD & 0x80U) == 0x80U),
               "ec_power_state_handler: G3 AC plug-in -> rails on, G3->SD");

    /* G3 + PWR_FLAG_G3_RESUME_REQ -> runs G3->S0 seq, clears dc_shutdown_cnt, calls OS_Resume(G3) */
    g_sys_power_state = PWR_STATE_G3;
    g_pwr_state_prev = PWR_STATE_G3;
    g_dc_shutdown_cnt = 12U;
    g_pwr_flags = 0x02U; /* PWR_FLAG_G3_RESUME_REQ */
    ITE_GPIO_GPDRB = 0x05U; /* AC=1, DC=1 (neither AC plug nor DC shutdown) */
    m_g3_step_cnt = 0U;
    m_log_resume_seen = 0U;
    start_t0_countdown_tick();
    ec_power_state_handler();
    stop_t0();
    sim_record((g_sys_power_state == PWR_STATE_S0) && (g_pwr_state_prev == PWR_STATE_S0) &&
               ((g_pwr_flags & 0x02U) == 0U) && (g_dc_shutdown_cnt == 0U) &&
               (m_g3_step_cnt == 1U) && (m_log_resume_seen == 1U),
               "ec_power_state_handler: G3->S0 resume clears flag/dc_cnt & calls OS_Resume(G3)");

    /* G3PP -> S0 must NOT call OS_Resume (prev_state=5 > PWR_STATE_G3) */
    g_sys_power_state = PWR_STATE_S0;
    g_pwr_state_prev = PWR_STATE_G3PP;
    m_log_resume_seen = 0U;
    ec_power_state_handler();
    sim_record((g_pwr_state_prev == PWR_STATE_S0) && (m_log_resume_seen == 0U),
               "ec_power_state_handler: G3PP->S0 skips OS_Resume (prev_state > G3)");

    /* S0 -> STR calls OS_Suspend, STR -> S0 with STR_ACTIVE calls OS_Resume (PWM 100%, fan update, WGPIO) */
    g_sys_power_state = PWR_STATE_STR;
    g_pwr_state_prev = PWR_STATE_S0;
    g_pwr_flags = 0x04U; /* PWR_FLAG_STR_ACTIVE */
    m_wgpio_cnt = 0U; m_pwm_cnt = 0U; m_pwm_last_duty = 0xffU;
    ec_power_state_handler();
    sim_record((g_pwr_state_prev == PWR_STATE_STR) && ((g_pwr_flags & 0x04U) == 0x04U) &&
               (m_wgpio_cnt == 2U) && (m_wgpio_last_val == 0U) &&
               (m_pwm_cnt == 1U) && (m_pwm_last_duty == 0U),
               "ec_power_state_handler: S0->STR calls OS_Suspend (WGPIO=0, PWM=0, keeps STR_ACTIVE)");

    g_sys_power_state = PWR_STATE_S0;
    g_fan_mode_curr = FAN_MODE_AUTO;
    g_tstate_curr = 4U;
    m_wgpio_cnt = 0U; m_pwm_cnt = 0U; m_fan_upd_cnt = 0U; m_log_resume_seen = 0U;
    ec_power_state_handler();
    sim_record((g_pwr_state_prev == PWR_STATE_S0) && (g_tstate_curr == 0U) &&
               (m_pwm_cnt == 1U) && (m_pwm_last_duty == 100U) &&
               (m_fan_upd_cnt == 1U) && (m_wgpio_cnt == 2U) &&
               (m_wgpio_last_val == 1U) && (m_log_resume_seen == 1U),
               "ec_power_state_handler: STR->S0 calls OS_Resume (PWM=100, fan_upd, WGPIO=1)");

    /* 5. check_power_on_reason(): AC path and DC-only low-SoC (<5%) path */
    g_pwr_init_flags = 0U;
    g_ac_present_flag = 0U;
    g_pwr_flags = 0U;
    g_pwr_wake_mask = 0xffU;
    m_ac_step_cnt = 0U;
    ITE_GPIO_GPDRB = 0x04U; /* AC=0 (present), DC=1 (absent) */
    start_t0_countdown_tick();
    check_power_on_reason();
    stop_t0();
    sim_record((g_sys_power_state == PWR_STATE_S0) && ((g_pwr_flags & 0x01U) == 0x01U) &&
               (g_pwr_wake_mask == 0xf0U) && (g_ac_present_flag == 1U) &&
               (g_pwr_init_flags == 0x01U) && (m_ac_step_cnt == 9U),
               "check_power_on_reason: AC boot runs AC seq, sets AC flag & wake mask");

    g_pwr_init_flags = 0U;
    g_ac_present_flag = 0U;
    g_backup_auto_pwr_on = 1U;
    m_rsoc_calls = 0U;
    m_delay_ms_cnt = 0U;
    m_dc_step_cnt = 0U;
    ITE_GPIO_GPDRA = 0x00U;
    ITE_GPIO_GPDRB = 0x01U; /* AC=1 (absent), DC=0 (present) */
    start_t0_countdown_tick();
    check_power_on_reason();
    stop_t0();
    sim_record((m_delay_ms_cnt == 1U) && ((ITE_GPIO_GPDRA & 0x08U) == 0x08U) &&
               (g_ac_present_flag == 0U) && (g_pwr_init_flags == 0x02U) &&
               (m_dc_step_cnt >= 6U),
               "check_power_on_reason: DC-only low-SoC (<5%) blinks LED, delays, runs DC seq");

    /* 6. power_seq_sx_to_s0(): hold_cnt kept when AC=0 & DC=0, cleared when AC=1 or DC=1 */
    g_pwr_seq_hold_cnt = 123U;
    g_pwr_seq_poll_cnt = 0U;
    g_charge_tick_flag = 0U;
    m_step_wait_ticks = 1U;
    ITE_GPIO_GPDRB = 0x00U; /* AC=0, DC=0 -> both present, must NOT clear hold_cnt */
    power_seq_sx_to_s0(s_hold_test_tbl, 1U, "TST");
    sim_record(g_pwr_seq_hold_cnt == 123U,
               "power_seq_sx_to_s0: AC=0 & DC=0 preserves g_pwr_seq_hold_cnt");

    g_pwr_seq_hold_cnt = 123U;
    g_pwr_seq_poll_cnt = 0U;
    g_charge_tick_flag = 0U;
    m_step_wait_ticks = 1U;
    ITE_GPIO_GPDRB = 0x01U; /* AC=1 (absent) -> must reset hold_cnt to 0 */
    power_seq_sx_to_s0(s_hold_test_tbl, 1U, "TST");
    sim_record(g_pwr_seq_hold_cnt == 0U,
               "power_seq_sx_to_s0: AC=1 (absent) resets g_pwr_seq_hold_cnt=0");

    /* 7. led_blink_update(): SDCC LE bit-6 check on g_bat_soc_cache (no swap_u16_bytes) */
    g_sys_power_state = PWR_STATE_S0;
    ITE_GPIO_GPDRH = 0x10U;
    ITE_GPIO_GPDRB = 0x00U; /* AC=0, DC=0 */
    ITE_GPIO_GPDRA = 0x08U; /* CHG LED bit3 currently high */
    /* Raw SMBus LE bytes: 0x8528 = 0x00 (bit6=0 -> charging), 0x8529 = 0x40 (bit6 of MSB set) */
    XDATA_REG(uint8_t, 0x8528) = 0x00U;
    XDATA_REG(uint8_t, 0x8529) = 0x40U;
    led_blink_update();
    sim_record((ITE_GPIO_GPDRA & 0x08U) == 0x00U,
               "led_blink_update: LE 0x8528=0x00,0x8529=0x40 toggles CHG LED low");

    ITE_GPIO_GPDRA = 0x08U;
    /* Raw SMBus LE bytes: 0x8528 = 0x40 (bit6=1 -> discharging), 0x8529 = 0x00 */
    XDATA_REG(uint8_t, 0x8528) = 0x40U;
    XDATA_REG(uint8_t, 0x8529) = 0x00U;
    led_blink_update();
    sim_record((ITE_GPIO_GPDRA & 0x08U) == 0x08U,
               "led_blink_update: LE 0x8528=0x40 (DISCHARGING) keeps CHG LED high");

    /* 8. ec_reset(): big-endian UART2 sanity delay_sec at g_sanity_cmd_buf[2..3] (0x953e..0x953f) */
    g_sanity_cmd_buf[2] = 0x00U;
    g_sanity_cmd_buf[3] = 0x05U; /* 5 seconds BE -> 5000 ms (not 0x0500 * 1000) */
    m_wdt_timeout_ms = 0UL;
    ec_reset();
    sim_record(m_wdt_timeout_ms == 5000UL,
               "ec_reset: BE sanity_cmd_buf[2..3]={0x00,0x05} -> 5000ms WDT");

    /* 9. ec_read_backup_regs() & ec_backup_regs_sync(): big-endian POffR in flash 0x01fcfc..0x01fcff */
    m_backup_flash[0] = 0x01U; /* 0x01fcfb: AutoPwrOnFlg */
    m_backup_flash[1] = 0x12U; /* 0x01fcfc: POffR MSB */
    m_backup_flash[2] = 0x34U;
    m_backup_flash[3] = 0x56U;
    m_backup_flash[4] = 0x78U; /* 0x01fcff: POffR LSB */
    ec_read_backup_regs();
    sim_record((g_backup_auto_pwr_on == 0x01U) && (g_backup_pwr_off_reason == 0x12345678UL),
               "ec_read_backup_regs: stock BE flash {01,12,34,56,78} -> 0x12345678UL");

    m_erase_cnt = 0U;
    ec_backup_regs_sync(0x00000004UL);
    sim_record((m_erase_cnt == 1U) &&
               (m_backup_flash[0] == 0x01U) &&
               (m_backup_flash[1] == 0x00U) &&
               (m_backup_flash[2] == 0x00U) &&
               (m_backup_flash[3] == 0x00U) &&
               (m_backup_flash[4] == 0x04U) &&
               (ec_backup_get_power_off_reason() == 0x00000004UL),
               "ec_backup_regs_sync: writes BE {01,00,00,00,04} and reads back 0x00000004UL");

    sim_done();
}
"""

# ---------------------------------------------------------------------------
# Unit Test Suite 6: intc_gctrl.c + real INT1 ISR register/P1[2:0]/SP safety
# ---------------------------------------------------------------------------

TEST_INTC_GCTRL_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Real INT1 ISR prototype so SDCC emits vector 2 (0x0013) -> _isr_ext1_intc */
extern void isr_ext1_intc(void) INTERRUPT(2) USING_BANK(2);

/* Functions under test from src/intc_gctrl.c */
extern void ite_intc_init(void);
extern void gctrl_save_and_clear_rsts(void);
extern void delay_1ms_spin(void);
extern void delay_ms_busy(uint16_t ms);
extern void ec2i_write_sio_table(void);
extern void intc_isr0_bit4_handler(void);
extern void intc_isr3_bit0_handler(void);
extern void intc_isr20_bit1_handler(void);
extern void wuc2_bit3_handler(void);
extern void wuc5_bit0_handler(void);
extern void wuc9_bit7_pwr_btn_handler(void);
extern void wuc10_bit0_lid_handler(void);
extern void adc_channels_enable_mask(uint8_t mask);
extern void adc_channels_disable_mask(uint8_t mask);

/* ASM probe helpers in intc_isr_probe.asm */
extern uint8_t probe_int1_isr(uint8_t ivect_val, uint8_t init_p1);

SFR_AT(SFR_IE, 0xa8);
SBIT_AT(SBIT_EX1, 0xaa);
SBIT_AT(SBIT_EA,  0xaf);

/* Shared telemetry populated by intc_isr_probe.asm */
volatile __xdata uint8_t g_isr_sp_before  = 0U;
volatile __xdata uint8_t g_isr_sp_after   = 0U;
volatile __xdata uint8_t g_isr_p1_after   = 0U;
volatile __xdata uint8_t g_isr_p1_in_bank = 0U;
volatile __xdata uint8_t g_isr_ie_after   = 0U;
volatile __xdata uint8_t g_isr_bank_hits  = 0U;

/* Stubs for unrelated externs referenced by src/intc_gctrl.c */
static volatile __xdata uint8_t  m_pre_hook_cnt = 0U;
static volatile __xdata uint8_t  m_post_hook_cnt = 0U;
static volatile __xdata uint8_t  m_isr3_b0_hook_cnt = 0U;
static volatile __xdata uint16_t m_last_nop_loops = 0U;
static volatile __xdata uint8_t  m_adc_post_arg = 0U;

void busy_wait_nop_loops(uint16_t loops) { m_last_nop_loops = loops; }
void intc_pre_dispatch_hook(void) { m_pre_hook_cnt++; }
void intc_post_dispatch_hook(void) { m_post_hook_cnt++; }
void intc_isr3_bit0_hook(void) { m_isr3_b0_hook_cnt++; }
void intc_isr3_bit3_hook(void) {}
void uart2_rx_cmd_parser(void) {}
void smbb_slave_hw_isr(void) BANKED {}
void ps2_ch1_isr_body(void) BANKED {}
void ps2_ch2_isr_body(void) BANKED {}
void ps2_ch3_isr_body(void) BANKED {}
void pmc2_intc_isr3_bit1_handler(void) BANKED {}
void adc_hw_chip_setup(void) BANKED { m_adc_post_arg++; }

static const __code uint16_t s_isr_addrs[21] = {
    0x1100U, 0x1101U, 0x1102U, 0x1103U,
    0x1114U, 0x1118U, 0x111cU, 0x1120U,
    0x1124U, 0x1128U, 0x112cU, 0x1130U,
    0x1134U, 0x1138U, 0x113cU, 0x1140U,
    0x1144U, 0x1148U, 0x114cU, 0x1150U,
    0x1154U
};

void main(void)
{
    uint8_t i;
    uint8_t all_ff;
    uint8_t ex1_after;
    uint8_t ea_after;
    uint8_t ok;

    /* 1. ite_intc_init(): clears all 21 ISR0..ISR20 = 0xff, sets EX1=1 and EA=1 */
    SFR_IE = 0x00U;
    for (i = 0U; i < 21U; i++) {
        XDATA_REG(uint8_t, s_isr_addrs[i]) = 0x00U;
    }
    ITE_INTC_IER0 = 0x5aU;
    ITE_INTC_IER3 = 0xa5U;
    ite_intc_init();
    ex1_after = SBIT_EX1 ? 1U : 0U;
    ea_after  = SBIT_EA  ? 1U : 0U;
    SFR_IE = 0x00U;
    all_ff = 1U;
    for (i = 0U; i < 21U; i++) {
        if (XDATA_REG(uint8_t, s_isr_addrs[i]) != 0xffU) {
            all_ff = 0U;
        }
    }
    sim_record(all_ff && (ex1_after == 1U) && (ea_after == 1U) &&
               (ITE_INTC_IER0 == 0x5aU) && (ITE_INTC_IER3 == 0xa5U),
               "ite_intc_init: all 21 ISR0..20=0xff, EX1=1, EA=1, IER untouched");

    /* 2. gctrl_save_and_clear_rsts(): snapshots RSTS and ORs 0x03 preserving VCCDO[7:6] */
    ITE_GCTRL_RSTS = 0xc1U;
    g_gctrl_rsts_saved = 0x00U;
    gctrl_save_and_clear_rsts();
    sim_record((g_gctrl_rsts_saved == 0xc1U) && (ITE_GCTRL_RSTS == 0xc3U),
               "gctrl_save_and_clear_rsts: saves 0xc1, writes 0xc3 (preserves upper bits)");

    /* 3. INTC W1C semantics: direct write to ISR (no RMW clearing sibling flags) */
    ITE_INTC_IER0 = 0xffU;
    ITE_INTC_ISR0 = 0xefU; /* sibling pending bits set */
    g_intc_isr0_bit4_flag = 0U;
    intc_isr0_bit4_handler();
    sim_record((ITE_INTC_IER0 == 0xefU) && (ITE_INTC_ISR0 == 0x10U) &&
               (g_intc_isr0_bit4_flag == 1U),
               "intc_isr0_bit4_handler: masks IER0.4, direct W1C ISR0=0x10, sets flag");

    ITE_INTC_IER3 = 0xffU;
    ITE_INTC_ISR3 = 0xfeU;
    g_iram_b0_flags = 0x00U;
    g_tmr_shared_bits = 0x00U;
    m_isr3_b0_hook_cnt = 0U;
    intc_isr3_bit0_handler();
    sim_record((ITE_INTC_IER3 == 0xfeU) && (ITE_INTC_ISR3 == 0x01U) &&
               (g_iram_b0_flags == 0x80U) && ((g_tmr_shared_bits & 0x01U) == 0x01U) &&
               (m_isr3_b0_hook_cnt == 1U),
               "intc_isr3_bit0_handler: IER3.0 clr, direct W1C ISR3=0x01, iram_b0|0x80");

    ITE_INTC_IER20 = 0x07U;
    ITE_INTC_ISR20 = 0xfdU;
    g_intc_isr20_bit1_flag = 0U;
    intc_isr20_bit1_handler();
    sim_record((ITE_INTC_IER20 == 0x05U) && (ITE_INTC_ISR20 == 0x02U) &&
               (g_intc_isr20_bit1_flag == 1U),
               "intc_isr20_bit1_handler: IER20.1 clr, direct W1C ISR20=0x02, sets flag");

    /* 4. WUC clear + edge toggle handlers */
    ITE_WUC_WUESR2 = 0x00U;
    ITE_WUC_WUEMR2 = 0x01U; /* sibling bit0 set */
    g_pwr_init_mask_1d = 0x00U;
    wuc2_bit3_handler();
    sim_record((ITE_WUC_WUESR2 == 0x08U) && (ITE_WUC_WUEMR2 == 0x09U) &&
               (g_pwr_init_mask_1d == 0x40U),
               "wuc2_bit3_handler: WUESR2|=0x08, toggles WUEMR2.3 0->1, mask_1d|=0x40");

    wuc2_bit3_handler();
    sim_record(ITE_WUC_WUEMR2 == 0x01U,
               "wuc2_bit3_handler: toggles WUEMR2.3 1->0 preserving sibling bits");

    ITE_WUC_WUESR5 = 0x00U;
    ITE_WUC_WUEMR5 = 0x00U;
    ITE_GPIO_GPDRH = 0x01U;
    g_pwr_wake_mask = 0x00U;
    g_btn_event_flags = 0x00U;
    wuc5_bit0_handler();
    sim_record((ITE_WUC_WUESR5 == 0x01U) && (ITE_WUC_WUEMR5 == 0x01U) &&
               (g_pwr_wake_mask == 0x02U) && (g_btn_event_flags == 0x03U),
               "wuc5_bit0_handler: 0->1 edge + GPDRH.0=1 sets wake_mask.1 & btn_flags=0x03");

    ITE_GPIO_GPDRH = 0x00U;
    wuc5_bit0_handler();
    sim_record((ITE_WUC_WUEMR5 == 0x00U) && (g_pwr_wake_mask == 0x03U) &&
               (g_btn_event_flags == 0x01U),
               "wuc5_bit0_handler: 1->0 edge + GPDRH.0=0 sets wake_mask.0, clears btn bit1");

    /* 5. wuc9_bit7_pwr_btn_handler(): press latch + debounce + G3 release wake */
    ITE_WUC_WUESR9 = 0x00U;
    g_sys_event_flags = 0x00U;
    g_pwr_btn_release_flag = 0U;
    g_pwr_flags = 0x01U; /* boot_done=1 */
    g_sys_power_state = PWR_STATE_G3;
    ITE_GPIO_GPDRB = 0x00U; /* GPB3=0 (pressed) */
    ITE_GPIO_GPDRJ = 0x00U;
    m_last_nop_loops = 0U;
    wuc9_bit7_pwr_btn_handler();
    sim_record((ITE_WUC_WUESR9 == 0x80U) && ((g_sys_event_flags & 0x18U) == 0x18U) &&
               (g_pwr_btn_release_flag == 1U) && (m_last_nop_loops == 200U) &&
               ((ITE_GPIO_GPDRJ & 0x10U) == 0x10U) && ((g_pwr_flags & 0x02U) == 0U),
               "wuc9_bit7_pwr_btn_handler: press debounces 200 loops, latches GPDRJ.4");

    ITE_GPIO_GPDRB = 0x08U; /* GPB3=1 (released in G3) */
    wuc9_bit7_pwr_btn_handler();
    sim_record(((g_sys_event_flags & 0x10U) == 0U) && ((ITE_GPIO_GPDRJ & 0x10U) == 0U) &&
               (g_pwr_btn_release_flag == 0U) && ((g_pwr_flags & 0x02U) == 0x02U),
               "wuc9_bit7_pwr_btn_handler: release in G3 clears GPDRJ.4 & sets G3 resume");

    /* 6. wuc10_bit0_lid_handler(): edge toggle + GPDRB.5 polarity */
    ITE_WUC_WUESR10 = 0x00U;
    ITE_WUC_WUEMR10 = 0x00U;
    ITE_GPIO_GPDRB = 0x20U;
    g_pwr_wake_mask = 0x00U;
    g_sys_event_flags = 0x00U;
    wuc10_bit0_lid_handler();
    sim_record((ITE_WUC_WUESR10 == 0x01U) && (ITE_WUC_WUEMR10 == 0x01U) &&
               (g_pwr_wake_mask == 0x08U) && ((g_sys_event_flags & 0x60U) == 0x60U),
               "wuc10_bit0_lid_handler: 0->1 edge + GPDRB.5=1 sets wake.3 & sys_evt=0x60");

    /* 7. delay_ms_busy & ec2i_write_sio_table */
    ITE_GCTRL_BADDRSEL = 0xffU;
    delay_ms_busy(2U);
    sim_record((g_delay_spin_idx == 0x42U) && (g_delay_ms_rem == 0U) &&
               (ITE_GCTRL_BADDRSEL == 0x00U),
               "delay_ms_busy(2): completes 2x66 GCTRL_BADDRSEL writes");

    ITE_EC2I_LSIOHA = 0x00U;
    ITE_EC2I_IBMAE  = 0x00U;
    ITE_EC2I_IBCTL  = 0x00U; /* bit2=0 (buffer free) */
    ec2i_write_sio_table();
    sim_record((ITE_EC2I_IHIOA == 0x01U) && (ITE_EC2I_IHD == 0x01U) &&
               (ITE_EC2I_LSIOHA == 0x00U) && (ITE_EC2I_IBMAE == 0x00U) &&
               (ITE_EC2I_IBCTL == 0x00U),
               "ec2i_write_sio_table: writes final pair {0x30,0x01} and disables bridge");

    /* 8. Real hardware INT1 -> _isr_ext1_intc unbanked dispatch (IVECT=0x14):
     *    verifies ACC, B, DPL, DPH, R0..R7, CY, P1[7:0], IE, and SP preservation. */
    g_intc_override_byte = 0x00U;
    ITE_INTC_IER0 = 0x10U;
    ITE_INTC_ISR0 = 0x00U;
    g_intc_isr0_bit4_flag = 0U;
    m_post_hook_cnt = 0U;
    ok = probe_int1_isr(0x14U, 0xaaU); /* P1[7:3]=0xa8, P1[2:0]=0x02 (BANK1) */
    sim_record((ok == 1U) && (g_isr_p1_after == 0xaaU) &&
               (g_isr_sp_after == g_isr_sp_before) &&
               (g_isr_ie_after == 0x84U) &&
               (g_intc_isr0_bit4_flag == 1U) && (m_post_hook_cnt == 1U),
               "INT1 ISR (unbanked IVECT=0x14): preserves regs/CY/P1=0xaa/IE/SP");

    /* 9. Real hardware INT1 -> _isr_ext1_intc BANKED dispatch (IVECT=0x19 -> smba_slave_hw_isr):
     *    __sdcc_banked_call switches P1[2:0] 0x02 -> 0x00, callee clobbers regs,
     *    __sdcc_banked_ret restores P1[2:0]=0x02; RETI restores all regs/CY/SP/IE. */
    g_intc_override_byte = 0x00U;
    g_isr_bank_hits = 0U;
    g_isr_p1_in_bank = 0xffU;
    m_post_hook_cnt = 0U;
    ok = probe_int1_isr(0x19U, 0xaaU);
    sim_record((ok == 1U) && (g_isr_bank_hits == 1U) &&
               (g_isr_p1_in_bank == 0xa8U) && /* P1[7:3]=0xa8 kept, P1[2:0]=0x00 in callee */
               (g_isr_p1_after == 0xaaU) &&   /* P1[2:0]=0x02 restored on RETI */
               (g_isr_sp_after == g_isr_sp_before) &&
               (g_isr_ie_after == 0x84U) &&
               (m_post_hook_cnt == 1U),
               "INT1 ISR (banked IVECT=0x19): P1[2:0] 2->0->2, P1[7:3]/regs/CY/SP/IE intact");

    /* 10. Real hardware INT1 with g_intc_override_byte bit 6 set -> pre_dispatch_hook */
    g_intc_override_byte = 0x40U;
    m_pre_hook_cnt = 0U;
    m_post_hook_cnt = 0U;
    g_isr_bank_hits = 0U;
    ok = probe_int1_isr(0x19U, 0x53U); /* P1[7:3]=0x50, P1[2:0]=0x03 (BANK2) */
    sim_record((ok == 1U) && (m_pre_hook_cnt == 1U) && (m_post_hook_cnt == 1U) &&
               (g_isr_bank_hits == 0U) && (g_isr_p1_after == 0x53U) &&
               (g_isr_sp_after == g_isr_sp_before),
               "INT1 ISR (override bit6=1): calls pre_dispatch_hook, preserves P1=0x53/SP");

    sim_done();
}
"""

TEST_INTC_ISR_PROBE_ASM = r"""
	.module intc_isr_probe

_SP	= 0x81
_TCON	= 0x88
_IT1	= 0x8a
_IE1	= 0x8b
_P1	= 0x90
_IE	= 0xa8
_EX1	= 0xaa
_EA	= 0xaf

	.globl _probe_int1_isr
	.globl _smba_slave_hw_isr
	.globl __sdcc_banked_ret
	.globl _g_ite_cur_bank
	.globl _g_isr_sp_before
	.globl _g_isr_sp_after
	.globl _g_isr_p1_after
	.globl _g_isr_p1_in_bank
	.globl _g_isr_ie_after
	.globl _g_isr_bank_hits

	.area CSEG (CODE)

;--------------------------------------------------------------------------
; uint8_t probe_int1_isr(uint8_t ivect_val [DPL], uint8_t init_p1 [stack])
;   Sets IVECT (0x1110), loads sentinel values into A, B, DPL, DPH, R0..R7,
;   CY=1, and P1=init_p1, fires hardware INT1 (edge-triggered IT1=1, IE1=1,
;   EX1=1, EA=1), and verifies every register, CY, P1, IE, and SP after RETI.
;--------------------------------------------------------------------------
_probe_int1_isr::
	push	_bp
	mov	_bp, sp
	; Write ivect_val (DPL) to ITE_INTC_IVECT (0x1110)
	mov	a, dpl
	mov	dptr, #0x1110
	movx	@dptr, a
	; Load init_p1 from stack (_bp - 3) into P1 and sync _g_ite_cur_bank shadow
	mov	a, _bp
	add	a, #0xfd
	mov	r0, a
	mov	a, @r0
	mov	_P1, a
	anl	a, #0x07
	mov	_g_ite_cur_bank, a

	; Record SP before firing INT1
	mov	dptr, #_g_isr_sp_before
	mov	a, _SP
	movx	@dptr, a

	; Configure edge-triggered INT1 (IT1=1), IE = 0x84 (EA=1, EX1=1)
	clr	_IE1
	setb	_IT1
	mov	_IE, #0x84

	; Load known sentinels into all CPU registers + CY=1
	mov	r0, #0x10
	mov	r1, #0x21
	mov	r2, #0x32
	mov	r3, #0x43
	mov	r4, #0x54
	mov	r5, #0x65
	mov	r6, #0x76
	mov	r7, #0x87
	mov	dpl, #0x5a
	mov	dph, #0xa5
	mov	b, #0x3c
	mov	a, #0xc3
	setb	c

	; Trigger hardware INT1 (vector 2 @ 0x0013 -> _isr_ext1_intc)
	setb	_IE1
	nop
	nop

	; Verify CY and every register survived intact across RETI
	jnc	probe_fail
	cjne	a, #0xc3, probe_fail
	mov	a, b
	cjne	a, #0x3c, probe_fail
	mov	a, dpl
	cjne	a, #0x5a, probe_fail
	mov	a, dph
	cjne	a, #0xa5, probe_fail
	cjne	r0, #0x10, probe_fail
	cjne	r1, #0x21, probe_fail
	cjne	r2, #0x32, probe_fail
	cjne	r3, #0x43, probe_fail
	cjne	r4, #0x54, probe_fail
	cjne	r5, #0x65, probe_fail
	cjne	r6, #0x76, probe_fail
	cjne	r7, #0x87, probe_fail

	mov	dptr, #_g_isr_ie_after
	mov	a, _IE
	movx	@dptr, a
	mov	_IE, #0x00

	mov	dptr, #_g_isr_p1_after
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_isr_sp_after
	mov	a, _SP
	movx	@dptr, a

	mov	dpl, #0x01
	pop	_bp
	ret

probe_fail:
	mov	_IE, #0x00
	mov	dpl, #0x00
	pop	_bp
	ret

;--------------------------------------------------------------------------
; Real BANKED ISR callee (_smba_slave_hw_isr) invoked via __sdcc_banked_call.
; Records P1 inside the banked callee, clobbers A/B/DPTR/R0..R7/CY, and
; returns via __sdcc_banked_ret to verify full P1[2:0] + register restoration.
;--------------------------------------------------------------------------
_smba_slave_hw_isr::
	mov	dptr, #_g_isr_p1_in_bank
	mov	a, _P1
	movx	@dptr, a
	mov	dptr, #_g_isr_bank_hits
	movx	a, @dptr
	inc	a
	movx	@dptr, a
	; Clobber all bank-0 scratch regs, A, B, DPTR, CY
	mov	r0, #0xee
	mov	r1, #0xee
	mov	r2, #0xee
	mov	r3, #0xee
	mov	r4, #0xee
	mov	r5, #0xee
	mov	r6, #0xee
	mov	r7, #0xee
	mov	dpl, #0x11
	mov	dph, #0x22
	mov	b, #0x33
	mov	a, #0x44
	clr	c
	ljmp	__sdcc_banked_ret
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 7: ite_wuc_enable_pin (src/gpio.c)
# ---------------------------------------------------------------------------

TEST_WUC_ENABLE_C = r"""
#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

extern void ite_wuc_enable_pin(uint8_t wuc_id, uint8_t edge_mode, uint8_t intc_en);
extern uint8_t pca9535_read_board_id(void);
extern uint8_t pca9535_write_reg(uint8_t reg, uint8_t value);
extern uint8_t pca9535_read_reg(uint8_t reg, uint8_t __xdata *out_val);
extern uint8_t ioexp_check_present(void);
extern void charger_pre_step_a900(void);
extern void charger_secondary_poll(void);
extern void charger_mirror_opt_regs(void);
extern void charger_sc8886_step_machine(void);
extern void charger_budget_and_rate_update(void);
extern void smbus_channel_reset(uint8_t ch);
extern uint8_t smbus_quick_cmd(uint8_t ch, uint8_t slave_addr, uint8_t cmd);
extern void smbus_poll_channel_advance(uint8_t arg);
extern void smbus_irq_poll_channel(uint8_t ch);
extern void gpio_dump_gpcr(uint16_t gpcr_addr, char port_letter);
extern void gpio_poll_port_a_pd_int(void);
extern void gpio_poll_port_b_pwr_key(void);
extern void gpio_poll_port_d_prochot_rst(void);
extern void gpio_poll_port_h_slp_pg(void);
extern uint8_t OS_RGPIO(uint8_t pin_id);
extern void OS_WGPIO(uint8_t pin_id, uint8_t value);

static __xdata uint8_t  m_pca_log_hits;
static __xdata uint16_t m_pca_log_word;
static __xdata uint8_t  m_pca_log_b0;
static __xdata uint8_t  m_pca_log_b1;
static __xdata uint8_t  m_gpcr_log_lvl[8];
static __xdata uint8_t  m_i2c_calls;
static __xdata uint8_t  m_i2c_last_ch;
static __xdata uint8_t  m_i2c_last_mode;
static __xdata uint8_t  m_i2c_last_addr;
static __xdata uint8_t  m_i2c_last_hdr;
static __xdata uint8_t  m_i2c_last_hi;
static __xdata uint8_t  m_i2c_last_lo;
static __xdata uint8_t  m_i2c_last_pad;
static __xdata uint8_t  m_acpi_calls;
static __xdata uint8_t  m_backup_calls;
static __xdata uint32_t m_backup_last_reason;
static __xdata uint8_t  m_pd_port_id;
static __xdata uint8_t  m_pd_p1_att;
static __xdata uint8_t  m_pd_p2_att;
static __xdata uint8_t  m_pd_parse_calls;
static __xdata uint8_t  m_pd_parse_last_reg;
static __xdata uint8_t  m_wr_calls;
static __xdata uint8_t  m_wr_last_cmd;
static __xdata uint8_t  m_wr_last_hi;
static __xdata uint8_t  m_wr_last_lo;
static __xdata uint8_t  m_wait_ret;
static __xdata uint8_t  m_smb_irq_cb_hits;
static __xdata uint8_t  m_async_proto;
static __xdata uint8_t  m_async_ch;
static __xdata uint8_t  m_async_addr;
static __xdata uint8_t  m_async_cmd;

/* Minimal stubs for unrelated externs referenced by other functions in src/gpio.c */
void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    va_list ap;
    (void)enable;
    if (fmt[0] == 'I' && fmt[1] == 'D') {
        va_start(ap, fmt);
        m_pca_log_word = va_arg(ap, unsigned int);
        m_pca_log_b0   = (uint8_t)va_arg(ap, int);
        m_pca_log_b1   = (uint8_t)va_arg(ap, int);
        va_end(ap);
        m_pca_log_hits++;
    } else if (fmt[0] == 'G' && fmt[1] == 'P' && fmt[2] == 'C' && fmt[3] == 'R') {
        uint8_t pin;
        va_start(ap, fmt);
        (void)va_arg(ap, int);          /* port_letter */
        pin = (uint8_t)va_arg(ap, int); /* pin */
        (void)va_arg(ap, int);          /* gpcr */
        (void)va_arg(ap, const char *); /* dir */
        (void)va_arg(ap, const char *); /* pull_up */
        (void)va_arg(ap, const char *); /* pull_down */
        if (pin < 8U) {
            m_gpcr_log_lvl[pin] = (uint8_t)va_arg(ap, int);
        }
        va_end(ap);
    }
}
uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t addr)
{
    m_i2c_calls++;
    m_i2c_last_ch   = ch;
    m_i2c_last_mode = mode;
    m_i2c_last_addr = addr;
    m_i2c_last_hdr  = XDATA_REG(uint8_t, 0x96c0);
    m_i2c_last_hi   = XDATA_REG(uint8_t, 0x96c1);
    m_i2c_last_lo   = XDATA_REG(uint8_t, 0x96c2);
    m_i2c_last_pad  = XDATA_REG(uint8_t, 0x96c3);
    return 1U;
}
uint8_t i2c_master_write_read(uint8_t ch, uint8_t addr_r, uint8_t addr_w)
{
    (void)ch; (void)addr_r; (void)addr_w;
    m_wr_calls++;
    m_wr_last_cmd = XDATA_REG(uint8_t, 0x96b8);
    m_wr_last_hi  = XDATA_REG(uint8_t, 0x96b9);
    m_wr_last_lo  = XDATA_REG(uint8_t, 0x96ba);
    return 1U;
}
uint8_t i2c_bus_wait_ready(uint8_t ch, uint8_t timeout_mode) { (void)ch; (void)timeout_mode; return m_wait_ret; }
void acpi_int_event_set(uint32_t event_mask) { (void)event_mask; m_acpi_calls++; }
void led_blink_update(void) {}
void bat_poll_status_and_protect(void) {}
uint8_t pd_trigger_interrupt_slave(void) { return m_pd_port_id; }
uint8_t pd_get_port1_attached(void) { return m_pd_p1_att; }
uint8_t pd_get_port2_attached(void) { return m_pd_p2_att; }
void pd_parse_src_pdo(uint8_t reg_addr) { m_pd_parse_calls++; m_pd_parse_last_reg = reg_addr; }
void delay_ms_busy(uint16_t ms) { (void)ms; }
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) { (void)channel; (void)duty_pct; }
void ec_backup_regs_sync(uint32_t power_off_reason) { m_backup_calls++; m_backup_last_reason = power_off_reason; }
void smfi_spi_bus_select_ext(void) {}
void ext_flash_update_board_id(uint8_t cur_id, uint8_t flash_id, uint8_t method) { (void)cur_id; (void)flash_id; (void)method; }
void kbs_clear_kso_idle(void) {}
void kbs_clear_kso_and_enable_irq(void) {}
void kbc_scan_post_clear(void) {}
void kbc_clear_buf_e0(void) {}
void smba_slave_irq_handler(void) { m_smb_irq_cb_hits++; g_smb_ch_active[0] = 0U; }
void smbb_slave_irq_handler(void) { m_smb_irq_cb_hits++; g_smb_ch_active[1] = 0U; }
void smbc_slave_irq_handler(void) { m_smb_irq_cb_hits++; g_smb_ch_active[2] = 0U; }
void smbd_slave_irq_handler(void) { m_smb_irq_cb_hits++; g_smb_ch_active[3] = 0U; }
void smbe_slave_irq_handler(void) { m_smb_irq_cb_hits++; g_smb_ch_active[4] = 0U; }
void smbf_slave_irq_handler(void) { m_smb_irq_cb_hits++; g_smb_ch_active[5] = 0U; }
void smbus_async_send_byte_tail(uint8_t ch, uint8_t addr) { m_async_proto = 2U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = 0U; }
void smbus_async_send_byte(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 1U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }
void smbus_async_write_byte(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 3U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }
void smbus_async_write_byte_data(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 4U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }
void smbus_async_read_byte(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 5U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }
void smbus_async_read_word_data(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 6U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }
void smbus_async_read_block(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 7U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }
void smbus_async_write_block(uint8_t ch, uint8_t addr, uint8_t cmd) { m_async_proto = 8U; m_async_ch = ch; m_async_addr = addr; m_async_cmd = cmd; }

#define REG_WUC_WUEMR1   XDATA_REG(uint8_t, 0x1b00)
#define REG_WUC_WUESR1   XDATA_REG(uint8_t, 0x1b04)
#define REG_WUC_WUBEMR1  XDATA_REG(uint8_t, 0x1b08)
#define REG_WUC_WUEMR9   XDATA_REG(uint8_t, 0x1b20)
#define REG_WUC_WUESR9   XDATA_REG(uint8_t, 0x1b21)
#define REG_INTC_ISR13   XDATA_REG(uint8_t, 0x1138)
#define REG_INTC_IER13   XDATA_REG(uint8_t, 0x1139)
#define REG_CANARY_FFFF  XDATA_REG(uint8_t, 0xffff)
SFR_AT(TEST_TMOD, 0x89);
SFR_AT(TEST_TH1, 0x8d);
SFR_AT(TEST_TL1, 0x8b);
SBIT_AT(TEST_ET1, 0xab);

void main(void)
{
    /* 1. Pin 0x4f (WUC9.7 power button, WUBEMR = {0x00,0xff,0xff} null sentinel):
     *    Must NOT touch XDATA[0xffff], must direct-write WUESR9 & ISR13 (W1C),
     *    and must OR-enable IER13.4 (0x10) preserving sibling IER bits. */
    REG_CANARY_FFFF = 0xa5U;
    REG_WUC_WUEMR9  = 0x05U;
    REG_WUC_WUESR9  = 0x7fU; /* sibling pending bits */
    REG_INTC_ISR13  = 0xefU; /* sibling pending bits */
    REG_INTC_IER13  = 0x01U; /* sibling enabled bit */

    ite_wuc_enable_pin(0x4fU, 1U, 1U);
    sim_record((REG_CANARY_FFFF == 0xa5U) &&
               (REG_WUC_WUEMR9 == 0x85U) &&
               (REG_WUC_WUESR9 == 0x80U) && /* direct W1C write */
               (REG_INTC_ISR13 == 0x10U) && /* direct W1C write (offset 13) */
               (REG_INTC_IER13 == 0x11U),   /* OR enable (offset 10) */
               "ite_wuc_enable_pin(0x4f): skips null WUBEMR (0xffff safe), W1C ISR13, sets IER13");

    /* 2. Pin 0x09 (WUC2.1, WUBEMR = {0x00,0xff,0xff}, IER3=0x1107, ISR3=0x1103, mask=0x80) */
    REG_CANARY_FFFF = 0x5aU;
    ITE_WUC_WUEMR2  = 0x02U;
    ITE_WUC_WUESR2  = 0xfdU;
    ITE_INTC_ISR3   = 0x7fU;
    ITE_INTC_IER3   = 0x03U;

    ite_wuc_enable_pin(0x09U, 0U, 1U);
    sim_record((REG_CANARY_FFFF == 0x5aU) &&
               (ITE_WUC_WUEMR2 == 0x00U) &&
               (ITE_WUC_WUESR2 == 0x02U) &&
               (ITE_INTC_ISR3 == 0x80U) &&
               (ITE_INTC_IER3 == 0x83U),
               "ite_wuc_enable_pin(0x09, edge=0): clears WUEMR2.1, W1C ISR3=0x80, enables IER3.7");

    /* 3. Pin 0x00 (WUC1.0, valid WUBEMR1=0x1b08, pmask=0x01, IER0=0x1104, ISR0=0x1100, imask=0x20) */
    REG_WUC_WUEMR1  = 0x03U;
    REG_WUC_WUESR1  = 0xfeU;
    REG_WUC_WUBEMR1 = 0x02U;
    ITE_INTC_ISR0   = 0xdfU;
    ITE_INTC_IER0   = 0x04U;

    ite_wuc_enable_pin(0x00U, 0U, 0U);
    sim_record((REG_WUC_WUEMR1 == 0x02U) &&
               (REG_WUC_WUESR1 == 0x01U) &&
               (REG_WUC_WUBEMR1 == 0x03U) && /* intc_en==0 -> sets WUBEMR1.0 */
               (ITE_INTC_ISR0 == 0x20U) &&
               (ITE_INTC_IER0 == 0x24U),
               "ite_wuc_enable_pin(0x00, edge=0, both=0): sets WUBEMR1.0, W1C ISR0=0x20, IER0|=0x20");

    ite_wuc_enable_pin(0x00U, 1U, 1U);
    sim_record((REG_WUC_WUEMR1 == 0x03U) && (REG_WUC_WUBEMR1 == 0x02U),
               "ite_wuc_enable_pin(0x00, edge=1, both=1): sets WUEMR1.0, clears WUBEMR1.0");

    /* 4. pca9535_read_board_id: 0x9557..0x9558 = {0x00, encoded} & FMT_PCA_ID = 0x00XX */
    {
        uint8_t ret;
        m_pca_log_hits = 0U;
        XDATA_REG(uint8_t, 0x9557) = 0xeeU;
        XDATA_REG(uint8_t, 0x9558) = 0xddU;
        ITE_GPIO_GPDRJ = 0x02U; /* raw_straps = (2<<2)|1 = 0x09 -> encoded = 0x8c */
        ITE_GPIO_GPDRF = 0x01U;
        ret = pca9535_read_board_id();
        sim_record((ret == 0x0cU) &&
                   (g_ec_cmd_status_9557[0] == 0x00U) &&
                   (g_board_id_cur == 0x8cU) &&
                   (m_pca_log_hits == 1U) &&
                   (m_pca_log_word == 0x008cU) &&
                   (m_pca_log_b0 == 0x00U) &&
                   (m_pca_log_b1 == 0x8cU),
                   "pca9535_read_board_id: 0x9557..0x9558={0x00,0x8c}, FMT_PCA_ID=0x008c");
    }

    /* 5. charger_pre_step_a900 + charger_mirror_opt_regs: SDCC LE -> SMBus LE shadow */
    charger_pre_step_a900();
    g_chg_opt_regs[1]  = 0xc210U;
    g_charger_mode_reg = 0x0bb8U;
    g_chg_max_volt_reg = 0x3390U;
    charger_mirror_opt_regs();
    sim_record((g_charger_timeout_reg == 0xe108U) &&
               (XDATA_REG(uint8_t, 0x8380) == 0x08U) &&
               (XDATA_REG(uint8_t, 0x8381) == 0xe1U) &&
               (g_chg_shadow_regs[1] == 0xc210U) &&
               (XDATA_REG(uint8_t, 0x838e) == 0xb8U) &&
               (XDATA_REG(uint8_t, 0x838f) == 0x0bU) &&
               (g_chg_shadow_regs[8] == 0x3390U),
               "charger_pre_step_a900 & charger_mirror_opt_regs preserve SMBus LE bytes");

    /* 6. charger_budget_and_rate_update: LE 0x8504 temp, LE 0x8528 bits 5/6, LE 0x8310 override */
    ITE_GPIO_GPDRB      = 0x00U; /* AC in & battery present */
    g_chg_init_flags    = 0U;
    g_chg_init_step     = 0U;
    g_chg_reg_word_8518 = 0x3390U;
    g_chg_reg_word_8520 = 0x0001U;
    g_chg_rate_override = 0x00U;
    g_chg_mode_override = 0x0000U;
    g_pwr_seq_hold_copy = 0U;
    g_chg_idle_tick_div = 0U;
    /* 25 C = 2980 (0.1 K) = 0x0ba4 in raw SMBus LE bytes {0xa4, 0x0b} */
    XDATA_REG(uint8_t, 0x8504) = 0xa4U;
    XDATA_REG(uint8_t, 0x8505) = 0x0bU;
    /* SMBus LE 0x8528: low byte bits 5&6 clear, high byte bits 5&6 set (catches leftover swap) */
    XDATA_REG(uint8_t, 0x8528) = 0x00U;
    XDATA_REG(uint8_t, 0x8529) = 0x60U;
    charger_budget_and_rate_update();
    sim_record((g_chg_target_pct == 25U) &&
               (g_charger_mode_reg == 0x10ccU) &&
               (g_charger_timeout_reg == 0xe108U) &&
               (g_chg_idle_tick_div == 1U),
               "charger_budget_and_rate_update: LE 0x8504=25C -> 0x10cc, LE 0x8528=0x6000 keeps charging");

    /* Override 0x8310 = 0x07d0 (LE {0xd0, 0x07}); 0x8528 = 0x0040 (DISCHARGING only -> keeps override, skips div++) */
    XDATA_REG(uint8_t, 0x8310) = 0xd0U;
    XDATA_REG(uint8_t, 0x8311) = 0x07U;
    XDATA_REG(uint8_t, 0x8528) = 0x40U;
    XDATA_REG(uint8_t, 0x8529) = 0x00U;
    charger_budget_and_rate_update();
    sim_record((g_charger_mode_reg == 0x07d0U) &&
               (XDATA_REG(uint8_t, 0x858e) == 0xd0U) &&
               (XDATA_REG(uint8_t, 0x858f) == 0x07U) &&
               (g_charger_timeout_reg == 0xe108U) &&
               (g_chg_idle_tick_div == 1U),
               "charger_budget_and_rate_update: LE 0x8310 override & LE 0x8528 bit6 pauses div");

    /* 0x8528 = 0x0060 (FULLY_CHARGED | DISCHARGING) -> bank0:a89a..a8ab sets 0x8580=0xe109 AND zeroes 0x858e */
    XDATA_REG(uint8_t, 0x8528) = 0x60U;
    XDATA_REG(uint8_t, 0x8529) = 0x00U;
    charger_budget_and_rate_update();
    sim_record((g_charger_timeout_reg == 0xe109U) &&
               (g_charger_mode_reg == 0x0000U) &&
               (g_chg_idle_tick_div == 1U),
               "charger_budget_and_rate_update: FULLY_CHARGED inhibits 0x8580=0xe109 & zeroes 0x858e");

    /* 7. charger_secondary_poll: ROM table 0x3a12/0x3a4e lookup, mode/addr 0x12, 0x858e clear */
    g_charger_mode_reg         = 0x1234U;
    XDATA_REG(uint8_t, 0x8480) = 0x00U;
    XDATA_REG(uint8_t, 0x8481) = 0x02U; /* phase-0 entry [2]: {0x8c, 0x12, 0x83, 0x80} */
    m_i2c_calls = 0U;
    charger_secondary_poll();
    sim_record((g_charger_mode_reg == 0U) &&
               (m_i2c_calls == 1U) &&
               (m_i2c_last_ch == 4U) &&
               (m_i2c_last_mode == 0x8cU) &&
               (m_i2c_last_addr == 0x12U) &&
               (m_i2c_last_hdr == 0x12U) &&
               (m_i2c_last_hi == 0x83U) &&
               (m_i2c_last_lo == 0x80U) &&
               (m_i2c_last_pad == 0U) &&
               (XDATA_REG(uint8_t, 0x8481) == 0x03U),
               "charger_secondary_poll: phase0[2] clears 0x858e & xfers 0x8c/0x12->0x8380 @0x12");

    /* Phase-0 wrap at cnt=15 with 0x8594==0 aborts cleanly; with 0x8594!=0 sets bit0 & runs [0] */
    XDATA_REG(uint8_t, 0x8480) = 0x00U;
    XDATA_REG(uint8_t, 0x8481) = 15U;
    XDATA_REG(uint16_t, 0x8594) = 0x0000U;
    m_i2c_calls = 0U;
    charger_secondary_poll();
    sim_record((m_i2c_calls == 0U) &&
               (XDATA_REG(uint8_t, 0x8480) == 0x00U) &&
               (XDATA_REG(uint8_t, 0x8481) == 0x00U),
               "charger_secondary_poll: cnt=15 with 0x8594==0 resets state & returns");

    XDATA_REG(uint8_t, 0x8481) = 15U;
    XDATA_REG(uint16_t, 0x8594) = 0x0055U;
    charger_secondary_poll();
    sim_record((m_i2c_calls == 1U) &&
               (XDATA_REG(uint8_t, 0x8480) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x8481) == 0x01U) &&
               (m_i2c_last_mode == 0x0cU) && (m_i2c_last_hdr == 0xfeU) &&
               (m_i2c_last_hi == 0x85U) && (m_i2c_last_lo == 0x92U),
               "charger_secondary_poll: cnt=15 with 0x8594!=0 transitions to phase1 & runs phase0[0]");

    XDATA_REG(uint8_t, 0x8481) = 4U; /* phase-1 entry [4]: {0x0c, 0x12, 0x85, 0x9a} */
    m_i2c_calls = 0U;
    charger_secondary_poll();
    sim_record((m_i2c_calls == 1U) &&
               (m_i2c_last_mode == 0x0cU) && (m_i2c_last_addr == 0x12U) &&
               (m_i2c_last_hdr == 0x12U) && (m_i2c_last_hi == 0x85U) && (m_i2c_last_lo == 0x9aU) &&
               (XDATA_REG(uint8_t, 0x8481) == 5U),
               "charger_secondary_poll: phase1[4] reads reg 0x12 -> 0x859a");

    /* 8. gpio_dump_gpcr: reads GPDR at 0x15c0 + port_letter (0x1601 for 'A'), NOT gpcr_addr */
    {
        uint8_t i;
        for (i = 0U; i < 8U; i++) {
            XDATA_REG(uint8_t, (uint16_t)(0x1610U + i)) = 0x80U; /* INPUT mode */
            m_gpcr_log_lvl[i] = 0xffU;
        }
        XDATA_REG(uint8_t, 0x1610) = 0x40U; /* GPCRA0=0x40 (bit2=0, bit6=1) */
        ITE_GPIO_GPDRA = 0x04U;             /* GPDRA bit2=1, bit6=0 */
        gpio_dump_gpcr(0x1610U, 'A');
        sim_record((m_gpcr_log_lvl[2] == 1U) && (m_gpcr_log_lvl[6] == 0U),
                   "gpio_dump_gpcr: reads level from GPDR (0x15c0+port), not GPCRx0");
    }

    /* 9. pca9535_write_reg / pca9535_read_reg / ioexp_check_present clear PEC byte 0x96c3 */
    {
        static __xdata uint8_t rx_b;
        XDATA_REG(uint8_t, 0x96c3) = 0xaaU;
        pca9535_write_reg(2U, 0x55U);
        sim_record((m_i2c_last_pad == 0U) && (m_i2c_last_mode == 0x88U) && (m_i2c_last_addr == 0x48U),
                   "pca9535_write_reg clears 0x96c3 (PEC=0)");

        XDATA_REG(uint8_t, 0x96c3) = 0xbbU;
        pca9535_read_reg(0U, &rx_b);
        sim_record((m_i2c_last_pad == 0U) && (m_i2c_last_mode == 0x08U) && (m_i2c_last_addr == 0x48U),
                   "pca9535_read_reg clears 0x96c3 (PEC=0)");

        XDATA_REG(uint8_t, 0x96c3) = 0xccU;
        ioexp_check_present();
        sim_record((m_i2c_last_pad == 0U) && (m_i2c_last_mode == 0x08U) && (m_i2c_last_addr == 0x48U),
                   "ioexp_check_present clears 0x96c3 (PEC=0)");
    }

    /* 10. gpio_poll_port_a_pd_int: nested attached==1 check preserves sibling port budget */
    g_pd_pwr_budget_p1 = 0x1111U; g_pd_p1_volt_mv = 0x2222U; g_pd_p1_curr_ma = 0x3333U;
    g_pd_pwr_budget_p2 = 0x4444U; g_pd_p2_volt_mv = 0x5555U; g_pd_p2_curr_ma = 0x6666U;
    g_pd_p1_extra_94fc = 0x7777U; g_pd_p1_extra_94fe = 0x8888U;
    g_pwr_init_mask_1a = 0x01U;
    ITE_GPIO_GPDRA = 0x00U; /* bit6=0 active-low INT_PD1 */
    m_pd_port_id = 1U; m_pd_p1_att = 1U; m_pd_parse_calls = 0U;
    gpio_poll_port_a_pd_int();
    sim_record((m_pd_parse_calls == 1U) && (m_pd_parse_last_reg == 0xceU) &&
               (g_pd_pwr_budget_p2 == 0x4444U) && (g_pd_p2_volt_mv == 0x5555U) &&
               (g_pd_p1_extra_94fc == 0x7777U),
               "gpio_poll_port_a_pd_int: P1 attach calls parse(0xce) & preserves P2 budget");

    g_pwr_init_mask_1a = 0x01U;
    m_pd_port_id = 1U; m_pd_p1_att = 0U; m_pd_parse_calls = 0U;
    gpio_poll_port_a_pd_int();
    sim_record((m_pd_parse_calls == 0U) &&
               (g_pd_pwr_budget_p1 == 0U) && (g_pd_p1_volt_mv == 0U) && (g_pd_p1_curr_ma == 0U) &&
               (g_pd_p1_extra_94fc == 0U) && (g_pd_p1_extra_94fe == 0U) &&
               (g_pd_pwr_budget_p2 == 0x4444U),
               "gpio_poll_port_a_pd_int: P1 detach clears P1 budget only, skips parse");

    /* 11. gpio_poll_port_b_pwr_key: RSOC <= 0x5f boundary (SETB CY; SUBB A, #0x5f) */
    g_sys_event_flags = 0x01U; /* evt_1c bit0 = AC */
    ITE_GPIO_GPDRB    = 0x00U; /* AC=0, BAT=0 */
    g_pwr_init_flags  = 0x04U; /* bit2 set, bit3 clear */
    g_bat_rsoc_raw    = 0x5fU; /* boundary: <= 0x5f must set bit3 & clear bit2 */
    gpio_poll_port_b_pwr_key();
    sim_record((g_pwr_init_flags & 0x0cU) == 0x08U,
               "gpio_poll_port_b_pwr_key: RSOC==0x5f sets bit3 & clears bit2 (<= 0x5f)");

    /* 12. gpio_poll_port_d_prochot_rst & port_h: no spurious acpi_int_event_set on backup sync,
     *     and SOC_SLP3 accepts g_sys_power_state <= PWR_STATE_SD (2) */
    m_acpi_calls = 0U; m_backup_calls = 0U;
    g_pwr_init_mask_1e = 0x10U; /* SOC_PWR_OK */
    ITE_GPIO_GPDRB = 0x00U; ITE_GPIO_GPDRH = 0x00U; ITE_GPIO_GPDRD = 0x10U;
    gpio_poll_port_d_prochot_rst();
    sim_record((m_acpi_calls == 0U) && (m_backup_calls == 1U) && (m_backup_last_reason == 0x10UL),
               "gpio_poll_port_d_prochot_rst: SOC_PWR_OK syncs 0x10 without ACPI event");

    m_acpi_calls = 0U; m_backup_calls = 0U;
    g_btn_event_flags = 0x04U; /* THERMTRIP */
    ITE_GPIO_GPDRH = 0x04U;
    gpio_poll_port_h_slp_pg();
    sim_record((m_acpi_calls == 0U) && (m_backup_calls == 1U) && (m_backup_last_reason == 0x01UL),
               "gpio_poll_port_h_slp_pg: THERMTRIP syncs 0x01 without ACPI event");

    m_acpi_calls = 0U; m_backup_calls = 0U;
    g_btn_event_flags = 0x01U; /* SOC_SLP3 */
    g_sys_power_state = PWR_STATE_SD; /* boundary: <= PWR_STATE_SD with GPDRH.4==0 */
    ITE_GPIO_GPDRB = 0x00U; ITE_GPIO_GPDRH = 0x00U; ITE_GPIO_GPDRD = 0x00U; ITE_GPIO_GPDRJ = 0x00U;
    gpio_poll_port_h_slp_pg();
    sim_record((g_sys_power_state == PWR_STATE_S0) && ((ITE_GPIO_GPDRH & 0x08U) != 0U),
               "gpio_poll_port_h_slp_pg: SOC_SLP3 wakes from PWR_STATE_SD (<= SD)");

    /* 13. OS_RGPIO / OS_WGPIO: <= 0x57 (GPM7) inclusive & IOEXP 0xc8..0xd7 stock stubs (no I2C) */
    g_os_wgpio_allowlist[0] = 0x57U;
    ITE_GPIO_GPDRM = 0x00U;
    OS_WGPIO(0x57U, 1U);
    sim_record((ITE_GPIO_GPDRM == 0x80U) && (OS_RGPIO(0x57U) == 1U),
               "OS_WGPIO/OS_RGPIO: pin 0x57 (GPM7) inclusive (<= 0x57)");

    m_i2c_calls = 0U;
    OS_WGPIO(0xcfU, 1U);
    OS_WGPIO(0xd7U, 1U);
    sim_record((m_i2c_calls == 0U) && (OS_RGPIO(0xcfU) == 0U) && (OS_RGPIO(0xd7U) == 0U),
               "OS_WGPIO/OS_RGPIO: IOEXP 0xcf/0xd7 match stock no-I2C stubs (bank1:abd7/abe3)");

    /* 14. charger_sc8886_step_machine: skip 0x851a..0x851b, || graduation, BE 0x96b9..0x96ba */
    ITE_GPIO_GPDRB = 0x04U; /* battery absent */
    XDATA_REG(uint16_t, 0x8518) = 0x1111U;
    XDATA_REG(uint16_t, 0x851a) = 0xa55aU;
    XDATA_REG(uint16_t, 0x851c) = 0x2222U;
    charger_sc8886_step_machine();
    sim_record((XDATA_REG(uint16_t, 0x8518) == 0U) &&
               (XDATA_REG(uint16_t, 0x851a) == 0xa55aU) &&
               (XDATA_REG(uint16_t, 0x851c) == 0U),
               "charger_sc8886_step_machine: bat-absent clear skips 0x851a..0x851b");

    ITE_GPIO_GPDRB = 0x00U;
    g_chg_init_flags = 0U; g_chg_init_step = 0x18U;
    g_chg_reg_word_8520 = 0x1234U; g_chg_reg_word_8514 = 0x0000U;
    charger_sc8886_step_machine();
    sim_record((g_chg_init_flags == 0U) && (g_chg_init_step == 0U),
               "charger_sc8886_step_machine: phase0 step>=0x18 resets when 0x8514==0 (OR check)");

    g_chg_init_flags = 0U; g_chg_init_step = 0x14U; /* step 20: {0x14, 0x20, 0x85, 0x2a} */
    m_wr_calls = 0U;
    charger_sc8886_step_machine();
    sim_record((m_wr_calls == 1U) && (m_wr_last_cmd == 0x20U) &&
               (m_wr_last_hi == 0x85U) && (m_wr_last_lo == 0x2aU),
               "charger_sc8886_step_machine: step20 stages BE ptr {0x85,0x2a} in 0x96b9..0x96ba");

    /* 15. charger_budget_and_rate_update: a840..a857 updates 0x858c immediately on single-port PD */
    ITE_GPIO_GPDRB = 0x00U;
    g_pd_pwr_budget_a = 0U; g_pd_pwr_budget_p1 = 0x0a00U; g_pd_pwr_budget_p2 = 0U;
    g_pd_pwr_budget_sel = 0x0500U; g_chg_input_limit_reg = 0U;
    g_bat_soc_cache = 0x0000U; g_chg_mode_override = 0U; g_pwr_seq_hold_copy = 0U;
    charger_budget_and_rate_update();
    sim_record((g_pd_pwr_budget_sel == 0x0a00U) && (g_chg_input_limit_reg == 0x0a00U),
               "charger_budget_and_rate_update: a840..a857 updates 0x8360 & 0x858c immediately");

    /* 16. smbus_channel_reset: HOCTL.KILL, HOSTA=0xfe, gpcra/gpcrb=0x00, gpdr|=mask, hctl2=1, srst=7 */
    XDATA_REG(uint8_t, 0x1c01) = 0x00U; /* ch0 HOCTL */
    XDATA_REG(uint8_t, 0x1c00) = 0x00U; /* ch0 HOSTA */
    XDATA_REG(uint8_t, 0x1c10) = 0xaaU; /* ch0 HOCTL2 (hctl2) */
    XDATA_REG(uint8_t, 0x1c0a) = 0xbbU; /* ch0 SMBPCTL (srst) */
    XDATA_REG(uint8_t, 0x163a) = 0x80U; /* ch0 gpcra */
    XDATA_REG(uint8_t, 0x163b) = 0x80U; /* ch0 gpcrb */
    XDATA_REG(uint8_t, 0x1606) = 0x01U; /* ch0 gpdr (pin_mask=0x0c) */
    XDATA_REG(uint8_t, 0x1105) = 0x07U; /* ch0 IER (irq_mask=0x02) */
    XDATA_REG(uint8_t, 0x1101) = 0x00U; /* ch0 ISR */
    g_smb_ch_active[0] = 1U; g_smb_irq_pending[0] = 1U;
    g_boot_zero_block_c[0] = 0x00U;
    smbus_channel_reset(0U);
    sim_record((XDATA_REG(uint8_t, 0x1c01) == 0x00U) &&
               (XDATA_REG(uint8_t, 0x1c00) == 0xfeU) &&
               (XDATA_REG(uint8_t, 0x163a) == 0x00U) &&
               (XDATA_REG(uint8_t, 0x163b) == 0x00U) &&
               (XDATA_REG(uint8_t, 0x1606) == 0x0dU) &&
               (XDATA_REG(uint8_t, 0x1c10) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x1c0a) == 0x07U) &&
               (XDATA_REG(uint8_t, 0x1105) == 0x05U) &&
               (XDATA_REG(uint8_t, 0x1101) == 0x02U) &&
               (g_smb_ch_active[0] == 0U) &&
               (g_smb_irq_pending[0] == 0U),
               "smbus_channel_reset: exact ch0 HOCTL/HOSTA/GPCR/GPDR/HOCTL2/SRST/IER/ISR");

    /* 17. smbus_quick_cmd: reloads TH1=0xb2, TL1=0x19 and re-enables ET1=1 on exit */
    {
        uint8_t qret;
        m_wait_ret = 1U;
        TEST_TMOD = 0x10U; /* Timer 1 16-bit mode 1 (matches EC init) */
        TEST_ET1 = 0;
        /* In ucsim XRAM, HOSTA retains 0xfe written at start -> breaks on 1st poll & takes err path */
        qret = smbus_quick_cmd(0U, 0x48U, 0x05U);
        sim_record((qret == 0U) && (TEST_TH1 == 0xb2U) &&
                   (TEST_TL1 >= 0x19U) && (TEST_TL1 < 0x80U) && (TEST_ET1 == 1),
                   "smbus_quick_cmd: TH1=0xb2, TL1=0x19(+cycles) and re-enables ET1=1");
    }

    /* 18. smbus_poll_channel_advance & smbus_irq_poll_channel: timeout, launch, pending IRQ */
    g_smb_poll_chan = 5U; /* next advance wraps to ch=0 */
    g_smb_poll_idx[0] = 0U;
    XDATA_REG(uint8_t, 0x91d7) = 1U; /* count=1 */
    g_smb_ch_active[0] = 1U;
    XDATA_REG(uint8_t, 0x91c5) = 0x31U; /* timeout_cnt=49 -> 50 (<=0x32, no abort!) */
    g_smb_slave_blk_len[0] = 0x77U;     /* 0x91bf must NOT be touched by timeout counter */
    g_boot_zero_block_b[0] = 0x04U;     /* ch0 status var 0x0059 bit2 */
    g_boot_zero_block_c[0] = 0x00U;
    smbus_poll_channel_advance(0U);
    sim_record((XDATA_REG(uint8_t, 0x91c5) == 0x32U) &&
               (g_smb_slave_blk_len[0] == 0x77U) &&
               (g_smb_ch_active[0] == 1U),
               "smbus_poll_channel_advance: active timeout uses 0x91c5 & strict >0x32 boundary");

    g_smb_poll_chan = 5U; /* ch=0 again: timeout_cnt 0x32 -> 0x33 (>0x32) aborts & calls err_cb */
    smbus_poll_channel_advance(0U);
    sim_record((g_smb_ch_active[0] == 0U) &&
               (g_boot_zero_block_b[0] == 0x00U) &&
               (g_boot_zero_block_c[0] == 0x44U),
               "smbus_poll_channel_advance: count==0x33 resets ch0, clears 0x0059.2, calls err_cb(0x44)");

    /* Idle launch on ch1 (pdesc[1] -> status 0x005a & 0x04, proto=3, dynamic mailbox 0x56/0x57) */
    g_smb_poll_chan = 0U; /* next advance -> ch=1 */
    g_smb_poll_idx[1] = 0U;
    XDATA_REG(uint8_t, 0x91d8) = 1U;
    g_smb_ch_active[1] = 0U;
    g_boot_zero_block_b[1] = 0x04U; /* 0x005a bit2 set -> triggers */
    g_boot_zero_block_a = 0x34U;    /* dynamic addr */
    XDATA_REG(uint8_t, 0x0057) = 0x56U; /* dynamic cmd */
    m_async_proto = 0U;
    smbus_poll_channel_advance(0U);
    sim_record((g_smb_ch_active[1] == 1U) &&
               (m_async_proto == 3U) && (m_async_ch == 1U) &&
               (m_async_addr == 0x34U) && (m_async_cmd == 0x56U),
               "smbus_poll_channel_advance: ch1 idle launch dispatches proto3 via dynamic mailbox");

    /* smbus_irq_poll_channel checks g_smb_irq_pending[ch] (0x91b9), NOT timeout_cnt (0x91c5) */
    g_smb_ch_active[0] = 1U;
    g_smb_irq_pending[0] = 1U;
    XDATA_REG(uint8_t, 0x91c5) = 0x00U;
    XDATA_REG(uint8_t, 0x1105) = 0x02U; /* ch0 IER */
    XDATA_REG(uint8_t, 0x1101) = 0x00U; /* ch0 ISR */
    m_smb_irq_cb_hits = 0U;
    smbus_irq_poll_channel(0U);
    sim_record((m_smb_irq_cb_hits == 1U) &&
               (g_smb_irq_pending[0] == 0U) &&
               (XDATA_REG(uint8_t, 0x1105) == 0x00U) &&
               (XDATA_REG(uint8_t, 0x1101) == 0x02U),
               "smbus_irq_poll_channel: dispatches on g_smb_irq_pending[0]==1, clears IER/ISR/pending");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 8: timers.c + ec_misc.c timers & busy_wait_nop_loops
# ---------------------------------------------------------------------------

TEST_TIMERS_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Real Timer 0/1/2 ISRs so SDCC emits vectors 1, 3, 5 */
extern void isr_timer0(void) INTERRUPT(1) USING_BANK(2);
extern void isr_timer1(void) INTERRUPT(3) USING_BANK(2);
extern void isr_timer2(void) INTERRUPT(5) USING_BANK(2);

/* Functions under test from src/timers.c and src/ec_misc.c */
extern void timer0_countdown_tick(void);
extern void timer0_1ms_tick(void);
extern void sw_timer_clear(void);
extern void timer2_hw_start(void);
extern void timer2_hw_stop(void);
extern void sw_timer_start_cb(uint16_t target_ticks, void (*callback)(void));
extern void sw_timer_start(uint16_t target_ticks, void (*callback)(void));
extern uint8_t timer2_sw_dispatch(void);
extern void charge_mode_timer_cb(void);
extern void ite_etwd_ext_timer1_init(uint32_t period_ms);
extern void ite_etwd_watchdog_init(uint32_t timeout_ms);
extern void ec_timers01_init(void);
extern void timer1_delay_ms(uint16_t ms);
extern void busy_wait_nop_loops(uint16_t loops);

SFR_AT(SFR_TCON,   0x88);
SFR_AT(SFR_TMOD,   0x89);
SFR_AT(SFR_TL0,    0x8a);
SFR_AT(SFR_TL1,    0x8b);
SFR_AT(SFR_TH0,    0x8c);
SFR_AT(SFR_TH1,    0x8d);
SFR_AT(SFR_IE,     0xa8);
SFR_AT(SFR_T2CON,  0xc8);
SFR_AT(SFR_T2MOD,  0xc9);
SFR_AT(SFR_RCAP2L, 0xca);
SFR_AT(SFR_RCAP2H, 0xcb);
SFR_AT(SFR_TL2,    0xcc);
SFR_AT(SFR_TH2,    0xcd);

SBIT_AT(SBIT_TR0,  0x8c);
SBIT_AT(SBIT_TF0,  0x8d);
SBIT_AT(SBIT_TR1,  0x8e);
SBIT_AT(SBIT_TF1,  0x8f);
SBIT_AT(SBIT_ET0,  0xa9);
SBIT_AT(SBIT_ET1,  0xab);
SBIT_AT(SBIT_ET2,  0xad);
SBIT_AT(SBIT_EA,   0xaf);
SBIT_AT(SBIT_TR2,  0xca);
SBIT_AT(SBIT_TF2,  0xcf);

static volatile __xdata uint8_t m_shdn_cnt = 0U;
static volatile __xdata uint8_t m_cb_cnt   = 0U;

void ec_self_shutdown_hold(void) { m_shdn_cnt++; }

/* Unrelated extern stubs for src/ec_misc.c */
void kbc_subsystem_init_987c(void) {}
void smfi_sys_reg_init_tbl(void) {}
void smfi_rom_op_dispatch(uint8_t op) { (void)op; }
void ec_warm_boot_entry(void) {}

static void test_sw_cb(void)
{
    m_cb_cnt++;
}

static uint16_t measure_nop_loops(uint16_t loops)
{
    uint8_t hi;
    uint8_t lo;
    SFR_IE = 0x00U;
    SBIT_TR0 = 0;
    SBIT_TF0 = 0;
    SFR_TMOD = 0x11U;
    SFR_TH0 = 0x00U;
    SFR_TL0 = 0x00U;
    SBIT_TR0 = 1;
    busy_wait_nop_loops(loops);
    SBIT_TR0 = 0;
    hi = SFR_TH0;
    lo = SFR_TL0;
    return ((uint16_t)hi << 8) | lo;
}

static void reset_etwd_regs(void)
{
    ITE_INTC_ISR7     = 0x00U;
    ITE_ETWD_ETWCFG   = 0x00U;
    ITE_ETWD_ETPSR    = 0xaaU;
    ITE_ETWD_ETCNTLHR = 0x00U;
    ITE_ETWD_ETWCTRL  = 0x25U; /* bit5=1, bits[2,0]=101 */
    ITE_ETWD_EWDCNTLR = 0xaaU;
    ITE_ETWD_EWDCNTHR = 0x55U;
    ITE_ETWD_ET1PSR    = 0xaaU;
    ITE_ETWD_ET1CNTLHR = 0xaaU;
    ITE_ETWD_ET1CNTLMR = 0xaaU;
    ITE_ETWD_ET1CNTLLR = 0xaaU;
}

void main(void)
{
    uint8_t i;
    uint8_t r;
    uint16_t t0;
    uint16_t t1;
    uint16_t t10;
    uint16_t t50;
    uint16_t t1_cycles;
    uint8_t th0_snap;
    uint8_t tmod_snap;
    uint8_t tr0_snap;
    uint8_t et0_snap;
    uint8_t tr1_snap;
    uint8_t tl1_snap;
    uint8_t th1_snap;
    uint8_t et1_snap;
    uint16_t wdt_cnt;
    uint32_t et1_cnt;

    /* 1. ec_timers01_init(): verifies TMOD=0x11, T0=0xfd00 running+ET0, T1=0xfa01 stopped+ET1 */
    SFR_IE = 0x00U;
    SFR_TCON = 0x00U;
    SFR_TMOD = 0x00U;
    ec_timers01_init();
    tmod_snap = SFR_TMOD;
    th0_snap  = SFR_TH0;
    tr0_snap  = SBIT_TR0 ? 1U : 0U;
    et0_snap  = SBIT_ET0 ? 1U : 0U;
    tr1_snap  = SBIT_TR1 ? 1U : 0U;
    tl1_snap  = SFR_TL1;
    th1_snap  = SFR_TH1;
    et1_snap  = SBIT_ET1 ? 1U : 0U;
    SBIT_TR0 = 0;
    SFR_IE = 0x00U;
    sim_record((tmod_snap == 0x11U) && (th0_snap == 0xfdU) && (tr0_snap == 1U) && (et0_snap == 1U) &&
               (tr1_snap == 0U) && (tl1_snap == 0x01U) && (th1_snap == 0xfaU) && (et1_snap == 1U),
               "ec_timers01_init: TMOD=0x11, T0=0xfd00 TR0=1 ET0=1, T1=0xfa01 TR1=0 ET1=1");

    /* 2. timer2_hw_start() and timer2_hw_stop() */
    SFR_T2MOD = 0xffU;
    SFR_T2CON = 0xffU;
    SBIT_ET2 = 0;
    timer2_hw_start();
    sim_record((SFR_T2MOD == 0x00U) && (SFR_TH2 == 0xfdU) &&
               (SBIT_TF2 == 0) && (SBIT_ET2 == 1) && (SBIT_TR2 == 1),
               "timer2_hw_start: T2MOD=0, TH2=0xfd, TF2=0, ET2=1, TR2=1");

    g_sw_timer_cnt = 7U;
    g_sw_timer_target = 9U;
    g_sw_timer_active = 1U;
    timer2_hw_stop();
    sim_record((SBIT_TF2 == 0) && (SBIT_TR2 == 0) &&
               (g_sw_timer_cnt == 0U) && (g_sw_timer_target == 0U) && (g_sw_timer_active == 0U),
               "timer2_hw_stop: clears TF2/TR2 and sw_timer state");

    /* 3. Real hardware TF0 -> isr_timer0: reload, countdowns, debounce, delay_ms, pwr hold */
    SFR_IE = 0x00U;
    SBIT_TR0 = 0;
    g_tmr_shared_bits = 0x00U;
    g_tmr0_countdown_a = 2U;
    g_tmr0_countdown_b = 1U;
    g_delay_ms_cnt = 1U;
    g_delay_flag_lo = 0x00U;
    g_delay_flag_hi = 0x00U;
    g_pwr_flags = 0x60U; /* LID + BTN debounce enabled */
    g_lid_debounce_cnt = 14U; /* 15th tick fires! */
    g_pwr_btn_debounce_cnt = 13U; /* 14th tick does NOT fire yet */
    g_sys_event_flags = 0x10U; /* PWR_HOLD_EN */
    g_btn_event_flags = 0x00U;
    g_pwr_btn_hold_ticks = 7999U; /* next tick hits 8000 -> shutdown! */
    m_shdn_cnt = 0U;

    SBIT_TF0 = 1;
    SBIT_ET0 = 1;
    SBIT_EA  = 1;
    NOP();
    NOP();
    SFR_IE = 0x00U;
    sim_record((SFR_TH0 == 0xfdU) && (SBIT_TF0 == 0) &&
               ((g_tmr_shared_bits & 0x20U) == 0x20U) &&
               (g_tmr0_countdown_a == 1U) && (g_tmr0_countdown_b == 0U) &&
               (g_delay_ms_cnt == 0U) && (g_delay_flag_lo == 0xffU) && (g_delay_flag_hi == 0xffU) &&
               ((g_pwr_flags & 0x40U) == 0U) && ((g_sys_event_flags & 0x20U) == 0x20U) &&
               (g_lid_debounce_cnt == 0U) &&
               ((g_pwr_flags & 0x20U) == 0x20U) && (g_pwr_btn_debounce_cnt == 14U) &&
               (g_pwr_btn_hold_ticks == 8000U) && (m_shdn_cnt == 1U),
               "isr_timer0 (HW TF0): reload 0xfd00, countdowns, 15ms debounce, 8000ms hold");

    /* Fire TF0 once more with PWR_HOLD_EN=0: countdown_b stays 0 (no underflow), hold resets */
    g_sys_event_flags = 0x00U;
    SBIT_TF0 = 1;
    SBIT_ET0 = 1;
    SBIT_EA  = 1;
    NOP();
    NOP();
    SFR_IE = 0x00U;
    sim_record((g_tmr0_countdown_a == 0U) && (g_tmr0_countdown_b == 0U) &&
               ((g_pwr_flags & 0x20U) == 0U) && ((g_btn_event_flags & 0x01U) == 0x01U) &&
               (g_pwr_btn_hold_ticks == 0U),
               "isr_timer0 (tick 2): no underflow at 0, btn debounce fires at 15, hold resets");

    /* 4. Real hardware TF1 -> isr_timer1: stop path & reload-request path */
    SBIT_TR1 = 1;
    g_tmr_shared_bits = 0x04U;
    g_tmr1_ctrl_flags = 0x00U;
    SBIT_TF1 = 1;
    SBIT_ET1 = 1;
    SBIT_EA  = 1;
    NOP();
    NOP();
    SFR_IE = 0x00U;
    sim_record((SBIT_TR1 == 0) && (SBIT_TF1 == 0) && ((g_tmr_shared_bits & 0x04U) == 0U),
               "isr_timer1 (no reload req): stops TR1, clears TF1 and TMR1_DONE");

    g_tmr1_ctrl_flags = 0x10U; /* TMR1_FLAG_RELOAD_REQ */
    SFR_TL1 = 0x00U;
    SFR_TH1 = 0x00U;
    SBIT_TF1 = 1;
    SBIT_ET1 = 1;
    SBIT_EA  = 1;
    NOP();
    NOP();
    SFR_IE = 0x00U;
    SBIT_TR1 = 0;
    sim_record(((g_tmr_shared_bits & 0x04U) == 0x04U) &&
               ((g_tmr1_ctrl_flags & 0x10U) == 0U) &&
               (SFR_TH1 == 0xfaU) && (SBIT_TF1 == 0),
               "isr_timer1 (reload req): sets TMR1_DONE, clears req, reloads TH1=0xfa");

    /* 5. timer1_delay_ms(1U) regression test: must use 0xfd00 (~768 cycles), NOT 0xfa01 (~1535) */
    SFR_IE = 0x00U;
    SFR_TMOD = 0x11U;
    SBIT_TR0 = 0;
    SBIT_TF0 = 0;
    SFR_TH0 = 0x00U;
    SFR_TL0 = 0x00U;
    SBIT_TR0 = 1;
    timer1_delay_ms(1U);
    SBIT_TR0 = 0;
    t1_cycles = ((uint16_t)SFR_TH0 << 8) | SFR_TL0;
    sim_record((t1_cycles >= 760U) && (t1_cycles <= 860U) &&
               (SBIT_ET1 == 1) && (SBIT_TR1 == 0) && (SBIT_TF1 == 0),
               "timer1_delay_ms(1): 0xfd00 reload (~768 cycles, not ~1535), restores ET1=1");
    SFR_IE = 0x00U;

    /* 6. sw_timer_* expiry, reload, re-arm guard, cancel, and charge_mode coupling */
    sw_timer_clear();
    g_charge_mode_flag = 0U;
    m_cb_cnt = 0U;
    sw_timer_start(0U, test_sw_cb); /* target=0 -> expires on 1st dispatch */
    SBIT_TR2 = 0;
    r = timer2_sw_dispatch();
    sim_record((r == 1U) && (m_cb_cnt == 1U) && (g_charge_mode_flag == 1U) &&
               (g_sw_timer_active == 0U) && (SBIT_TR2 == 0),
               "sw_timer_start(0): expires on 1st dispatch, sets g_charge_mode_flag=1");

    /* target=3 -> ticks 1..3 return 0, tick 4 returns 1 and fires callback */
    g_charge_mode_flag = 0U;
    m_cb_cnt = 0U;
    sw_timer_start_cb(3U, test_sw_cb);
    /* Re-arm while active must be ignored */
    sw_timer_start(99U, charge_mode_timer_cb);
    SBIT_TR2 = 0;
    sim_record((g_sw_timer_target == 3U) && (g_sw_timer_target_arg == 3U) &&
               (g_charge_mode_flag == 0U) && (g_sw_timer_active == 1U),
               "sw_timer_start_cb(3): keeps charge_mode=0, ignores re-arm while active");

    r = 0U;
    for (i = 0U; i < 3U; i++) {
        r |= timer2_sw_dispatch();
    }
    sim_record((r == 0U) && (g_sw_timer_cnt == 3U) && (m_cb_cnt == 0U),
               "timer2_sw_dispatch(target=3): ticks 1..3 return 0 without firing cb");

    r = timer2_sw_dispatch();
    sim_record((r == 1U) && (m_cb_cnt == 1U) && (g_sw_timer_active == 0U) &&
               (g_sw_timer_cnt == 0U) && (g_sw_timer_target == 0U),
               "timer2_sw_dispatch(target=3): tick 4 fires cb, clears state, stops T2");

    /* Real hardware TF2 -> isr_timer2 with charge_mode_timer_cb (target=1) */
    g_charge_tick_flag = 0U;
    sw_timer_start(1U, charge_mode_timer_cb);
    SBIT_TR2 = 0;
    SFR_RCAP2L = 0x55U;
    SFR_RCAP2H = 0x55U;
    SBIT_TF2 = 1;
    SBIT_EA  = 1;
    NOP(); NOP();
    SFR_IE = 0x00U;
    sim_record((SFR_RCAP2L == 0x00U) && (SFR_RCAP2H == 0xfdU) &&
               (SBIT_TF2 == 0) && (g_sw_timer_cnt == 1U) && (g_charge_tick_flag == 0U),
               "isr_timer2 (HW TF2 tick 1/2): loads RCAP2=0xfd00, cnt=1, tick_flag=0");

    SBIT_TF2 = 1;
    SBIT_ET2 = 1;
    SBIT_EA  = 1;
    NOP(); NOP();
    SFR_IE = 0x00U;
    sim_record((g_charge_tick_flag == 1U) && (g_sw_timer_active == 0U) && (SBIT_TR2 == 0),
               "isr_timer2 (HW TF2 tick 2/2): charge_mode_timer_cb sets g_charge_tick_flag=1");

    /* 7. ite_etwd_watchdog_init(): range guards, prescaler 0/1/2 boundaries, 16-bit wrap */
    reset_etwd_regs();
    ite_etwd_watchdog_init(0UL);
    ite_etwd_watchdog_init(999UL);
    ite_etwd_watchdog_init(1800001UL);
    ite_etwd_watchdog_init((uint32_t)(uint16_t)(66U * 1000U)); /* 66000 wraps mod 65536 -> 464 < 1000 */
    sim_record((ITE_ETWD_ETPSR == 0xaaU) && (ITE_ETWD_EWDCNTHR == 0x55U) &&
               (ITE_ETWD_EWDCNTLR == 0xaaU),
               "ite_etwd_watchdog_init: rejects 0, 999, 1800001, and 16-bit wrap (66*1000=464)");

    reset_etwd_regs();
    ite_etwd_watchdog_init(1000UL);
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 0U) && (ITE_ETWD_ETCNTLHR == 0xffU) &&
               (ITE_ETWD_ETWCFG == 0x30U) && (ITE_ETWD_ETWCTRL == 0x15U) &&
               (wdt_cnt == 0x7ff8U),
               "ite_etwd_watchdog_init(1000ms): psr=0, count=0x7ff8, ETWCTRL=0x15");

    ite_etwd_watchdog_init(1800UL);
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 0U) && (wdt_cnt == 0xe658U),
               "ite_etwd_watchdog_init(1800ms): psr=0 max, count=0xe658 (58968)");

    ite_etwd_watchdog_init(1801UL);
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 1U) && (wdt_cnt == 0x0400U),
               "ite_etwd_watchdog_init(1801ms): psr=1 min, count=0x0400 (1024)");

    ite_etwd_watchdog_init(60000UL);
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 1U) && (wdt_cnt == 0xf000U),
               "ite_etwd_watchdog_init(60000ms): psr=1 max, count=0xf000 (61440)");

    ite_etwd_watchdog_init(60001UL);
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 2U) && (wdt_cnt == 0x076cU),
               "ite_etwd_watchdog_init(60001ms): psr=2 min, count=0x076c (1900)");

    ite_etwd_watchdog_init((uint32_t)(uint16_t)(65U * 1000U)); /* max un-wrapped ec_reset */
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 2U) && (wdt_cnt == 0x07d0U),
               "ite_etwd_watchdog_init(65000ms): psr=2, count=0x07d0 (2000)");

    ite_etwd_watchdog_init(1800000UL);
    wdt_cnt = ((uint16_t)ITE_ETWD_EWDCNTHR << 8) | ITE_ETWD_EWDCNTLR;
    sim_record((ITE_ETWD_ETPSR == 2U) && (wdt_cnt == 0xe100U),
               "ite_etwd_watchdog_init(1800000ms): psr=2 max, count=0xe100 (57600)");

    /* 8. ite_etwd_ext_timer1_init(): range guards & 24-bit prescaler 0/1/2 boundaries */
    reset_etwd_regs();
    ite_etwd_ext_timer1_init(0UL);
    ite_etwd_ext_timer1_init(86400001UL);
    sim_record((ITE_ETWD_ET1PSR == 0xaaU) && (ITE_INTC_ISR7 == 0x00U),
               "ite_etwd_ext_timer1_init: rejects 0 and 86400001");

    ITE_INTC_ISR7 = 0xfbU;
    ite_etwd_ext_timer1_init(500000UL);
    et1_cnt = ((uint32_t)ITE_ETWD_ET1CNTLHR << 16) |
              ((uint32_t)ITE_ETWD_ET1CNTLMR << 8) |
              ITE_ETWD_ET1CNTLLR;
    sim_record((ITE_INTC_ISR7 == 0x04U) && (ITE_ETWD_ET1PSR == 0U) &&
               (et1_cnt == 0xf9f060UL),
               "ite_etwd_ext_timer1_init(500000ms): W1C ISR7=0x04, psr=0, count=0xf9f060");

    ite_etwd_ext_timer1_init(500001UL);
    et1_cnt = ((uint32_t)ITE_ETWD_ET1CNTLHR << 16) |
              ((uint32_t)ITE_ETWD_ET1CNTLMR << 8) |
              ITE_ETWD_ET1CNTLLR;
    sim_record((ITE_ETWD_ET1PSR == 1U) && (et1_cnt == 0x07d000UL),
               "ite_etwd_ext_timer1_init(500001ms): psr=1 min, count=0x07d000");

    ite_etwd_ext_timer1_init(16000000UL);
    et1_cnt = ((uint32_t)ITE_ETWD_ET1CNTLHR << 16) |
              ((uint32_t)ITE_ETWD_ET1CNTLMR << 8) |
              ITE_ETWD_ET1CNTLLR;
    sim_record((ITE_ETWD_ET1PSR == 1U) && (et1_cnt == 0xfa0000UL),
               "ite_etwd_ext_timer1_init(16000000ms): psr=1 max, count=0xfa0000");

    ite_etwd_ext_timer1_init(16000001UL);
    et1_cnt = ((uint32_t)ITE_ETWD_ET1CNTLHR << 16) |
              ((uint32_t)ITE_ETWD_ET1CNTLMR << 8) |
              ITE_ETWD_ET1CNTLLR;
    sim_record((ITE_ETWD_ET1PSR == 2U) && (et1_cnt == 0x07d000UL),
               "ite_etwd_ext_timer1_init(16000001ms): psr=2 min, count=0x07d000");

    ite_etwd_ext_timer1_init(86400000UL);
    et1_cnt = ((uint32_t)ITE_ETWD_ET1CNTLHR << 16) |
              ((uint32_t)ITE_ETWD_ET1CNTLMR << 8) |
              ITE_ETWD_ET1CNTLLR;
    sim_record((ITE_ETWD_ET1PSR == 2U) && (et1_cnt == 0x2a3000UL),
               "ite_etwd_ext_timer1_init(86400000ms): psr=2 max, count=0x2a3000");

    /* 9. busy_wait_nop_loops(0, 1, 10, 50): no 0->65536 wrap, not optimized away, linear scaling */
    t0  = measure_nop_loops(0U);
    t1  = measure_nop_loops(1U);
    t10 = measure_nop_loops(10U);
    t50 = measure_nop_loops(50U);
    sim_record((t0 < 40U) && (t1 > t0) && (t10 > t1) && (t50 > t10) &&
               ((t50 - t0) >= (uint16_t)(4U * (t10 - t0))) &&
               ((t50 - t0) <= (uint16_t)(6U * (t10 - t0))),
               "busy_wait_nop_loops(0,1,10,50): no 0-wrap, live NOP loop, ~5x scaling");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 9: pmic.c framing, bitmasks/polarities, error handling, BE/LE
# ---------------------------------------------------------------------------

TEST_PMIC_C = r"""
#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Production symbols from src/pmic.c */
extern uint8_t pmic_set_stage_ab(void);
extern uint8_t pmic_enable_rails_ok_d13a(void);
extern uint8_t rRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t *out_val);
extern uint8_t wRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t val);
extern uint8_t wPMIC15475_byte(uint8_t reg, uint8_t val);
extern uint8_t rPMIC15475_byte(uint8_t reg, uint8_t *out_val);
extern uint8_t wPMIC25475_byte(uint8_t reg, uint8_t val);
extern uint8_t rPMIC25475_byte(uint8_t reg, uint8_t *out_val);
extern uint8_t wPMIC35475_byte(uint8_t reg, uint8_t val);
extern uint8_t rPMIC35475_byte(uint8_t reg, uint8_t *out_val);
extern uint8_t pmic2_rmw_bits(uint8_t reg, uint8_t mask, uint8_t val);
extern uint8_t pmic1_rmw_bits(uint8_t reg, uint8_t mask, uint8_t val);
extern void pmic_compare_table_log(pmic_cfg_entry_t *dst_tbl,
                                   const pmic_cfg_entry_t *src_tbl,
                                   uint8_t count);
extern uint8_t CheckPMICVersion(const __code pmic_cfg_entry_t *cfg_tbl, uint8_t pmic_idx);
extern uint8_t update_i2c2_acpi_pmic2(const __code pmic_cfg_entry_t *cfg_tbl);
extern uint8_t update_i2c1_hid_pmic1(const __code pmic_cfg_entry_t *cfg_tbl);
extern uint8_t update_i2c3_csu_pmic3(const __code pmic_cfg_entry_t *cfg_tbl);
extern void pmic2_set_rail_volt(uint8_t rail_idx, uint16_t voltage_mv);
extern void pmic2_set_rail_en(uint8_t rail_idx, uint8_t enable);
extern uint8_t check_board_id_sku(void);
extern uint8_t wPMIC1_byte(uint8_t reg, uint8_t val);
extern uint8_t wPMIC2_byte(uint8_t reg, uint8_t val);
extern uint8_t wPMIC3_byte(uint8_t reg, uint8_t val);
extern uint8_t wCsuPM(uint16_t addr, uint16_t val);
extern uint8_t rCsuPM(uint16_t *out_value);
extern void wPM_reg(uint8_t reg_addr);

/* Shared overlay globals expected by src/pmic.c */
#define g_i2c_xfer_cmd      XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_buf_hi   XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_buf_lo   XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pec_en   XDATA_REG(uint8_t, 0x96c3)

__xdata uint8_t  g_smb_ext_addr_96b1;
__xdata uint16_t g_smb_ext_len_96b2;
__xdata uint16_t g_smb_ext_buf_96b4;
__xdata uint16_t g_smb_ext_len_96ba;
__xdata uint16_t g_smb_ext_buf_96bc;
__xdata uint8_t  g_smb_ext_pec_96be;

/* Mock state in XDATA */
static __xdata uint8_t  m_log_cnt;
static __xdata uint8_t  m_log_args[5];
static __xdata uint8_t  m_i2c_cnt;
static __xdata uint8_t  m_last_ch;
static __xdata uint8_t  m_last_mode;
static __xdata uint8_t  m_last_addr;
static __xdata uint8_t  m_last_cmd;
static __xdata uint8_t  m_last_pec;
static __xdata uint8_t  m_last_wr_val;
static __xdata uint8_t  m_i2c_fail_cnt;     /* fail next N i2c_master_cmd_xfer calls */
static __xdata uint8_t  m_i2c_force_fail;   /* 1 = always fail i2c_master_cmd_xfer */
static __xdata uint8_t  m_i2c_fail_reg;     /* if != 0xff, fail reads/writes to this reg */
static __xdata uint8_t  m_reg_file[3][256]; /* simulated register maps for PMIC ch 0..2 */
static __xdata uint8_t  m_ren_rd_val;
static __xdata uint8_t  m_reg_seen_33;

static __xdata uint8_t  m_ext_wr_cnt;
static __xdata uint8_t  m_ext_wr_ch;
static __xdata uint8_t  m_ext_wr_addr;
static __xdata uint16_t m_ext_wr_len;
static __xdata uint8_t  m_ext_wr_bytes[4];
static __xdata uint8_t  m_ext_wr_ret;
static __xdata uint8_t  m_ext_rd_ch;
static __xdata uint8_t  m_ext_rd_addr;
static __xdata uint8_t  m_ext_rd_bytes[2];
static __xdata uint8_t  m_ext_rd_ret;
static __xdata uint8_t  m_nop_cnt;
static __xdata uint16_t m_nop_last;
static __xdata uint8_t  m_smb_init_b_cnt;

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    va_list ap;
    (void)enable;
    m_log_cnt++;
    /* Capture 5 byte-sized varargs when pmic_compare_table_log format is used */
    if (fmt[0] == '%' && fmt[1] == 'b' && fmt[2] == 'd' && fmt[3] == ':') {
        va_start(ap, fmt);
        m_log_args[0] = (uint8_t)va_arg(ap, int);
        m_log_args[1] = (uint8_t)va_arg(ap, int);
        m_log_args[2] = (uint8_t)va_arg(ap, int);
        m_log_args[3] = (uint8_t)va_arg(ap, int);
        m_log_args[4] = (uint8_t)va_arg(ap, int);
        va_end(ap);
    }
}

uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr)
{
    uint16_t ptr = ((uint16_t)g_i2c_xfer_buf_hi << 8) | g_i2c_xfer_buf_lo;
    __xdata uint8_t *buf = (__xdata uint8_t *)ptr;

    m_i2c_cnt++;
    m_last_ch   = ch;
    m_last_mode = mode;
    m_last_addr = slave_addr;
    m_last_cmd  = g_i2c_xfer_cmd;
    m_last_pec  = g_i2c_xfer_pec_en;

    if (m_last_cmd == 0x33U) {
        m_reg_seen_33++;
    }

    if (m_i2c_force_fail != 0U) {
        return 0U;
    }
    if (m_i2c_fail_cnt != 0U) {
        m_i2c_fail_cnt--;
        return 0U;
    }
    if ((m_i2c_fail_reg != 0xffU) && (m_last_cmd == m_i2c_fail_reg)) {
        return 0U;
    }

    if ((mode & 0x80U) != 0U) {
        m_last_wr_val = buf[0];
        if (ch < 3U) {
            m_reg_file[ch][m_last_cmd] = buf[0];
        }
    } else {
        if (ch == 5U) {
            buf[0] = m_ren_rd_val;
        } else if (ch < 3U) {
            buf[0] = m_reg_file[ch][m_last_cmd];
        }
    }
    return 1U;
}

uint8_t ite_smbus_ext_helper(uint8_t ch)
{
    __xdata uint8_t *buf = (__xdata uint8_t *)g_smb_ext_buf_96b4;
    uint8_t i;

    m_ext_wr_cnt++;
    m_ext_wr_ch   = ch;
    m_ext_wr_addr = g_smb_ext_addr_96b1;
    m_ext_wr_len  = g_smb_ext_len_96b2;
    for (i = 0U; i < 4U; i++) {
        m_ext_wr_bytes[i] = buf[i];
    }
    return m_ext_wr_ret;
}

uint8_t ite_smbus_ext_xfer(uint8_t ch, uint8_t slave_addr)
{
    __xdata uint8_t *buf = (__xdata uint8_t *)g_smb_ext_buf_96bc;

    m_ext_rd_ch   = ch;
    m_ext_rd_addr = slave_addr;
    if (m_ext_rd_ret == 1U) {
        buf[0] = m_ext_rd_bytes[0];
        buf[1] = m_ext_rd_bytes[1];
    }
    return m_ext_rd_ret;
}

void power_smbus_regs_init_b(void) { m_smb_init_b_cnt++; }
void greenpak_update(void) {}
void timer1_delay_ms(uint16_t ms) { (void)ms; }
void busy_wait_nop_loops(uint16_t loops) { m_nop_cnt++; m_nop_last = loops; }

static void reset_mocks(void)
{
    m_log_cnt        = 0U;
    m_i2c_cnt        = 0U;
    m_i2c_fail_cnt   = 0U;
    m_i2c_force_fail = 0U;
    m_i2c_fail_reg   = 0xffU;
    m_reg_seen_33    = 0U;
    m_ext_wr_cnt     = 0U;
    m_ext_wr_ret     = 1U;
    m_ext_rd_ret     = 1U;
    m_nop_cnt        = 0U;
    m_nop_last       = 0U;
    m_smb_init_b_cnt = 0U;
}

/* Custom 37-entry table: entry 0 uses custom reg 0x33 (not 0x10), entry 35 is
 * reg 0x51 version=0x2a, entry 36 is commit reg 0x43 val=0xd0. */
static const __code pmic_cfg_entry_t s_test_cfg_tbl[37] = {
    { 0x33U, 0xaaU }, { 0x11U, 0x01U }, { 0x12U, 0x02U }, { 0x13U, 0x03U },
    { 0x14U, 0x04U }, { 0x15U, 0x05U }, { 0x16U, 0x06U }, { 0x17U, 0x07U },
    { 0x18U, 0x08U }, { 0x19U, 0x09U }, { 0x1aU, 0x0aU }, { 0x1bU, 0x0bU },
    { 0x1cU, 0x0cU }, { 0x1dU, 0x0dU }, { 0x1eU, 0x0eU }, { 0x20U, 0x10U },
    { 0x21U, 0x11U }, { 0x22U, 0x12U }, { 0x23U, 0x13U }, { 0x24U, 0x14U },
    { 0x25U, 0x15U }, { 0x26U, 0x16U }, { 0x27U, 0x17U }, { 0x28U, 0x18U },
    { 0x29U, 0x19U }, { 0x2aU, 0x1aU }, { 0x2bU, 0x1bU }, { 0x2cU, 0x1cU },
    { 0x2dU, 0x1dU }, { 0x2eU, 0x1eU }, { 0x40U, 0x20U }, { 0x41U, 0x21U },
    { 0x42U, 0x22U }, { 0x44U, 0x24U }, { 0x45U, 0x25U }, { 0x51U, 0x2aU },
    { 0x43U, 0xd0U }
};

static const __code pmic_cfg_entry_t s_cmp_src[3] = {
    { 0x10U, 0x81U }, { 0x24U, 0x90U }, { 0x51U, 0x3cU }
};
static __xdata pmic_cfg_entry_t s_cmp_dst[3];

static void seed_pmic_regs(uint8_t ch)
{
    uint8_t i;
    for (i = 0U; i < 37U; i++) {
        m_reg_file[ch][s_test_cfg_tbl[i].reg] = s_test_cfg_tbl[i].val;
    }
}

void main(void)
{
    uint8_t ret;
    uint8_t stack_byte;
    uint16_t stack_word;

    /* 1. Boot helpers: pmic_set_stage_ab & pmic_enable_rails_ok_d13a */
    g_pwr_seq_stage = 0U;
    ITE_GPIO_GPDRE = 0x01U;
    ITE_GPIO_GPDRH = 0x02U;
    ret = pmic_set_stage_ab();
    sim_record((ret == 1U) && (g_pwr_seq_stage == 0xabU),
               "pmic_set_stage_ab sets g_pwr_seq_stage=0xab, returns 1");
    ret = pmic_enable_rails_ok_d13a();
    sim_record((ret == 1U) && (ITE_GPIO_GPDRE == 0x21U) && (ITE_GPIO_GPDRH == 0x0aU),
               "pmic_enable_rails_ok_d13a sets GPDRE.5 & GPDRH.3 preserving other bits");

    /* 2. rRenByte: 8-bit addr framing, --stack-auto ptr, and failure preservation */
    reset_mocks();
    m_ren_rd_val = 0xa5U;
    stack_byte = 0x77U;
    ret = rRenByte(0x05U, 0x03U, 0xcaU, &stack_byte);
    sim_record((ret == 1U) && (stack_byte == 0xa5U) &&
               (m_last_ch == 5U) && (m_last_mode == 0x08U) &&
               (m_last_addr == 0x56U) && (m_last_cmd == 0xcaU) &&
               (m_last_pec == 0U) && (m_log_cnt == 0U),
               "rRenByte ok: ch=5, mode=0x08, addr8=0x56, stack ptr updated");

    reset_mocks();
    m_i2c_force_fail = 1U;
    stack_byte = 0x5cU;
    ret = rRenByte(0x05U, 0x03U, 0xcaU, &stack_byte);
    sim_record((ret == 0U) && (stack_byte == 0x5cU) && (m_log_cnt == 1U),
               "rRenByte fail: returns 0, preserves *out_val, logs fail");

    /* 3. wRenByte: success, reg 0xe3 NACK-as-success fix, and normal reg NACK */
    reset_mocks();
    g_ren_wr_err_code = 0U;
    ret = wRenByte(0x05U, 0x03U, 0x12U, 0x3cU);
    sim_record((ret == 1U) && (m_last_ch == 5U) && (m_last_mode == 0x88U) &&
               (m_last_addr == 0x56U) && (m_last_cmd == 0x12U) &&
               (m_last_wr_val == 0x3cU) && (g_ren_wr_err_code == 0x56U) &&
               (m_log_cnt == 0U),
               "wRenByte ok: ch=5, mode=0x88, addr8=0x56, val=0x3c");

    reset_mocks();
    m_i2c_force_fail = 1U;
    ret = wRenByte(0x02U, 0x00U, 0xe3U, 0x80U);
    sim_record((ret == 1U) && (m_log_cnt == 0U) && (g_ren_wr_err_code == 0x20U),
               "wRenByte reg=0xe3 NACK: returns 1 (success) and suppresses log");

    reset_mocks();
    m_i2c_force_fail = 1U;
    ret = wRenByte(0x02U, 0x00U, 0x10U, 0x80U);
    sim_record((ret == 0U) && (m_log_cnt == 1U) && (g_ren_wr_err_code == 0x20U),
               "wRenByte reg!=0xe3 NACK: returns 0 and logs fail");

    /* 4. rPMIC1/2/35475_byte: channels 0/1/2, addr 0xc0, 0x52 log suppress, fail preserve */
    reset_mocks();
    m_reg_file[0][0x51U] = 0x11U;
    m_reg_file[1][0x51U] = 0x22U;
    m_reg_file[2][0x51U] = 0x33U;
    stack_byte = 0U;
    ret = rPMIC15475_byte(0x51U, &stack_byte);
    sim_record((ret == 1U) && (stack_byte == 0x11U) && (m_last_ch == 0U) && (m_last_addr == 0xc0U),
               "rPMIC15475_byte ok: ch=0, addr=0xc0, stack ptr=0x11");
    ret = rPMIC25475_byte(0x51U, &stack_byte);
    sim_record((ret == 1U) && (stack_byte == 0x22U) && (m_last_ch == 1U) && (m_last_addr == 0xc0U),
               "rPMIC25475_byte ok: ch=1, addr=0xc0, stack ptr=0x22");
    ret = rPMIC35475_byte(0x51U, &stack_byte);
    sim_record((ret == 1U) && (stack_byte == 0x33U) && (m_last_ch == 2U) && (m_last_addr == 0xc0U),
               "rPMIC35475_byte ok: ch=2, addr=0xc0, stack ptr=0x33");

    reset_mocks();
    m_i2c_force_fail = 1U;
    stack_byte = 0x99U;
    ret = rPMIC15475_byte(0x52U, &stack_byte);
    sim_record((ret == 0U) && (stack_byte == 0x99U) && (m_log_cnt == 0U),
               "rPMIC15475_byte(0x52) fail: preserves *out_val & suppresses log");
    ret = rPMIC25475_byte(0x51U, &stack_byte);
    sim_record((ret == 0U) && (stack_byte == 0x99U) && (m_log_cnt == 1U),
               "rPMIC25475_byte(0x51) fail: preserves *out_val & logs fail");

    /* 5. pmic2_rmw_bits (0x947f) & pmic1_rmw_bits (0x9487) distinct shift slots */
    reset_mocks();
    m_reg_file[1][0x12U] = 0xe3U;
    m_reg_file[0][0x14U] = 0x9fU;
    g_pmic2_rmw_shift = 2U;
    g_pmic1_rmw_shift = 5U;
    ret = pmic2_rmw_bits(0x12U, 0x07U, 0x05U);
    sim_record((ret == 1U) && (m_reg_file[1][0x12U] == 0xf7U),
               "pmic2_rmw_bits uses g_pmic2_rmw_shift(0x947f)=2: 0xe3 -> 0xf7");
    ret = pmic1_rmw_bits(0x14U, 0x03U, 0x02U);
    sim_record((ret == 1U) && (m_reg_file[0][0x14U] == 0xdfU),
               "pmic1_rmw_bits uses g_pmic1_rmw_shift(0x9487)=5: 0x9f -> 0xdf");

    /* 6. pmic2_set_rail_volt & pmic2_set_rail_en */
    reset_mocks();
    m_reg_file[1][0x23U] = 0xfcU; /* upper bits [7:2] must be preserved */
    m_reg_file[1][0x24U] = 0x00U;
    pmic2_set_rail_volt(2U, 800U); /* base=0x10 -> regs 0x23/0x24, code=400=0x0190 */
    sim_record((m_reg_file[1][0x23U] == 0xfdU) && (m_reg_file[1][0x24U] == 0x90U),
               "pmic2_set_rail_volt(rail=2, 800mV): reg 0x23=0xfd, 0x24=0x90");

    m_reg_file[1][0x2aU] = 0xbfU; /* bit 6 = 0, others 1 */
    pmic2_set_rail_en(3U, 1U);    /* reg 3*8+0x12 = 0x2a, bit 6 -> 1 */
    ret = m_reg_file[1][0x2aU];
    pmic2_set_rail_en(3U, 0U);    /* bit 6 -> 0 */
    sim_record((ret == 0xffU) && (m_reg_file[1][0x2aU] == 0xbfU),
               "pmic2_set_rail_en(rail=3): toggles reg 0x2a bit 6 only");

    /* 7. pmic_compare_table_log: copies both .reg & .val and logs (i, dst.reg, dst.val, src.reg, src.val) */
    reset_mocks();
    s_cmp_dst[0].reg = 0xffU; s_cmp_dst[0].val = 0xffU;
    s_cmp_dst[1].reg = 0xffU; s_cmp_dst[1].val = 0xffU;
    s_cmp_dst[2].reg = 0xffU; s_cmp_dst[2].val = 0xffU;
    pmic_compare_table_log(s_cmp_dst, s_cmp_src, 3U);
    sim_record((s_cmp_dst[0].reg == 0x10U) && (s_cmp_dst[0].val == 0x81U) &&
               (s_cmp_dst[1].reg == 0x24U) && (s_cmp_dst[1].val == 0x90U) &&
               (s_cmp_dst[2].reg == 0x51U) && (s_cmp_dst[2].val == 0x3cU) &&
               (m_log_cnt == 3U) && (m_log_args[0] == 2U) &&
               (m_log_args[1] == 0x51U) && (m_log_args[2] == 0x3cU) &&
               (m_log_args[3] == 0x51U) && (m_log_args[4] == 0x3cU),
               "pmic_compare_table_log copies .reg+.val and logs exact arg order");

    /* 8. update_i2c1/2/3: uses cfg_tbl[i].reg, masks reg 0x43 with 0xbf, sets GPDRM */
    reset_mocks();
    seed_pmic_regs(0U);
    seed_pmic_regs(1U);
    seed_pmic_regs(2U);
    /* Differ only in bit 6 on commit reg 0x43 (0x90 vs 0xd0 -> masked equal under 0xbf) */
    m_reg_file[0][0x43U] = 0x90U;
    m_reg_file[1][0x43U] = 0x90U;
    m_reg_file[2][0x43U] = 0x90U;
    ITE_GPIO_GPDRM = 0x00U;
    sim_record((update_i2c1_hid_pmic1(s_test_cfg_tbl) == 0U) &&
               (update_i2c2_acpi_pmic2(s_test_cfg_tbl) == 0U) &&
               (update_i2c3_csu_pmic3(s_test_cfg_tbl) == 0U) &&
               (m_reg_seen_33 == 3U) && (ITE_GPIO_GPDRM == 0x13U),
               "update_i2c1/2/3 use cfg_tbl[i].reg (0x33), mask 0x43&0xbf, set GPDRM 0x13");

    reset_mocks();
    seed_pmic_regs(1U);
    m_reg_file[1][0x43U] = 0xd1U; /* bit 0 differs -> must fail */
    ITE_GPIO_GPDRM = 0x00U;
    ret = update_i2c2_acpi_pmic2(s_test_cfg_tbl);
    sim_record((ret == 1U) && (ITE_GPIO_GPDRM == 0x00U) && (m_log_cnt == 1U),
               "update_i2c2 fails on reg 0x43 non-bit6 mismatch without setting GPDRM");

    /* 9. wPMIC1/2/3_byte retry loop: 1 initial + 3 retries = 4 attempts max */
    reset_mocks();
    m_i2c_fail_cnt = 3U; /* fail 3 times, succeed on 4th */
    ret = wPMIC1_byte(0x10U, 0x55U);
    sim_record((ret == 1U) && (m_i2c_cnt == 4U) && (m_log_cnt == 0U),
               "wPMIC1_byte succeeds on 4th attempt (3 retries), no error log");

    reset_mocks();
    m_i2c_force_fail = 1U;
    ret = wPMIC2_byte(0x10U, 0x55U);
    sim_record((ret == 0U) && (m_i2c_cnt == 4U) && (m_log_cnt == 1U),
               "wPMIC2_byte aborts after 4 attempts (3 retries) and logs fail");

    reset_mocks();
    m_i2c_fail_cnt = 1U;
    ret = wPMIC3_byte(0x10U, 0x7aU);
    sim_record((ret == 1U) && (m_i2c_cnt == 2U) && (m_last_ch == 2U) && (m_reg_file[2][0x10U] == 0x7aU),
               "wPMIC3_byte succeeds on 2nd attempt on ch 2");

    /* 10. wCsuPM (0x08 addr fix + BE frame), rCsuPM (BE->LE), and wPM_reg float encoding */
    reset_mocks();
    g_smb_ext_addr_96b1 = 0xfeU; /* poison to verify wCsuPM overwrites with 0x08 */
    ret = wCsuPM(0x0015U, 0x2a07U);
    sim_record((ret == 1U) && (m_ext_wr_ch == 2U) && (m_ext_wr_addr == 0x08U) &&
               (m_ext_wr_len == 4U) &&
               (m_ext_wr_bytes[0] == 0x00U) && (m_ext_wr_bytes[1] == 0x15U) &&
               (m_ext_wr_bytes[2] == 0x2aU) && (m_ext_wr_bytes[3] == 0x07U) &&
               (m_log_cnt == 0U),
               "wCsuPM sets g_smb_ext_addr_96b1=0x08, len=4, BE [00 15 2a 07]");

    reset_mocks();
    m_ext_rd_bytes[0] = 0x19U;
    m_ext_rd_bytes[1] = 0x80U;
    stack_word = 0U;
    ret = rCsuPM(&stack_word);
    sim_record((ret == 1U) && (m_ext_rd_ch == 2U) && (m_ext_rd_addr == 0x08U) &&
               (g_smb_ext_len_96ba == 2U) && (g_smb_ext_pec_96be == 0U) &&
               (stack_word == 0x1980U) && (m_log_cnt == 1U),
               "rCsuPM converts BE [19 80] -> SDCC LE 0x1980 into stack ptr");

    reset_mocks();
    g_temp_sensor_filtered[0] = 25.0f;
    g_temp_sensor_filtered[1] = 31.4f;
    g_temp_sensor_filtered[2] = 42.75f;
    g_temp_sensor_filtered[3] = 50.9f;
    g_temp_sensor_filtered[4] = 60.1f;
    g_temp_sensor_filtered[5] = 72.3f;
    wPM_reg(2U);
    sim_record((m_ext_wr_cnt == 1U) && (m_ext_wr_addr == 0x08U) &&
               (m_ext_wr_bytes[0] == 0x00U) && (m_ext_wr_bytes[1] == 0x12U) &&
               (m_ext_wr_bytes[2] == 0x2aU) && (m_ext_wr_bytes[3] == 0x07U),
               "wPM_reg(2) encodes 42.75C -> addr 0x0012, val 0x2a07");

    reset_mocks();
    wPM_reg(6U);
    sim_record((m_ext_wr_cnt == 6U) && (m_nop_cnt == 6U) && (m_nop_last == 1000U) &&
               (m_log_cnt == 6U) && (m_ext_wr_bytes[1] == 0x15U) &&
               (m_ext_wr_bytes[2] == 72U) && (m_ext_wr_bytes[3] == 3U),
               "wPM_reg(6) sends all 6 channels (0x10..0x15) with 1000-loop delays");

    reset_mocks();
    wPM_reg(7U);
    sim_record((m_ext_wr_cnt == 0U) && (m_log_cnt == 0U),
               "wPM_reg(7) out-of-range is a no-op");

    /* 11. CheckPMICVersion & check_board_id_sku */
    reset_mocks();
    m_reg_file[0][0x51U] = 0x2aU;
    m_reg_file[1][0x51U] = 0x99U; /* mismatch vs 0x2a */
    g_ec_cmd_state_9383[0] = 0U;
    g_ec_cmd_state_9383[1] = 0U;
    sim_record((CheckPMICVersion(s_test_cfg_tbl, 0U) == 0U) &&
               (g_ec_cmd_state_9383[0] == 0x2aU) &&
               (CheckPMICVersion(s_test_cfg_tbl, 1U) == 1U) &&
               (g_ec_cmd_state_9383[1] == 0x99U) &&
               (CheckPMICVersion(s_test_cfg_tbl, 3U) == 0U),
               "CheckPMICVersion: match->0, mismatch->1, invalid idx->0, updates 0x9383[]");

    reset_mocks();
    m_reg_file[0][0x51U] = 0x00U;
    m_reg_file[1][0x51U] = 0x00U;
    m_reg_file[2][0x51U] = 0x00U;
    g_board_id_cur = 0xf2U; /* sku = 0xf2 & 0x07 = 2 (<=3 -> sku0 tables) */
    ret = check_board_id_sku();
    sim_record((ret == 0U) && (m_smb_init_b_cnt == 1U),
               "check_board_id_sku masks upper bits (0xf2->sku=2), calls power_smbus_regs_init_b");

    sim_done();
}
"""

# ---------------------------------------------------------------------------
# Unit Test Suite 10: host_cmd.c protocol, BE packing, ACPI events & sanity
# ---------------------------------------------------------------------------

TEST_HOST_CMD_C = r"""
#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Production symbols from src/host_cmd.c */
extern uint8_t ec_cmd_read_resp_byte(uint8_t idx);
extern uint8_t ec_cmd_req_checksum(const uint8_t *hdr, const uint8_t *payload, uint16_t len);
extern uint8_t ec_cmd_resp_checksum(const uint8_t *hdr, const uint8_t *payload, uint16_t len);
extern void ec_cmd_dispatch(const uint8_t *unused_ctx);
extern void ec_cmd_rx_byte(uint8_t idx, uint8_t byte_val);
extern void os_host_cmd_handler(void);
extern void acpi_int_event_set(uint32_t bit_mask);
extern void sanity_cmd_handler(void);
extern void pmc2_intc_isr3_bit1_handler(void);
extern void kbs_commit_key_event(void);

/* Mock state in XDATA */
static __xdata uint8_t  m_fan_duty;
static __xdata uint16_t m_os_fan_rpm;
static __xdata uint8_t  m_os_fan_cnt;
static __xdata uint8_t  m_pd_upd_cnt;
static __xdata uint8_t  m_pd_upd_addr;
static __xdata uint8_t  m_pd_upd_idx;
static __xdata uint8_t  m_pd_upd_start;
static __xdata uint8_t  m_pmc2_hook_cnt;
static __xdata uint8_t  m_kbs_log_cnt;
static __xdata uint8_t  m_kbs_seen_rc;
static __xdata uint8_t  m_kbs_seen_type;
static __xdata uint8_t  m_spi_rec_cnt;

/* Log capture buffers */
static __xdata uint8_t  m_rpm_log_cnt;
static __xdata uint32_t m_rpm_log_val;
static __xdata uint8_t  m_rpm_log_b[4];

static __xdata uint8_t  m_pd_log_cnt;
static __xdata uint32_t m_pd_log_size;
static __xdata uint8_t  m_pd_log_idx;

static __xdata uint8_t  m_acpi_log_cnt;
static __xdata uint32_t m_acpi_log_val;
static __xdata uint32_t m_acpi_log_bit;

static __xdata uint8_t  m_mirror_log_cnt;

static __xdata uint8_t  m_sanity_hdr_cnt;
static __xdata uint8_t  m_sanity_hdr_b[4];
static __xdata uint8_t  m_gpcr_log_cnt;
static __xdata uint8_t  m_gpcr_port[4];
static __xdata uint8_t  m_gpcr_pin[4];
static __xdata uint8_t  m_gpcr_cfg[4];
static __xdata uint8_t  m_gpcr_pu_ok[4];
static __xdata uint8_t  m_gpcr_pd_ok[4];
static __xdata uint8_t  m_gpcr_out_ok[4];
static __xdata uint8_t  m_gpcr_lvl[4];
static __xdata uint8_t  m_crlf_cnt;

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    va_list ap;
    (void)enable;
    va_start(ap, fmt);
    if (sim_streq(fmt, "OS set rpm:%ld (%bx %bx %bx %bx) done.\n")) {
        m_rpm_log_cnt++;
        m_rpm_log_val = va_arg(ap, uint32_t);
        m_rpm_log_b[0] = (uint8_t)va_arg(ap, int);
        m_rpm_log_b[1] = (uint8_t)va_arg(ap, int);
        m_rpm_log_b[2] = (uint8_t)va_arg(ap, int);
        m_rpm_log_b[3] = (uint8_t)va_arg(ap, int);
    } else if (sim_streq(fmt, "OS trigger PD FW update, size:0x%lx, index:%bd.")) {
        m_pd_log_cnt++;
        m_pd_log_size = va_arg(ap, uint32_t);
        m_pd_log_idx = (uint8_t)va_arg(ap, int);
    } else if (sim_streq(fmt, "ACPI_INT_EventSet IntVal:%lx BITx:0x%lx.\n")) {
        m_acpi_log_cnt++;
        m_acpi_log_val = va_arg(ap, uint32_t);
        m_acpi_log_bit = va_arg(ap, uint32_t);
    } else if (sim_streq(fmt, "EC mirror...\n")) {
        m_mirror_log_cnt++;
    } else if (sim_streq(fmt, "SanityCmd: %bx %bx %bx %bx.\n")) {
        m_sanity_hdr_cnt++;
        m_sanity_hdr_b[0] = (uint8_t)va_arg(ap, int);
        m_sanity_hdr_b[1] = (uint8_t)va_arg(ap, int);
        m_sanity_hdr_b[2] = (uint8_t)va_arg(ap, int);
        m_sanity_hdr_b[3] = (uint8_t)va_arg(ap, int);
    } else if (sim_streq(fmt, "GPCR%C%bd:%bx %s %s %s\t\tval:%bd.\n")) {
        uint8_t k = m_gpcr_log_cnt;
        uint8_t port = (uint8_t)va_arg(ap, int);
        uint8_t pin  = (uint8_t)va_arg(ap, int);
        uint8_t cfg  = (uint8_t)va_arg(ap, int);
        const char *s_out = va_arg(ap, const char *);
        const char *s_pu  = va_arg(ap, const char *);
        const char *s_pd  = va_arg(ap, const char *);
        uint8_t lvl  = (uint8_t)va_arg(ap, int);
        if (k < 4U) {
            m_gpcr_port[k]   = port;
            m_gpcr_pin[k]    = pin;
            m_gpcr_cfg[k]    = cfg;
            m_gpcr_out_ok[k] = sim_streq(s_out, "OUTPUT");
            m_gpcr_pu_ok[k]  = sim_streq(s_pu, "PU") ? 1U : (sim_streq(s_pu, "  ") ? 0U : 2U);
            m_gpcr_pd_ok[k]  = sim_streq(s_pd, "PD") ? 1U : (sim_streq(s_pd, "  ") ? 0U : 2U);
            m_gpcr_lvl[k]    = lvl;
        }
        m_gpcr_log_cnt++;
    } else if (sim_streq(fmt, "\r\n")) {
        m_crlf_cnt++;
    }
    va_end(ap);
}

/* External subsystem stubs required by src/host_cmd.c */
void busy_wait_nop_loops(uint16_t loops) { (void)loops; }
void os_set_fan_duty(uint16_t target_rpm) { m_os_fan_cnt++; m_os_fan_rpm = target_rpm; }
void fan_set_pwm_duty(uint8_t duty) { m_fan_duty = duty; }
uint8_t fan_get_pwm_duty(void) { return m_fan_duty; }
void OS_WGPIO(uint8_t pin_id, uint8_t value) { (void)pin_id; (void)value; }
uint8_t OS_RGPIO(uint8_t pin_id) { return (uint8_t)(pin_id ^ 0x01U); }
void ec_backup_set_auto_pwr_on(uint8_t enable) { g_backup_auto_pwr_on = enable; }
uint8_t pd_fw_update(uint8_t port_addr, uint8_t port_idx, uint8_t is_start)
{
    m_pd_upd_cnt++;
    m_pd_upd_addr = port_addr;
    m_pd_upd_idx = port_idx;
    m_pd_upd_start = is_start;
    return 1U;
}
void pd_prog_flash_chunk(void) {}
void pmc2_isr3_bit1_hook(void) { m_pmc2_hook_cnt++; }
void kbs_select_row(uint8_t row) { (void)row; }
void kbs_scan_prep_8ff3(void) {}
uint8_t kbs_get_col_idx_9e6d(void) { return (uint8_t)(g_kbs_row_col_curr & 0x07U); }
void kbs_set_col_9e79(void) {}
uint8_t kbs_read_key_code_9f12(void) { return 0x1cU; }
void kbs_log_key_event(void)
{
    m_kbs_log_cnt++;
    m_kbs_seen_rc = XDATA_REG(uint8_t, 0x969a);
    m_kbs_seen_type = XDATA_REG(uint8_t, 0x969b);
}
void smfi_set_mode_flag(uint8_t mode) { (void)mode; }
void spi_rom_call_tramp(uint8_t op) { (void)op; }
void spi_recovery_enter(void) { m_spi_rec_cnt++; }

static void send_host_frame(uint16_t cmd_id, const uint8_t *payload, uint8_t plen, uint8_t corrupt_csum)
{
    static __xdata uint8_t hdr[9];
    uint8_t i;

    for (i = 0U; i < 64U; i++) {
        g_ec_cmd_req_payload[i] = 0U;
        g_ec_cmd_resp_payload[i] = 0U;
    }
    for (i = 0U; i < 9U; i++) {
        g_ec_cmd_req_hdr[i] = 0U;
    }
    for (i = 0U; i < 10U; i++) {
        g_ec_cmd_resp_hdr[i] = 0U;
    }

    hdr[0] = 0xdaU;
    hdr[1] = 0x03U;
    hdr[2] = 0x00U;
    hdr[3] = (uint8_t)(cmd_id >> 8);
    hdr[4] = (uint8_t)(cmd_id & 0xffU);
    hdr[5] = 0x00U;
    hdr[6] = 0x00U;
    hdr[7] = 0x00U;
    hdr[8] = plen;
    hdr[2] = ec_cmd_req_checksum(hdr, payload, plen);
    if (corrupt_csum != 0U) {
        hdr[2] ^= 0x55U;
    }

    for (i = 0U; i < 9U; i++) {
        ec_cmd_rx_byte(i, hdr[i]);
    }
    for (i = 0U; i < plen; i++) {
        ec_cmd_rx_byte((uint8_t)(9U + i), payload[i]);
    }
}

void main(void)
{
    static __xdata uint8_t tx[16];
    uint8_t i;
    uint8_t exp_csum;

    g_ec_cmd_resp_tag = 0x55U;
    g_pwr_irq_flags_a = 0U;
    g_pwr_irq_flags_b = 0U;

    /* 1. Framing magic/proto error checks & non-magic ignore */
    g_ec_cmd_req_hdr[0] = 0x00U;
    g_ec_cmd_req_hdr[1] = 0x00U;
    g_ec_cmd_req_hdr[7] = 0x00U;
    g_ec_cmd_req_hdr[8] = 0x00U;
    ec_cmd_rx_byte(0U, 0x11U);
    sim_record(g_ec_cmd_err_code == 0x01U, "ec_cmd_rx_byte bad magic -> err=1");
    ec_cmd_rx_byte(1U, 0x03U);
    sim_record((g_ec_cmd_err_code == 0x01U) && (g_ec_cmd_req_hdr[1] == 0x00U),
               "ec_cmd_rx_byte ignores idx!=0 when hdr[0]!=0xda");
    ec_cmd_rx_byte(0U, 0xdaU);
    ec_cmd_rx_byte(1U, 0x02U);
    sim_record(g_ec_cmd_err_code == 0x06U, "ec_cmd_rx_byte bad proto -> err=6");

    /* 2. Case 0x000b (get_caps): BE resp_len, caps[6..7]={0x00,0x4a}, checksum, read_resp_byte */
    send_host_frame(0x000bU, (const uint8_t *)0, 0U, 0U);
    exp_csum = ec_cmd_resp_checksum((const uint8_t *)g_ec_cmd_resp_hdr,
                                    (const uint8_t *)g_ec_cmd_resp_payload, 12U);
    sim_record((g_ec_cmd_err_code == 0U) &&
               (g_ec_cmd_resp_hdr[0] == 0x55U) &&
               (g_ec_cmd_resp_hdr[1] == 22U) &&
               (g_ec_cmd_resp_hdr[2] == 0x03U) &&
               (g_ec_cmd_resp_hdr[6] == 0x00U) &&
               (g_ec_cmd_resp_hdr[7] == 0x0cU) &&
               (exp_csum == 0U),
               "cmd 0x000b BE resp_len=12, hdr[1]=22, valid resp checksum");
    sim_record((g_ec_cmd_resp_payload[3] == 0x08U) &&
               (g_ec_cmd_resp_payload[4] == 0x00U) &&
               (g_ec_cmd_resp_payload[5] == 0x49U) &&
               (g_ec_cmd_resp_payload[6] == 0x00U) &&
               (g_ec_cmd_resp_payload[7] == 0x4aU),
               "cmd 0x000b caps[4..7] == {0x00,0x49,0x00,0x4a}");
    sim_record((ec_cmd_read_resp_byte(0U) == 0x55U) &&
               (ec_cmd_read_resp_byte(1U) == 22U) &&
               (ec_cmd_read_resp_byte(13U) == 0x08U) &&
               (ec_cmd_read_resp_byte(15U) == 0x49U) &&
               (ec_cmd_read_resp_byte(17U) == 0x4aU) &&
               (ec_cmd_read_resp_byte(74U) == 0x00U),
               "ec_cmd_read_resp_byte hdr/payload offset (no -10 bug) & OOB=0");

    /* 3. Bad checksum & unknown command dispatch */
    send_host_frame(0x3e20U, (const uint8_t *)0, 0U, 1U);
    sim_record(g_ec_cmd_err_code == 0x07U, "ec_cmd_rx_byte bad checksum -> err=7");
    send_host_frame(0x9999U, (const uint8_t *)0, 0U, 0U);
    sim_record(g_ec_cmd_err_code == 0x01U, "ec_cmd_dispatch unknown cmd -> err=1");

    /* 4. Case 0x0020 (get_fan_rpm) & 0x0021 (set_fan_rpm) + os_host_cmd_handler BE */
    g_fan_measured_rpm_u32 = 0x00001234UL;
    send_host_frame(0x0020U, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_hdr[7] == 4U) &&
               (g_ec_cmd_resp_payload[0] == 0x00U) &&
               (g_ec_cmd_resp_payload[1] == 0x00U) &&
               (g_ec_cmd_resp_payload[2] == 0x12U) &&
               (g_ec_cmd_resp_payload[3] == 0x34U),
               "cmd 0x0020 packs g_fan_measured_rpm_u32 in BE");

    tx[0] = 0x00U; tx[1] = 0x00U; tx[2] = 0x0bU; tx[3] = 0xb8U; /* 3000 RPM BE */
    g_fan_pid_enable = 0U;
    g_pwr_irq_flags_a = 0U;
    send_host_frame(0x0021U, tx, 4U, 0U);
    sim_record((g_fan_target_rpm == 3000UL) && (g_fan_pid_enable == 1U) &&
               ((g_pwr_irq_flags_a & 0x02U) != 0U),
               "cmd 0x0021 unpacks BE target RPM=3000 & arms flag");
    m_os_fan_cnt = 0U; m_rpm_log_cnt = 0U;
    os_host_cmd_handler();
    sim_record((m_os_fan_cnt == 1U) && (m_os_fan_rpm == 3000U) &&
               (m_rpm_log_cnt == 1U) && (m_rpm_log_val == 3000UL) &&
               (m_rpm_log_b[0] == 0x00U) && (m_rpm_log_b[1] == 0x00U) &&
               (m_rpm_log_b[2] == 0x0bU) && (m_rpm_log_b[3] == 0xb8U),
               "os_host_cmd_handler set_fan_duty(3000) & FMT_OS_SET_RPM BE bytes");

    /* 5. Case 0x0032, 0x0600, 0x0601, 0x3e07, 0x3e0c, 0x3e14 BE wire packing */
    g_ec_cmd_param_9319[0] = 0x5aU;
    g_scm3218_last_raw = 0x00001234UL;
    send_host_frame(0x0032U, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_payload[0] == 0x5aU) &&
               (g_ec_cmd_resp_payload[1] == 0x00U) &&
               (g_ec_cmd_resp_payload[2] == 0x00U) &&
               (g_ec_cmd_resp_payload[3] == 0x12U) &&
               (g_ec_cmd_resp_payload[4] == 0x34U),
               "cmd 0x0032 packs ALS raw 32-bit in BE");

    g_bat_design_cap_mah = 0x1149U;
    g_bat_design_volt_mv = 0x3480U;
    g_bat_info_reserved_9351 = 0x0000002aUL;
    g_bat_mfr_name[0] = 'C'; g_bat_mfr_name[1] = 'I'; g_bat_mfr_name[2] = 'X';
    send_host_frame(0x0600U, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_hdr[7] == 40U) &&
               (g_ec_cmd_resp_payload[0] == 0x11U) && (g_ec_cmd_resp_payload[1] == 0x49U) &&
               (g_ec_cmd_resp_payload[2] == 0x34U) && (g_ec_cmd_resp_payload[3] == 0x80U) &&
               (g_ec_cmd_resp_payload[4] == 'C') &&
               (g_ec_cmd_resp_payload[36] == 0x00U) && (g_ec_cmd_resp_payload[39] == 0x2aU),
               "cmd 0x0600 packs design cap/volt & cycles in BE");

    g_bat_volt_mv = 0x3390U;
    g_bat_curr_ma = 0x01f4U;
    g_bat_rem_cap_mah = 0x0bb8U;
    g_bat_full_cap_mah = 0x1149U;
    g_bat_temp_status = 0U;
    g_pwr_init_flags = 0x08U;
    g_bat_exp_volt_mv = 0x3480U;
    g_bat_exp_curr_ma = 0x0200U;
    send_host_frame(0x0601U, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_hdr[7] == 14U) &&
               (g_ec_cmd_resp_payload[0] == 0x33U) && (g_ec_cmd_resp_payload[1] == 0x90U) &&
               (g_ec_cmd_resp_payload[2] == 0x01U) && (g_ec_cmd_resp_payload[3] == 0xf4U) &&
               (g_ec_cmd_resp_payload[8] == 0x00U) && (g_ec_cmd_resp_payload[9] == 0x08U) &&
               (g_ec_cmd_resp_payload[12] == 0x02U) && (g_ec_cmd_resp_payload[13] == 0x00U),
               "cmd 0x0601 packs bat_ext words BE + raw flags byte");

    g_pd_fw_ver_p1 = 0x0102U;
    g_pd_fw_ver_p2 = 0x0304U;
    send_host_frame(0x3e07U, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_payload[0] == 0x01U) && (g_ec_cmd_resp_payload[1] == 0x02U) &&
               (g_ec_cmd_resp_payload[2] == 0x03U) && (g_ec_cmd_resp_payload[3] == 0x04U),
               "cmd 0x3e07 packs PD FW versions in BE");

    g_pvt_temp_raw = 0x2a80U;
    send_host_frame(0x3e0cU, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_payload[0] == 0x2aU) && (g_ec_cmd_resp_payload[1] == 0x80U),
               "cmd 0x3e0c packs PVT temp raw in BE");

    /* 6. Case 0x3e0d (PD FW update req) + os_host_cmd_handler BE size */
    ITE_GPIO_GPDRD = 0x08U;
    g_pwr_irq_flags_a = 0U;
    for (i = 0U; i < 4U; i++) { tx[i] = 0U; }
    tx[4] = 0x00U; tx[5] = 0x01U; tx[6] = 0x23U; tx[7] = 0x45U; /* BE size = 0x12345 */
    tx[8] = 0x01U; /* index = 1 -> port 0xd0 */
    tx[9] = 0x01U; /* flags = 1 (start) */
    send_host_frame(0x3e0dU, tx, 10U, 0U);
    sim_record(((ITE_GPIO_GPDRD & 0x08U) == 0U) && ((g_pwr_irq_flags_a & 0x60U) == 0x20U),
               "cmd 0x3e0d clears GPDRD.3 & sets irq_flags_a[6:5]");
    m_pd_log_cnt = 0U; m_pd_upd_cnt = 0U;
    os_host_cmd_handler();
    sim_record((m_pd_log_cnt == 1U) && (m_pd_log_size == 0x00012345UL) && (m_pd_log_idx == 1U) &&
               (m_pd_upd_cnt == 1U) && (m_pd_upd_addr == 0xd0U) && (m_pd_upd_idx == 1U) &&
               (m_pd_upd_start == 1U) && ((ITE_GPIO_GPDRD & 0x08U) != 0U),
               "os_host_cmd_handler logs BE PD size 0x12345 & calls pd_fw_update");

    /* 7. Case 0x3e10 (PD FW chunk): dynamic length re-read when rx_buf[4] starts at 0 */
    for (i = 0U; i < 16U; i++) { g_pd_fw_rx_buf[i] = 0U; }
    tx[0] = 0x04U; tx[1] = 0x00U; tx[2] = 0x10U; tx[3] = 0x20U; tx[4] = 0x06U;
    for (i = 0U; i < 6U; i++) { tx[5U + i] = (uint8_t)(0xa0U + i); }
    ITE_GPIO_GPDRD = 0x08U;
    g_pwr_irq_flags_b = 0U;
    send_host_frame(0x3e10U, tx, 11U, 0U);
    sim_record((g_pd_fw_rx_buf[4] == 0x06U) &&
               (g_pd_fw_rx_buf[5] == 0xa0U) &&
               (g_pd_fw_rx_buf[10] == 0xa5U) &&
               (g_pd_fw_rx_buf[11] == 0x00U) &&
               ((g_pwr_irq_flags_b & 0x01U) != 0U) &&
               ((ITE_GPIO_GPDRD & 0x08U) == 0U),
               "cmd 0x3e10 copies all rx_buf[4]+5=11 bytes from initial 0");

    /* 8. ACPI event bitmask gating (S0 & STR allowed, SD/suppress blocked) & 0x0055 BE */
    g_pwr_init_state = 0x07U;
    g_pwr_init_elapsed = 0UL;
    g_host_evt_suppress_a = 0U;
    g_host_evt_suppress_b = 0U;
    m_acpi_log_cnt = 0U;

    g_sys_power_state = PWR_STATE_S0;
    acpi_int_event_set(0x00004000UL);
    g_sys_power_state = PWR_STATE_STR;
    acpi_int_event_set(0x00000020UL);
    sim_record((g_pwr_init_elapsed == 0x00004020UL) &&
               (m_acpi_log_cnt == 2U) &&
               (m_acpi_log_val == 0x00004020UL) &&
               (m_acpi_log_bit == 0x00000020UL),
               "acpi_int_event_set allows S0 (0) & STR (1) and logs IntVal/BITx");

    g_sys_power_state = PWR_STATE_SD;
    acpi_int_event_set(0x00000001UL);
    g_sys_power_state = PWR_STATE_S0;
    g_host_evt_suppress_a = 1U;
    acpi_int_event_set(0x00000002UL);
    g_host_evt_suppress_a = 0U;
    g_host_evt_suppress_b = 1U;
    acpi_int_event_set(0x00000004UL);
    g_host_evt_suppress_b = 0U;
    sim_record((g_pwr_init_elapsed == 0x00004020UL) && (m_acpi_log_cnt == 2U),
               "acpi_int_event_set blocks SD (>=2) and suppress_a/b==1");

    ITE_GPIO_GPDRD = 0x08U;
    send_host_frame(0x0055U, (const uint8_t *)0, 0U, 0U);
    sim_record((g_ec_cmd_resp_hdr[7] == 5U) &&
               (g_ec_cmd_resp_payload[0] == 0x07U) &&
               (g_ec_cmd_resp_payload[1] == 0x00U) &&
               (g_ec_cmd_resp_payload[2] == 0x00U) &&
               (g_ec_cmd_resp_payload[3] == 0x40U) &&
               (g_ec_cmd_resp_payload[4] == 0x20U) &&
               (g_pwr_init_state == 0U) && (g_pwr_init_elapsed == 0UL) &&
               ((ITE_GPIO_GPDRD & 0x08U) == 0U),
               "cmd 0x0055 packs ACPI bitmask BE and clears state/GPDRD.3");

    /* 9. EC mirror delay boundary: >100 (count 99->100 must NOT trigger reset loop) */
    g_pwr_irq_flags_a = 0U;
    g_pwr_irq_flags_b = 0x80U;
    g_ec_mirror_cnt = 99U;
    m_mirror_log_cnt = 0U;
    os_host_cmd_handler();
    sim_record((g_ec_mirror_cnt == 100U) && ((g_pwr_irq_flags_b & 0x80U) != 0U) &&
               (m_mirror_log_cnt == 0U),
               "os_host_cmd_handler EC mirror threshold >100 (100 does not fire)");
    g_pwr_irq_flags_b = 0U;

    /* 10. sanity_cmd_handler + sanity_cmd_dump_gpio_port() GPCR/GPDR & ROM 0x5690 args */
    g_sanity_cmd_buf[0] = 0x11U; g_sanity_cmd_buf[1] = 0xffU;
    g_sanity_cmd_buf[2] = 0x22U; g_sanity_cmd_buf[3] = 0x33U;
    g_sanity_gpio_val = (uint8_t)'B';       /* GPDRB = 0x15c0 + 0x42 = 0x1602 */
    g_sanity_gpio_meta[0] = 0x16U;          /* GPCRB0 base = 0x1618 (BE) */
    g_sanity_gpio_meta[1] = 0x18U;
    g_sanity_gpio_dir = 1U;
    ITE_GPIO_GPDRB = 0x00U;
    XDATA_REG(uint8_t, 0x1618) = 0x44U;     /* pin 0: OUTPUT + PU */
    XDATA_REG(uint8_t, 0x1619) = 0x80U;     /* pin 1: INPUT (skip) */
    XDATA_REG(uint8_t, 0x161a) = 0x42U;     /* pin 2: OUTPUT + PD */
    for (i = 3U; i < 8U; i++) { XDATA_REG(uint8_t, 0x1618U + i) = 0x80U; }

    m_sanity_hdr_cnt = 0U; m_gpcr_log_cnt = 0U; m_crlf_cnt = 0U;
    sanity_cmd_handler();
    sim_record((m_sanity_hdr_cnt == 1U) &&
               (m_sanity_hdr_b[0] == 0x11U) && (m_sanity_hdr_b[1] == 0xffU) &&
               (m_sanity_hdr_b[2] == 0x22U) && (m_sanity_hdr_b[3] == 0x33U),
               "sanity_cmd_handler logs SanityCmd 4 bytes");
    sim_record((ITE_GPIO_GPDRB == 0x05U) &&
               (m_gpcr_log_cnt == 2U) && (m_crlf_cnt == 1U) &&
               (m_gpcr_port[0] == 'B') && (m_gpcr_pin[0] == 0U) && (m_gpcr_cfg[0] == 0x44U) &&
               (m_gpcr_out_ok[0] == 1U) && (m_gpcr_pu_ok[0] == 1U) && (m_gpcr_pd_ok[0] == 0U) &&
               (m_gpcr_lvl[0] == 1U) &&
               (m_gpcr_port[1] == 'B') && (m_gpcr_pin[1] == 2U) && (m_gpcr_cfg[1] == 0x42U) &&
               (m_gpcr_out_ok[1] == 1U) && (m_gpcr_pu_ok[1] == 0U) && (m_gpcr_pd_ok[1] == 1U) &&
               (m_gpcr_lvl[1] == 1U),
               "sanity_cmd_dump_gpio_port(dir=1) reads GPCR meta, sets GPDRB, logs ROM 0x5690");

    g_sanity_gpio_dir = 0U;
    m_gpcr_log_cnt = 0U;
    sanity_cmd_handler();
    sim_record((ITE_GPIO_GPDRB == 0x00U) && (m_gpcr_log_cnt == 2U) &&
               (m_gpcr_lvl[0] == 0U) && (m_gpcr_lvl[1] == 0U),
               "sanity_cmd_dump_gpio_port(dir=0) clears GPDRB & logs val=0");

    /* 10b. sanity_cmd_handler opcode 0xF0 + "SPIR" magic gate */
    m_spi_rec_cnt = 0U;
    m_gpcr_log_cnt = 0U;
    g_sanity_cmd_buf[0] = 0x00U; g_sanity_cmd_buf[1] = 0xf0U;
    g_sanity_cmd_buf[2] = 'S';   g_sanity_cmd_buf[3] = 'P';
    g_sanity_cmd_buf[4] = 'I';   g_sanity_cmd_buf[5] = 'X';
    g_sanity_cmd_buf[6] = 0x00U;
    sanity_cmd_handler();
    sim_record((m_spi_rec_cnt == 0U) && (m_gpcr_log_cnt == 0U),
               "sanity 0xF0 rejects wrong magic 'SPIX' without GPIO dump");

    g_sanity_cmd_buf[0] = 0x01U; g_sanity_cmd_buf[5] = 'R';
    sanity_cmd_handler();
    g_sanity_cmd_buf[0] = 0x00U; g_sanity_cmd_buf[6] = 0x01U;
    sanity_cmd_handler();
    sim_record(m_spi_rec_cnt == 0U,
               "sanity 0xF0 rejects non-zero pad bytes [0] or [6]");

    g_sanity_cmd_buf[0] = 0x00U; g_sanity_cmd_buf[6] = 0x00U;
    sanity_cmd_handler();
    sim_record(m_spi_rec_cnt == 1U,
               "sanity 0xF0 accepts exact 'E'|00|F0|'S''P''I''R'|00|'C' magic");

    /* 11. PMC2 ISR W1C & KBS commit event-type staging */
    ITE_PMC_PM2STS = 0x02U;
    ITE_INTC_IER3 = 0xffU;
    ITE_INTC_ISR3 = 0x00U;
    g_tmr_shared_bits_hi = 0U;
    m_pmc2_hook_cnt = 0U;
    pmc2_intc_isr3_bit1_handler();
    sim_record(((g_tmr_shared_bits_hi & 0x02U) != 0U) &&
               (ITE_INTC_IER3 == 0xfdU) && (ITE_INTC_ISR3 == 0x02U) &&
               (m_pmc2_hook_cnt == 1U),
               "pmc2_intc_isr3_bit1_handler sets bit 0x39, clears IER3.1, W1C ISR3.1");

    g_kbs_matrix_all_rows[2] = 0x00U;
    g_kbs_row_col_curr = 0x23U; /* row 2, col 3 -> press toggles bit 3 -> released=0 */
    m_kbs_log_cnt = 0U;
    XDATA_REG(uint8_t, 0x969b) = 0xffU;
    kbs_commit_key_event();
    sim_record((m_kbs_log_cnt == 1U) && (m_kbs_seen_rc == 0x23U) && (m_kbs_seen_type == 0U),
               "kbs_commit_key_event stages 0x969a & 0x969b (g_kbs_key_released)");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 11: battery.c SMBus LE/BE, protection, thresholds & SCM3218
# ---------------------------------------------------------------------------

TEST_BATTERY_C = r"""
#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Production symbols from src/battery.c */
extern uint8_t rBatReg(uint8_t reg, uint8_t *buf);
extern uint8_t wBatReg(uint8_t reg, uint8_t *buf);
extern int16_t bat_read_current_ma(void);
extern uint16_t bat_read_voltage_mv(void);
extern uint8_t bat_read_rsoc(void);
extern uint16_t bat_read_temp_dk(void);
extern uint16_t bat_read_design_capacity(void);
extern uint16_t bat_read_design_voltage(void);
extern uint16_t bat_read_cycles(void);
extern uint16_t bat_read_charging_current(void);
extern uint16_t bat_read_mode_clear_cap(void);
extern void bat_refresh_static_info(void);
extern uint8_t bat_quit_low_power_mode(void);
extern void bat_poll_status_and_protect(void);
extern uint8_t rSCM3218_word(uint8_t reg, uint8_t *buf);
extern uint8_t wSCM3218_word(uint8_t reg, uint16_t val);
extern uint16_t rSCM3218_raw(void);
extern void rSCM3218_reg(void);
extern void bat_scm3218_als_poll(void);
extern void charge_mode_periodic(void);

#define g_i2c_xfer_cmd      XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_buf_hi   XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_buf_lo   XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pec_en   XDATA_REG(uint8_t, 0x96c3)

/* Mock SMBus register maps & counters */
static __xdata uint16_t m_bat_regs[64];
static __xdata uint16_t m_scm_regs[8];
static __xdata uint8_t  m_fail_all;
static __xdata uint8_t  m_fail_reg;
static __xdata uint8_t  m_last_wr_reg;
static __xdata uint8_t  m_last_wr_b0;
static __xdata uint8_t  m_last_wr_b1;
static __xdata uint8_t  m_ship_wr_cnt;
static __xdata uint8_t  m_ship_wr_seq[4];
static __xdata uint8_t  m_scm_rd_mask;
static __xdata uint8_t  m_scm_first_reg;
static __xdata uint8_t  m_scm_rd_cnt;
static __xdata uint8_t  m_scm_wr_cnt;
static __xdata uint8_t  m_scm_wr_b0;
static __xdata uint8_t  m_scm_wr_b1;

static __xdata uint8_t  m_acpi_cnt;
static __xdata uint32_t m_acpi_last;
static __xdata uint8_t  m_shdn_cnt;
static __xdata uint8_t  m_self_shdn_cnt;
static __xdata uint8_t  m_pwm_cnt;
static __xdata uint8_t  m_pwm_ch;
static __xdata uint8_t  m_pwm_pct;
static __xdata uint8_t  m_dvolt_fmt_ok;
static __xdata uint8_t  m_chg_hooks_mask;

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    (void)enable;
    if (sim_streq(fmt, "Design voltage: (%bx, %bx)%mV.\n")) {
        m_dvolt_fmt_ok = 1U;
    }
}

uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr)
{
    uint16_t ptr = ((uint16_t)g_i2c_xfer_buf_hi << 8) | g_i2c_xfer_buf_lo;
    __xdata uint8_t *buf = (__xdata uint8_t *)ptr;
    uint8_t reg = g_i2c_xfer_cmd;

    if ((m_fail_all != 0U) || ((m_fail_reg != 0xffU) && (reg == m_fail_reg))) {
        return 0U;
    }

    if ((ch == 4U) && (slave_addr == 0x16U)) {
        if (mode == 0x0cU) {
            uint16_t v = (reg < 64U) ? m_bat_regs[reg] : 0U;
            buf[0] = (uint8_t)(v & 0xffU);
            buf[1] = (uint8_t)(v >> 8);
            return 1U;
        } else if (mode == 0x8cU) {
            m_last_wr_reg = reg;
            m_last_wr_b0 = buf[0];
            m_last_wr_b1 = buf[1];
            if (reg < 64U) {
                m_bat_regs[reg] = (uint16_t)(((uint16_t)buf[1] << 8) | buf[0]);
            }
            if ((reg == 0x34U) && (m_ship_wr_cnt < 2U)) {
                m_ship_wr_seq[m_ship_wr_cnt * 2U]      = buf[0];
                m_ship_wr_seq[m_ship_wr_cnt * 2U + 1U] = buf[1];
                m_ship_wr_cnt++;
            }
            return 1U;
        }
    } else if ((ch == 5U) && (slave_addr == 0x52U)) {
        if (mode == 0x0cU) {
            uint16_t v = (reg < 8U) ? m_scm_regs[reg] : 0U;
            if (m_scm_rd_cnt == 0U) {
                m_scm_first_reg = reg;
            }
            m_scm_rd_cnt++;
            if (reg < 8U) {
                m_scm_rd_mask |= (uint8_t)(1U << reg);
            }
            buf[0] = (uint8_t)(v & 0xffU);
            buf[1] = (uint8_t)(v >> 8);
            return 1U;
        } else if (mode == 0x8cU) {
            m_scm_wr_cnt++;
            m_scm_wr_b0 = buf[0];
            m_scm_wr_b1 = buf[1];
            return 1U;
        }
    }
    return 0U;
}

/* External stubs required by src/battery.c */
void acpi_int_event_set(uint32_t bit_mask) { m_acpi_cnt++; m_acpi_last = bit_mask; }
void OS_Shutdown(void) { m_shdn_cnt++; }
void ec_self_shutdown_hold(void) { m_self_shdn_cnt++; }
void timer2_hw_stop(void) {}
void sw_timer_start(uint16_t target_ticks, void (*callback)(void)) { (void)target_ticks; (void)callback; }
void pd_init_port(uint8_t port_addr) { (void)port_addr; }
void gpio_poll_port_j_alw_pg(void) { m_chg_hooks_mask |= 0x01U; }
void fan_rpm_poll_tick(void) { m_chg_hooks_mask |= 0x02U; }
void fan_control_tick(void) { m_chg_hooks_mask |= 0x04U; }
void charger_budget_and_rate_update(void) { m_chg_hooks_mask |= 0x08U; }
void busy_wait_nop_loops(uint16_t loops) { (void)loops; }
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) { m_pwm_cnt++; m_pwm_ch = channel; m_pwm_pct = duty_pct; }
void charge_mode_timer_cb(void) {}

void main(void)
{
    uint8_t buf[2];
    uint8_t ret;
    uint16_t w;
    int16_t curr;

    m_fail_all = 0U;
    m_fail_reg = 0xffU;

    /* 1. rBatReg & rSCM3218_word failed-read preservation (no zero clobber) */
    buf[0] = 0xaaU; buf[1] = 0x55U;
    m_fail_all = 1U;
    ret = rBatReg(0x09U, buf);
    sim_record((ret == 0U) && (buf[0] == 0xaaU) && (buf[1] == 0x55U),
               "rBatReg failed read preserves caller buf[0..1]");

    buf[0] = 0xdeU; buf[1] = 0xadU;
    ret = rSCM3218_word(0x04U, buf);
    sim_record((ret == 0U) && (buf[0] == 0xdeU) && (buf[1] == 0xadU),
               "rSCM3218_word failed read preserves caller buf[0..1]");
    m_fail_all = 0U;

    /* 2. SMBus LE word parsing, signed current, mode bit15 clear, defaults, ROM 0x5ae7 */
    m_bat_regs[0x0a] = 0xfc18U; /* -1000 mA */
    m_bat_regs[0x09] = 0x3390U; /* 13200 mV */
    m_bat_regs[0x0d] = 0x004bU; /* RSOC = 75% */
    m_bat_regs[0x08] = 0x0ba6U; /* 2982 dK = 25 C */
    m_bat_regs[0x03] = 0xe123U; /* bit 15 set */
    curr = bat_read_current_ma();
    w = bat_read_mode_clear_cap();
    sim_record((curr == -1000) && (bat_read_voltage_mv() == 13200U) &&
               (bat_read_rsoc() == 75U) && (bat_read_temp_dk() == 2982U) &&
               (w == 0x6123U) && (m_last_wr_reg == 0x03U) &&
               (m_last_wr_b0 == 0x23U) && (m_last_wr_b1 == 0x61U),
               "SMBus LE word reads, signed -1000mA, mode bit15 clear");

    m_fail_all = 1U;
    sim_record((bat_read_design_capacity() == 0x1149U) &&
               (bat_read_design_voltage() == 0x3480U) &&
               (bat_read_charging_current() == 0x0100U),
               "bat_read_design_cap/volt & chg_curr return defaults on fail");
    m_fail_all = 0U;

    /* 3. bat_refresh_static_info stores cycles & uses ROM 0x5ae7 %mV string */
    m_bat_regs[0x18] = 0x1200U;
    m_bat_regs[0x19] = 0x3500U; /* note vendor quirk: cycles reads reg 0x19 too */
    m_dvolt_fmt_ok = 0U;
    bat_refresh_static_info();
    sim_record((g_bat_design_cap_mah == 0x1200U) &&
               (g_bat_design_volt_mv == 0x3500U) &&
               (g_bat_info_reserved_9351 == 0x00003500UL) &&
               (g_bat_mfr_name[0] == 'C') && (g_bat_chemistry_str[3] == 'n') &&
               (m_dvolt_fmt_ok == 1U),
               "bat_refresh_static_info stores cycles & matches ROM 0x5ae7 %mV");

    /* 4. bat_quit_low_power_mode: shipping exit & fail preserves retry counter */
    ITE_GPIO_GPDRB = 0x00U; /* AC present + bat present */
    m_bat_regs[0x00] = 0x0000U;
    m_bat_regs[0x34] = 0x0100U; /* buf_ship = {0x00, 0x01} -> in shipping mode */
    g_bat_quit_shdn_tries = 0U;
    g_bat_quit_ship_tries = 2U;
    m_ship_wr_cnt = 0U;
    ret = bat_quit_low_power_mode();
    sim_record((ret == 0U) && (g_bat_quit_ship_tries == 3U) &&
               (m_ship_wr_cnt == 2U) &&
               (m_ship_wr_seq[0] == 0x00U) && (m_ship_wr_seq[1] == 0x20U) &&
               (m_ship_wr_seq[2] == 0x00U) && (m_ship_wr_seq[3] == 0x40U),
               "bat_quit_low_power_mode exits shipping mode & increments tries");

    m_fail_reg = 0x34U;
    ret = bat_quit_low_power_mode();
    sim_record((ret == 1U) && (g_bat_quit_ship_tries == 3U),
               "bat_quit_low_power_mode preserves ship_tries when reg 0x34 fails");
    m_fail_reg = 0xffU;

    m_bat_regs[0x34] = 0x0000U;
    ret = bat_quit_low_power_mode();
    sim_record((ret == 1U) && (g_bat_quit_ship_tries == 0U),
               "bat_quit_low_power_mode resets ship_tries when not in shipping mode");

    /* 5. bat_poll_status_and_protect: LE FULLY_CHARGED (bit 5) vs swapped bit 13 */
    g_sys_power_state = PWR_STATE_S0;
    g_bat_rsoc_prev = 80U;
    g_bat_full_chg_latch = 0U;
    g_bat_low_alert_sent = 0U;
    g_bat_chg_timeout_cnt = 0U;
    g_bat_prechg_timeout_cnt = 0U;
    g_bat_prev_status_word = 0U;
    g_pwr_init_flags = 0x00U;
    m_bat_regs[0x0d] = 80U;
    m_bat_regs[0x09] = 12800U;
    m_bat_regs[0x0a] = (uint16_t)(-1250);
    m_bat_regs[0x10] = 4400U;
    m_bat_regs[0x0f] = 3520U;
    m_bat_regs[0x16] = 0x0040U; /* DISCHARGING */
    m_bat_regs[0x15] = 13440U;
    m_bat_regs[0x14] = 1500U;

    /* 5a. AC+bat present, g_bat_soc_cache=0x0020 (SMBus LE FULLY_CHARGED) -> clear 0x0c, no chg_timeout */
    ITE_GPIO_GPDRB = 0x00U;
    g_bat_soc_cache = 0x0020U;
    bat_poll_status_and_protect();
    sim_record((g_bat_curr_ma == 1250U) &&
               ((g_pwr_init_flags & 0x0cU) == 0U) &&
               (g_bat_chg_timeout_cnt == 0U),
               "bat_poll LE g_bat_soc_cache=0x0020 clears 0x0c & |curr|=1250");

    /* 5b. AC+bat present, g_bat_soc_cache=0x2000 (bit 13, NOT bit 5) -> charging active! */
    g_bat_soc_cache = 0x2000U;
    bat_poll_status_and_protect();
    sim_record(((g_pwr_init_flags & 0x0cU) == 0x08U) &&
               (g_bat_chg_timeout_cnt == 1U),
               "bat_poll LE g_bat_soc_cache=0x2000 does not false-trigger bit5");

    /* 6. RSOC=100 latch & hysteresis cutoff at <=95 (96 stays latched, 95 clears) */
    g_bat_soc_cache = 0x0000U;
    m_acpi_cnt = 0U; m_acpi_last = 0UL;
    m_bat_regs[0x0d] = 100U;
    bat_poll_status_and_protect();
    sim_record((g_bat_rem_cap_mah == 4400U) && (g_bat_full_chg_latch == 1U) &&
               (m_acpi_cnt == 1U) && (m_acpi_last == 0x00004000UL),
               "bat_poll RSOC=100 mirrors FCC, latches full_chg & fires 0x4000");

    m_bat_regs[0x0d] = 96U;
    bat_poll_status_and_protect();
    sim_record(g_bat_full_chg_latch == 1U, "bat_poll RSOC=96 keeps full_chg_latch=1");

    m_bat_regs[0x0d] = 95U;
    bat_poll_status_and_protect();
    sim_record(g_bat_full_chg_latch == 0U, "bat_poll RSOC=95 (0x5f) clears full_chg_latch=0");

    /* 7. Low-SOC shutdown polarity (RSOC<=2): DC-only shuts down, AC/no-bat do NOT */
    m_shdn_cnt = 0U; m_acpi_cnt = 0U;
    m_bat_regs[0x0d] = 2U;
    ITE_GPIO_GPDRB = 0x00U; /* AC present + bat present */
    bat_poll_status_and_protect();
    sim_record((m_shdn_cnt == 0U) && (g_bat_low_alert_sent == 1U) &&
               (m_acpi_last == 0x00000020UL),
               "bat_poll RSOC=2 on AC: no shutdown, sends 5% alert 0x20");

    ITE_GPIO_GPDRB = 0x05U; /* AC absent + bat absent */
    bat_poll_status_and_protect();
    sim_record(m_shdn_cnt == 0U, "bat_poll RSOC=2 with no battery: no shutdown");

    ITE_GPIO_GPDRB = 0x01U; /* DC-only: AC absent + bat present */
    m_bat_regs[0x0d] = 3U;
    bat_poll_status_and_protect();
    sim_record(m_shdn_cnt == 0U, "bat_poll RSOC=3 on DC: no shutdown");

    m_bat_regs[0x0d] = 2U;
    bat_poll_status_and_protect();
    sim_record(m_shdn_cnt == 1U, "bat_poll RSOC=2 on DC (bat present, AC absent): OS_Shutdown");

    m_bat_regs[0x0d] = 5U;
    ITE_GPIO_GPDRB = 0x00U;
    bat_poll_status_and_protect();
    sim_record(g_bat_low_alert_sent == 0U, "bat_poll RSOC=5 clears low_alert_sent");

    /* 8. SCM3218: wSCM3218_word %0xff quirk, rSCM3218_reg (ID + 0..7), ALS >0x8000 */
    m_scm_wr_cnt = 0U;
    wSCM3218_word(0x00U, 0x0105U);
    sim_record((m_scm_wr_cnt == 1U) && (m_scm_wr_b0 == 0x01U) && (m_scm_wr_b1 == 0x06U),
               "wSCM3218_word(0x0105) preserves vendor (val % 0xff) -> {0x01,0x06}");

    m_scm_rd_cnt = 0U; m_scm_rd_mask = 0U; m_scm_wr_cnt = 0U;
    rSCM3218_reg();
    sim_record((m_scm_first_reg == 0x07U) && (m_scm_wr_cnt == 1U) &&
               (m_scm_rd_cnt == 9U) && (m_scm_rd_mask == 0xffU),
               "rSCM3218_reg reads ID(7), writes 0x0004, reads all regs 0..7");

    m_scm_regs[0x04] = 0x0100U;
    bat_scm3218_als_poll();
    sim_record((m_pwm_ch == 0U) && (m_pwm_pct == 50U),
               "bat_scm3218_als_poll raw=0x0100 -> 50% (not 100%)");

    m_scm_regs[0x04] = 0x8000U;
    bat_scm3218_als_poll();
    sim_record(m_pwm_pct == 50U, "bat_scm3218_als_poll raw=0x8000 -> 50% (>0x8000)");

    m_scm_regs[0x04] = 0x8001U;
    bat_scm3218_als_poll();
    sim_record((m_pwm_pct == 100U) && (g_scm3218_last_raw == 0xffff8001UL),
               "bat_scm3218_als_poll raw=0x8001 -> 100% & sign-extended last_raw");

    /* 9. charge_mode_periodic AC plug-out polarity */
    m_self_shdn_cnt = 0U; m_chg_hooks_mask = 0U;
    ITE_GPIO_GPDRB = 0x00U;
    charge_mode_periodic();
    sim_record((m_self_shdn_cnt == 0U) && (m_chg_hooks_mask == 0x0fU),
               "charge_mode_periodic AC present runs all 4 hooks, no shutdown");

    ITE_GPIO_GPDRB = 0x01U;
    charge_mode_periodic();
    sim_record(m_self_shdn_cnt == 1U,
               "charge_mode_periodic AC unplugged triggers ec_self_shutdown_hold");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 12: smbus_i2c.c *hosaddr R/W bit & readback
# ---------------------------------------------------------------------------

TEST_SMBUS_I2C_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

extern uint8_t smbus_is_bus_busy(uint8_t ch);
extern uint8_t i2c_bus_wait_ready(uint8_t ch, uint8_t issue_quick_cmd);
extern uint8_t i2c_master_cmd_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr);
extern uint8_t i2c_master_write_read(uint8_t ch, uint8_t proto, uint8_t slave_addr);
extern uint8_t i2c_master_block_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr);
extern uint8_t i2c_master_read(uint8_t ch, uint8_t slave_addr, uint8_t *out_val);
extern uint8_t ite_smbus_ext_xfer(uint8_t ch, uint8_t slave_addr);
extern uint8_t ite_smbus_ext_helper(uint8_t ch);
extern uint8_t ite_smbus_ext_poll(uint8_t ch, uint8_t slave_addr);
extern void smbus_async_send_byte_tail(uint8_t ch, uint8_t addr);
extern void smbus_async_send_byte(uint8_t ch, uint8_t addr, uint8_t cmd);
extern void smbus_async_write_byte(uint8_t ch, uint8_t addr, uint8_t cmd);
extern void smbus_async_write_byte_data(uint8_t ch, uint8_t addr, uint8_t cmd);
extern void smbus_async_read_word_data(uint8_t ch, uint8_t addr, uint8_t cmd);
extern void smbus_async_write_block(uint8_t ch, uint8_t addr, uint8_t cmd);
extern void smba_slave_irq_handler(void);
extern void smbb_slave_irq_handler(void);
extern void smbus_poll_pending_irqs(void);
extern void ite_smbus_intc_setup(uint8_t bus_grp, uint8_t sub_idx);
extern void smbus_slave_ab_init(uint8_t sub_a, uint8_t sub_b, uint8_t addr_a1, uint8_t addr_a2, uint8_t addr_b1, uint8_t addr_b2);
extern void smbus_slave_c_init(uint8_t sub_c, uint8_t addr1, uint8_t addr2);
extern void smba_slave_tx_byte(void);
extern void smba_slave_protocol_poll(void);
extern uint8_t i2c_ch5_write_byte(uint8_t reg, uint8_t value);
extern uint8_t i2c_ch5_read_byte(uint8_t reg, __xdata uint8_t *out_val);
extern uint16_t i2c_check_slave_addr(void);

extern __xdata uint8_t  g_smb_ext_addr_96b1;
extern __xdata uint16_t g_smb_ext_len_96b2;
extern __xdata uint16_t g_smb_ext_buf_96b4;
extern __xdata uint8_t  g_smb_ext_pec_96b5;
extern __xdata uint16_t g_smb_ext_len_96ad;
extern __xdata uint16_t g_smb_ext_buf_96af;
extern __xdata uint8_t  g_smb_ext_pec_96be;
extern __xdata uint16_t g_smb_ext_len_96ba;
extern __xdata uint16_t g_smb_ext_buf_96bc;

/* Minimal stubs/spies for externs referenced by src/smbus_i2c.c */
static volatile __xdata uint8_t m_reset_cnt;
static volatile __xdata uint8_t m_reset_ch;
static volatile __xdata uint8_t m_cmd11_cnt;
static volatile __xdata uint8_t m_cmd11_ch;
static volatile __xdata uint8_t m_ren_calls;
static volatile __xdata uint8_t m_ren_match_idx;
static volatile __xdata uint8_t m_ren_bad_args;
static volatile __xdata uint8_t m_ren_last_idx;
static volatile __xdata uint8_t m_ren_last_sub;
static volatile __xdata uint8_t m_ren_last_reg;

void ec_log_printf(uint8_t enable, const char *fmt, ...) { (void)enable; (void)fmt; }
void smbus_channel_reset(uint8_t ch) { m_reset_cnt++; m_reset_ch = ch; }
void smbus_irq_poll_channel(uint8_t ch) { (void)ch; }
uint8_t smbus_write_chan_cmd_11(const uint8_t *chan) {
    m_cmd11_cnt++;
    m_cmd11_ch = *chan;
    return 0U;
}
void ec_cmd_rx_byte(uint8_t idx, uint8_t byte_val) { (void)idx; (void)byte_val; }
uint8_t ec_cmd_read_resp_byte(uint8_t idx) { (void)idx; return 0U; }
void charger_pre_step_a900(void) {}
void charger_post_step_a8e8(void) {}
void charger_secondary_poll(void) {}
uint8_t rRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t *out_val)
{
    m_ren_calls++;
    m_ren_last_idx = slave_idx;
    m_ren_last_sub = sub_addr;
    m_ren_last_reg = reg;
    if (sub_addr != 0U || reg != 0xcaU) {
        m_ren_bad_args++;
    }
    if (slave_idx == m_ren_match_idx) {
        *out_val = (uint8_t)(0x50U + slave_idx);
        return 1U;
    }
    return 0U;
}
void rGreenPakChip(uint8_t addr, uint8_t ch) { (void)addr; (void)ch; }
uint8_t ec_mode_get_05_c36c(uint8_t slot) { (void)slot; return 0U; }

/* SMBus ch0/ch5 registers (from g_smbus_ctl_tbl & g_smbus_chan_reg_tbl) */
#define REG_SMB0_HOSTA    XDATA_REG(uint8_t, 0x1c00)
#define REG_SMB0_HOCTL    XDATA_REG(uint8_t, 0x1c01)
#define REG_SMB0_HOCMD    XDATA_REG(uint8_t, 0x1c02)
#define REG_SMB0_HOSADDR  XDATA_REG(uint8_t, 0x1c03)
#define REG_SMB0_D0       XDATA_REG(uint8_t, 0x1c04)
#define REG_SMB0_D1       XDATA_REG(uint8_t, 0x1c05)
#define REG_SMB0_HOBDB    XDATA_REG(uint8_t, 0x1c06)
#define REG_SMB0_PECERC   XDATA_REG(uint8_t, 0x1c07)
#define REG_SMB0_SMBPCTL  XDATA_REG(uint8_t, 0x1c0a)
#define REG_SMB0_HCTL2    XDATA_REG(uint8_t, 0x1c10)
#define REG_SMB0_GPCRA    XDATA_REG(uint8_t, 0x163a)
#define REG_SMB0_GPCRB    XDATA_REG(uint8_t, 0x163b)
#define REG_SMB0_ERRCNT   XDATA_REG(uint8_t, 0x0089)
#define REG_SMB5_HOSTA    XDATA_REG(uint8_t, 0x1cb0)
#define REG_SMB5_HOCTL    XDATA_REG(uint8_t, 0x1cb1)
#define REG_SMB5_HOCMD    XDATA_REG(uint8_t, 0x1cb2)
#define REG_SMB5_HOSADDR  XDATA_REG(uint8_t, 0x1cb3)
#define REG_SMB5_D0       XDATA_REG(uint8_t, 0x1cb4)
#define REG_SMB5_SMBPCTL  XDATA_REG(uint8_t, 0x1cb9)
#define REG_SMB5_GPCRA    XDATA_REG(uint8_t, 0x1614)
#define REG_SMB5_GPCRB    XDATA_REG(uint8_t, 0x1615)

#define g_i2c_xfer_cmd       XDATA_REG(uint8_t, 0x96c0)
#define g_i2c_xfer_buf_hi    XDATA_REG(uint8_t, 0x96c1)
#define g_i2c_xfer_buf_lo    XDATA_REG(uint8_t, 0x96c2)
#define g_i2c_xfer_pec_en    XDATA_REG(uint8_t, 0x96c3)
#define g_i2c_wr_cmd         XDATA_REG(uint8_t, 0x96b8)
#define g_i2c_wr_buf_hi      XDATA_REG(uint8_t, 0x96b9)
#define g_i2c_wr_buf_lo      XDATA_REG(uint8_t, 0x96ba)
#define g_i2c_wr_len         XDATA_REG(uint8_t, 0x96bb)
#define g_i2c_wr_pec_or_cnt  XDATA_REG(uint8_t, 0x96bc)

SFR_AT(SFR_TMOD, 0x89);
SFR_AT(SFR_TL0,  0x8a);
SFR_AT(SFR_TH0,  0x8c);
SBIT_AT(SBIT_TR0, 0x8c);
SBIT_AT(SBIT_TF0, 0x8d);
SBIT_AT(SBIT_ET0, 0xa9);
SBIT_AT(SBIT_ET1, 0xab);
SBIT_AT(SBIT_EA,  0xaf);

/*
 * Timer 0 mock SMBus controller modes:
 *   0: when HOSTA==0xfe -> set m_hosta_done_val
 *   1: scripted sequence on HOSTA==0xfe or 0xfc (or HOCTL==0x5c start):
 *      feeds m_seq_hosta[idx] and optional m_seq_hobdb[idx], capturing
 *      HOCTL/HCTL2/HOBDB snapshots on each step.
 */
static volatile __xdata uint8_t m_isr_mode;
static volatile __xdata uint8_t m_hosta_done_val;
static volatile __xdata uint8_t m_seq_len;
static volatile __xdata uint8_t m_seq_idx;
static volatile __xdata uint8_t m_seq_armed;
static volatile __xdata uint8_t m_seq_hosta[8];
static volatile __xdata uint8_t m_seq_hobdb[8];
static volatile __xdata uint8_t m_seq_use_hobdb;
static volatile __xdata uint8_t m_cap_hctl2[8];
static volatile __xdata uint8_t m_cap_hoctl[8];
static volatile __xdata uint8_t m_cap_hobdb[8];
static volatile __xdata uint8_t m_cap_cnt;
static __xdata uint8_t m_xfer_buf[8];
static __xdata uint8_t m_tx_buf[4];
static __xdata uint8_t m_slave_mem[64];
static __idata uint8_t m_idata_probe;

void isr_timer0(void) INTERRUPT(1) USING_BANK(2)
{
    if (m_isr_mode == 0U) {
        if (REG_SMB0_HOSTA == 0xfeU) {
            REG_SMB0_HOSTA = m_hosta_done_val;
        }
        if (REG_SMB5_HOSTA == 0xfeU) {
            REG_SMB5_HOSTA = m_hosta_done_val;
        }
    } else if (m_isr_mode == 1U) {
        uint8_t trig = 0U;
        if (m_seq_armed == 0U) {
            if ((REG_SMB0_HOCTL & 0x40U) != 0U) {
                m_seq_armed = 1U;
                trig = 1U;
            }
        } else if (REG_SMB0_HOSTA == 0xfeU || REG_SMB0_HOSTA == 0xfcU ||
                   (m_seq_idx > 0U && REG_SMB0_HOSTA == 0x80U && m_seq_hosta[m_seq_idx - 1U] == 0x80U &&
                    m_seq_use_hobdb == 2U)) {
            trig = 1U;
        }
        if (trig != 0U && m_seq_idx < m_seq_len) {
            if (m_cap_cnt < 8U) {
                m_cap_hctl2[m_cap_cnt] = REG_SMB0_HCTL2;
                m_cap_hoctl[m_cap_cnt] = REG_SMB0_HOCTL;
                m_cap_hobdb[m_cap_cnt] = REG_SMB0_HOBDB;
                m_cap_cnt++;
            }
            if (m_seq_use_hobdb == 1U) {
                REG_SMB0_HOBDB = m_seq_hobdb[m_seq_idx];
            }
            REG_SMB0_HOSTA = m_seq_hosta[m_seq_idx];
            m_seq_idx++;
        }
    }
    SBIT_TF0 = 0;
    SFR_TL0 = 0xf0U;
}

static void smb0_bus_idle_setup(void)
{
    m_isr_mode = 0U;
    m_seq_armed = 0U;
    m_seq_idx = 0U;
    m_cap_cnt = 0U;
    m_reset_cnt = 0U;
    m_cmd11_cnt = 0U;
    m_cmd11_ch = 0xffU;
    REG_SMB0_GPCRA = 0x00U;
    REG_SMB0_GPCRB = 0x00U;
    REG_SMB0_SMBPCTL = 0x03U;
    REG_SMB0_HCTL2 = 0x00U;
    REG_SMB0_HOCTL = 0x00U;
    REG_SMB0_HOSTA = 0x00U;
    REG_SMB0_PECERC = 0x00U;
    REG_SMB0_HOBDB = 0x00U;
}

void main(void)
{
    uint8_t ok;
    uint8_t rd_val;
    uint16_t buf_addr = (uint16_t)m_xfer_buf;

    /* Timer 0 Mode 2 auto-reload (TH0=0xf8, TL0=0xf0 at ISR exit -> ~6-8 cycles after RETI) */
    SFR_TMOD = 0x12U; /* T1=mode1 (16-bit), T0=mode2 (8-bit auto-reload) */
    SFR_TH0  = 0xf8U;
    SFR_TL0  = 0xf0U;
    SBIT_ET0 = 1;
    SBIT_EA  = 1;
    SBIT_TR0 = 1;

    /* 1. i2c_master_cmd_xfer READ word (0x0c) with even addr 0x40: sets |0x01 & reads D0/D1 */
    smb0_bus_idle_setup();
    m_hosta_done_val = 0x02U;
    m_xfer_buf[0] = 0x00U;
    m_xfer_buf[1] = 0x00U;
    REG_SMB0_D0 = 0x34U;
    REG_SMB0_D1 = 0x12U;
    g_i2c_xfer_cmd    = 0x08U;
    g_i2c_xfer_buf_hi = (uint8_t)(buf_addr >> 8);
    g_i2c_xfer_buf_lo = (uint8_t)(buf_addr & 0xffU);
    g_i2c_xfer_pec_en = 0U;
    ok = i2c_master_cmd_xfer(0U, 0x0cU, 0x40U);
    sim_record((ok == 1U) && (REG_SMB0_HOSADDR == 0x41U) &&
               (m_xfer_buf[0] == 0x34U) && (m_xfer_buf[1] == 0x12U) && (SBIT_ET1 == 1),
               "i2c_master_cmd_xfer READ word(0x40): HOSADDR=0x41, reads D0/D1, restores ET1=1");

    /* 2. i2c_master_cmd_xfer READ byte (0x08) with even addr 0x40: reads D0 only */
    smb0_bus_idle_setup();
    m_xfer_buf[0] = 0x00U;
    m_xfer_buf[1] = 0x55U;
    REG_SMB0_D0 = 0xabU;
    REG_SMB0_D1 = 0xcdU;
    ok = i2c_master_cmd_xfer(0U, 0x08U, 0x40U);
    sim_record((ok == 1U) && (REG_SMB0_HOSADDR == 0x41U) &&
               (m_xfer_buf[0] == 0xabU) && (m_xfer_buf[1] == 0x55U),
               "i2c_master_cmd_xfer READ byte(0x40): HOSADDR=0x41 & reads D0 only");

    /* 3. i2c_master_cmd_xfer WRITE word (0x8c) with even addr 0x40: keeps even & no readback */
    smb0_bus_idle_setup();
    m_xfer_buf[0] = 0x78U;
    m_xfer_buf[1] = 0x56U;
    REG_SMB0_D0 = 0x00U;
    REG_SMB0_D1 = 0x00U;
    ok = i2c_master_cmd_xfer(0U, 0x8cU, 0x40U);
    sim_record((ok == 1U) && (REG_SMB0_HOSADDR == 0x40U) &&
               (REG_SMB0_D0 == 0x78U) && (REG_SMB0_D1 == 0x56U) &&
               (m_xfer_buf[0] == 0x78U) && (m_xfer_buf[1] == 0x56U),
               "i2c_master_cmd_xfer WRITE word(0x40): HOSADDR=0x40, writes D0/D1, no readback");

    /* 3b. i2c_master_cmd_xfer WRITE byte with PEC writes PECERC (0x1c07), not HOBDB (0x1c06),
     *     and ignores HOSTA=0x80 until 0x02 (mask 0x7e) */
    smb0_bus_idle_setup();
    m_xfer_buf[0] = 0x5aU;
    REG_SMB0_HOBDB  = 0xa5U;
    REG_SMB0_PECERC = 0x00U;
    g_i2c_xfer_cmd    = 0x08U;
    g_i2c_xfer_pec_en = 1U;
    m_seq_hosta[0] = 0x80U;
    m_seq_hosta[1] = 0x02U;
    m_seq_len = 2U;
    m_seq_use_hobdb = 2U;
    m_isr_mode = 1U;
    ok = i2c_master_cmd_xfer(0U, 0x88U, 0x40U);
    sim_record((ok == 1U) && (REG_SMB0_PECERC == g_smb_pec_acc) && (g_smb_pec_acc != 0U) &&
               (REG_SMB0_HOBDB == 0xa5U) && (m_seq_idx == 2U) && (SBIT_ET1 == 1),
               "i2c_master_cmd_xfer PEC->PECERC(0x1c07), ignores HOSTA=0x80, ET1=1");
    g_i2c_xfer_pec_en = 0U;

    /* 4. i2c_master_write_read (block READ, common:208e): sets |0x01 on even addr 0x16 */
    smb0_bus_idle_setup();
    m_hosta_done_val = 0x80U;
    m_xfer_buf[0] = 0x00U;
    REG_SMB0_D0    = 0x01U;
    REG_SMB0_HOBDB = 0x9aU;
    g_i2c_wr_cmd    = 0x20U;
    g_i2c_wr_buf_hi = (uint8_t)(buf_addr >> 8);
    g_i2c_wr_buf_lo = (uint8_t)(buf_addr & 0xffU);
    ok = i2c_master_write_read(0U, 0x14U, 0x16U);
    sim_record((ok == 1U) && (REG_SMB0_HOSADDR == 0x17U) && (m_xfer_buf[0] == 0x9aU) &&
               (SBIT_ET1 == 1),
               "i2c_master_write_read(0x16): HOSADDR=0x17 (|0x01), reads block, ET1=1");

    /* 5. i2c_master_block_xfer (block WRITE, common:21bb): keeps even addr 0x16 */
    smb0_bus_idle_setup();
    m_hosta_done_val = 0x80U;
    m_xfer_buf[0] = 0x11U;
    REG_SMB0_HOBDB = 0x00U;
    g_i2c_wr_len        = 1U;
    g_i2c_wr_pec_or_cnt = 0U;
    ok = i2c_master_block_xfer(0U, 0x94U, 0x16U);
    sim_record((ok == 1U) && (REG_SMB0_HOSADDR == 0x16U) && (REG_SMB0_HOBDB == 0x11U),
               "i2c_master_block_xfer(0x16): HOSADDR=0x16 (write-only)");

    /* 5b. i2c_master_block_xfer 2-byte write with PEC: PEC->PECERC, HOBDB keeps payload[1], no LAST_BYTE */
    smb0_bus_idle_setup();
    m_xfer_buf[0] = 0x22U;
    m_xfer_buf[1] = 0x33U;
    g_i2c_wr_len        = 2U;
    g_i2c_wr_pec_or_cnt = 1U;
    m_seq_hosta[0] = 0x80U;
    m_seq_hosta[1] = 0x80U;
    m_seq_len = 2U;
    m_seq_use_hobdb = 0U;
    m_isr_mode = 1U;
    ok = i2c_master_block_xfer(0U, 0x94U, 0x16U);
    sim_record((ok == 1U) && (REG_SMB0_HOBDB == 0x33U) && (REG_SMB0_PECERC == g_smb_pec_acc) &&
               ((REG_SMB0_HOCTL & 0x20U) == 0U) && (SBIT_ET1 == 1),
               "i2c_master_block_xfer PEC->PECERC, HOBDB untouched, no LAST_BYTE");

    /* 5c. i2c_master_read ignores HOSTA=0x80 (mask 0x7e), reads D0 on 0x02, and preserves out_val on error */
    smb0_bus_idle_setup();
    REG_SMB0_D0 = 0x7eU;
    rd_val = 0x00U;
    m_seq_hosta[0] = 0x80U;
    m_seq_hosta[1] = 0x02U;
    m_seq_len = 2U;
    m_seq_use_hobdb = 2U;
    m_isr_mode = 1U;
    ok = i2c_master_read(0U, 0x40U, &rd_val);
    sim_record((ok == 1U) && (rd_val == 0x7eU) && (m_seq_idx == 2U) && (SBIT_ET1 == 1),
               "i2c_master_read ignores HOSTA=0x80, reads D0 on 0x02, restores ET1=1");

    smb0_bus_idle_setup();
    m_hosta_done_val = 0x04U;
    REG_SMB0_D0 = 0xeeU;
    rd_val = 0x55U;
    ok = i2c_master_read(0U, 0x40U, &rd_val);
    sim_record((ok == 0U) && (rd_val == 0x55U) && (SBIT_ET1 == 1),
               "i2c_master_read error returns 0 without clobbering out_val");

    /* 6. smbus_is_bus_busy (SMBPCTL 0x1c0a) & i2c_bus_wait_ready (0x0089 retry > limit) */
    smb0_bus_idle_setup();
    REG_SMB0_HCTL2 = 0x00U;
    REG_SMB0_SMBPCTL = 0x03U;
    sim_record(smbus_is_bus_busy(0U) == 0U,
               "smbus_is_bus_busy reads SMBPCTL(0x1c0a)=0x03 (idle) even when HCTL2=0");
    REG_SMB0_HCTL2 = 0x03U;
    REG_SMB0_SMBPCTL = 0x01U;
    sim_record(smbus_is_bus_busy(0U) == 1U,
               "smbus_is_bus_busy reads SMBPCTL(0x1c0a)=0x01 (busy) even when HCTL2=0x03");

    g_smb_bus_err_limit = 2U;
    REG_SMB0_ERRCNT = 0U;
    m_reset_cnt = 0U;
    ok = i2c_bus_wait_ready(0U, 0U); /* retries=0 -> 1, 0>2 false */
    ok |= i2c_bus_wait_ready(0U, 0U); /* retries=1 -> 2, 1>2 false */
    ok |= i2c_bus_wait_ready(0U, 0U); /* retries=2 -> 3, 2>2 false (NOT >=!) */
    sim_record((ok == 0U) && (REG_SMB0_ERRCNT == 3U) && (REG_SMB0_SMBPCTL == 0x01U) &&
               (m_reset_cnt == 0U),
               "i2c_bus_wait_ready increments 0x0089 (not SMBPCTL) & no reset at retries==limit");
    ok = i2c_bus_wait_ready(0U, 0U); /* retries=3 -> 4, 3>2 true -> reset! */
    sim_record((ok == 0U) && (REG_SMB0_ERRCNT == 4U) && (m_reset_cnt == 1U) && (m_reset_ch == 0U),
               "i2c_bus_wait_ready resets channel when retries > g_smb_bus_err_limit");
    REG_SMB0_SMBPCTL = 0x03U;
    ok = i2c_bus_wait_ready(0U, 0U);
    sim_record((ok == 1U) && (REG_SMB0_ERRCNT == 0U) && (REG_SMB0_SMBPCTL == 0x03U),
               "i2c_bus_wait_ready idle clears 0x0089 and preserves SMBPCTL");

    /* 7. ite_smbus_ext_xfer: rem==0 guard, HCTL2=0x13 (not PECERC), dynamic 2B len, &ch to cmd11 */
    smb0_bus_idle_setup();
    g_smb_ext_len_96ba = 0U;
    g_smb_ext_buf_96bc = buf_addr;
    g_smb_ext_pec_96be = 0U;
    ok = ite_smbus_ext_xfer(0U, 0x40U);
    sim_record((ok == 0U) && (REG_SMB0_HCTL2 == 0x00U) && (REG_SMB0_HOCTL == 0x00U),
               "ite_smbus_ext_xfer rem==0 returns 0 immediately");

    smb0_bus_idle_setup();
    g_smb_ext_len_96ba = 4U;
    g_smb_ext_buf_96bc = buf_addr;
    g_smb_ext_pec_96be = 1U;
    m_seq_hobdb[0] = 0x03U; /* LE len LSB = 3 -> total 3 bytes */
    m_seq_hobdb[1] = 0x00U; /* LE len MSB = 0 -> rem becomes 3-2=1 -> sets LAST_BYTE! */
    m_seq_hobdb[2] = 0xabU; /* 3rd byte */
    m_seq_hobdb[3] = 0x00U;
    m_seq_hosta[0] = 0x80U;
    m_seq_hosta[1] = 0x80U;
    m_seq_hosta[2] = 0x80U;
    m_seq_hosta[3] = 0x02U; /* INTR with rem==0 -> ok=1 */
    m_seq_len = 4U;
    m_seq_use_hobdb = 1U;
    m_isr_mode = 1U;
    ok = ite_smbus_ext_xfer(0U, 0x40U);
    sim_record((ok == 1U) && (m_cap_hctl2[0] == 0x13U) && (REG_SMB0_PECERC == 0x00U) &&
               ((m_cap_hoctl[2] & 0x20U) != 0U) &&
               (m_xfer_buf[0] == 0x03U) && (m_xfer_buf[1] == 0x00U) && (m_xfer_buf[2] == 0xabU) &&
               (m_cmd11_cnt == 1U) && (m_cmd11_ch == 0U) &&
               (REG_SMB0_HOSTA == 0xfeU) && (SBIT_ET1 == 1),
               "ite_smbus_ext_xfer HCTL2=0x13, dyn 2B len->LAST_BYTE, cmd11(&ch), HOSTA=0xfe, ET1=1");

    /* 8. ite_smbus_ext_helper: rem==0 guard, HCTL2=0x13->0x11, cmd11(&ch), HOSTA=0xfe, ET1=1 */
    smb0_bus_idle_setup();
    g_smb_ext_addr_96b1 = 0x40U;
    g_smb_ext_len_96b2  = 0U;
    g_smb_ext_buf_96b4  = (uint16_t)m_tx_buf;
    ok = ite_smbus_ext_helper(0U);
    sim_record((ok == 0U) && (REG_SMB0_HCTL2 == 0x00U) && (REG_SMB0_HOCTL == 0x00U),
               "ite_smbus_ext_helper rem==0 returns 0 immediately");

    smb0_bus_idle_setup();
    m_tx_buf[0] = 0x12U;
    m_tx_buf[1] = 0x34U;
    g_smb_ext_addr_96b1 = 0x40U;
    g_smb_ext_len_96b2  = 2U;
    g_smb_ext_buf_96b4  = (uint16_t)m_tx_buf;
    m_seq_hosta[0] = 0x80U;
    m_seq_hosta[1] = 0x80U;
    m_seq_hosta[2] = 0x02U;
    m_seq_len = 3U;
    m_seq_use_hobdb = 0U;
    m_isr_mode = 1U;
    ok = ite_smbus_ext_helper(0U);
    sim_record((ok == 1U) && (m_cap_hctl2[0] == 0x13U) && (m_cap_hctl2[2] == 0x11U) &&
               (REG_SMB0_PECERC == 0x00U) && (m_cap_hobdb[0] == 0x12U) && (m_cap_hobdb[1] == 0x34U) &&
               (m_cmd11_cnt == 1U) && (m_cmd11_ch == 0U) &&
               (REG_SMB0_HOSTA == 0xfeU) && (SBIT_ET1 == 1),
               "ite_smbus_ext_helper HCTL2=0x13->0x11, HOBDB bytes, cmd11(&ch), HOSTA=0xfe, ET1=1");

    /* 9. ite_smbus_ext_poll: wr_rem==0 guard, 2-step repeated start on HCTL2, Phase-1 error cleanup */
    smb0_bus_idle_setup();
    g_smb_ext_len_96ad = 0U;
    g_smb_ext_buf_96af = (uint16_t)m_tx_buf;
    g_smb_ext_len_96b2 = 1U;
    g_smb_ext_buf_96b4 = buf_addr;
    g_smb_ext_pec_96b5 = 0U;
    ok = ite_smbus_ext_poll(0U, 0x40U);
    sim_record((ok == 0U) && (REG_SMB0_HCTL2 == 0x00U) && (REG_SMB0_HOCTL == 0x00U),
               "ite_smbus_ext_poll wr_rem==0 returns 0 immediately");

    smb0_bus_idle_setup();
    m_tx_buf[0] = 0xc0U;
    m_xfer_buf[0] = 0x00U;
    g_smb_ext_len_96ad = 1U;
    g_smb_ext_buf_96af = (uint16_t)m_tx_buf;
    g_smb_ext_len_96b2 = 1U;
    g_smb_ext_buf_96b4 = buf_addr;
    g_smb_ext_pec_96b5 = 0U;
    m_seq_hobdb[0] = 0x00U;
    m_seq_hobdb[1] = 0xdeU;
    m_seq_hobdb[2] = 0x00U;
    m_seq_hosta[0] = 0x80U; /* Phase 1 write byte done -> triggers repeated start */
    m_seq_hosta[1] = 0x80U; /* Phase 2 read byte done */
    m_seq_hosta[2] = 0x02U; /* Phase 2 INTR */
    m_seq_len = 3U;
    m_seq_use_hobdb = 1U;
    m_isr_mode = 1U;
    ok = ite_smbus_ext_poll(0U, 0x40U);
    sim_record((ok == 1U) && (m_cap_hctl2[0] == 0x13U) && ((m_cap_hctl2[1] & 0x0cU) == 0x0cU) &&
               (REG_SMB0_PECERC == 0x00U) && (m_xfer_buf[0] == 0xdeU) &&
               (REG_SMB0_HCTL2 == 0x11U) && (REG_SMB0_HOSTA == 0xfeU) && (SBIT_ET1 == 1),
               "ite_smbus_ext_poll 2-step rep-start HCTL2|=0x0c before HOSTA=0xfc, cleanup, ET1=1");

    /* 9b. ite_smbus_ext_poll Phase-1 error runs shared epilogue (HOSTA=0xfe, HCTL2=0x11, ET1=1) */
    smb0_bus_idle_setup();
    g_smb_ext_len_96ad = 1U;
    g_smb_ext_buf_96af = (uint16_t)m_tx_buf;
    g_smb_ext_len_96b2 = 1U;
    g_smb_ext_buf_96b4 = buf_addr;
    g_smb_ext_pec_96b5 = 0U;
    m_seq_hosta[0] = 0x04U; /* DEV_ERR in Phase 1 */
    m_seq_len = 1U;
    m_seq_use_hobdb = 0U;
    m_isr_mode = 1U;
    ok = ite_smbus_ext_poll(0U, 0x40U);
    sim_record((ok == 0U) && (REG_SMB0_HCTL2 == 0x11U) && (REG_SMB0_HOSTA == 0xfeU) &&
               (SBIT_ET1 == 1),
               "ite_smbus_ext_poll Phase-1 error cleans up HCTL2=0x11, HOSTA=0xfe, ET1=1");

    /* 9c. ite_smbus_ext_poll Phase-2 dynamic 2-byte LE length mode (g_smb_ext_pec_96b5=1) */
    smb0_bus_idle_setup();
    m_tx_buf[0] = 0xaaU;
    g_smb_ext_len_96ad = 1U;
    g_smb_ext_buf_96af = (uint16_t)m_tx_buf;
    g_smb_ext_len_96b2 = 4U;
    g_smb_ext_buf_96b4 = buf_addr;
    g_smb_ext_pec_96b5 = 1U;
    m_seq_hobdb[0] = 0x00U; /* Phase 1 write done */
    m_seq_hobdb[1] = 0x03U; /* Phase 2 len LSB = 3 */
    m_seq_hobdb[2] = 0x00U; /* Phase 2 len MSB = 0 -> rd_rem = 3-2 = 1 -> LAST_BYTE! */
    m_seq_hobdb[3] = 0x5cU; /* 3rd byte */
    m_seq_hobdb[4] = 0x00U;
    m_seq_hosta[0] = 0x80U;
    m_seq_hosta[1] = 0x80U;
    m_seq_hosta[2] = 0x80U;
    m_seq_hosta[3] = 0x80U;
    m_seq_hosta[4] = 0x02U;
    m_seq_len = 5U;
    m_seq_use_hobdb = 1U;
    m_isr_mode = 1U;
    ok = ite_smbus_ext_poll(0U, 0x40U);
    sim_record((ok == 1U) && ((m_cap_hoctl[3] & 0x20U) != 0U) &&
               (m_xfer_buf[0] == 0x03U) && (m_xfer_buf[1] == 0x00U) && (m_xfer_buf[2] == 0x5cU) &&
               (SBIT_ET1 == 1),
               "ite_smbus_ext_poll Phase-2 dyn 2B len->LAST_BYTE & reads 3 bytes");

    /* 10. smbus_async_* callers feeding smbus_async_start_common R/W bit polarity & no HOSTA write */
    SBIT_TR0 = 0;
    SBIT_EA  = 0;
    smb0_bus_idle_setup();
    REG_SMB0_HOSTA = 0x5aU;
    smbus_async_send_byte_tail(0U, 0x40U);
    sim_record((REG_SMB0_HOSADDR == 0x41U) && (REG_SMB0_HOSTA == 0x5aU),
               "smbus_async_send_byte_tail(b259): HOSADDR |= 0x01 & HOSTA untouched");

    smb0_bus_idle_setup();
    smbus_async_write_byte(0U, 0x40U, 0x10U);
    sim_record(REG_SMB0_HOSADDR == 0x41U, "smbus_async_write_byte(b2db): HOSADDR |= 0x01");

    smb0_bus_idle_setup();
    smbus_async_write_byte_data(0U, 0x41U, 0x10U);
    sim_record(REG_SMB0_HOSADDR == 0x40U, "smbus_async_write_byte_data(b32f): HOSADDR &= 0xfe");

    smb0_bus_idle_setup();
    smbus_async_read_word_data(0U, 0x41U, 0x10U);
    sim_record(REG_SMB0_HOSADDR == 0x40U, "smbus_async_read_word_data(b3e5): HOSADDR &= 0xfe");

    smb0_bus_idle_setup();
    smbus_async_write_block(0U, 0x41U, 0x10U);
    sim_record(REG_SMB0_HOSADDR == 0x40U, "smbus_async_write_block(b4ac): HOSADDR &= 0xfe");

    /* --- Pass 2 regression tests (functions #36..#70) --- */

    /* 11. smba/smbb_slave_irq_handler: per-ch pdesc, data->0x005c, status&=~0x04, ok/err cb */
    g_smb_poll_idx[0] = 0U;
    g_smb_poll_idx[1] = 0U;
    g_smb_ch_active[0] = 1U;
    g_smb_ad_irq_state = 0U;
    XDATA_REG(uint8_t, 0x0059) = 0x0fU; /* ch0 status var (buf_hi/lo) */
    XDATA_REG(uint8_t, 0x005c) = 0x00U; /* data buf (target_hi/lo) */
    g_boot_zero_block_c[0] = 0U;
    g_boot_zero_block_a = 1U;
    REG_SMB0_HOSTA = 0x02U; /* INTR */
    REG_SMB0_D0 = 0x7aU;
    smba_slave_irq_handler();
    sim_record((XDATA_REG(uint8_t, 0x005c) == 0x7aU) &&
               (XDATA_REG(uint8_t, 0x0059) == 0x0bU) &&
               (g_boot_zero_block_c[0] == 0x33U) && (g_boot_zero_block_a == 0U) &&
               (g_smb_ch_active[0] == 0U) && (REG_SMB0_HOSTA == 0xfeU),
               "smba_slave_irq_handler: data->0x005c, st(0x0059)&=~0x04, OK cb=0x33");

    g_smb_ch_active[1] = 1U;
    XDATA_REG(uint8_t, 0x0059) = 0x0fU;
    XDATA_REG(uint8_t, 0x005a) = 0x14U; /* ch1 status var */
    XDATA_REG(uint8_t, 0x005c) = 0x00U;
    ITE_SMBB_HOSTA = 0x02U;
    ITE_SMBB_D0REG = 0x5eU;
    smbb_slave_irq_handler();
    sim_record((XDATA_REG(uint8_t, 0x005c) == 0x5eU) &&
               (XDATA_REG(uint8_t, 0x005a) == 0x10U) &&
               (XDATA_REG(uint8_t, 0x0059) == 0x0fU),
               "smbb_slave_irq_handler: uses pdesc[1] (clears 0x005a, leaves 0x0059)");

    /* Timeout error calls smbus_channel_reset & dispatches ERR cb (0x44); err_bit beats ok_bit */
    m_reset_cnt = 0U;
    g_smb_ch_active[0] = 1U;
    XDATA_REG(uint8_t, 0x0059) = 0x04U;
    g_boot_zero_block_c[0] = 0U;
    REG_SMB0_HOSTA = 0x10U; /* TIMEOUT */
    g_smb_irq_pending[0] = 1U;
    smbus_poll_pending_irqs();
    sim_record((g_smb_irq_pending[0] == 0U) && (m_reset_cnt == 1U) && (m_reset_ch == 0U) &&
               (XDATA_REG(uint8_t, 0x0059) == 0x00U) && (g_boot_zero_block_c[0] == 0x44U),
               "smbus_poll_pending_irqs + timeout: reset ch0, clear st bit, ERR cb=0x44");

    g_smb_ch_active[0] = 0U;
    g_smb_ad_irq_state = 0x03U; /* both ok_bit and err_bit set -> ROM tests err_bit first */
    g_boot_zero_block_c[0] = 0U;
    smba_slave_irq_handler();
    sim_record((g_boot_zero_block_c[0] == 0x44U) && (g_smb_ad_irq_state == 0x00U),
               "smba_slave_irq_handler: err_bit takes priority over ok_bit");

    /* 12. ite_smbus_intc_setup, smbus_slave_ab_init, smbus_slave_c_init bounds & GPCR/addr */
    ITE_SMBA_HOCTL2 = 0U; ITE_SMBB_HOCTL2 = 0U; ITE_SMBC_HOCTL2 = 0U;
    ITE_INTC_ISR1 = 0U;   ITE_INTC_IER1 = 0U;   ITE_INTC_ISR2 = 0U; ITE_INTC_IER2 = 0U;
    ITE_GPIO_GPCRB3 = 0x80U; ITE_GPIO_GPCRB4 = 0x80U;
    XDATA_REG(uint8_t, 0x1621) = 0x80U; XDATA_REG(uint8_t, 0x1622) = 0x80U;
    XDATA_REG(uint8_t, 0x163e) = 0x80U; XDATA_REG(uint8_t, 0x163f) = 0x80U;
    ITE_SMBA_RESLADR = 0U; ITE_SMBA_RESLADR2 = 0U;
    ITE_SMBB_RESLADR = 0U; ITE_SMBB_RESLADR2 = 0U;
    smbus_slave_ab_init(0U, 1U, 0x3aU, 0x76U, 0x3aU, 0x76U);
    sim_record((ITE_SMBA_HOCTL2 == 0x20U) && (ITE_SMBB_HOCTL2 == 0x20U) &&
               (ITE_GPIO_GPCRB3 == 0U) && (ITE_GPIO_GPCRB4 == 0U) &&
               (XDATA_REG(uint8_t, 0x1621) == 0U) && (XDATA_REG(uint8_t, 0x1622) == 0U) &&
               (ITE_INTC_IER1 == 0x06U) &&
               (ITE_SMBA_RESLADR == 0x3aU) && (ITE_SMBA_RESLADR2 == 0xf6U) &&
               (ITE_SMBB_RESLADR == 0x3aU) && (ITE_SMBB_RESLADR2 == 0xf6U),
               "smbus_slave_ab_init(0,1,0x3a,0x76,0x3a,0x76): enables SMBA+SMBB, clears GPCRs, sets RESLADR/2");

    ITE_SMB_1c5a = 0U; ITE_SMB_1c54 = 0U;
    smbus_slave_c_init(2U, 0x24U, 0x42U);
    sim_record((ITE_SMBC_HOCTL2 == 0x20U) &&
               (XDATA_REG(uint8_t, 0x163e) == 0U) && (XDATA_REG(uint8_t, 0x163f) == 0U) &&
               (ITE_INTC_ISR2 == 0x01U) && (ITE_INTC_IER2 == 0x01U) &&
               (ITE_SMB_1c5a == 0x24U) && (ITE_SMB_1c54 == 0xc2U),
               "smbus_slave_c_init(2,0x24,0x42): sub_c==2 accepted, GPCRF6/7=0, addr cfg");

    ITE_SMBC_HOCTL2 = 0U; ITE_SMB_1c5a = 0x11U;
    smbus_slave_c_init(3U, 0x24U, 0x42U);
    sim_record((ITE_SMBC_HOCTL2 == 0U) && (ITE_SMB_1c5a == 0x11U),
               "smbus_slave_c_init(3,...): sub_c==3 rejected");

    /* 13. smba_slave_tx_byte: pwr_mode==2 reads IDATA; pwr_mode>2 keeps io; req_zero!=0 no-op */
    m_idata_probe = 0x9cU;
    g_smb_slave_cmd_id = 0x0022U;
    g_smba_slave_tx_idx = 3U;
    g_smb_slave_pwr_mode = 2U;
    g_smba_slave_rd_ptr_hi = 0xc0U;
    g_smba_slave_rd_ptr_lo = (uint8_t)(uint16_t)&m_idata_probe;
    ITE_SMBA_SLDA = 0x00U;
    smba_slave_tx_byte();
    sim_record((ITE_SMBA_SLDA == 0x9cU) &&
               (g_smba_slave_rd_ptr_lo == (uint8_t)((uint8_t)(uint16_t)&m_idata_probe + 1U)) &&
               (g_smba_slave_tx_idx == 4U),
               "smba_slave_tx_byte cmd=0x22 mode=2: reads IDATA & increments rd_ptr");

    g_smb_slave_pwr_mode = 3U;
    g_smb_slave_io_a = 0x42U;
    g_smb_slave_io_b = 0x42U;
    g_smba_slave_rd_ptr_lo = 0x10U;
    smba_slave_tx_byte();
    sim_record((ITE_SMBA_SLDA == 0x42U) && (g_smba_slave_rd_ptr_lo == 0x10U),
               "smba_slave_tx_byte cmd=0x22 mode>2: resends io_a/b without advancing rd_ptr");

    g_smb_slave_cmd_id = 0x0099U;
    g_smb_slave_req_zero = 1U;
    g_smb_slave_req_cmd = 0x00U;
    ITE_SMBA_SLDA = 0xa5U;
    smba_slave_tx_byte();
    sim_record(ITE_SMBA_SLDA == 0xa5U,
               "smba_slave_tx_byte req_zero!=0: returns without writing 0 to SLDA");

    g_smb_slave_req_zero = 0U;
    smba_slave_tx_byte();
    sim_record(ITE_SMBA_SLDA == 0x00U,
               "smba_slave_tx_byte req_zero==0 & cmd!=0xec: writes 0 to SLDA");

    /* 14. smba_slave_protocol_poll: <2 / <4 / >=6 guards, 0x39 BE addr+rd_ptr+0xbb, 0x3a, rpt=1 */
    g_smba_slave_rx_idx = 0U;
    g_smb_slave_cmd_id = 0xbeefU;
    g_smb_slave_rx_buf[1] = 0x00U; /* stale */
    ITE_SMBA_SLDA = 0x22U;         /* byte 0 -> rx_idx=1 (<2: must NOT set cmd_id) */
    smba_slave_protocol_poll();
    sim_record((g_smba_slave_rx_idx == 1U) && (g_smb_slave_cmd_id == 0xbeefU),
               "smba_slave_protocol_poll: returns on byte 0 (rx_idx < 2)");

    ITE_SMBA_SLDA = 0x00U;         /* byte 1 -> rx_idx=2 (sets cmd_id=0x0022, <4 returns) */
    smba_slave_protocol_poll();
    g_smb_slave_rpt_type = 0xffU;
    g_smb_slave_rx_buf[3] = 0x08U; /* stale */
    ITE_SMBA_SLDA = 0x77U;         /* byte 2 -> rx_idx=3 (<4: must NOT read rx_buf[3]) */
    smba_slave_protocol_poll();
    sim_record((g_smb_slave_cmd_id == 0x0022U) && (g_smb_slave_rpt_type == 0xffU),
               "smba_slave_protocol_poll cmd=0x22: returns on rx_idx==3 (< 4)");

    ITE_SMBA_SLDA = 0x08U;         /* byte 3 -> rx_idx=4 -> rpt_type=8, feature_id=rx_buf[2] */
    smba_slave_protocol_poll();
    sim_record((g_smb_slave_rpt_type == 0x08U) && (g_smb_slave_feature_id == 0x77U),
               "smba_slave_protocol_poll cmd=0x22: dispatches on rx_idx==4");

    /* cmd 0x0017: must wait for rx_idx >= 6 before reading rx_buf[5] */
    g_smba_slave_rx_idx = 4U;
    g_smb_slave_rx_buf[0] = 0x17U;
    g_smb_slave_rx_buf[1] = 0x00U;
    g_smb_slave_rx_buf[5] = 0x03U; /* stale */
    XDATA_REG(uint8_t, 0x160d) = 0x12U;
    ITE_SMBA_SLDA = 0x32U;         /* byte 4 -> rx_idx=5 (<6: must NOT touch 0x160d) */
    smba_slave_protocol_poll();
    sim_record(XDATA_REG(uint8_t, 0x160d) == 0x12U,
               "smba_slave_protocol_poll cmd=0x17: ignores rx_idx==5 (< 6)");
    ITE_SMBA_SLDA = 0x03U;         /* byte 5 -> rx_idx=6 -> clears bits 4 and 1 */
    smba_slave_protocol_poll();
    sim_record(XDATA_REG(uint8_t, 0x160d) == 0x00U,
               "smba_slave_protocol_poll cmd=0x17: dispatches on rx_idx==6");

    /* rpt_type==3, 0x39 sub_op=0x81: BE addr rx_buf[11]:rx_buf[12], writes & advances rd_ptr */
    {
        uint16_t dst_addr = (uint16_t)m_slave_mem;
        m_slave_mem[0] = 0U; m_slave_mem[1] = 0U;
        g_smb_slave_rx_buf[0] = 0x22U; g_smb_slave_rx_buf[1] = 0x00U;
        g_smb_slave_rx_buf[3] = 0x03U; g_smb_slave_rx_buf[4] = 0x39U;
        g_smb_slave_rx_buf[10] = 0x81U;
        g_smb_slave_rx_buf[11] = (uint8_t)(dst_addr >> 8);
        g_smb_slave_rx_buf[12] = (uint8_t)(dst_addr & 0xffU);
        g_smb_slave_rx_buf[13] = 2U;
        g_smb_slave_rx_buf[14] = 0xdeU;
        g_smb_slave_rx_buf[15] = 0xadU;
        g_smba_slave_rx_idx = 0x10U;
        ITE_SMBA_SLDA = 0x00U; /* byte 16 -> rx_idx=0x11 */
        smba_slave_protocol_poll();
        sim_record((m_slave_mem[0] == 0xdeU) && (m_slave_mem[1] == 0xadU) &&
                   (g_smba_slave_rd_ptr_hi == (uint8_t)((dst_addr + 2U) >> 8)) &&
                   (g_smba_slave_rd_ptr_lo == (uint8_t)((dst_addr + 2U) & 0xffU)) &&
                   (g_smb_slave_rx_buf[10] == 0x00U),
                   "smba_slave_protocol_poll 0x39/0x81: BE addr [11]:[12], writes & advances rd_ptr");

        /* sub_op=0xbb must NOT clear rx_buf[10] */
        g_smb_slave_rx_buf[10] = 0xbbU;
        g_smb_slave_rx_buf[11] = 0x55U;
        g_smba_slave_rx_idx = 0x10U;
        ITE_SMBA_SLDA = 0x00U;
        smba_slave_protocol_poll();
        sim_record((g_smb_slave_mode_bb == 0x55U) && (g_smb_slave_rx_buf[10] == 0xbbU),
                   "smba_slave_protocol_poll 0x39/0xbb: preserves rx_buf[10]==0xbb");

        /* rpt_type==1: pulses GPDRF.4 and writes BADDRSEL=0 (common:1a15) */
        ITE_GCTRL_BADDRSEL = 0x55U;
        ITE_GPIO_GPDRF = 0x10U;
        g_smb_slave_rx_buf[3] = 0x01U;
        g_smba_slave_rx_idx = 4U;
        ITE_SMBA_SLDA = 0x00U;
        smba_slave_protocol_poll();
        sim_record((g_smb_slave_req_cmd == 0xecU) && (ITE_GCTRL_BADDRSEL == 0x00U) &&
                   ((ITE_GPIO_GPDRF & 0x10U) == 0U),
                   "smba_slave_protocol_poll rpt=1: runs 1a15 (BADDRSEL=0) & clears GPDRF.4");
    }

    /* 15. i2c_ch5_write_byte / i2c_ch5_read_byte use slave addr 0x72 (not reg) & preserve on err */
    SBIT_TR0 = 1;
    SBIT_EA  = 1;
    m_isr_mode = 0U;
    m_hosta_done_val = 0x02U;
    REG_SMB5_GPCRA = 0x00U; REG_SMB5_GPCRB = 0x00U; REG_SMB5_SMBPCTL = 0x03U;
    REG_SMB5_HOSTA = 0x00U; REG_SMB5_HOSADDR = 0x00U; REG_SMB5_HOCMD = 0x00U; REG_SMB5_D0 = 0x00U;
    ok = i2c_ch5_write_byte(0x80U, 0x03U);
    sim_record((ok == 1U) && (REG_SMB5_HOSADDR == 0x72U) &&
               (REG_SMB5_HOCMD == 0x80U) && (REG_SMB5_D0 == 0x03U),
               "i2c_ch5_write_byte(0x80,0x03): HOSADDR=0x72 (not reg), HOCMD=0x80, D0=0x03");

    REG_SMB5_HOSTA = 0x00U; REG_SMB5_HOSADDR = 0x00U; REG_SMB5_D0 = 0x6bU;
    m_xfer_buf[0] = 0x00U;
    ok = i2c_ch5_read_byte(0x91U, &m_xfer_buf[0]);
    sim_record((ok == 1U) && (REG_SMB5_HOSADDR == 0x73U) &&
               (REG_SMB5_HOCMD == 0x91U) && (m_xfer_buf[0] == 0x6bU),
               "i2c_ch5_read_byte(0x91): HOSADDR=0x73 (0x72|1), HOCMD=0x91, reads D0");

    m_hosta_done_val = 0x04U; /* error */
    REG_SMB5_HOSTA = 0x00U; REG_SMB5_D0 = 0xeeU;
    m_xfer_buf[0] = 0x3cU;
    ok = i2c_ch5_read_byte(0x91U, &m_xfer_buf[0]);
    sim_record((ok == 0U) && (m_xfer_buf[0] == 0x3cU),
               "i2c_ch5_read_byte error: returns 0 without clobbering out_val");

    /* 16. i2c_check_slave_addr passes (idx, 0U, 0xcaU) to rRenByte */
    SBIT_TR0 = 0;
    SBIT_EA  = 0;
    m_ren_calls = 0U; m_ren_bad_args = 0U; m_ren_match_idx = 3U;
    {
        uint16_t res = i2c_check_slave_addr();
        sim_record((res == 0x0053U) && (m_ren_calls == 4U) &&
                   (m_ren_bad_args == 0U) && (m_ren_last_idx == 3U) && (m_ren_last_sub == 0U),
                   "i2c_check_slave_addr: calls rRenByte(idx,0,0xca,&out) & returns probe_out");
    }
    m_ren_calls = 0U; m_ren_bad_args = 0U; m_ren_match_idx = 0xffU;
    sim_record((i2c_check_slave_addr() == 0x0100U) && (m_ren_calls == 15U) && (m_ren_bad_args == 0U),
               "i2c_check_slave_addr miss: probes 15 indices & returns 0x0100");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 13: flash_smfi.c (BE buf ptr, FBC/size cfg, hdr fallback,
#                     SCAR0 dispatch, SPI op sequences & board-ID updates)
# ---------------------------------------------------------------------------

TEST_FLASH_SMFI_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Production symbols under test from src/flash_smfi.c */
extern void smfi_set_mode_flag(uint8_t mode);
extern void smfi_tramp_rom_875f(uint16_t buf_addr, uint8_t a_hi, uint8_t a_mid);
extern void smfi_tramp_prog_256(uint16_t buf_addr, uint8_t a_hi, uint8_t a_mid, uint8_t a_lo);
extern void smfi_tramp_read_256(uint16_t buf_addr, uint8_t a_hi, uint8_t a_mid, uint8_t a_lo);
extern void smfi_flash_write_enable(void);
extern void smfi_flash_write_disable_wait(void);
extern void smfi_flash_fast_read_256(void);
extern void smfi_flash_program_one_byte(void);
extern void smfi_ecind_read_buf(uint8_t addr_hi, uint8_t addr_mid, uint8_t addr_lo);
extern void smfi_flash_checksum_range(void);
extern void smfi_flash_sum_endpoints(void);
extern void smfi_flash_verify_range(uint32_t start_addr);
extern void smfi_rom_op_dispatch(uint8_t op);
extern void smfi_ec_ram_map_init(void);
extern void smfi_spi_bus_select_ext(void);
extern void smfi_hram_window_init(void);
extern void smfi_ec_mirror_arm(void);
extern void smfi_ec_mirror_disarm(void);
extern void smfi_spi_flash_update_wait(void);
extern void smfi_set_fbc_mode(uint8_t mode);
extern void smfi_set_flash_size_cfg(uint8_t mode);
extern void smfi_sys_reg_init_tbl(void);
extern uint8_t ext_flash_parse_fw_header(uint32_t start_addr);
extern void ext_flash_find_mem_cfg(void);
extern void ext_flash_update_board_id(uint8_t cur_id, uint8_t flash_id, uint8_t method);

/* Mock spies for externs called by src/flash_smfi.c */
static volatile __xdata uint8_t  m_setup_cnt;
static volatile __xdata uint8_t  m_setup_bank_hi;
static volatile __xdata uint16_t m_setup_fn_ptr;
static volatile __xdata uint8_t  m_tramp_mode; /* 0=record only, 1=dispatch real op, 2=virtual ext flash */
static volatile __xdata uint8_t  m_last_op;
static volatile __xdata uint8_t  m_tramp_cnt;
static volatile __xdata uint8_t  m_sel_handler_cnt;
static volatile __xdata uint8_t  m_prep_cnt;
static volatile __xdata uint8_t  m_enter_cnt;
static volatile __xdata uint8_t  m_exit_cnt;
static volatile __xdata uint8_t  m_boot_jump_cnt;

/* Virtual external SPI flash model for ext_flash_* tests */
static volatile __xdata uint8_t  m_vf_id_valid;
static volatile __xdata uint8_t  m_vf_hdr_at_1m;
static volatile __xdata uint8_t  m_vf_hdr_at_2m;
static volatile __xdata uint8_t  m_vf_entry_cnt;
static volatile __xdata uint8_t  m_vf_read_cnt;
static volatile __xdata uint32_t m_vf_read_addrs[4];
static volatile __xdata uint8_t  m_vf_prog_cnt;
static volatile __xdata uint32_t m_vf_prog_addrs[4];
static volatile __xdata uint8_t  m_vf_prog_vals[4];
static volatile __xdata uint8_t  m_vf_cfg_bytes[4];

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    (void)enable;
    (void)fmt;
}

void spi_rom_call_setup(uint8_t bank_hi, uint16_t fn_ptr)
{
    m_setup_cnt++;
    m_setup_bank_hi = bank_hi;
    m_setup_fn_ptr  = fn_ptr;
}

void spi_rom_call_tramp(uint8_t op)
{
    m_last_op = op;
    m_tramp_cnt++;
    if (m_tramp_mode == 1U) {
        smfi_rom_op_dispatch(op);
    } else if (m_tramp_mode == 2U) {
        if (op == SPI_OP_READ_JEDEC_ID) {
            if (m_vf_id_valid != 0U) {
                g_smfi_flash_id[0] = 0xefU;
                g_smfi_flash_id[1] = 0x40U;
                g_smfi_flash_id[2] = 0x16U;
                g_smfi_flash_id[3] = 0x00U;
            } else {
                g_smfi_flash_id[0] = 0x00U;
                g_smfi_flash_id[1] = 0x00U;
                g_smfi_flash_id[2] = 0x00U;
                g_smfi_flash_id[3] = 0x00U;
            }
            g_smfi_jedec_mfr = g_smfi_flash_id[0];
        } else if (op == SPI_OP_FAST_READ_256) {
            uint32_t a = ((uint32_t)g_smfi_flash_addr[0] << 16) |
                         ((uint32_t)g_smfi_flash_addr[1] << 8) |
                          (uint32_t)g_smfi_flash_addr[2];
            uint16_t dst = ((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo;
            uint8_t i;
            if (m_vf_read_cnt < 4U) {
                m_vf_read_addrs[m_vf_read_cnt] = a;
            }
            m_vf_read_cnt++;
            for (i = 0U; i < 64U; i++) {
                XDATA_REG(uint8_t, (uint16_t)(dst + i)) = 0xffU;
            }
            if ((a == 0x00100000UL && m_vf_hdr_at_1m != 0U) ||
                (a == 0x00200000UL && m_vf_hdr_at_2m != 0U)) {
                XDATA_REG(uint8_t, (uint16_t)(dst + 0U)) = 0xaaU;
                XDATA_REG(uint8_t, (uint16_t)(dst + 1U)) = 0x55U;
                XDATA_REG(uint8_t, (uint16_t)(dst + 2U)) = 0xaaU;
                XDATA_REG(uint8_t, (uint16_t)(dst + 3U)) = 0x55U;
                XDATA_REG(uint8_t, (uint16_t)(dst + 8U)) = m_vf_entry_cnt;
                /* Put type 0x03 entry in the last slot (idx == entry_cnt) to test <= bound */
                {
                    uint16_t off = (uint16_t)m_vf_entry_cnt * 16U;
                    XDATA_REG(uint8_t, (uint16_t)(dst + off + 0U)) = 0x03U;
                    XDATA_REG(uint8_t, (uint16_t)(dst + off + 4U)) = 0x78U;
                    XDATA_REG(uint8_t, (uint16_t)(dst + off + 5U)) = 0x56U;
                    XDATA_REG(uint8_t, (uint16_t)(dst + off + 6U)) = 0x34U;
                    XDATA_REG(uint8_t, (uint16_t)(dst + off + 7U)) = 0x00U;
                }
            } else if (a == 0x00345678UL) {
                XDATA_REG(uint8_t, (uint16_t)(dst + 0U)) = m_vf_cfg_bytes[0];
                XDATA_REG(uint8_t, (uint16_t)(dst + 1U)) = m_vf_cfg_bytes[1];
                XDATA_REG(uint8_t, (uint16_t)(dst + 2U)) = m_vf_cfg_bytes[2];
            }
        } else if (op == SPI_OP_PROG_ONE_BYTE) {
            uint32_t a = ((uint32_t)g_smfi_flash_addr[0] << 16) |
                         ((uint32_t)g_smfi_flash_addr[1] << 8) |
                          (uint32_t)g_smfi_flash_addr[2];
            uint16_t src = ((uint16_t)g_smfi_buf_ptr_hi << 8) | g_smfi_buf_ptr_lo;
            if (m_vf_prog_cnt < 4U) {
                m_vf_prog_addrs[m_vf_prog_cnt] = a;
                m_vf_prog_vals[m_vf_prog_cnt]  = XDATA_REG(uint8_t, src);
            }
            m_vf_prog_cnt++;
        }
    }
}

void spi_flash_select_rom_handler(void) { m_sel_handler_cnt++; }
void spi_flash_prep_8874(uint8_t flag)  { (void)flag; m_prep_cnt++; }
void spi_flash_enter_892e(void)         { m_enter_cnt++; }
void spi_flash_exit_8936(void)          { m_exit_cnt++; }
void flash_boot_jump_entry(void)        { m_boot_jump_cnt++; }

static __xdata uint8_t m_ecind_dst[4];

SFR_AT(SFR_TMOD, 0x89);
SFR_AT(SFR_TL0,  0x8a);
SFR_AT(SFR_TH0,  0x8c);
SBIT_AT(SBIT_TR0, 0x8c);
SBIT_AT(SBIT_TF0, 0x8d);
SBIT_AT(SBIT_ET0, 0xa9);
SBIT_AT(SBIT_EA,  0xaf);

/* Timer 0 mock SPI flash SR responder: when ECINDAR1==0xfd and ECINDDR==0x05 (RDSR),
 * replace ECINDDR with m_spi_sr_val (e.g. 0x00 WIP=0, or 0x02 WEL=1/WIP=0). */
static volatile __xdata uint8_t m_spi_sr_val;
static volatile __xdata uint8_t m_saw_ewsr;
static volatile __xdata uint8_t m_saw_dbg5;

void isr_timer0(void) INTERRUPT(1) USING_BANK(2)
{
    if (ITE_SMFI_ECINDAR1 == 0xfdU) {
        if (ITE_SMFI_ECINDDR == 0x05U) {
            ITE_SMFI_ECINDDR = m_spi_sr_val;
        } else if (ITE_SMFI_ECINDDR == 0x50U) {
            m_saw_ewsr = 1U;
        }
    }
    if (g_flash_dbg_stage == 5U) {
        m_saw_dbg5 = 1U;
    }
    SBIT_TF0 = 0;
    SFR_TL0 = 0xf0U;
}

void main(void)
{
    uint8_t ok;

    SFR_TMOD = 0x12U;
    SFR_TH0  = 0xf8U;
    SFR_TL0  = 0xf0U;
    SBIT_ET0 = 1;
    SBIT_EA  = 1;
    SBIT_TR0 = 1;
    m_spi_sr_val = 0x00U;

    /* 1. smfi_set_mode_flag: 0 -> 0x4f (internal), non-zero -> 0x0f (external) */
    smfi_set_mode_flag(0U);
    sim_record(g_smfi_cmd_mode == 0x4fU, "smfi_set_mode_flag(0) -> 0x4f (internal)");
    smfi_set_mode_flag(1U);
    sim_record(g_smfi_cmd_mode == 0x0fU, "smfi_set_mode_flag(1) -> 0x0f (external)");
    smfi_set_mode_flag(0x55U);
    sim_record(g_smfi_cmd_mode == 0x0fU, "smfi_set_mode_flag(0x55) -> 0x0f (external)");

    /* 2. Trampoline buffer pointer BE byte order (0x009b=HI, 0x009c=LO) & 24-bit addr */
    m_tramp_mode = 0U;
    m_sel_handler_cnt = 0U;
    g_smfi_addr_lo_9129 = 0x77U;
    smfi_tramp_rom_875f(0x8234U, 0x12U, 0x56U);
    sim_record((g_smfi_buf_ptr_hi == 0x82U) && (g_smfi_buf_ptr_lo == 0x34U) &&
               (g_smfi_flash_addr[0] == 0x12U) && (g_smfi_flash_addr[1] == 0x56U) &&
               (g_smfi_flash_addr[2] == 0x77U) && (m_sel_handler_cnt == 1U),
               "smfi_tramp_rom_875f stages BE buf_ptr {0x82,0x34}, addr {12,56,77}");

    m_last_op = 0xffU;
    smfi_tramp_prog_256(0x8205U, 0xaaU, 0xbbU, 0xccU);
    sim_record((g_smfi_buf_ptr_hi == 0x82U) && (g_smfi_buf_ptr_lo == 0x05U) &&
               (g_smfi_flash_addr[0] == 0xaaU) && (g_smfi_flash_addr[1] == 0xbbU) &&
               (g_smfi_flash_addr[2] == 0xccU) && (m_last_op == SPI_OP_PROG_ONE_BYTE),
               "smfi_tramp_prog_256 stages BE buf_ptr {0x82,0x05} & dispatches PROG_ONE_BYTE");

    m_last_op = 0xffU;
    smfi_tramp_read_256(0x8210U, 0x01U, 0x02U, 0x03U);
    sim_record((g_smfi_buf_ptr_hi == 0x82U) && (g_smfi_buf_ptr_lo == 0x10U) &&
               (g_smfi_flash_addr[0] == 0x01U) && (g_smfi_flash_addr[1] == 0x02U) &&
               (g_smfi_flash_addr[2] == 0x03U) && (m_last_op == SPI_OP_FAST_READ_256),
               "smfi_tramp_read_256 stages BE buf_ptr {0x82,0x10} & dispatches FAST_READ_256");

    /* 3. End-to-end smfi_tramp_read_256 -> smfi_rom_op_dispatch -> smfi_flash_fast_read_256:
     *    verifies reads land in 0x8200..0x82ff (NOT LE-swapped 0x0082!) & SCAR0 bank_hi==0x01 */
    m_tramp_mode = 1U;
    m_spi_sr_val = 0x00U;
    m_setup_cnt = 0U; m_setup_bank_hi = 0U; m_setup_fn_ptr = 0U;
    g_smfi_cmd_mode = 0x0fU;
    XDATA_REG(uint8_t, 0x0082U) = 0xdeU; /* canary at swapped LE addr 0x0082 */
    g_flash_page_buf[0]   = 0x77U;
    g_flash_page_buf[255] = 0x77U;
    smfi_tramp_read_256(0x8200U, 0x10U, 0x00U, 0x00U);
    sim_record((m_setup_cnt == 1U) && (m_setup_bank_hi == 0x01U) && (m_setup_fn_ptr != 0U) &&
               (g_flash_page_buf[0] == 0x00U) && (g_flash_page_buf[255] == 0x00U) &&
               (XDATA_REG(uint8_t, 0x0082U) == 0xdeU) &&
               (ITE_SMFI_ECINDAR3 == 0x00U) && (ITE_SMFI_ECINDAR2 == 0x00U),
               "smfi_tramp_read_256 end-to-end: SCAR0 bank_hi=1, fills 0x8200..0x82ff, canary 0x0082 ok");

    /* 4. End-to-end smfi_tramp_prog_256 -> smfi_flash_program_one_byte (1 byte only) */
    g_flash_page_buf[0] = 0xc3U;
    g_flash_page_buf[1] = 0x99U;
    smfi_tramp_prog_256(0x8200U, 0x10U, 0x20U, 0x30U);
    sim_record((g_smfi_loop_idx == 1U) && (g_smfi_buf_ptr_hi == 0x82U) &&
               (g_smfi_buf_ptr_lo == 0x01U) && (ITE_SMFI_ECINDAR3 == 0x00U),
               "smfi_flash_program_one_byte programs exactly 1 byte (idx=1, ptr_lo=1)");

    /* 5. smfi_flash_write_enable (internal forces mfr=0xbf) & smfi_flash_write_disable_wait */
    g_smfi_cmd_mode  = 0x4fU;
    g_smfi_jedec_mfr = 0xefU;
    m_spi_sr_val     = 0x02U; /* WIP=0, WEL=1 */
    smfi_flash_write_enable();
    sim_record((g_smfi_jedec_mfr == 0xbfU) && (ITE_SMFI_ECINDAR3 == 0x00U),
               "smfi_flash_write_enable(0x4f) forces mfr=0xbf & completes WEL poll");

    m_spi_sr_val = 0x00U; /* WIP=0, WEL=0 */
    g_flash_dbg_stage = 4U;
    smfi_flash_write_disable_wait();
    sim_record((g_flash_dbg_stage == 8U) && (ITE_SMFI_ECINDAR3 == 0x00U) &&
               (ITE_SMFI_ECINDAR2 == 0x00U),
               "smfi_flash_write_disable_wait completes WIP/WEL polls -> stage 8, AR3/2=0");

    /* Disable Timer 0 mock ISR for the remaining pure MMIO / virtual-flash tests */
    SBIT_TR0 = 0;
    SBIT_EA  = 0;

    /* 6. smfi_set_fbc_mode (bank0:f223): mode 0->00, 1->10, 2->20, 3->30 */
    ITE_SMFI_1031 = 0xc5U;
    smfi_set_fbc_mode(0U);
    ok = (ITE_SMFI_1031 == 0xc5U);
    smfi_set_fbc_mode(1U);
    ok &= (ITE_SMFI_1031 == 0xd5U);
    smfi_set_fbc_mode(2U);
    ok &= (ITE_SMFI_1031 == 0xe5U);
    smfi_set_fbc_mode(3U);
    ok &= (ITE_SMFI_1031 == 0xf5U);
    smfi_set_fbc_mode(4U);
    ok &= (ITE_SMFI_1031 == 0xc5U);
    sim_record(ok, "smfi_set_fbc_mode: mode 0/1/2/3/4 -> bits[5:4] = 00/01/10/11/00");

    /* 7. smfi_set_flash_size_cfg (bank0:f24f): mode 0->04, 1->0c, 2->14, 3->1c */
    smfi_set_flash_size_cfg(0U);
    ok = (ITE_SMFI_1039 == 0x04U);
    smfi_set_flash_size_cfg(1U);
    ok &= (ITE_SMFI_1039 == 0x0cU);
    smfi_set_flash_size_cfg(2U);
    ok &= (ITE_SMFI_1039 == 0x14U);
    smfi_set_flash_size_cfg(3U);
    ok &= (ITE_SMFI_1039 == 0x1cU);
    smfi_set_flash_size_cfg(5U);
    ok &= (ITE_SMFI_1039 == 0x04U);
    sim_record(ok, "smfi_set_flash_size_cfg: mode 0/1/2/3/5 -> 0x04/0x0c/0x14/0x1c/0x04");

    /* 8. ext_flash_parse_fw_header: fallback 0x00100000 -> 0x00200000 & <= entry_count */
    m_tramp_mode = 2U;
    g_ext_flash_hdr_addr = 0x00100000UL;
    g_ext_flash_mem_cfg_addr = 0UL;
    m_vf_hdr_at_1m = 0U;
    m_vf_hdr_at_2m = 1U;
    m_vf_entry_cnt = 2U;
    m_vf_read_cnt  = 0U;
    ok = ext_flash_parse_fw_header(g_ext_flash_hdr_addr);
    sim_record((ok == 1U) && (m_vf_read_cnt == 2U) &&
               (m_vf_read_addrs[0] == 0x00100000UL) && (m_vf_read_addrs[1] == 0x00200000UL) &&
               (g_ext_flash_mem_cfg_addr == 0x00345678UL),
               "ext_flash_parse_fw_header falls back 0x100000->0x200000 & parses entry 2");

    /* Both primary & backup invalid: must terminate after 2 reads (no infinite loop!) */
    m_vf_hdr_at_1m = 0U;
    m_vf_hdr_at_2m = 0U;
    m_vf_read_cnt  = 0U;
    ok = ext_flash_parse_fw_header(g_ext_flash_hdr_addr);
    sim_record((ok == 0U) && (m_vf_read_cnt == 2U) &&
               (m_vf_read_addrs[0] == 0x00100000UL) && (m_vf_read_addrs[1] == 0x00200000UL),
               "ext_flash_parse_fw_header returns 0 after 2 reads when both headers invalid");

    /* Primary valid with entry_count=1: tests idx <= entry_count boundary */
    m_vf_hdr_at_1m = 1U;
    m_vf_entry_cnt = 1U;
    m_vf_read_cnt  = 0U;
    g_ext_flash_mem_cfg_addr = 0UL;
    ok = ext_flash_parse_fw_header(g_ext_flash_hdr_addr);
    sim_record((ok == 1U) && (m_vf_read_cnt == 1U) && (g_ext_flash_mem_cfg_addr == 0x00345678UL),
               "ext_flash_parse_fw_header primary valid & entry_count=1 boundary");

    /* 9. ext_flash_find_mem_cfg & ext_flash_update_board_id */
    m_vf_id_valid = 1U;
    m_vf_hdr_at_1m = 1U;
    m_vf_entry_cnt = 1U;
    m_vf_cfg_bytes[0] = 0x02U; /* method */
    m_vf_cfg_bytes[1] = 0x04U; /* board_id_in_flash */
    m_vf_cfg_bytes[2] = 0xffU; /* warning area */
    ITE_GPIO_GPDRJ = 0x20U;
    g_mem_cfg_found = 0U;
    g_board_id_in_flash = 0U;
    g_board_id_method = 0U;
    ext_flash_find_mem_cfg();
    sim_record(((ITE_GPIO_GPDRJ & 0x20U) == 0U) && (g_mem_cfg_found == 1U) &&
               (g_board_id_in_flash == 0x04U) && (g_board_id_method == 0x02U),
               "ext_flash_find_mem_cfg clears GPDRJ.5 & populates board_id/method/found");

    /* Blank flash (0xff, 0xff) -> writes method=0x02 at +0 and cur_id at +1 */
    m_vf_prog_cnt = 0U; m_prep_cnt = 0U; m_enter_cnt = 0U; m_exit_cnt = 0U;
    g_board_id_dbg_stage = 0U; g_flash_dbg_stage = 0U;
    ext_flash_update_board_id(0x05U, 0xffU, 0xffU);
    sim_record((m_vf_prog_cnt == 2U) &&
               (m_vf_prog_addrs[0] == 0x00345678UL) && (m_vf_prog_vals[0] == 0x02U) &&
               (m_vf_prog_addrs[1] == 0x00345679UL) && (m_vf_prog_vals[1] == 0x05U) &&
               (g_board_id_dbg_stage == 0xe5U) && (g_flash_dbg_stage == 9U) &&
               (m_prep_cnt == 2U) && (m_enter_cnt == 2U) && (m_exit_cnt == 2U),
               "ext_flash_update_board_id(0x05,0xff,0xff) writes 0x02@+0, 0x05@+1, stage=0xe5");

    /* Unexpected flash ID -> writes cur_id at +2 (warning area) */
    m_vf_prog_cnt = 0U;
    ext_flash_update_board_id(0x05U, 0x03U, 0x02U);
    sim_record((m_vf_prog_cnt == 1U) &&
               (m_vf_prog_addrs[0] == 0x0034567aUL) && (m_vf_prog_vals[0] == 0x05U) &&
               (g_board_id_dbg_stage == 0xe7U),
               "ext_flash_update_board_id(0x05,0x03,0x02) writes 0x05@+2, stage=0xe7");

    /* Matching ID -> no program ops */
    m_vf_prog_cnt = 0U;
    ext_flash_update_board_id(0x05U, 0x05U, 0x02U);
    sim_record(m_vf_prog_cnt == 0U, "ext_flash_update_board_id matching ID skips programming");

    /* Missing flash -> sets stage 0xe2 */
    m_vf_id_valid = 0U;
    ext_flash_update_board_id(0x05U, 0xffU, 0xffU);
    sim_record(g_board_id_dbg_stage == 0xe2U,
               "ext_flash_update_board_id missing flash sets stage=0xe2");

    /* 10. smfi_ecind_read_buf: invalid mode guard + 24-bit carry + register restore */
    ITE_SMFI_ECINDAR3 = 0x55U;
    ITE_SMFI_FLHCTRL3 = 0x03U;
    g_ecind_mode = 2U;
    g_ecind_len  = 2U;
    g_ecind_dst_addr = (uint16_t)m_ecind_dst;
    smfi_ecind_read_buf(0x00U, 0xffU, 0xfeU);
    sim_record((ITE_SMFI_ECINDAR3 == 0x55U) && (ITE_SMFI_FLHCTRL3 == 0x03U) && (g_ecind_len == 2U),
               "smfi_ecind_read_buf mode=2 returns early without touching regs");

    g_ecind_mode = 1U;
    g_ecind_len  = 3U;
    g_ecind_dst_addr = (uint16_t)m_ecind_dst;
    ITE_SMFI_ECINDDR = 0x42U;
    smfi_ecind_read_buf(0x00U, 0xffU, 0xfeU);
    sim_record((g_ecind_len == 0U) && (m_ecind_dst[0] == 0x42U) && (m_ecind_dst[2] == 0x42U) &&
               (ITE_SMFI_ECINDAR2 == 0x01U) && (ITE_SMFI_ECINDAR1 == 0x00U) &&
               (ITE_SMFI_ECINDAR0 == 0x00U) &&
               (ITE_SMFI_ECINDAR3 == 0x55U) && (ITE_SMFI_FLHCTRL3 == 0x03U),
               "smfi_ecind_read_buf 24-bit carry 0x00fffe->0x010000 & restores AR3/FLHCTRL3");

    /* 11. smfi_flash_checksum_range & smfi_flash_sum_endpoints (incl. vendor quirks) */
    g_smfi_cmd_mode = 0x4fU;
    g_flash_arg_end  = 0x00000002UL;
    g_flash_arg_mode = 0U;
    m_tramp_mode = 1U;
    ITE_SMFI_ECINDDR = 0x05U;
    smfi_flash_verify_range(0x00000000UL); /* 3 bytes of 0x05 -> sum=15 -> two's comp 0xfff1 */
    sim_record((g_flash_checksum == 0xfff1U) && (g_flash_range_ar3 == 0x40U) &&
               (ITE_SMFI_ECINDAR3 == 0x00U),
               "smfi_flash_verify_range/checksum_range: 3*0x05 -> 0xfff1, quirk AR3->0x9148");

    ITE_SMFI_ECINDDR = 0x12U;
    smfi_flash_sum_endpoints();
    sim_record((g_flash_endpoint_sum == 0x1212U) && (ITE_SMFI_ECINDAR3 == 0x00U),
               "smfi_flash_sum_endpoints packs (end<<8)+start = 0x1212 & clears AR3");

    /* 12. HRAM init, mirror arm/disarm, bus select ext, update wait (non-0x18) & sys init tbl */
    ITE_SMFI_1051 = 0x00U; ITE_SMFI_1020 = 0x00U;
    smfi_hram_window_init();
    sim_record((ITE_SMFI_104f == 0x01U) && (ITE_SMFI_1050 == 0x80U) &&
               (ITE_SMFI_1051 == 0x47U) && ((ITE_SMFI_1020 & 0x04U) != 0U),
               "smfi_hram_window_init configures 104f/1050/1051/1020");

    ITE_GCTRL_SPCTRL2 = 0x00U;
    smfi_ec_mirror_arm();
    ok = (ITE_GPIO_GPCRH3 == 0x00U) && (ITE_GPIO_GPCRH6 == 0x00U) &&
         (ITE_SMFI_1058 == 0x00U) && (ITE_SMFI_103a == 0x10U) && (ITE_SMFI_1036 == 0x10U);
    smfi_ec_mirror_disarm();
    ok &= (ITE_SMFI_1036 == 0x00U) && (ITE_GPIO_GPCRH3 == 0x80U) &&
          (ITE_GPIO_GPCRH6 == 0x80U) && ((ITE_GCTRL_SPCTRL2 & 0x01U) != 0U);
    sim_record(ok, "smfi_ec_mirror_arm/disarm sets GPCRH3..6, 1036/103a/1058 & SPCTRL2.0");

    ITE_SMFI_FLHCTRL3 = 0x00U; ITE_GPIO_GPDRJ = 0x00U; ITE_GPIO_GPDRE = 0x04U;
    smfi_spi_bus_select_ext();
    sim_record((ITE_SMFI_FLHCTRL3 == 0x01U) && (ITE_GPIO_GPDRJ == 0x20U) && (ITE_GPIO_GPDRE == 0x00U),
               "smfi_spi_bus_select_ext sets FLHCTRL3.0, GPDRJ.5, clears GPDRE.2");

    ITE_SMFI_1057 = 0x00U; ITE_INTC_ISR7 = 0x00U; ITE_INTC_IER7 = 0x01U; ITE_SMFI_1058 = 0x00U;
    smfi_spi_flash_update_wait();
    sim_record((ITE_INTC_ISR7 == 0x08U) && (ITE_SMFI_1058 == 0x0fU) && (ITE_INTC_IER7 == 0x09U),
               "smfi_spi_flash_update_wait(1057!=0x18): W1C ISR7=0x08, 1058=0x0f, IER7|=0x08");

    ITE_SMFI_1032 = 0x0fU;
    smfi_sys_reg_init_tbl();
    sim_record((XDATA_REG(uint8_t, 0x1007U) == 0x1fU) &&
               (XDATA_REG(uint8_t, 0x1d05U) == 0x04U) &&
               (ITE_SMFI_1032 == 0x07U),
               "smfi_sys_reg_init_tbl applies 18 ROM init records & clears 1032.3");

    sim_done();
}
"""

# ---------------------------------------------------------------------------
# Unit Test Suite 14: pd.c (RTS54xx I2C transport, command lengths/payloads,
#                     PDO/RDO parsing, max-power product, FW update & version)
# ---------------------------------------------------------------------------

TEST_PD_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Production symbols under test from src/pd.c */
extern void pd_clear_xfer_bufs(void);
extern uint8_t pd_write_trans_protocol(uint8_t port_addr, uint8_t cmd,
                                       __xdata uint8_t *tx_buf, uint8_t len);
extern uint8_t rPDTransProtocol(uint8_t port_addr, uint8_t cmd,
                                __xdata uint8_t *tx_buf, uint8_t len);
extern uint8_t rPDTransProtocol_Alt(uint8_t port_addr, uint8_t cmd,
                                    __xdata uint8_t *tx_buf, uint8_t len);
extern void pd_read_capabilities(uint8_t port_addr);
extern void pd_parse_pdo_list(uint8_t port_addr, uint8_t role_sel);
extern void pd_read_rdo_list(uint8_t port_addr);
extern void pd_set_power_role(uint8_t port_addr, uint8_t role_cmd);
extern void pd_prepare_and_select_switch(void);
extern void pd_parse_src_pdo(uint8_t port_addr);
extern uint8_t pd_trigger_interrupt_slave(void);
extern void pd_ack_rtk_status(uint8_t port_addr);
extern void pd_read_connector_status(uint8_t port_addr);
extern uint8_t pd_read_rtk_status(uint8_t port_addr);
extern void pd_read_ic_status_and_ver(uint8_t port_addr, uint8_t port_idx);
extern void pd_init_port(uint8_t port_addr);
extern void pd_prog_flash_chunk(void);
extern uint8_t pd_fw_update(uint8_t port_addr, uint8_t port_idx, uint8_t is_start);

#define g_i2c_wr_cmd        XDATA_REG(uint8_t, 0x96b8)
#define g_i2c_wr_buf_hi     XDATA_REG(uint8_t, 0x96b9)
#define g_i2c_wr_buf_lo     XDATA_REG(uint8_t, 0x96ba)
#define g_i2c_wr_len        XDATA_REG(uint8_t, 0x96bb)
#define g_i2c_wr_pec_or_cnt XDATA_REG(uint8_t, 0x96bc)

#define MAX_LOG 12U
static volatile __xdata uint8_t  m_w_cnt;
static volatile __xdata uint8_t  m_w_addr[MAX_LOG];
static volatile __xdata uint8_t  m_w_cmd[MAX_LOG];
static volatile __xdata uint8_t  m_w_len[MAX_LOG];
static volatile __xdata uint16_t m_w_buf[MAX_LOG];
static volatile __xdata uint8_t  m_w_b0[MAX_LOG];
static volatile __xdata uint8_t  m_w_b1[MAX_LOG];
static volatile __xdata uint8_t  m_w_b2[MAX_LOG];
static volatile __xdata uint8_t  m_w_b6[MAX_LOG];

static volatile __xdata uint8_t  m_r_cnt;
static volatile __xdata uint8_t  m_ping_status;
static volatile __xdata uint8_t  m_ara_val;
static volatile __xdata uint8_t  m_rx_len;
static volatile __xdata uint8_t  m_rx_data[36];
static volatile __xdata uint8_t  m_fail_on_w_idx; /* 0xff = never fail */

static void spy_reset(void)
{
    uint8_t i;
    m_w_cnt = 0U;
    m_r_cnt = 0U;
    m_ping_status = 0x01U;
    m_ara_val = 0U;
    m_rx_len = 0U;
    m_fail_on_w_idx = 0xffU;
    for (i = 0U; i < 36U; i++) {
        m_rx_data[i] = 0U;
    }
}

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    (void)enable;
    (void)fmt;
}

void busy_wait_nop_loops(uint16_t loops)
{
    (void)loops;
}

uint8_t i2c_master_block_xfer(uint8_t ch, uint8_t mode, uint8_t slave_addr)
{
    uint16_t ptr = ((uint16_t)g_i2c_wr_buf_hi << 8) | g_i2c_wr_buf_lo;
    (void)ch;
    (void)mode;
    if (m_w_cnt < MAX_LOG) {
        uint8_t k = m_w_cnt;
        m_w_addr[k] = slave_addr;
        m_w_cmd[k]  = g_i2c_wr_cmd;
        m_w_len[k]  = g_i2c_wr_len;
        m_w_buf[k]  = ptr;
        m_w_b0[k]   = XDATA_REG(uint8_t, ptr);
        m_w_b1[k]   = XDATA_REG(uint8_t, (uint16_t)(ptr + 1U));
        m_w_b2[k]   = XDATA_REG(uint8_t, (uint16_t)(ptr + 2U));
        m_w_b6[k]   = XDATA_REG(uint8_t, (uint16_t)(ptr + 6U));
    }
    m_w_cnt++;
    return 1U;
}

uint8_t i2c_master_read(uint8_t ch, uint8_t slave_addr, uint8_t *out_val)
{
    (void)ch;
    if (slave_addr == 0x18U) {
        *out_val = m_ara_val;
        return 1U;
    }
    if (m_fail_on_w_idx != 0xffU && (uint8_t)(m_w_cnt - 1U) == m_fail_on_w_idx) {
        *out_val = 0x03U;
        return 1U;
    }
    if (m_ping_status == 0xffU) {
        uint8_t last_cmd = (m_w_cnt > 0U && m_w_cnt <= MAX_LOG) ? m_w_cmd[m_w_cnt - 1U] : 0U;
        if (last_cmd == 0x3aU || last_cmd == 0x08U || last_cmd == 0x09U || last_cmd == 0x0eU) {
            *out_val = (uint8_t)((m_rx_len << 2) | 0x01U);
        } else {
            *out_val = 0x01U;
        }
        return 1U;
    }
    *out_val = m_ping_status;
    return 1U;
}

uint8_t i2c_master_write_read(uint8_t ch, uint8_t proto, uint8_t slave_addr)
{
    uint16_t ptr = ((uint16_t)g_i2c_wr_buf_hi << 8) | g_i2c_wr_buf_lo;
    uint8_t i;
    (void)ch;
    (void)proto;
    (void)slave_addr;
    m_r_cnt++;
    for (i = 0U; i < m_rx_len; i++) {
        XDATA_REG(uint8_t, (uint16_t)(ptr + i)) = m_rx_data[i];
    }
    g_smb_last_rx_cnt = m_rx_len;
    return 1U;
}

void main(void)
{
    uint8_t ret;

    /* 1. pd_read_capabilities / pd_read_rdo_list / pd_read_connector_status len=2 & buf clear */
    spy_reset();
    g_pd_tx_buf[1] = 0xaaU;
    g_pd_rx_buf[0] = 0x55U;
    pd_read_capabilities(0xceU);
    sim_record((m_w_cnt == 1U) && (m_w_cmd[0] == 0x0eU) && (m_w_len[0] == 2U) &&
               (m_w_b0[0] == 0x06U) && (m_w_b1[0] == 0x00U),
               "pd_read_capabilities sends cmd=0x0e, tx={0x06,0x00}, len=2");

    spy_reset();
    g_pd_tx_buf[1] = 0xbbU;
    pd_read_rdo_list(0xceU);
    sim_record((m_w_cnt == 1U) && (m_w_cmd[0] == 0x08U) && (m_w_len[0] == 2U) &&
               (m_w_b0[0] == 0x84U) && (m_w_b1[0] == 0x00U),
               "pd_read_rdo_list sends cmd=0x08, tx={0x84,0x00}, len=2");

    spy_reset();
    g_pd_tx_buf[1] = 0xccU;
    g_pd_rx_buf[0] = 0x77U;
    m_ping_status = 0x02U; /* error -> no 0x80 read, rx_buf must remain cleared */
    g_smb_last_rx_cnt = 0x00U;
    pd_read_connector_status(0xd0U);
    sim_record((m_w_cnt == 1U) && (m_r_cnt == 0U) && (m_w_addr[0] == 0xd0U) &&
               (m_w_cmd[0] == 0x0eU) && (m_w_len[0] == 2U) &&
               (m_w_b0[0] == 0x12U) && (m_w_b1[0] == 0x00U) && (g_pd_rx_buf[0] == 0x00U),
               "pd_read_connector_status clears bufs and sends cmd=0x0e, {0x12,0x00}, len=2");

    /* 2. rPDTransProtocol_Alt: ok returns status>>2; err preserves stale g_smb_last_rx_cnt quirk */
    spy_reset();
    m_ping_status = (uint8_t)((4U << 2) | 0x01U);
    m_rx_len = 4U;
    g_smb_last_rx_cnt = 0x09U;
    ret = rPDTransProtocol_Alt(0xceU, 0x08U, g_pd_tx_buf, 3U);
    sim_record((ret == 4U) && (m_r_cnt == 1U),
               "rPDTransProtocol_Alt returns status>>2 on complete");

    spy_reset();
    m_ping_status = 0x00U;
    g_smb_last_rx_cnt = 0x07U;
    ret = rPDTransProtocol_Alt(0xceU, 0x08U, g_pd_tx_buf, 3U);
    sim_record((ret == 0x07U) && (m_r_cnt == 0U),
               "rPDTransProtocol_Alt preserves stale g_smb_last_rx_cnt on error");

    /* 3. pd_parse_pdo_list forwards role_sel into tx[2] + APDO stock quirks */
    spy_reset();
    m_ping_status = (uint8_t)((4U << 2) | 0x01U);
    m_rx_len = 4U;
    m_rx_data[0] = 0x3cU; /* (0x3c & 0x7f) >> 1 = 0x1e */
    m_rx_data[1] = 0x21U;
    m_rx_data[2] = 0xaaU; /* (0xaa & 0xfe) >> 1 = 0x55 */
    m_rx_data[3] = 0xc1U; /* type=3, bit 0 discarded */
    pd_parse_pdo_list(0xceU, 0x00U);
    sim_record((m_w_b0[0] == 0x83U) && (m_w_b1[0] == 0x00U) && (m_w_b2[0] == 0x00U) &&
               (g_pd_apdo_curr_raw == 0x1eU) && (g_pd_apdo_min_volt_raw == 0x21U) &&
               (g_pd_apdo_max_volt_raw == 0x55U),
               "pd_parse_pdo_list passes role_sel in tx[2] & preserves APDO decoding");

    /* 4. pd_read_rtk_status clears stale rx_buf on failed read; pd_ack_rtk_status clears tx_buf */
    spy_reset();
    g_pd_rx_buf[4] = 0x80U;
    m_ping_status = 0x00U;
    g_smb_last_rx_cnt = 0U;
    ret = pd_read_rtk_status(0xceU);
    sim_record(ret == 0U, "pd_read_rtk_status clears stale rx_buf[4] before read");

    spy_reset();
    m_ping_status = (uint8_t)((6U << 2) | 0x01U);
    m_rx_len = 6U;
    m_rx_data[0] = 0x11U; m_rx_data[1] = 0x22U;
    m_rx_data[2] = 0x33U; m_rx_data[3] = 0x44U;
    m_rx_data[4] = 0x81U;
    ret = pd_read_rtk_status(0xceU);
    sim_record((ret == 1U) && (g_pd_rtk_status_buf[0] == 0x11U) &&
               (g_pd_rtk_status_buf[3] == 0x44U),
               "pd_read_rtk_status caches bytes 0..3 and returns rx[4].7");

    spy_reset();
    g_pd_tx_buf[7] = 0xeeU;
    pd_ack_rtk_status(0xceU);
    sim_record((m_w_cmd[0] == 0x0aU) && (m_w_len[0] == 7U) &&
               (m_w_b0[0] == 0x00U) && (m_w_b2[0] == 0x11U) &&
               (m_w_b6[0] == 0x01U) && (g_pd_tx_buf[7] == 0x00U),
               "pd_ack_rtk_status clears tx_buf and stages cached status bytes len=7");

    /* 5. pd_parse_src_pdo: 16-bit product strictly '>' (not curr >=) + port budgets */
    spy_reset();
    g_pd_p1_extra_94fc = 0U;
    g_pd_p1_extra_94fe = 0U;
    g_pd_pwr_budget_p1 = 0U;
    g_pd_pwr_budget_p2 = 0U;
    g_pd_pwr_budget_sel = 0U;
    /* PDO0: 5V(100) @ 2A(200) -> prod=20000 -> updates max to (200, 100)
     * PDO1: 15V(300) @ 1.5A(150) -> curr 150<200, prod=45000>20000 -> MUST update!
     * PDO2: 9V(180) @ 2.5A(250) -> prod=45000==45000 -> MUST NOT update (strictly >)! */
    m_ping_status = (uint8_t)((12U << 2) | 0x01U);
    m_rx_len = 12U;
    m_rx_data[0] = 0xc8U; m_rx_data[1] = (uint8_t)((100U & 0x3fU) << 2);
    m_rx_data[2] = (uint8_t)((100U >> 6) & 0x0fU); m_rx_data[3] = 0x00U;
    m_rx_data[4] = 0x96U; m_rx_data[5] = (uint8_t)((300U & 0x3fU) << 2);
    m_rx_data[6] = (uint8_t)((300U >> 6) & 0x0fU); m_rx_data[7] = 0x00U;
    m_rx_data[8] = 0xfaU; m_rx_data[9] = (uint8_t)((180U & 0x3fU) << 2);
    m_rx_data[10] = (uint8_t)((180U >> 6) & 0x0fU); m_rx_data[11] = 0x00U;
    pd_parse_src_pdo(0xceU);
    sim_record((g_pd_p1_extra_94fc == 150U) && (g_pd_p1_extra_94fe == 300U),
               "pd_parse_src_pdo tracks max PDO via strictly '>' 16-bit curr*volt product");
    sim_record((g_pd_pwr_budget_p1 == 2500U) && (g_pd_p1_volt_mv == 9000U) &&
               (g_pd_p1_curr_ma == 22U) && (g_pd_pwr_budget_sel == 2500U),
               "pd_parse_src_pdo exports last PDO mA/mV/W into 0x8340..0x8344 & 0x8360");

    /* 6. pd_prepare_and_select_switch: 0.0005f score comparison & role commands */
    spy_reset();
    g_pd_p1_max_curr_raw = 300U; g_pd_p1_max_volt_raw = 400U; /* 60W */
    g_pd_p2_max_curr_raw = 200U; g_pd_p2_max_volt_raw = 200U; /* 20W */
    pd_prepare_and_select_switch();
    sim_record((m_w_cnt == 2U) && (m_w_addr[0] == 0xd0U) && (m_w_b2[0] == 0x50U) &&
               (m_w_addr[1] == 0xceU) && (m_w_b2[1] == 0x53U) &&
               (g_pd_p1_extra_94fc == 300U) && (g_pd_p1_extra_94fe == 400U),
               "pd_prepare_and_select_switch selects PD1 when P1 score > P2 score");

    /* 7. pd_read_ic_status_and_ver: GET_IC_STATUS tx[2]=0x14 (not tx[1]), BE->LE unpack */
    spy_reset();
    m_ping_status = 0xffU;
    m_rx_len = 5U;
    m_rx_data[3] = 0x01U;
    m_rx_data[4] = 0x23U;
    g_pd_fw_ver_p1 = 0U;
    g_pd_fw_ver_p2 = 0U;
    pd_read_ic_status_and_ver(0xceU, 0U);
    sim_record((m_w_cnt == 2U) && (m_w_cmd[0] == 0x01U) &&
               (m_w_b0[0] == 0xdaU) && (m_w_b1[0] == 0x0bU) && (m_w_b2[0] == 0x01U) &&
               (m_w_cmd[1] == 0x3aU) && (m_w_len[1] == 3U) &&
               (m_w_b0[1] == 0x00U) && (m_w_b1[1] == 0x00U) && (m_w_b2[1] == 0x14U) &&
               (g_pd_fw_ver_p1 == 0x0123U) && (g_pd_fw_ver_p2 == 0U),
               "pd_read_ic_status_and_ver sends tx[2]=0x14 & unpacks BE version 0x0123");

    /* 8. pd_fw_update start (is_start=1): GET_IC_STATUS tx[2]=0x14 & flash access enable */
    spy_reset();
    m_ping_status = 0xffU;
    m_rx_len = 16U;
    m_rx_data[0] = 0x01U;  /* flash code */
    m_rx_data[14] = 0x10U; /* bank 1 */
    g_host_evt_suppress_a = 0U;
    ret = pd_fw_update(0xceU, 0U, 1U);
    sim_record((ret == 1U) && (g_host_evt_suppress_a == 1U) && (m_w_cnt == 3U) &&
               (m_w_cmd[1] == 0x3aU) && (m_w_b1[1] == 0x00U) && (m_w_b2[1] == 0x14U) &&
               (m_w_cmd[2] == 0x01U) && (m_w_len[2] == 3U) && (m_w_b2[2] == 0x03U) &&
               (g_pd_fw_code_type == 1U) && (g_pd_fw_bank_id == 1U) &&
               (g_pd_fw_target_addr == 0xceU),
               "pd_fw_update(start) sends GET_IC_STATUS tx[2]=0x14 & flash enable 0xda 0x0b 0x03");

    /* 9. pd_prog_flash_chunk: bank-dependent cmd & raw XDATA payload &rx[2] len=dlen+3 */
    spy_reset();
    g_pd_fw_rx_buf[0] = 0x84U;
    g_pd_fw_rx_buf[2] = 0x12U;
    g_pd_fw_rx_buf[3] = 0x34U;
    g_pd_fw_rx_buf[4] = 0x08U;
    g_pd_fw_rx_buf[5] = 0xaaU;
    g_pd_fw_bank_id = 1U;
    pd_prog_flash_chunk();
    sim_record((m_w_cnt == 1U) && (m_w_cmd[0] == 0x04U) && (m_w_len[0] == 11U) &&
               (m_w_buf[0] == 0x8902U) && (m_w_b0[0] == 0x12U) && (m_w_b1[0] == 0x34U),
               "pd_prog_flash_chunk bank1 cmd=0x04 stages &g_pd_fw_rx_buf[2] len=dlen+3");

    spy_reset();
    g_pd_fw_rx_buf[0] = 0x06U;
    g_pd_fw_bank_id = 0U;
    pd_prog_flash_chunk();
    sim_record((m_w_cnt == 1U) && (m_w_cmd[0] == 0x14U),
               "pd_prog_flash_chunk bank0 non-0x04 selects cmd=0x14");

    /* 10. pd_fw_update stop (is_start=0): flash-disable (0x01, da 0b 01, len 3),
     *     ISP validate (0x16, 01, len 1), reboot-bank (0x05, da 0b 01, len 3),
     *     post-reboot GET_IC_STATUS (0x3a, 00 00 14, len 3), and version refresh */
    spy_reset();
    m_ping_status = 0xffU;
    m_rx_len = 16U;
    m_rx_data[3] = 0x04U;
    m_rx_data[4] = 0x56U;
    m_rx_data[14] = 0x00U;
    ret = pd_fw_update(0xd0U, 1U, 0U);
    sim_record((ret == 1U) && (g_host_evt_suppress_b == 2U) && (m_w_cnt == 6U) &&
               (m_w_cmd[0] == 0x01U) && (m_w_len[0] == 3U) &&
               (m_w_b0[0] == 0xdaU) && (m_w_b1[0] == 0x0bU) && (m_w_b2[0] == 0x01U) &&
               (m_w_cmd[1] == 0x16U) && (m_w_len[1] == 1U) && (m_w_b0[1] == 0x01U) &&
               (m_w_cmd[2] == 0x05U) && (m_w_len[2] == 3U) &&
               (m_w_b0[2] == 0xdaU) && (m_w_b1[2] == 0x0bU) && (m_w_b2[2] == 0x01U) &&
               (m_w_cmd[3] == 0x3aU) && (m_w_len[3] == 3U) &&
               (m_w_b1[3] == 0x00U) && (m_w_b2[3] == 0x14U) &&
               (g_pd_fw_ver_p2 == 0x0456U),
               "pd_fw_update(stop) sends flash-dis/isp-val/reset-bank(len3)/ic-status(tx2=0x14)");

    /* 11. pd_fw_update failure path sets suppress flag=3 and returns 0 */
    spy_reset();
    m_fail_on_w_idx = 2U; /* fail reboot-at-another-bank */
    ret = pd_fw_update(0xd0U, 1U, 0U);
    sim_record((ret == 0U) && (g_host_evt_suppress_b == 3U),
               "pd_fw_update failure path sets suppress=3 and returns 0");

    /* 12. pd_init_port enters status/ack unconditionally even if port_addr==0 && ARA==0 */
    spy_reset();
    m_ara_val = 0U;
    pd_init_port(0x00U);
    sim_record((m_w_cnt == 5U) && (m_w_cmd[0] == 0x09U) && (m_w_cmd[1] == 0x0aU),
               "pd_init_port runs status/ack block when port_addr==0 && ARA==0");

    sim_done();
}
"""

# ---------------------------------------------------------------------------
# Unit Test Suite 15: greenpak.c + ec_misc.c
# ---------------------------------------------------------------------------

TEST_GREENPAK_EC_MISC_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* --- Functions under test: src/greenpak.c --- */
extern void greenpak_delay_ticks(uint8_t ticks);
extern uint8_t greenpak_verify_regs(uint8_t slave_idx, uint8_t sub_addr,
                                    const __code uint8_t *expected);
extern void rGreenPakChip(uint8_t addr, uint8_t ch);
extern uint8_t greenpak_erase_nvm(uint8_t slave_idx);
extern void wGreenPakChip(uint8_t addr, uint8_t ch, const __code uint8_t *image);
extern uint8_t greenpak_is_need_update_fw(uint8_t addr, uint8_t ch,
                                          const __code uint8_t *cfg_blob);
extern uint8_t greenpak_get_version(uint8_t addr, uint8_t ch);
extern void greenpak_update(void);

/* --- Functions under test: src/ec_misc.c --- */
extern void ec_ram_zero_init(void);
extern uint8_t ec_state_table_lookup(void);
extern void ec_hw_iram_init(void);
extern void ec_flag_iram_clear(void);
extern void early_boot_state_init(void);
extern uint8_t ec_any_flag_active(void);
extern void ec_state_flag_tick(void);
extern void ec_mode_set_slot(uint8_t slot, uint8_t value);
extern uint8_t ec_mode_get_slot(uint8_t slot);
extern void spi_rom_call_tramp(uint8_t op);
extern void spi_flash_select_rom_handler(void);
extern uint8_t flash_backup_read_byte(uint8_t bank, uint8_t mid, uint8_t low);
extern uint8_t flash_backup_erase_sector(uint8_t bank, uint8_t mid, uint8_t low);
extern void flash_backup_write_byte(uint8_t bank, uint8_t mid, uint8_t low, uint8_t val);

SFR_AT(SFR_TCON, 0x88);
SFR_AT(SFR_TMOD, 0x89);
SFR_AT(SFR_TL0,  0x8a);
SFR_AT(SFR_TH0,  0x8c);
SFR_AT(SFR_IE,   0xa8);
SBIT_AT(SBIT_TR0, 0x8c);
SBIT_AT(SBIT_TF0, 0x8d);
SBIT_AT(SBIT_ET1, 0xab);
SBIT_AT(SBIT_EA,  0xaf);

/* --- Shared SMBus ext buffer pointers referenced by src/greenpak.c --- */
__xdata uint16_t g_smb_ext_buf_96b4;
__xdata uint16_t g_smb_ext_buf_96af;

/* --- Test 272-byte (16 x 17) GreenPAK NVM image in CODE space --- */
static const __code uint8_t s_test_gp_img[272] = {
    0x00U, 0x11U, 0x12U, 0x13U, 0x14U, 0x15U, 0x16U, 0x17U, 0x18U, 0x19U, 0x1aU, 0x1bU, 0x1cU, 0x1dU, 0x1eU, 0x1fU, 0x20U,
    0x10U, 0x21U, 0x22U, 0x23U, 0x24U, 0x25U, 0x26U, 0x27U, 0x28U, 0x29U, 0x2aU, 0x2bU, 0x2cU, 0x2dU, 0x2eU, 0x2fU, 0x30U,
    0x20U, 0x31U, 0x32U, 0x33U, 0x34U, 0x35U, 0x36U, 0x37U, 0x38U, 0x39U, 0x3aU, 0x3bU, 0x3cU, 0x3dU, 0x3eU, 0x3fU, 0x40U,
    0x30U, 0x41U, 0x42U, 0x43U, 0x44U, 0x45U, 0x46U, 0x47U, 0x48U, 0x49U, 0x4aU, 0x4bU, 0x4cU, 0x4dU, 0x4eU, 0x4fU, 0x50U,
    0x40U, 0x51U, 0x52U, 0x53U, 0x54U, 0x55U, 0x56U, 0x57U, 0x58U, 0x59U, 0x5aU, 0x5bU, 0x5cU, 0x5dU, 0x5eU, 0x5fU, 0x60U,
    0x50U, 0x61U, 0x62U, 0x63U, 0x64U, 0x65U, 0x66U, 0x67U, 0x68U, 0x69U, 0x6aU, 0x6bU, 0x6cU, 0x6dU, 0x6eU, 0x6fU, 0x70U,
    0x60U, 0x71U, 0x72U, 0x73U, 0x74U, 0x75U, 0x76U, 0x77U, 0x78U, 0x79U, 0x7aU, 0x7bU, 0x7cU, 0x7dU, 0x7eU, 0x7fU, 0x80U,
    0x70U, 0x81U, 0x82U, 0x83U, 0x84U, 0x85U, 0x86U, 0x87U, 0x88U, 0x89U, 0x8aU, 0x8bU, 0x8cU, 0x8dU, 0x8eU, 0x8fU, 0x90U,
    0x80U, 0x91U, 0x92U, 0x93U, 0x94U, 0x95U, 0x96U, 0x97U, 0x98U, 0x99U, 0x9aU, 0x9bU, 0x9cU, 0x9dU, 0x9eU, 0x9fU, 0xa0U,
    0x90U, 0xa1U, 0xa2U, 0xa3U, 0xa4U, 0xa5U, 0xa6U, 0xa7U, 0xa8U, 0xa9U, 0xaaU, 0xabU, 0xacU, 0xadU, 0xaeU, 0xafU, 0xb0U,
    0xa0U, 0xb1U, 0xb2U, 0xb3U, 0xb4U, 0xb5U, 0xb6U, 0xb7U, 0xb8U, 0xb9U, 0xbaU, 0xbbU, 0xbcU, 0xbdU, 0xbeU, 0xbfU, 0xc0U,
    0xb0U, 0xc1U, 0xc2U, 0xc3U, 0xc4U, 0xc5U, 0xc6U, 0xc7U, 0xc8U, 0xc9U, 0xcaU, 0xcbU, 0xccU, 0xcdU, 0xceU, 0xcfU, 0xd0U,
    0xc0U, 0xd1U, 0xd2U, 0xd3U, 0xd4U, 0xd5U, 0xd6U, 0xd7U, 0xd8U, 0xd9U, 0xdaU, 0xdbU, 0x42U, 0xddU, 0xdeU, 0xdfU, 0xe0U,
    0xd0U, 0xe1U, 0xe2U, 0xe3U, 0xe4U, 0xe5U, 0xe6U, 0xe7U, 0xe8U, 0xe9U, 0xeaU, 0xebU, 0xecU, 0xedU, 0xeeU, 0xefU, 0xf0U,
    0xe0U, 0xf1U, 0xf2U, 0xf3U, 0xf4U, 0xf5U, 0xf6U, 0xf7U, 0xf8U, 0xf9U, 0xfaU, 0xfbU, 0xfcU, 0xfdU, 0xfeU, 0xffU, 0x01U,
    0xf0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xa5U
};

/* --- Spy state --- */
static __xdata uint16_t m_log_cnt;
static __xdata uint16_t m_rren_cnt;
static __xdata uint8_t  m_rren_mismatch_reg;
static __xdata uint8_t  m_rren_fail_reg;
static __xdata uint8_t  m_wren_cnt;
static __xdata uint8_t  m_wren_fail_idx;
static __xdata uint8_t  m_wren_regs[16];
static __xdata uint8_t  m_wren_vals[16];
static __xdata uint8_t  m_wren_ok;

static __xdata uint8_t  m_blk_rd_cnt;
static __xdata uint8_t  m_blk_rd_fail_idx;
static __xdata uint8_t  m_blk_rd_ch;
static __xdata uint8_t  m_blk_rd_addr;
static __xdata uint8_t  m_blk_rd_regs[16];
static __xdata uint8_t  m_blk_rd_len;
static __xdata uint16_t m_blk_rd_ptr;
static __xdata uint8_t  m_blk_rd_ver_fill;
static __xdata uint8_t  m_blk_rd_b0_pre;
static __xdata uint8_t  m_blk_rd_b1_pre;
static __xdata uint8_t  m_blk_rd_b2_pre;

static __xdata uint8_t  m_blk_wr_cnt;
static __xdata uint8_t  m_blk_wr_fail_idx;
static __xdata uint8_t  m_blk_wr_ch;
static __xdata uint8_t  m_blk_wr_addr;
static __xdata uint8_t  m_blk_wr_len;
static __xdata uint16_t m_blk_wr_ptr;
static __xdata uint8_t  m_blk_wr_hdrs[16];
static __xdata uint8_t  m_blk_wr_d0[16];

static __xdata uint16_t m_probe_ret;

static __xdata uint8_t  m_spi_op_cnt;
static __xdata uint8_t  m_spi_ops[8];
static __xdata uint8_t  m_spi_ea_during[8];
static __xdata uint8_t  m_spi_cmd_snap;
static __xdata uint8_t  m_spi_hi_snap;
static __xdata uint8_t  m_spi_mid_snap;
static __xdata uint8_t  m_spi_lo_snap;
static __xdata uint8_t  m_spi_data_snap;

static void spy_reset(void)
{
    m_log_cnt = 0U;
    m_rren_cnt = 0U;
    m_rren_mismatch_reg = 0xffU;
    m_rren_fail_reg = 0xffU;
    m_wren_cnt = 0U;
    m_wren_fail_idx = 0xffU;
    m_wren_ok = 1U;
    m_blk_rd_cnt = 0U;
    m_blk_rd_fail_idx = 0xffU;
    m_blk_rd_ch = 0U;
    m_blk_rd_addr = 0U;
    m_blk_rd_len = 0U;
    m_blk_rd_ptr = 0U;
    m_blk_rd_ver_fill = 0x42U;
    m_blk_wr_cnt = 0U;
    m_blk_wr_fail_idx = 0xffU;
    m_blk_wr_ch = 0U;
    m_blk_wr_addr = 0U;
    m_blk_wr_len = 0U;
    m_blk_wr_ptr = 0U;
    m_probe_ret = 0x0100U;
    m_spi_op_cnt = 0U;
    m_spi_cmd_snap = 0U;
    m_spi_hi_snap = 0U;
    m_spi_mid_snap = 0U;
    m_spi_lo_snap = 0U;
    m_spi_data_snap = 0U;
}

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    (void)enable;
    (void)fmt;
    m_log_cnt++;
}

uint8_t rRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t *out_val)
{
    uint16_t idx;
    (void)slave_idx;
    (void)sub_addr;
    m_rren_cnt++;
    if (reg == m_rren_fail_reg) {
        return 0U; /* leave *out_val untouched, matching real rRenByte */
    }
    idx = (uint16_t)reg + ((uint16_t)reg >> 4) + 1U;
    *out_val = s_test_gp_img[idx];
    if (reg == m_rren_mismatch_reg) {
        *out_val ^= 0xffU;
    }
    return 1U;
}

uint8_t wRenByte(uint8_t slave_idx, uint8_t sub_addr, uint8_t reg, uint8_t val)
{
    uint8_t idx = m_wren_cnt;
    if ((slave_idx != 0x03U) || (sub_addr != 0x00U)) {
        m_wren_ok = 0U;
    }
    if (idx < 16U) {
        m_wren_regs[idx] = reg;
        m_wren_vals[idx] = val;
    }
    m_wren_cnt++;
    return (idx == m_wren_fail_idx) ? 0U : 1U;
}

uint16_t i2c_check_slave_addr(void)
{
    return m_probe_ret;
}

uint8_t smbus_block_read_ch(uint8_t ch, uint8_t addr, uint8_t reg, uint8_t len)
{
    uint8_t idx = m_blk_rd_cnt;
    __xdata uint8_t *rx = (__xdata uint8_t *)g_smb_ext_buf_96af;
    if (idx == 0U) {
        m_blk_rd_b0_pre = rx[0];
        m_blk_rd_b1_pre = rx[1];
        m_blk_rd_b2_pre = rx[2];
    }
    m_blk_rd_ch = ch;
    m_blk_rd_addr = addr;
    m_blk_rd_len = len;
    m_blk_rd_ptr = g_smb_ext_buf_96af;
    if (idx < 16U) {
        m_blk_rd_regs[idx] = reg;
    }
    m_blk_rd_cnt++;
    if (idx == m_blk_rd_fail_idx) {
        return 0U;
    }
    rx[0x0b] = m_blk_rd_ver_fill;
    return 1U;
}

uint8_t smbus_block_write_ch(uint8_t ch, uint8_t addr, uint8_t len)
{
    uint8_t idx = m_blk_wr_cnt;
    __xdata uint8_t *tx = (__xdata uint8_t *)g_smb_ext_buf_96b4;
    m_blk_wr_ch = ch;
    m_blk_wr_addr = addr;
    m_blk_wr_len = len;
    m_blk_wr_ptr = g_smb_ext_buf_96b4;
    if (idx < 16U) {
        m_blk_wr_hdrs[idx] = tx[0];
        m_blk_wr_d0[idx] = tx[1];
    }
    m_blk_wr_cnt++;
    return (idx == m_blk_wr_fail_idx) ? 0U : 1U;
}

void kbc_subsystem_init_987c(void) {}
void smfi_sys_reg_init_tbl(void) {}
void ec_warm_boot_entry(void) {}

void smfi_rom_op_dispatch(uint8_t op)
{
    uint8_t idx = m_spi_op_cnt;
    if (idx < 8U) {
        m_spi_ops[idx] = op;
        m_spi_ea_during[idx] = SBIT_EA ? 1U : 0U;
    }
    if (op == SPI_OP_ERASE_ADDR) {
        m_spi_cmd_snap = XDATA_REG(uint8_t, 0x0098);
        m_spi_hi_snap  = XDATA_REG(uint8_t, 0x0095);
        m_spi_mid_snap = XDATA_REG(uint8_t, 0x0096);
        m_spi_lo_snap  = XDATA_REG(uint8_t, 0x0097);
    } else if (op == SPI_OP_INT_PROG_BYTE) {
        m_spi_data_snap = XDATA_REG(uint8_t, 0x8200);
        m_spi_hi_snap   = XDATA_REG(uint8_t, 0x0095);
        m_spi_mid_snap  = XDATA_REG(uint8_t, 0x0096);
        m_spi_lo_snap   = XDATA_REG(uint8_t, 0x0097);
    }
    m_spi_op_cnt++;
}

void main(void)
{
    uint8_t r;
    uint16_t cyc;
    uint8_t ea_after;
    uint8_t et1_after;

    /* 1. greenpak_delay_ticks: TH1=0xfd/TL1=0x00 (~768 cyc/tick) + restores EA & ET1 */
    SFR_IE = 0x00U;
    SFR_TCON = 0x00U;
    SFR_TMOD = 0x11U;
    SFR_TH0 = 0x00U;
    SFR_TL0 = 0x00U;
    SBIT_TR0 = 1;
    greenpak_delay_ticks(2U);
    SBIT_TR0 = 0;
    ea_after = SBIT_EA ? 1U : 0U;
    et1_after = SBIT_ET1 ? 1U : 0U;
    SFR_IE = 0x00U;
    cyc = ((uint16_t)SFR_TH0 << 8) | SFR_TL0;
    sim_record((cyc >= 1500U) && (cyc <= 1800U) && (ea_after == 1U) && (et1_after == 1U),
               "greenpak_delay_ticks(2): ~1536 cyc (TH1=0xfd,TL1=0x00) and restores EA=1, ET1=1");

    /* 2. greenpak_verify_regs: full 240-byte pass using offset + (offset>>4) + 1 */
    spy_reset();
    r = greenpak_verify_regs(1U, 0U, s_test_gp_img);
    sim_record((r == 1U) && (m_rren_cnt == 240U) && (m_log_cnt == 0U),
               "greenpak_verify_regs: 240-byte match skips 17-byte row headers");

    /* 3. greenpak_verify_regs: mismatch at row-1 start (reg 16 -> table[18]) */
    spy_reset();
    m_rren_mismatch_reg = 16U;
    r = greenpak_verify_regs(1U, 0U, s_test_gp_img);
    sim_record((r == 0U) && (m_rren_cnt == 17U) && (m_log_cnt == 1U),
               "greenpak_verify_regs: detects mismatch at reg 16 (table idx 18)");

    /* 4. greenpak_verify_regs: vendor quirk #32 failed rRenByte leaves stale actual */
    spy_reset();
    m_rren_fail_reg = 1U; /* actual retains reg 0 value (0x11) != table[2] (0x12) */
    r = greenpak_verify_regs(1U, 0U, s_test_gp_img);
    sim_record((r == 0U) && (m_rren_cnt == 2U) && (m_log_cnt == 1U),
               "greenpak_verify_regs: failed rRenByte compares stale actual (quirk #32)");

    /* 5. rGreenPakChip: slave_addr = ((addr<<4)&0xf0)|(ch<<1) = 0x14, clears only 2 bytes (#31) */
    spy_reset();
    XDATA_REG(uint8_t, 0x9462) = 0xaaU;
    XDATA_REG(uint8_t, 0x9463) = 0xbbU;
    XDATA_REG(uint8_t, 0x9464) = 0xccU;
    rGreenPakChip(0x01U, 0x02U);
    sim_record((m_blk_rd_cnt == 16U) && (m_blk_rd_ch == 5U) && (m_blk_rd_addr == 0x14U) &&
               (m_blk_rd_len == 16U) && (m_blk_rd_ptr == 0x9462U) &&
               (m_blk_rd_regs[0] == 0x00U) && (m_blk_rd_regs[15] == 0xf0U) &&
               (m_blk_rd_b0_pre == 0x00U) && (m_blk_rd_b1_pre == 0x00U) &&
               (m_blk_rd_b2_pre == 0xccU),
               "rGreenPakChip(1,2): addr=0x14, 16 pages 0x00..0xf0, clears only [0..1] (quirk #31)");

    /* 6. rGreenPakChip: early exit on read error */
    spy_reset();
    m_blk_rd_fail_idx = 3U;
    rGreenPakChip(0x05U, 0x02U);
    sim_record((m_blk_rd_cnt == 4U) && (m_blk_rd_addr == 0x54U),
               "rGreenPakChip(5,2): addr=0x54, aborts on page 3 read failure");

    /* 7. greenpak_erase_nvm: 15 pages 0x80..0x8e via reg 0xe3, plus early failure */
    spy_reset();
    r = greenpak_erase_nvm(0x03U);
    SFR_IE = 0x00U;
    sim_record((r == 1U) && (m_wren_cnt == 15U) && (m_wren_ok == 1U) &&
               (m_wren_regs[0] == 0xe3U) && (m_wren_vals[0] == 0x80U) &&
               (m_wren_regs[14] == 0xe3U) && (m_wren_vals[14] == 0x8eU),
               "greenpak_erase_nvm: writes 0x80..0x8e to reg 0xe3 across 15 pages");

    spy_reset();
    m_wren_fail_idx = 4U;
    r = greenpak_erase_nvm(0x03U);
    SFR_IE = 0x00U;
    sim_record((r == 0U) && (m_wren_cnt == 5U),
               "greenpak_erase_nvm: aborts and returns 0 on page 4 write failure");

    /* 8. wGreenPakChip: 15 pages x 17B at slave_addr=0x14, plus early failure */
    spy_reset();
    wGreenPakChip(0x01U, 0x02U, s_test_gp_img);
    SFR_IE = 0x00U;
    sim_record((m_blk_wr_cnt == 15U) && (m_blk_wr_ch == 5U) && (m_blk_wr_addr == 0x14U) &&
               (m_blk_wr_len == 17U) && (m_blk_wr_ptr == 0x9451U) &&
               (m_blk_wr_hdrs[0] == 0x00U) && (m_blk_wr_d0[0] == 0x11U) &&
               (m_blk_wr_hdrs[14] == 0xe0U) && (m_blk_wr_d0[14] == 0xf1U),
               "wGreenPakChip(1,2): writes 15 x 17B pages to addr=0x14 from tx_buf 0x9451");

    spy_reset();
    m_blk_wr_fail_idx = 2U;
    wGreenPakChip(0x01U, 0x02U, s_test_gp_img);
    SFR_IE = 0x00U;
    sim_record((m_blk_wr_cnt == 3U),
               "wGreenPakChip: aborts on page 2 write failure");

    /* 9. greenpak_is_need_update_fw, greenpak_get_version & greenpak_update */
    spy_reset();
    m_blk_rd_ver_fill = 0x42U; /* matches s_test_gp_img[0xd8] == 0x42 */
    r = greenpak_is_need_update_fw(0x01U, 0x02U, s_test_gp_img);
    sim_record((r == 0U) && (m_blk_rd_addr == 0x14U) && (m_blk_rd_regs[0] == 0xc0U),
               "greenpak_is_need_update_fw: returns 0 when IC version == cfg[0xd8]");

    spy_reset();
    m_blk_rd_ver_fill = 0x99U;
    r = greenpak_is_need_update_fw(0x01U, 0x02U, s_test_gp_img);
    sim_record((r == 1U),
               "greenpak_is_need_update_fw: returns 1 when IC version != cfg[0xd8]");

    spy_reset();
    m_blk_rd_fail_idx = 0U;
    r = greenpak_is_need_update_fw(0x01U, 0x02U, s_test_gp_img);
    sim_record((r == 0U) && (m_log_cnt == 1U),
               "greenpak_is_need_update_fw: returns 0 on I2C read failure");

    spy_reset();
    XDATA_REG(uint8_t, 0x9386) = 0xeeU;
    m_probe_ret = 0x0100U;
    greenpak_update();
    sim_record((XDATA_REG(uint8_t, 0x9386) == 0xeeU) && (m_blk_rd_cnt == 0U),
               "greenpak_update: probe 0x0100 terminates without touching version cache");

    spy_reset();
    m_probe_ret = 0x0003U;
    m_blk_rd_ver_fill = 0x57U;
    greenpak_update();
    sim_record((XDATA_REG(uint8_t, 0x9386) == 0x57U) && (m_blk_rd_addr == 0x34U),
               "greenpak_update: probe 0x0003 reads addr=0x34 and caches version 0x57");

    /* 10. ec_mode_set_slot: Keil switch cases 0x01/0x02/0x09/0x0a/0x0b + 0x91ee trigger */
    XDATA_REG(uint8_t, 0x9202) = 0x00U;
    XDATA_REG(uint8_t, 0x9203) = 0x00U;
    XDATA_REG(uint8_t, 0x9204) = 0x00U;
    XDATA_REG(uint8_t, 0x9205) = 0x00U;
    XDATA_REG(uint8_t, 0x9206) = 0x00U;
    g_main_loop_flag_91ee = 0U;
    ec_mode_set_slot(0U, 0x01U);
    ec_mode_set_slot(1U, 0xaaU);
    r = g_main_loop_flag_91ee;
    ec_mode_set_slot(2U, 0xbbU);
    ec_mode_set_slot(3U, 0xccU); /* out of bounds for mode 1 */
    sim_record((XDATA_REG(uint8_t, 0x916d) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x9202) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x9203) == 0xaaU) &&
               (XDATA_REG(uint8_t, 0x9204) == 0xbbU) &&
               (XDATA_REG(uint8_t, 0x9205) == 0x00U) &&
               (r == 0U) && (g_main_loop_flag_91ee == 1U),
               "ec_mode_set_slot(mode 0x01): writes [0..2], sets 0x91ee on slot 2, ignores slot 3");

    g_main_loop_flag_91ee = 0U;
    ec_mode_set_slot(0U, 0x02U);
    ec_mode_set_slot(1U, 0x11U);
    ec_mode_set_slot(2U, 0x22U);
    r = g_main_loop_flag_91ee;
    ec_mode_set_slot(3U, 0x33U);
    ec_mode_set_slot(4U, 0x44U);
    sim_record((XDATA_REG(uint8_t, 0x9202) == 0x02U) &&
               (XDATA_REG(uint8_t, 0x9205) == 0x33U) &&
               (XDATA_REG(uint8_t, 0x9206) == 0x00U) &&
               (r == 0U) && (g_main_loop_flag_91ee == 1U),
               "ec_mode_set_slot(mode 0x02): writes [0..3], sets 0x91ee on slot 3, ignores slot 4");

    g_main_loop_flag_91ee = 0U;
    XDATA_REG(uint8_t, 0x9204) = 0x00U;
    ec_mode_set_slot(0U, 0x09U);
    ec_mode_set_slot(1U, 0x91U);
    ec_mode_set_slot(2U, 0x92U);
    sim_record((XDATA_REG(uint8_t, 0x9202) == 0x09U) &&
               (XDATA_REG(uint8_t, 0x9203) == 0x91U) &&
               (XDATA_REG(uint8_t, 0x9204) == 0x00U) &&
               (g_main_loop_flag_91ee == 1U),
               "ec_mode_set_slot(mode 0x09): writes [0..1], sets 0x91ee on slot 1, ignores slot 2");

    g_main_loop_flag_91ee = 0U;
    XDATA_REG(uint8_t, 0x9203) = 0x00U;
    XDATA_REG(uint8_t, 0x9204) = 0x00U;
    ec_mode_set_slot(0U, 0x0aU);
    ec_mode_set_slot(1U, 0xa1U);
    r = g_main_loop_flag_91ee;
    ec_mode_set_slot(2U, 0xa2U);
    sim_record((XDATA_REG(uint8_t, 0x9202) == 0x0aU) &&
               (XDATA_REG(uint8_t, 0x9203) == 0xa1U) &&
               (XDATA_REG(uint8_t, 0x9204) == 0xa2U) &&
               (r == 0U) && (g_main_loop_flag_91ee == 1U),
               "ec_mode_set_slot(mode 0x0a): writes [0..2], sets 0x91ee on slot 2");

    g_main_loop_flag_91ee = 0U;
    XDATA_REG(uint8_t, 0x9202) = 0x77U;
    XDATA_REG(uint8_t, 0x9203) = 0x88U;
    XDATA_REG(uint8_t, 0x9186) = 0x00U;
    XDATA_REG(uint8_t, 0x9187) = 0x00U;
    XDATA_REG(uint8_t, 0x9188) = 0x00U;
    ec_mode_set_slot(0U, 0x0bU);
    ec_mode_set_slot(1U, 0xb1U);
    ec_mode_set_slot(2U, 0xb2U);
    ec_mode_set_slot(3U, 0xb3U);
    sim_record((XDATA_REG(uint8_t, 0x9202) == 0x77U) &&
               (XDATA_REG(uint8_t, 0x9203) == 0x88U) &&
               (XDATA_REG(uint8_t, 0x9186) == 0xb1U) &&
               (XDATA_REG(uint8_t, 0x9187) == 0xb2U) &&
               (XDATA_REG(uint8_t, 0x9188) == 0x00U) &&
               (g_main_loop_flag_91ee == 0U),
               "ec_mode_set_slot(mode 0x0b): writes 0x9186..0x9187 (not 0x9202+), no 0x91ee");

    /* Mode 0x05/0x07/0x08/0x0d must NOT write 0x9202+ on slot != 0 */
    XDATA_REG(uint8_t, 0x9203) = 0x55U;
    ec_mode_set_slot(0U, 0x05U);
    ec_mode_set_slot(1U, 0xffU);
    ec_mode_set_slot(0U, 0x07U);
    ec_mode_set_slot(1U, 0xffU);
    sim_record((XDATA_REG(uint8_t, 0x9203) == 0x55U),
               "ec_mode_set_slot(mode 0x05/0x07): ignores slot != 0 (fixed Keil switch)");

    /* 11. ec_mode_get_slot across all 5 read modes + default */
    XDATA_REG(uint8_t, 0x916a + 1U) = 0xd1U;
    XDATA_REG(uint8_t, 0x9192) = 0x55U;
    XDATA_REG(uint8_t, 0x916e + 2U) = 0x72U;
    XDATA_REG(uint8_t, 0x917a + 1U) = 0x81U;
    XDATA_REG(uint8_t, 0x916d) = 0x0dU;
    r = ec_mode_get_slot(1U);
    XDATA_REG(uint8_t, 0x916d) = 0x05U;
    ea_after = ec_mode_get_slot(0U);
    et1_after = ec_mode_get_slot(0U); /* cleared on first read */
    XDATA_REG(uint8_t, 0x916d) = 0x0bU;
    sim_record((r == 0xd1U) && (ea_after == 0x55U) && (et1_after == 0x00U) &&
               (ec_mode_get_slot(0U) == 0xb1U) && (ec_mode_get_slot(1U) == 0xb2U),
               "ec_mode_get_slot: reads 0x0d/0x05(clear-on-read)/0x0b tables");

    /* 12. ec_state_flag_tick: normal 3-tick debounce + 0xff wrap-around edge case */
    g_pwr_init_mask_19 = 0x30U; /* bits 5 & 4 set */
    XDATA_REG(uint8_t, 0x913e) = 2U;
    ec_state_flag_tick(); /* bit 5 clears cnt->0, then 0->1, bit 4 stays set */
    sim_record((g_pwr_init_mask_19 == 0x10U) && (XDATA_REG(uint8_t, 0x913e) == 1U),
               "ec_state_flag_tick: bit 5 resets counter before increment");

    ec_state_flag_tick(); /* 1->2, bit 4 stays */
    r = g_pwr_init_mask_19;
    ec_state_flag_tick(); /* prev==2 >= 2: resets cnt->0 and clears bit 4 */
    sim_record((r == 0x10U) && (g_pwr_init_mask_19 == 0x00U) &&
               (XDATA_REG(uint8_t, 0x913e) == 0U),
               "ec_state_flag_tick: clears bit 4 on 3rd tick (prev==2)");

    g_pwr_init_mask_19 = 0x10U;
    XDATA_REG(uint8_t, 0x913e) = 0xffU;
    ec_state_flag_tick(); /* prev==0xff >= 2: must still reset cnt->0 and clear bit 4 */
    sim_record((g_pwr_init_mask_19 == 0x00U) && (XDATA_REG(uint8_t, 0x913e) == 0U),
               "ec_state_flag_tick: prev==0xff still triggers clear (post-inc match)");

    /* 13. ec_state_table_lookup, ec_ram_zero_init, ec_any_flag_active, early_boot_state_init */
    g_ec_state_reg = 0xc2U; /* top bits 0xc0 + idx 0x02 */
    r = ec_state_table_lookup();
    sim_record((r == 0xabU) && (g_ec_state_reg == 0xc9U) &&
               (XDATA_REG(uint8_t, 0x9104) == 0x09U),
               "ec_state_table_lookup(0xc2): returns 0xab, preserves 0xc0, sets low nibble 0x09");

    XDATA_REG(uint8_t, 0x0000) = 0x5aU;
    XDATA_REG(uint8_t, 0x00ff) = 0xa5U;
    XDATA_REG(uint8_t, 0x0100) = 0x33U;
    XDATA_REG(uint8_t, 0x9000) = 0x5aU;
    XDATA_REG(uint8_t, 0x97ff) = 0xa5U;
    XDATA_REG(uint8_t, 0x9800) = 0x44U;
    ec_ram_zero_init();
    sim_record((XDATA_REG(uint8_t, 0x0000) == 0U) && (XDATA_REG(uint8_t, 0x00ff) == 0U) &&
               (XDATA_REG(uint8_t, 0x0100) == 0x33U) &&
               (XDATA_REG(uint8_t, 0x9000) == 0U) && (XDATA_REG(uint8_t, 0x97ff) == 0U) &&
               (XDATA_REG(uint8_t, 0x9800) == 0x44U),
               "ec_ram_zero_init: clears 0x0000..0x00ff & 0x9000..0x97ff, preserves 0x0100/0x9800");

    early_boot_state_init();
    XDATA_REG(uint8_t, 0x91be) = 1U;
    sim_record((XDATA_REG(uint8_t, 0x91d7) == 1U) && (XDATA_REG(uint8_t, 0x91dc) == 1U) &&
               (ec_any_flag_active() == 1U),
               "early_boot_state_init & ec_any_flag_active");

    /* 14. spi_rom_call_tramp EA masking, spi_flash_select_rom_handler & flash_backup_* */
    spy_reset();
    SBIT_EA = 1;
    spi_rom_call_tramp(SPI_OP_READ_JEDEC_ID);
    ea_after = SBIT_EA ? 1U : 0U;
    SFR_IE = 0x00U;
    sim_record((m_spi_op_cnt == 1U) && (m_spi_ops[0] == SPI_OP_READ_JEDEC_ID) &&
               (m_spi_ea_during[0] == 0U) && (ea_after == 1U),
               "spi_rom_call_tramp: disables EA during dispatch and re-enables on exit");

    spy_reset();
    XDATA_REG(uint8_t, 0x009d) = 0xbfU;
    XDATA_REG(uint8_t, 0x009e) = 0x01U;
    spi_flash_select_rom_handler();
    XDATA_REG(uint8_t, 0x009e) = 0x41U;
    spi_flash_select_rom_handler();
    XDATA_REG(uint8_t, 0x009d) = 0xefU;
    spi_flash_select_rom_handler();
    SFR_IE = 0x00U;
    sim_record((m_spi_op_cnt == 3U) &&
               (m_spi_ops[0] == SPI_OP_AAI_BYTE_PROG) &&
               (m_spi_ops[1] == SPI_OP_AAI_WORD_PROG) &&
               (m_spi_ops[2] == SPI_OP_PAGE_PROG_256),
               "spi_flash_select_rom_handler: dispatches AAI-byte/AAI-word/PageProg256");

    XDATA_REG(uint8_t, 0x103f) = 0x6bU;
    r = flash_backup_read_byte(0x01U, 0xe2U, 0x34U);
    sim_record((r == 0x6bU) && (XDATA_REG(uint8_t, 0x103e) == 0x40U) &&
               (XDATA_REG(uint8_t, 0x103d) == 0x01U) &&
               (XDATA_REG(uint8_t, 0x103c) == 0xe2U) &&
               (XDATA_REG(uint8_t, 0x103b) == 0x34U),
               "flash_backup_read_byte: sets 0x103e=0x40 + 24-bit addr, reads 0x103f");

    spy_reset();
    r = flash_backup_erase_sector(0x01U, 0xdfU, 0x10U);
    sim_record((r == 0U) && (m_spi_op_cnt == 0U),
               "flash_backup_erase_sector: rejects mid < 0xe0");

    spy_reset();
    r = flash_backup_erase_sector(0x01U, 0xe0U, 0x20U);
    SFR_IE = 0x00U;
    sim_record((r == 1U) && (m_spi_op_cnt == 4U) &&
               (m_spi_ops[0] == SPI_OP_WRITE_STATUS) &&
               (m_spi_ops[1] == SPI_OP_WRITE_ENABLE) &&
               (m_spi_ops[2] == SPI_OP_ERASE_ADDR) &&
               (m_spi_ops[3] == SPI_OP_WRITE_DISABLE_WAIT) &&
               (m_spi_cmd_snap == 0xd7U) && (m_spi_hi_snap == 0x01U) &&
               (m_spi_mid_snap == 0xe0U) && (m_spi_lo_snap == 0x20U),
               "flash_backup_erase_sector(mid=0xe0): runs 4-op 0xd7 erase sequence");

    spy_reset();
    XDATA_REG(uint8_t, 0x91ef) = 0x00U;
    flash_backup_write_byte(0x01U, 0xdfU, 0x05U, 0xaaU);
    sim_record((m_spi_op_cnt == 0U) && (XDATA_REG(uint8_t, 0x91ef) == 0x00U),
               "flash_backup_write_byte: ignores mid < 0xe0");

    spy_reset();
    flash_backup_write_byte(0x01U, 0xe5U, 0x09U, 0xc3U);
    SFR_IE = 0x00U;
    sim_record((m_spi_op_cnt == 4U) &&
               (m_spi_ops[0] == SPI_OP_WRITE_STATUS) &&
               (m_spi_ops[1] == SPI_OP_INT_WRITE_ENABLE) &&
               (m_spi_ops[2] == SPI_OP_INT_PROG_BYTE) &&
               (m_spi_ops[3] == SPI_OP_INT_WRITE_DISABLE) &&
               (m_spi_data_snap == 0xc3U) && (m_spi_hi_snap == 0x01U) &&
               (m_spi_mid_snap == 0xe5U) && (m_spi_lo_snap == 0x09U) &&
               (XDATA_REG(uint8_t, 0x91ef) == 0x78U),
               "flash_backup_write_byte(mid=0xe5): runs 4-op prog sequence and sets 0x91ef=0x78");

    sim_done();
}
"""


TEST_KBC_HID_C = r"""
#include <stdint.h>
#include <stdarg.h>
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* Production symbols under test (src/kbc_hid.c lines 1..1959) */
extern void kbc_clear_buf_e0(void);
extern void kbc_scan_post_clear(void);
extern uint8_t kbs_get_col_idx_9e6d(void);
extern uint8_t kbc_read_status_byte(void);
extern void kbs_ext_action_930f(uint8_t arg, uint8_t evt);
extern void kbs_ext_debounce_step(void);
extern uint8_t kbc_scancode_fifo_almost_full(void);
extern void kbc_fifo_save_tail(void);
extern uint8_t kbc_scancode_fifo_pop(void);
extern uint8_t kbc_scancode_fifo_push(uint8_t byte);
extern uint8_t kbc_scancode_fifo_push_str(const uint8_t __code *seq);
extern uint8_t kbc_has_pending_scancode(void);
extern void kbc_schedule_timer1_reload(void);
extern void kbs_clear_kso_idle(void);
extern void kbs_clear_kso_and_enable_irq(void);
extern void kbs_select_row(uint8_t row);
extern uint8_t kbs_detect_ghost_key(uint8_t new_mask, uint8_t row);
extern void kbs_log_key_event(void);
extern void kbc_timer_tick_handler(void);
extern uint8_t kbs_key_state_bitmap_update(uint8_t key_code, uint8_t event);
extern uint8_t kbs_eval_modifier_flags(uint8_t flags, uint8_t key_code, uint8_t event);
extern void kbs_send_std_key(uint8_t code, uint8_t event);
extern void kbs_send_ext_shift_key(uint8_t code, uint8_t event);
extern void kbs_send_mod_key_a(uint8_t code, uint8_t event);
extern void kbs_send_mod_key_b(uint8_t code, uint8_t event);
extern void kbs_send_key_0x85(uint8_t code, uint8_t event);
extern void Hook_Fn_Key_Break(void);
extern void Hook_Fn_Key_Make(uint8_t mask, uint8_t event);
extern void kbs_dispatch_hotkey(uint8_t idx, uint8_t event);
extern void kbs_dispatch_mapped_key(uint8_t mapped, uint8_t event);
extern void kbs_matrix_dispatch(uint8_t key_code, uint8_t event);
extern void kbc_periodic_poll(void);
extern void hid_log_packet(void);
extern void ps2_ch1_isr_body(void);
extern void ps2_ch2_isr_body(void);
extern void ps2_ch3_isr_body(void);
extern void etwd_trigger_watchdog_reset(void);
extern void kbc_clear_warm_boot_flag(void);
extern void kbc_flash_boot_cmd_loop_a(void);
extern void kbc_host_irq_poll(void);
extern void kbs_set_typematic_rate(uint16_t raw_param);

SFR_AT(T_TL1, 0x8b);
SFR_AT(T_TH1, 0x8d);
SBIT_AT(T_TR1, 0x8e);
SBIT_AT(T_TF1, 0x8f);

/* Mock telemetry for ec_log_printf & external hooks */
static volatile __xdata uint8_t m_log_calls;
static volatile __xdata uint8_t m_log_col;
static volatile __xdata uint8_t m_log_row;
static volatile __xdata uint8_t m_log_ps;
static volatile __xdata char    m_log_evt[8];
static volatile __xdata uint8_t m_debounce_calls;
static volatile __xdata uint8_t m_ps2_xlate_ret;
static volatile __xdata uint8_t m_ps2_irq_calls[3];
static volatile __xdata uint8_t m_pwm_calls;
static volatile __xdata uint8_t m_pwm_ch;
static volatile __xdata uint8_t m_pwm_duty;
static volatile __xdata uint8_t m_flash_jump_calls;
static volatile __xdata uint8_t m_hid_log_args[7];
static volatile __xdata uint8_t m_hid_log_kind;

static uint8_t str_eq_code(const volatile __xdata char *a, const char __code *b)
{
    uint8_t i = 0U;
    while (b[i] != '\0') {
        if (a[i] != b[i]) {
            return 0U;
        }
        i++;
    }
    return (a[i] == '\0') ? 1U : 0U;
}

void ec_log_printf(uint8_t enable, const char *fmt, ...)
{
    va_list ap;
    (void)enable;
    m_log_calls++;
    /* Capture kbs_log_key_event format ("Ln:%bd, Col:%bd, PS:0x%bx %s.\n") */
    if (fmt != (const char *)0 && fmt[0] == 'L' && fmt[1] == 'n' && fmt[2] == ':') {
        const char *s;
        uint8_t i = 0U;
        va_start(ap, fmt);
        m_log_col = (uint8_t)va_arg(ap, int);
        m_log_row = (uint8_t)va_arg(ap, int);
        m_log_ps  = (uint8_t)va_arg(ap, int);
        s = va_arg(ap, const char *);
        va_end(ap);
        if (s != (const char *)0) {
            while (i < 7U && s[i] != '\0') {
                m_log_evt[i] = s[i];
                i++;
            }
        }
        m_log_evt[i] = '\0';
    } else if (fmt != (const char *)0 && fmt[0] == 'H' && fmt[1] == 'I' && fmt[2] == 'D') {
        uint8_t n = 5U;
        uint8_t i;
        if (fmt[4] == 'W') {
            m_hid_log_kind = 1U;
        } else if (fmt[4] == 'M') {
            m_hid_log_kind = 2U;
        } else {
            m_hid_log_kind = 3U;
            n = 7U;
        }
        va_start(ap, fmt);
        for (i = 0U; i < n; i++) {
            m_hid_log_args[i] = (uint8_t)va_arg(ap, int);
        }
        va_end(ap);
    }
}

void kbs_debounce_step(void) { m_debounce_calls++; }
uint8_t ps2_translate_scancode(uint8_t code) { (void)code; return m_ps2_xlate_ret; }
void ps2_ch1_irq_handler(void) { m_ps2_irq_calls[0]++; }
void ps2_ch2_irq_handler(void) { m_ps2_irq_calls[1]++; }
void ps2_ch3_irq_handler(void) { m_ps2_irq_calls[2]++; }
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct)
{
    m_pwm_calls++;
    m_pwm_ch = channel;
    m_pwm_duty = duty_pct;
}
void flash_boot_jump_entry(void) { m_flash_jump_calls++; }

static const __code uint8_t SEQ_TEST_3[] = { 0xe0U, 0x75U, 0x00U };

static void reset_kbc_state(void)
{
    uint8_t i;
    for (i = 0U; i < 19U; i++) {
        g_kbs_matrix_all_rows[i] = 0U;
    }
    for (i = 0U; i < 16U; i++) {
        g_kbc_clear_buf_a[i] = 0U;
        g_kbs_fn_bitmap[i] = 0U;
    }
    g_kbc_fifo_idx = 0U;
    g_kbc_fifo_save = 0U;
    g_kbc_state_0026 = 0U;
    g_kbc_timer_reload_lo = 0x03U;
    g_kbc_timer_reload_hi = 0x3cU;
    g_kbs_repeat_cnt = 0U;
    g_kbs_scan_state = 0U;
    g_kbs_row_active = 0U;
    g_kbs_row_col_curr = 0U;
    g_kbs_row_col_last = 0U;
    g_kbs_ext_row_col_curr = 0U;
    g_kbs_ext_scan_ctrl = 0U;
    g_kbs_ext_row_active = 0U;
    g_kbs_ext_scan_state = 0U;
    g_kbs_last_code = 0U;
    g_kbs_ext_row_count = 0U;
    g_kbs_db_row = 0U;
    g_kbs_db_col = 0U;
    g_kbs_db_timer = 0U;
    g_kbs_key_released = 0U;
    g_kbs_ext_loop_flag = 0U;
    g_kbs_mod_state = 0U;
    g_hid_mod_bitmap = 0U;
    g_hid_mode_flags = 0U;
    g_hid_timeout_cnt = 0U;
    g_kbc_mod_bits_29 = 0U;
    g_iram_b0_flags = 0U;
    g_kbc_status_b2 = 0U;
    g_tmr_shared_bits = 0U;
    g_tmr1_ctrl_flags = 0U;
    g_intc_override_byte = 0U;
    g_kbs_cap_mode = 0U;
    g_kbs_cap_status = 0U;
    g_kbs_fn_held = 0U;
    g_kbs_fn_lock = 0U;
    g_pwr_flags = 0U;
    g_tmr_shared_bits_hi = 0U;
    g_kbc_misc_bits_20 = 0U;
    g_kbc_irq_bits_23 = 0U;
    g_ps2_mode_bits_2c = 0U;
    g_ps2_active_ch = 0xffU;
    g_ps2_rx_timeout = 0U;
    g_ps2_ch1_data = 0U;
    g_ps2_ch2_data = 0U;
    g_ps2_ch3_data = 0U;
    g_hid_pending_evt = 0U;
    g_hid_prev_mod_byte = 0U;
    g_hid_ext_key_usage = 0U;
    g_hid_ext_key_meta = 0U;
    for (i = 0U; i < 6U; i++) {
        g_hid_key_buffer[i] = 0U;
    }
    for (i = 0U; i < 12U; i++) {
        g_hid_pkt_buf[i] = 0U;
    }
    XDATA_REG(uint8_t, 0x004b) = 0U;
    XDATA_REG(uint8_t, 0x004c) = 0U;
    ITE_KBS_KSI = 0xffU;
    ITE_KBS_KSOL = 0xffU;
    ITE_KBS_KSOH1 = 0xffU;
    ITE_KBS_KSOH2 = 0xffU;
    ITE_INTC_IER1 = 0x00U;
    ITE_INTC_IER2 = 0x00U;
    ITE_INTC_ISR2 = 0x00U;
    ITE_KBC_KBHISR = 0x00U;
    ITE_PMC_PM1STS = 0x00U;
    ITE_PMC_PM2STS = 0x00U;
    ITE_GPIO_GPDRF = 0x00U;
    m_log_calls = 0U;
    m_debounce_calls = 0U;
    m_ps2_xlate_ret = 0U;
    m_ps2_irq_calls[0] = 0U;
    m_ps2_irq_calls[1] = 0U;
    m_ps2_irq_calls[2] = 0U;
    m_pwm_calls = 0U;
    m_pwm_ch = 0xffU;
    m_pwm_duty = 0xffU;
    m_flash_jump_calls = 0U;
    m_hid_log_kind = 0U;

    {
        uint16_t std_addr = (uint16_t)g_kbs_std_keymap;
        uint16_t ext_addr = (uint16_t)g_kbs_ext_keymap;
        g_kbs_std_tbl_ptr_hi = (uint8_t)(std_addr >> 8);
        g_kbs_std_tbl_ptr_lo = (uint8_t)(std_addr & 0xffU);
        g_kbs_ext_tbl_ptr_hi = (uint8_t)(ext_addr >> 8);
        g_kbs_ext_tbl_ptr_lo = (uint8_t)(ext_addr & 0xffU);
    }
}

void main(void)
{
    uint8_t i, b0, b1, b2, r;

    /* 1. kbs_get_col_idx_9e6d: must mask 3-bit column (bank0:9e6d -> 9e6f) */
    reset_kbc_state();
    g_kbs_row_col_curr = 0x5bU; /* row=5, bit3=1, col=3 */
    sim_record(kbs_get_col_idx_9e6d() == 3U,
               "kbs_get_col_idx_9e6d masks row/bit3 -> col=3");
    g_kbs_row_col_curr = 0x08U;
    sim_record(kbs_get_col_idx_9e6d() == 0U,
               "kbs_get_col_idx_9e6d(0x08) -> col=0");

    /* 2. kbs_ext_action_930f: emits E0 11 / E0 14 via bank0:936e + updates LED/mod */
    reset_kbc_state();
    kbs_ext_action_930f(0x08U, 0U); /* Right Alt make */
    b0 = kbc_scancode_fifo_pop();
    b1 = kbc_scancode_fifo_pop();
    sim_record((b0 == 0xe0U) && (b1 == 0x11U) && (kbc_scancode_fifo_pop() == 0xffU) &&
               ((g_hid_mod_bitmap & 0x40U) == 0x40U) && ((g_kbs_mod_state & 0x08U) == 0x08U),
               "kbs_ext_action_930f(0x08, make): emits E0 11 and sets mod bits");

    kbs_ext_action_930f(0x08U, 1U); /* Right Alt break */
    b0 = kbc_scancode_fifo_pop();
    b1 = kbc_scancode_fifo_pop();
    b2 = kbc_scancode_fifo_pop();
    sim_record((b0 == 0xe0U) && (b1 == 0xf0U) && (b2 == 0x11U) &&
               ((g_hid_mod_bitmap & 0x40U) == 0U) && ((g_kbs_mod_state & 0x08U) == 0U),
               "kbs_ext_action_930f(0x08, break): emits E0 F0 11 and clears mod bits");

    kbs_ext_action_930f(0x10U, 0U); /* Right Ctrl make */
    b0 = kbc_scancode_fifo_pop();
    b1 = kbc_scancode_fifo_pop();
    sim_record((b0 == 0xe0U) && (b1 == 0x14U) &&
               ((g_hid_mod_bitmap & 0x10U) == 0x10U) && ((g_kbs_mod_state & 0x10U) == 0x10U),
               "kbs_ext_action_930f(0x10, make): emits E0 14 and sets mod bits");

    kbs_ext_action_930f(0x10U, 1U); /* Right Ctrl break */
    b0 = kbc_scancode_fifo_pop();
    b1 = kbc_scancode_fifo_pop();
    b2 = kbc_scancode_fifo_pop();
    sim_record((b0 == 0xe0U) && (b1 == 0xf0U) && (b2 == 0x14U) &&
               ((g_hid_mod_bitmap & 0x10U) == 0U) && ((g_kbs_mod_state & 0x10U) == 0U),
               "kbs_ext_action_930f(0x10, break): emits E0 F0 14 and clears mod bits");

    /* 3. kbs_ext_debounce_step polarity (bank0:9c34): confirm vs glitch */
    reset_kbc_state();
    g_kbs_ext_row_col_curr = 0x0aU; /* ext row 0, col 2, armed */
    g_kbs_ext_scan_state = 0x20U;   /* bit1=0 -> MAKE */
    ITE_KBS_KSI = (uint8_t)~0x04U;  /* active-low col 2 pressed */
    kbs_ext_debounce_step();
    sim_record((g_kbs_ext_matrix_rows[0] == 0x04U) && (g_kbs_last_code == 0x0aU) &&
               (g_kbs_db_timer == 0x32U) && (g_kbs_db_row == 0x10U) && (g_kbs_db_col == 2U) &&
               (g_kbs_ext_row_col_curr == 0U) && (g_kbs_ext_scan_state == 0U),
               "kbs_ext_debounce_step: confirmed MAKE commits ext matrix bit");

    /* Glitch on MAKE (pin released before debounce) must NOT commit */
    reset_kbc_state();
    g_kbs_ext_row_col_curr = 0x0aU;
    g_kbs_ext_scan_state = 0x20U;
    ITE_KBS_KSI = 0xffU; /* no key pressed */
    kbs_ext_debounce_step();
    sim_record((g_kbs_ext_matrix_rows[0] == 0U) && (g_kbs_ext_row_col_curr == 0U) &&
               (g_kbs_ext_scan_state == 0U),
               "kbs_ext_debounce_step: glitch on MAKE rejected");

    /* Confirmed BREAK (bit1=1, pin released) commits and clears matrix bit */
    reset_kbc_state();
    g_kbs_ext_matrix_rows[0] = 0x04U;
    g_kbs_ext_row_col_curr = 0x0aU;
    g_kbs_ext_scan_state = 0x22U; /* bit1=1 -> BREAK */
    ITE_KBS_KSI = 0xffU;
    kbs_ext_debounce_step();
    sim_record((g_kbs_ext_matrix_rows[0] == 0U) && (g_kbs_ext_row_col_curr == 0U),
               "kbs_ext_debounce_step: confirmed BREAK clears ext matrix bit");

    /* 4. 8051 bit 0x69 (g_intc_override_byte & 0x02) gates KSOH2, NOT g_kbs_key_released */
    reset_kbc_state();
    g_intc_override_byte = 0x00U;
    g_kbs_key_released = 1U;
    ITE_KBS_KSOH2 = 0x55U;
    kbs_clear_kso_idle();
    sim_record((ITE_KBS_KSOL == 0U) && (ITE_KBS_KSOH1 == 0U) && (ITE_KBS_KSOH2 == 0x55U),
               "kbs_clear_kso_idle: bit 0x69=0 leaves KSOH2 untouched despite key_released=1");
    kbs_select_row(3U);
    sim_record((ITE_KBS_KSOL == (uint8_t)~0x08U) && (ITE_KBS_KSOH1 == 0xffU) &&
               (ITE_KBS_KSOH2 == 0x55U),
               "kbs_select_row(3): drives KSOL, leaves KSOH2 untouched when bit 0x69=0");

    g_intc_override_byte = 0x02U;
    g_kbs_key_released = 0U;
    kbs_select_row(10U);
    sim_record((ITE_KBS_KSOL == 0xffU) && (ITE_KBS_KSOH1 == (uint8_t)~0x04U) &&
               (ITE_KBS_KSOH2 == 0xffU),
               "kbs_select_row(10): bit 0x69=1 drives KSOH2=0xff");
    kbs_clear_kso_and_enable_irq();
    sim_record((ITE_KBS_KSOL == 0U) && (ITE_KBS_KSOH1 == 0U) && (ITE_KBS_KSOH2 == 0U) &&
               ((ITE_INTC_IER1 & 0x08U) == 0x08U),
               "kbs_clear_kso_and_enable_irq: bit 0x69=1 clears KSOH2 and sets IER1.3");

    /* 5. Scancode FIFO: almost_full boundary, pending suppression, wrap & rollback */
    reset_kbc_state();
    sim_record((kbc_scancode_fifo_pop() == 0xffU) && (kbc_has_pending_scancode() == 0U) &&
               (kbc_scancode_fifo_almost_full() == 0U),
               "FIFO empty state: pop=0xff, pending=0, almost_full=0");
    for (i = 0U; i < 7U; i++) {
        (void)kbc_scancode_fifo_push((uint8_t)(0x10U + i));
    }
    sim_record((kbc_scancode_fifo_almost_full() == 0U) && (kbc_has_pending_scancode() == 1U),
               "FIFO 7 bytes: almost_full=0, pending=1");
    (void)kbc_scancode_fifo_push(0x17U);
    sim_record(kbc_scancode_fifo_almost_full() == 1U,
               "FIFO 8 bytes: almost_full=1");
    g_iram_b0_flags = 0x80U;
    sim_record(kbc_has_pending_scancode() == 0U,
               "kbc_has_pending_scancode: suppressed when g_kbc_status_b0.7=1");
    g_iram_b0_flags = 0x00U;
    g_kbc_status_b2 = 0x01U;
    sim_record(kbc_has_pending_scancode() == 0U,
               "kbc_has_pending_scancode: suppressed when g_kbc_status_b2.0=1");
    g_kbc_status_b2 = 0x00U;

    /* Overflow rollback to saved tail */
    kbc_fifo_save_tail(); /* saves tail=8 */
    r = 1U;
    for (i = 8U; i < 15U; i++) {
        if (kbc_scancode_fifo_push((uint8_t)(0x10U + i)) == 0U) {
            r = 0U;
        }
    }
    sim_record(r == 1U, "FIFO push up to 15 bytes succeeds");
    r = kbc_scancode_fifo_push(0x99U); /* 16th byte wraps tail->head=0 -> overflow! */
    sim_record((r == 0U) && (((g_kbc_fifo_idx >> 4) & 0x0fU) == 8U) &&
               (g_kbc_clear_buf_a[8] == 0U),
               "FIFO overflow: returns 0, rolls tail back to saved_tail=8 and clears slot");

    /* push_str success */
    reset_kbc_state();
    r = kbc_scancode_fifo_push_str(SEQ_TEST_3);
    sim_record((r == 0U) && (kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0x75U) && (kbc_scancode_fifo_pop() == 0xffU),
               "kbc_scancode_fifo_push_str: pushes NUL-terminated sequence");

    /* 6. kbs_log_key_event: generic 3-byte evt_str vararg & keymap lookup */
    reset_kbc_state();
    XDATA_REG(uint8_t, 0x969a) = 0x21U; /* row=2, col=1 -> tbl_idx=0x12 (0x29 space) */
    XDATA_REG(uint8_t, 0x969b) = 0U;    /* MAKE */
    kbs_log_key_event();
    sim_record((m_log_calls == 1U) && (m_log_col == 1U) && (m_log_row == 2U) &&
               (m_log_ps == 0x29U) && (g_kbs_matrix_byte == 0x29U) &&
               (str_eq_code(m_log_evt, "make") == 1U),
               "kbs_log_key_event(MAKE): 3-byte generic evt_str='make' & keymap=0x29");

    XDATA_REG(uint8_t, 0x969b) = 1U; /* BREAK */
    kbs_log_key_event();
    sim_record(str_eq_code(m_log_evt, "break") == 1U,
               "kbs_log_key_event(BREAK): 3-byte generic evt_str='break'");

    XDATA_REG(uint8_t, 0x969b) = 2U; /* REPEAT */
    kbs_log_key_event();
    sim_record(str_eq_code(m_log_evt, "repeat") == 1U,
               "kbs_log_key_event(REPEAT): 3-byte generic evt_str='repeat'");

    /* Factory capture mode */
    reset_kbc_state();
    g_kbs_cap_mode = 0x40U;
    g_kbs_cap_status = 0xffU;
    XDATA_REG(uint8_t, 0x969a) = 0x43U; /* row=4, col=3 */
    XDATA_REG(uint8_t, 0x969b) = 0U;
    kbs_log_key_event();
    sim_record((g_kbs_cap_col == 3U) && (g_kbs_cap_row == 4U) &&
               (g_kbs_cap_status == 0x33U) && (m_log_calls == 0U),
               "kbs_log_key_event: capture mode records col/row/0x33 without logging");

    /* 7. kbs_scan_std_rows active-bit clear, repeat prescaler /2, & tick handler */
    reset_kbc_state();
    g_kbs_row_active = 0x70U;     /* stale active bits MUST be cleared by 9efa */
    g_hid_mode_flags = 0x10U;
    g_tmr_shared_bits = 0x80U;
    g_kbs_ext_loop_flag = 0xffU;  /* must NOT trigger spurious ext commit */
    kbc_timer_tick_handler();
    sim_record(((g_kbs_row_active & 0x70U) == 0U) &&
               ((g_hid_mode_flags & 0x10U) == 0U) &&
               ((g_tmr_shared_bits & 0x80U) == 0U) &&
               ((ITE_INTC_IER1 & 0x08U) == 0x08U) &&
               (g_hid_timeout_cnt == 0U) && (g_kbs_ext_matrix_rows[0] == 0U),
               "kbc_timer_tick_handler(idle): clears row_active, enters idle, no spurious ext commit");

    /* Held std key: timeout refresh only when non-zero + repeat fires on tick 2 (divide-by-2) */
    reset_kbc_state();
    g_kbs_matrix_rows[2] = 0x02U; /* row 2, col 1 held */
    g_kbs_row_col_last = 0x29U;   /* row=2, bit3=1, col=1 */
    g_kbc_fifo_save = 0x20U;      /* prescale=2 */
    g_kbs_repeat_cnt = 1U;
    g_kbc_timer_reload_lo = 0x04U;
    g_hid_timeout_cnt = 0x05U;    /* non-zero -> should refresh to 0x96 */
    kbc_timer_tick_handler();     /* Tick 1: prescale 2 -> 1 */
    sim_record((g_hid_timeout_cnt == 0x96U) && ((g_kbc_fifo_save & 0xf0U) == 0x10U) &&
               (g_kbs_repeat_cnt == 1U) && (m_log_calls == 0U),
               "kbs_key_repeat_std tick 1: prescale 2->1, non-zero timeout refreshed to 0x96");

    g_hid_timeout_cnt = 0U;       /* zero -> must stay 0 even while active */
    kbc_timer_tick_handler();     /* Tick 2: prescale 1 -> 0 -> reload 2 & fire repeat! */
    sim_record((g_hid_timeout_cnt == 0U) && ((g_kbc_fifo_save & 0xf0U) == 0x20U) &&
               (g_kbs_repeat_cnt == 0x04U) && (m_log_calls == 1U) &&
               (str_eq_code(m_log_evt, "repeat") == 1U),
               "kbs_key_repeat_std tick 2: prescale 1->0 fires repeat (/2), timeout=0 stays 0");

    /* Ext repeat gated by bit 0x69 (g_intc_override_byte & 0x02) */
    reset_kbc_state();
    g_intc_override_byte = 0x02U;
    g_kbs_key_released = 0U;
    g_kbs_ext_row_count = 1U;
    g_kbs_ext_matrix_rows[0] = 0x01U;
    g_kbs_last_code = 0x08U;      /* ext row 0, col 0 */
    g_kbs_ext_scan_ctrl = 0x10U;  /* prescale=1 -> fires on this tick */
    g_kbs_repeat_cnt = 1U;
    g_kbc_timer_reload_lo = 0x05U;
    kbc_timer_tick_handler();
    sim_record(((g_kbs_ext_scan_ctrl & 0xf0U) == 0x20U) && (g_kbs_repeat_cnt == 0x05U),
               "kbs_key_repeat_ext: bit 0x69=1 runs ext scan and prescale 1->0 fires repeat");

    /* 8. kbs_detect_ghost_key */
    reset_kbc_state();
    g_kbs_matrix_rows[0] = 0x03U; /* cols 0 & 1 held in row 0 */
    g_kbs_matrix_rows[1] = 0x01U; /* col 0 held in row 1 */
    sim_record(kbs_detect_ghost_key(0x02U, 1U) == 1U,
               "kbs_detect_ghost_key: 3-corner rectangle detected as ghost");
    sim_record(kbs_detect_ghost_key(0x04U, 2U) == 0U,
               "kbs_detect_ghost_key: disjoint row/col returns 0");
    g_kbc_state_0026 = 0x02U;     /* ignore col 1 */
    sim_record(kbs_detect_ghost_key(0x02U, 1U) == 0U,
               "kbs_detect_ghost_key: ignored column in 0x0026 suppressed");

    /* 9. kbs_key_state_bitmap_update (Fn-held MAKE/REPEAT fix) & kbs_eval_modifier_flags */
    reset_kbc_state();
    sim_record(kbs_key_state_bitmap_update(0x9bU, 0U) == 0U,
               "kbs_key_state_bitmap_update: key < 0x9c returns 0");
    g_kbs_mod_state = 0x40U; /* Fn held */
    sim_record((kbs_key_state_bitmap_update(0xa0U, 0U) == 1U) &&
               ((g_kbs_fn_bitmap[2] & 0x01U) == 0x01U),
               "kbs_key_state_bitmap_update: Fn held MAKE sets bitmap and returns 1");
    sim_record(kbs_key_state_bitmap_update(0xa0U, 2U) == 1U,
               "kbs_key_state_bitmap_update: Fn held REPEAT returns 1");
    g_kbs_mod_state = 0x00U; /* Fn released while key still held */
    sim_record(kbs_key_state_bitmap_update(0xa0U, 2U) == 1U,
               "kbs_key_state_bitmap_update: Fn released REPEAT stays latched (returns 1)");
    sim_record((kbs_key_state_bitmap_update(0xa0U, 1U) == 1U) &&
               ((g_kbs_fn_bitmap[2] & 0x01U) == 0U),
               "kbs_key_state_bitmap_update: BREAK returns 1 and clears bitmap bit");
    sim_record(kbs_key_state_bitmap_update(0xa0U, 0U) == 0U,
               "kbs_key_state_bitmap_update: MAKE without Fn returns 0");

    /* Modifier flag packing: flags=0x3e (shift, alt, ctrl, numlock, fn) */
    g_kbs_mod_state = 0x55U; /* bit0(numlock)=1, bit2(rshift)=1, bit4(ctrl)=1, bit6(fn)=1 */
    r = kbs_eval_modifier_flags(0x3eU, 0xa0U, 0U);
    sim_record(r == 0x1dU,
               "kbs_eval_modifier_flags(0x3e, mod=0x55): packs shift|ctrl|numlock|fn -> 0x1d");

    /* 10. Timer1 & status helpers */
    reset_kbc_state();
    T_TR1 = 0;
    T_TF1 = 1;
    T_TH1 = 0x00U;
    T_TL1 = 0x00U;
    kbc_schedule_timer1_reload();
    b0 = T_TR1 ? 1U : 0U;
    b1 = T_TF1 ? 1U : 0U;
    T_TR1 = 0; /* freeze Timer1 before reading TL1/TH1 in ucsim */
    sim_record((T_TH1 == 0xfaU) && (T_TL1 >= 0x01U) && (T_TL1 < 0x20U) &&
               (b1 == 0U) && (b0 == 1U) && ((g_tmr1_ctrl_flags & 0x10U) == 0x10U),
               "kbc_schedule_timer1_reload: arms TL1=0x01, TH1=0xfa, TF1=0, TR1=1, flag|=0x10");

    ITE_GPIO_GPDRF = 0x00U;
    ITE_GCTRL_BADDRSEL = 0xaaU;
    r = kbc_read_status_byte();
    sim_record((r == 0U) && ((ITE_GPIO_GPDRF & 0x10U) == 0x10U) && (ITE_GCTRL_BADDRSEL == 0U),
               "kbc_read_status_byte: sets GPDRF.4, strobes 0x200b=0, returns 0");

    /* 11. Key-send helpers & kbs_send_key_0x85 (bank0:8fd2, 900d, 9162, 91d1, 9215) */
    reset_kbc_state();
    kbs_send_std_key(0x1cU, 0U);
    kbs_send_std_key(0x1cU, 1U);
    sim_record((kbc_scancode_fifo_pop() == 0x1cU) &&
               (kbc_scancode_fifo_pop() == 0xf0U) &&
               (kbc_scancode_fifo_pop() == 0x1cU) &&
               (kbc_scancode_fifo_pop() == 0xffU),
               "kbs_send_std_key: MAKE=[1c], BREAK=[f0 1c]");

    reset_kbc_state();
    kbs_send_ext_shift_key(0x1fU, 0U); /* Left Win MAKE */
    b0 = kbc_scancode_fifo_pop();
    b1 = kbc_scancode_fifo_pop();
    sim_record((b0 == 0xe0U) && (b1 == 0x1fU) && ((g_hid_mod_bitmap & 0x08U) == 0x08U),
               "kbs_send_ext_shift_key(0x1f, MAKE): E0 1F and sets HID bit3");
    g_hid_mod_bitmap = 0x88U;
    kbs_send_ext_shift_key(0x27U, 1U); /* Right Win BREAK */
    sim_record((kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0xf0U) &&
               (kbc_scancode_fifo_pop() == 0x27U) &&
               (g_hid_mod_bitmap == 0x08U),
               "kbs_send_ext_shift_key(0x27, BREAK): E0 F0 27 and clears HID bit7");

    reset_kbc_state();
    g_kbs_mod_state = 0x06U; /* LShift + RShift held */
    kbs_send_mod_key_a(0x4aU, 0U); /* MAKE wraps E0 F0 12, E0 F0 59, E0 4A */
    sim_record((kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0xf0U) &&
               (kbc_scancode_fifo_pop() == 0x12U) && (kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0xf0U) && (kbc_scancode_fifo_pop() == 0x59U) &&
               (kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0x4aU) &&
               (kbc_scancode_fifo_pop() == 0xffU),
               "kbs_send_mod_key_a(MAKE, L+R Shift): E0 F0 12 E0 F0 59 E0 4A");

    kbs_send_mod_key_a(0x4aU, 1U); /* BREAK: E0 F0 4A E0 12 E0 59 */
    sim_record((kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0xf0U) &&
               (kbc_scancode_fifo_pop() == 0x4aU) && (kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0x12U) && (kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0x59U) && (kbc_scancode_fifo_pop() == 0xffU),
               "kbs_send_mod_key_a(BREAK, L+R Shift): E0 F0 4A E0 12 E0 59");

    reset_kbc_state();
    kbs_send_mod_key_b(0x7cU, 0U); /* MAKE: E0 12 E0 7C */
    kbs_send_mod_key_b(0x7cU, 2U); /* REPEAT: E0 7C */
    kbs_send_mod_key_b(0x7cU, 1U); /* BREAK: E0 F0 7C E0 F0 12 */
    sim_record((kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0x12U) &&
               (kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0x7cU) &&
               (kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0x7cU) &&
               (kbc_scancode_fifo_pop() == 0xe0U) && (kbc_scancode_fifo_pop() == 0xf0U) &&
               (kbc_scancode_fifo_pop() == 0x7cU) && (kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0xf0U) && (kbc_scancode_fifo_pop() == 0x12U),
               "kbs_send_mod_key_b: MAKE/REPEAT/BREAK exact E0 wrap sequences");

    /* Regression: kbs_send_key_0x85 tests code==0||code==1 (bank0:9215), NOT event */
    reset_kbc_state();
    kbs_send_key_0x85(0U, 2U); /* valid code=0, REPEAT -> must emit 0x85 */
    kbs_send_key_0x85(1U, 1U); /* valid code=1, BREAK -> must emit F0 85 */
    kbs_send_key_0x85(2U, 0U); /* invalid code=2, MAKE -> must emit nothing */
    sim_record((kbc_scancode_fifo_pop() == 0x85U) &&
               (kbc_scancode_fifo_pop() == 0xf0U) &&
               (kbc_scancode_fifo_pop() == 0x85U) &&
               (kbc_scancode_fifo_pop() == 0xffU),
               "kbs_send_key_0x85: checks code in {0,1} (allows REPEAT, rejects code>=2)");

    /* 12. Fn modifier, full g_kbs_action_idx_tbl[194] (0xce..0xe0), and hotkey dispatch */
    reset_kbc_state();
    Hook_Fn_Key_Make(0x40U, 0U);
    sim_record((g_kbs_fn_held == 1U) && ((g_kbs_mod_state & 0x40U) == 0x40U) &&
               (m_log_calls == 1U),
               "Hook_Fn_Key_Make(0x40, MAKE): sets fn_held, mod_state.6, logs");
    Hook_Fn_Key_Make(0x40U, 1U);
    sim_record((g_kbs_fn_held == 0U) && ((g_kbs_mod_state & 0x40U) == 0U) &&
               (m_log_calls == 2U),
               "Hook_Fn_Key_Make(0x40, BREAK): clears fn_held & mod_state.6 via Hook_Fn_Key_Break");

    /* Regression: mapped 0xd0 (Fn+F1), 0xce (Fn+Space), 0xe0 (Fn+End) via action_idx_tbl[194] */
    reset_kbc_state();
    T_TR1 = 0;
    kbs_dispatch_mapped_key(0xd0U, 0U); /* Fn+F1 MAKE -> logs + pushes 0x05 + arms Timer1 */
    T_TR1 = 0;
    sim_record((m_log_calls == 1U) && (kbc_scancode_fifo_pop() == 0x05U) &&
               (kbc_scancode_fifo_pop() == 0xffU) && ((g_tmr1_ctrl_flags & 0x10U) == 0x10U),
               "kbs_dispatch_mapped_key(0xd0, MAKE): Fn+F1 via extended action table emits 0x05");

    reset_kbc_state();
    kbs_dispatch_mapped_key(0xceU, 0U); /* Fn+Space MAKE -> no-op */
    sim_record((m_pwm_calls == 0U) && ((g_pwr_flags & 0x04U) == 0U),
               "kbs_dispatch_mapped_key(0xce, MAKE): Fn+Space ignores MAKE");
    kbs_dispatch_mapped_key(0xceU, 1U); /* Fn+Space BREAK -> toggles bit2=1 -> PWM(0,100) */
    b0 = m_pwm_duty;
    kbs_dispatch_mapped_key(0xceU, 1U); /* Fn+Space BREAK -> toggles bit2=0 -> PWM(0,0) */
    sim_record((m_pwm_calls == 2U) && (m_pwm_ch == 0U) && (b0 == 100U) &&
               (m_pwm_duty == 0U) && ((g_pwr_flags & 0x04U) == 0U),
               "kbs_dispatch_mapped_key(0xce, BREAK): Fn+Space toggles backlight PWM 100/0");

    reset_kbc_state();
    kbs_dispatch_mapped_key(0xe0U, 0U); /* Fn+End MAKE (last entry [192..193]) -> E0 69 */
    T_TR1 = 0;
    sim_record((kbc_scancode_fifo_pop() == 0xe0U) &&
               (kbc_scancode_fifo_pop() == 0x69U) &&
               (kbc_scancode_fifo_pop() == 0xffU),
               "kbs_dispatch_mapped_key(0xe0, MAKE): Fn+End (table tail) emits E0 69");

    /* kbs_matrix_dispatch: Fn+Esc (0xb9 -> 0xdc) toggles g_kbs_fn_lock without emitting 0x76 */
    reset_kbc_state();
    g_kbs_fn_held = 1U;
    g_kbc_mod_bits_29 = 0x40U;
    kbs_matrix_dispatch(0xb9U, 0U);
    sim_record((g_kbs_fn_lock == 1U) && (kbc_scancode_fifo_pop() == 0xffU),
               "kbs_matrix_dispatch(0xb9, MAKE, Fn held): Fn+Esc toggles fn_lock without scancode");

    /* 13. Regression: kbc_periodic_poll reads XDATA 0x004b/0x004c, NOT IRAM 0x4b/0x4c */
    reset_kbc_state();
    g_kbc_fifo_save = 0x05U;   /* IRAM 0x4b != IRAM 0x4c must NOT trigger Timer1! */
    g_kbs_row_active = 0x0aU;
    XDATA_REG(uint8_t, 0x004b) = 0x33U;
    XDATA_REG(uint8_t, 0x004c) = 0x33U;
    ITE_KBC_KBHISR = 0x02U;
    ITE_PMC_PM1STS = 0x02U;
    ITE_PMC_PM2STS = 0x02U;
    kbc_periodic_poll();
    sim_record(((g_tmr1_ctrl_flags & 0x10U) == 0U) &&
               ((g_tmr_shared_bits & 0x41U) == 0x41U) &&
               ((g_tmr_shared_bits_hi & 0x02U) == 0x02U),
               "kbc_periodic_poll: XDATA 4b==4c does not arm Timer1 despite IRAM 4b!=4c; sets host bits");

    XDATA_REG(uint8_t, 0x004b) = 0x34U; /* XDATA 0x004b != 0x004c MUST arm Timer1 */
    g_kbc_fifo_save = 0U;
    g_kbs_row_active = 0U;
    T_TR1 = 0;
    kbc_periodic_poll();
    T_TR1 = 0;
    sim_record((g_tmr1_ctrl_flags & 0x10U) == 0x10U,
               "kbc_periodic_poll: XDATA 0x004b!=0x004c arms Timer1 reload");

    /* 14. hid_log_packet: Wifi (0x0f), Media (0x0c), and KB (0x07 / mod change) packets */
    reset_kbc_state();
    (void)kbc_scancode_fifo_push(0x11U);
    m_ps2_xlate_ret = 0x0fU;
    hid_log_packet();
    sim_record((m_hid_log_kind == 1U) && (g_hid_pending_evt == 0U) &&
               (g_hid_pkt_buf[0] == 0x05U) && (g_hid_pkt_buf[1] == 0x00U) &&
               (g_hid_pkt_buf[2] == 0x34U) && (g_hid_pkt_buf[3] == 0x01U) &&
               (g_hid_pkt_buf[4] == 0x00U) && (m_hid_log_args[2] == 0x34U),
               "hid_log_packet(0x0f): emits 5B HID_Wifi_Packet [05 00 34 01 00]");

    reset_kbc_state();
    (void)kbc_scancode_fifo_push(0x22U);
    m_ps2_xlate_ret = 0x0cU;
    g_hid_ext_key_usage = 0xe9U;
    g_hid_ext_key_meta = 0x02U;
    hid_log_packet();
    sim_record((m_hid_log_kind == 2U) && (g_hid_pending_evt == 0U) &&
               (g_hid_pkt_buf[0] == 0x05U) && (g_hid_pkt_buf[2] == 0x33U) &&
               (g_hid_pkt_buf[3] == 0xe9U) && (g_hid_pkt_buf[4] == 0x02U) &&
               (m_hid_log_args[3] == 0xe9U) && (m_hid_log_args[4] == 0x02U),
               "hid_log_packet(0x0c): emits 5B HID_Media_Packet [05 00 33 e9 02]");

    reset_kbc_state();
    g_hid_mod_bitmap = 0x05U; /* mod changed from 0x00 -> triggers KB report */
    g_hid_key_buffer[0] = 0x04U;
    g_hid_key_buffer[5] = 0x28U;
    hid_log_packet();
    sim_record((m_hid_log_kind == 3U) && (g_hid_prev_mod_byte == 0x05U) &&
               (g_hid_pkt_buf[0] == 0x0bU) && (g_hid_pkt_buf[2] == 0x32U) &&
               (g_hid_pkt_buf[3] == 0x05U) && (g_hid_pkt_buf[4] == 0x00U) &&
               (g_hid_pkt_buf[5] == 0x04U) && (g_hid_pkt_buf[10] == 0x28U) &&
               (m_hid_log_args[0] == 0x05U) && (m_hid_log_args[1] == 0x04U) &&
               (m_hid_log_args[6] == 0x28U),
               "hid_log_packet(KB mod change): emits 11B HID_KB_Packet with ctrl & 6 keys");

    /* 15. PS/2 ISR bodies (common:015c, 01ab, 0371) */
    reset_kbc_state();
    ITE_INTC_IER2 = 0xffU;
    g_ps2_mode_bits_2c = 0x01U;
    ITE_GPIO_GPDRF = 0x00U; /* stays low -> retry loop runs 5 times */
    g_kbc_irq_bits_23 = 0x03U;
    ITE_PS2_PSSTS3 = 0xaaU;
    ps2_ch3_isr_body();
    sim_record((ITE_INTC_IER2 == 0xfbU) && (ITE_INTC_ISR2 == 0x04U) &&
               (g_ps2_irq_retry_cnt == 5U) && (g_ps2_active_ch == 2U) &&
               ((g_tmr_shared_bits & 0x10U) == 0x10U) && (g_kbc_irq_bits_23 == 0x02U) &&
               (g_ps2_rx_timeout == 0xffU) && (g_ps2_ch3_data == 0xaaU) &&
               (m_ps2_irq_calls[2] == 1U),
               "ps2_ch3_isr_body: IER2/ISR2, 5 retries, PSCTL=0x11, ch=2, data=0xaa");

    reset_kbc_state();
    ITE_INTC_IER2 = 0xffU;
    g_ps2_mode_bits_2c = 0x01U;
    ITE_GPIO_GPDRF = 0x08U; /* bit3 high -> breaks out at retry 0 */
    ITE_PS2_PSSTS2 = 0xbbU;
    ps2_ch2_isr_body();
    sim_record((ITE_INTC_IER2 == 0xf7U) && (ITE_INTC_ISR2 == 0x08U) &&
               (g_ps2_irq_retry_cnt == 0U) && (g_ps2_active_ch == 1U) &&
               (g_ps2_ch2_data == 0xbbU) && (m_ps2_irq_calls[1] == 1U),
               "ps2_ch2_isr_body: IER2/ISR2, immediate GPDRF.3 break, ch=1, data=0xbb");

    reset_kbc_state();
    ITE_INTC_IER2 = 0xffU;
    g_ps2_mode_bits_2c = 0x00U;
    ITE_PS2_PSSTS1 = 0xccU;
    ps2_ch1_isr_body();
    sim_record((ITE_INTC_IER2 == 0xefU) && (ITE_INTC_ISR2 == 0x10U) &&
               (g_ps2_active_ch == 0U) && (g_ps2_ch1_data == 0xccU) &&
               (m_ps2_irq_calls[0] == 1U),
               "ps2_ch1_isr_body: IER2/ISR2, ch=0, data=0xcc");

    /* 16. System helpers (f084, c80b, c385, f14b) & kbs_set_typematic_rate (98de) */
    reset_kbc_state();
    ITE_ETWD_ETWCFG = 0U;
    ITE_ETWD_EWDKEYR = 0U;
    etwd_trigger_watchdog_reset();
    sim_record((ITE_ETWD_ETWCFG == 0x20U) && (ITE_ETWD_EWDKEYR == 0xffU),
               "etwd_trigger_watchdog_reset: writes ETWCFG=0x20, EWDKEYR=0xff");

    reset_kbc_state();
    ITE_BRAM_22bf = 0x55U;
    ITE_KBC_KBHISR = 0x07U;
    g_kbc_misc_bits_20 = 0x0fU;
    kbc_clear_warm_boot_flag();
    sim_record((ITE_BRAM_22bf == 0U) && (ITE_KBC_KBHISR == 0x03U) &&
               (g_kbc_misc_bits_20 == 0x0bU),
               "kbc_clear_warm_boot_flag(0x55): clears BRAM 22bf, KBHISR.2, misc_20.2");

    reset_kbc_state();
    g_kbc_boot_port_sel = 0x64U;
    ITE_SMFI_1020 = 0x01U;
    ITE_KBC_KBHIKDOR = 0x00U;
    ITE_KBC_KBHISR = 0x0aU;
    ITE_KBC_KBHIDIR = 0x55U;
    ITE_GPIO_GPCRH0 = 0x80U;
    g_flash_boot_sig = 0x00U;
    kbc_flash_boot_cmd_loop_a();
    sim_record((ITE_KBC_KBHIKDOR == 0xfaU) && (g_flash_boot_sig == 0x33U) &&
               ((ITE_SMFI_1020 & 0x20U) == 0U) && (ITE_GPIO_GPCRH0 == 0U) &&
               (m_flash_jump_calls == 1U),
               "kbc_flash_boot_cmd_loop_a(0x64, cmd=0x55): ACKs 0xfa, sets sig=0x33, jumps");

    reset_kbc_state();
    g_kbc_boot_port_sel = 0x66U;
    ITE_PMC_PM1DO = 0x00U;
    ITE_PMC_PM1STS = 0x0aU;
    ITE_PMC_PM1DI = 0x55U;
    ITE_GPIO_GPCRH0 = 0x80U;
    g_flash_boot_sig = 0x00U;
    kbc_host_irq_poll();
    sim_record((ITE_PMC_PM1DO == 0xfaU) && (g_flash_boot_sig == 0x33U) &&
               (ITE_GPIO_GPCRH0 == 0U) && (m_flash_jump_calls == 1U),
               "kbc_host_irq_poll(0x66, C/D+IBF=0x0a, cmd=0x55): ACKs 0xfa, sets sig=0x33, jumps");

    reset_kbc_state();
    kbs_set_typematic_rate(0x0065U); /* rate idx=5 -> 0x05; delay idx=3 -> 0x64 */
    sim_record((g_kbs_typematic_lo == 0x65U) &&
               (g_kbc_timer_reload_lo == 0x05U) &&
               (g_kbc_timer_reload_hi == 0x64U),
               "kbs_set_typematic_rate(0x0065): rate_lo=0x05, delay_hi=0x64, iram_96=0x65");

    sim_done();
}
"""

# ---------------------------------------------------------------------------
# Suite 17: ec_rom_tables.c + ec_stubs.c + ec_globals.c runtime verification
# ---------------------------------------------------------------------------

TEST_TABLES_STUBS_INIT_C = r"""
#include "sdcc_compat.h"
#include "ec_globals.h"
#include "sim_harness.h"

/* All 24 empty RET hooks from src/ec_stubs.c */
extern void intc_isr3_bit0_hook(void);
extern void intc_isr3_bit3_hook(void);
extern void intc_post_dispatch_hook(void);
extern void intc_pre_dispatch_hook(void);
extern void pmc2_isr3_bit1_hook(void);
extern void ps2_ch1_irq_handler(void);
extern void ps2_ch2_irq_handler(void);
extern void ps2_ch3_irq_handler(void);
extern void kbc_dispatch_pending_byte(uint8_t val);
extern void main_loop_hook_a033(void);
extern void main_loop_hook_a037(void);
extern void tick_even_preamble_9fec(void);
extern void tick_hid_hook_9fea(void);
extern void tick_odd_handler_9f60(void);
extern void tick_outer_case2_a022(void);
extern void tick_outer_case4_a024(void);
extern void tick_outer_handler_a021(void);
extern void tick_phase4_handler(void);
extern void tick_phase6_handler(void);
extern void tick_phase8_even_handler(void);
extern void boot_pre_ram_init_hook(void);
extern void boot_post_ram_init_hook(void);
extern void boot_irq_post_hook_ec70(void);
extern void tick_pre_hook_9f61(void);

static uint8_t code_streq(const __code char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (*a != *b) {
            return 0U;
        }
        a++;
        b++;
    }
    return (*a == *b) ? 1U : 0U;
}

void main(void)
{
    uint8_t i;
    uint8_t ok;

    /* 1. Struct / typedef sizes & strides */
    sim_record((sizeof(smbus_ctl_desc_t) == 21U) &&
               (sizeof(smbus_chan_reg_desc_t) == 15U) &&
               (sizeof(smbus_poll_desc_t) == 11U) &&
               (sizeof(smbus_state_desc_t) == 13U),
               "SMBus descriptor struct sizes match (21, 15, 11, 13)");

    sim_record((sizeof(pwr_state_name_t) == 5U) &&
               (sizeof(pwr_reason_name_t) == 8U) &&
               (sizeof(fan_mode_name_t) == 12U) &&
               (sizeof(tstate_entry_t) == 3U) &&
               (sizeof(sw_timer_cb_t) == 2U),
               "Power/fan/timer typedef sizes match (5, 8, 12, 3, 2)");

    /* 2. Power state names (ROM 0x3f25) */
    sim_record(code_streq(g_pwr_state_names[0], "S0") &&
               code_streq(g_pwr_state_names[1], "STR") &&
               code_streq(g_pwr_state_names[2], "SD") &&
               code_streq(g_pwr_state_names[3], "G3") &&
               code_streq(g_pwr_state_names[4], "G3P") &&
               code_streq(g_pwr_state_names[5], "G3PP"),
               "g_pwr_state_names[0..5] exact strings");

    /* 3. SMBus control table (ROM 0x25aa) & chan reg/desc table (ROM 0x2628 / 0x262a) */
    sim_record((g_smbus_ctl_tbl[0].hoctl_hi == 0x1cU) &&
               (g_smbus_ctl_tbl[0].hoctl_lo == 0x01U) &&
               (g_smbus_ctl_tbl[0].irq_mask == 0x02U) &&
               (g_smbus_ctl_tbl[3].ier_lo == 0x04U) &&
               (g_smbus_ctl_tbl[3].irq_mask == 0x10U) &&
               (g_smbus_ctl_tbl[5].hoctl_lo == 0xb1U) &&
               (g_smbus_ctl_tbl[5].hoctl2_lo == 0xb8U),
               "g_smbus_ctl_tbl[0..5] key register offsets & IRQ masks");

    sim_record((g_smbus_chan_reg_tbl[0].hosta_lo == 0x00U) &&
               (g_smbus_chan_reg_tbl[0].hctl2_lo == 0x10U) &&
               (g_smbus_chan_reg_tbl[0].chan_id == 0x89U) &&
               (g_smbus_chan_reg_tbl[4].chan_id == 0xa0U) &&
               (g_smbus_chan_reg_tbl[5].hctl2_lo == 0xbaU) &&
               (g_smbus_chan_reg_tbl[5].chan_id == 0xa1U),
               "g_smbus_chan_reg_tbl[0..5] register offsets & chan IDs");

    sim_record((g_smbus_chan_desc_tbl[0] == 0x1cU) &&
               (g_smbus_chan_desc_tbl[1] == 0x10U) &&
               (g_smbus_chan_desc_tbl[5U * 15U + 0U] == 0x1cU) &&
               (g_smbus_chan_desc_tbl[5U * 15U + 1U] == 0xbaU),
               "g_smbus_chan_desc_tbl (+2 alias of g_smbus_chan_reg_tbl) stride=15");

    /* 4. SMBus poll & state descriptor tables (ROM 0x3afa / 0x3b48) */
    ok = 1U;
    for (i = 0U; i < 6U; i++) {
        uint8_t exp_buf = (i < 3U) ? (uint8_t)(0x59U + i) : (uint8_t)(0xa2U + (i - 3U));
        if (g_smbus_poll_desc_tbl[i].flags != 0x03U ||
            g_smbus_poll_desc_tbl[i].mask != 0x01U ||
            g_smbus_poll_desc_tbl[i].cmd != 0xffU ||
            g_smbus_poll_desc_tbl[i].target_lo != 0x5cU ||
            g_smbus_poll_desc_tbl[i].len != 0x04U ||
            g_smbus_poll_desc_tbl[i].buf_lo != exp_buf ||
            g_smbus_poll_desc_tbl[i].ok_cb_id != SMBUS_POLL_CB_OK ||
            g_smbus_poll_desc_tbl[i].err_cb_id != SMBUS_POLL_CB_ERR) {
            ok = 0U;
        }
        if (g_smbus_state_desc_tbl[i].poll_idx_hi != 0x91U ||
            g_smbus_state_desc_tbl[i].poll_idx_lo != (uint8_t)(0xcbU + i) ||
            g_smbus_state_desc_tbl[i].busy_lo != (uint8_t)(0xb9U + i) ||
            g_smbus_state_desc_tbl[i].cb_id != (uint8_t)(SMBUS_CH_CB_A + i)) {
            ok = 0U;
        }
    }
    sim_record(ok, "g_smbus_poll_desc_tbl[0..5] & g_smbus_state_desc_tbl[0..5] all 6 channels");

    /* 5. ADC channel descriptor table (ROM 0x62df; trailing +12..+14 slots zeroed) */
    ok = 1U;
    for (i = 0U; i < 8U; i++) {
        uint16_t base = (uint16_t)i * 15U;
        if (g_adc_chan_desc_tbl[base + 9U] != 0x01U ||
            g_adc_chan_desc_tbl[base + 10U] != 0x16U ||
            g_adc_chan_desc_tbl[base + 11U] != (uint8_t)(0x50U + i) ||
            g_adc_chan_desc_tbl[base + 12U] != 0x00U ||
            g_adc_chan_desc_tbl[base + 13U] != 0x00U ||
            g_adc_chan_desc_tbl[base + 14U] != 0x00U) {
            ok = 0U;
        }
    }
    for (i = 120U; i < 136U; i++) {
        if (g_adc_chan_desc_tbl[i] != 0x00U) {
            ok = 0U;
        }
    }
    sim_record(ok && (g_adc_chan_desc_tbl[2] == 0x04U) &&
               (g_adc_chan_desc_tbl[7U * 15U + 2U] == 0x41U),
               "g_adc_chan_desc_tbl[136] GPCR/ADC regs + intentional zeroed +12..+14 slots");

    /* 6. KBS standard & extended keymaps (ROM 0x35fb / 0x377b) */
    ok = 1U;
    for (i = 0U; i < 24U; i++) {
        if (g_kbs_ext_keymap[i] != 0x00U) {
            ok = 0U;
        }
    }
    for (i = 24U; i < 176U; i++) {
        if (g_kbs_ext_keymap[i] != 0x55U) {
            ok = 0U;
        }
    }
    sim_record(ok &&
               (g_kbs_std_keymap[0] == 0x71U) &&
               (g_kbs_std_keymap[5] == 0xc2U) &&
               (g_kbs_std_keymap[106] == 0xc3U) &&
               (g_kbs_std_keymap[383] == 0x84U),
               "g_kbs_std_keymap[384] & g_kbs_ext_keymap[176] boundary & fill bytes");

    /* 7. Relocated IRAM globals (ec_globals.c): zero-init, contiguity, aliases & isolation */
    ok = (g_pwr_irq_flags_a == 0U && g_pwr_irq_flags_b == 0U &&
          g_pwr_flags == 0U && g_pwr_init_mask_19 == 0U &&
          g_pwr_init_mask_1a == 0U && g_pwr_wake_mask == 0U &&
          g_sys_event_flags == 0U && g_pwr_init_mask_1d == 0U &&
          g_pwr_init_mask_1e == 0U && g_btn_event_flags == 0U &&
          g_tmr_shared_bits == 0U && g_tmr_shared_bits_hi == 0U &&
          g_intc_override_byte == 0U && g_tmr1_ctrl_flags == 0U &&
          g_kbs_db_timer == 0U && g_iram_early_slot_08 == 0U &&
          g_smbb_slave_rx_idx == 0U) ? 1U : 0U;
    for (i = 0U; i < 19U; i++) {
        if (g_kbs_matrix_all_rows[i] != 0U) {
            ok = 0U;
        }
    }
    sim_record(ok, "ec_globals.c __data (15B) & __xdata (77B) zero-initialized by crt0");

    g_kbs_matrix_rows[15] = 0x5aU;
    g_kbs_ext_matrix_rows[0] = 0xa5U;
    g_kbs_ext_matrix_rows[2] = 0x3cU;
    sim_record((g_kbs_matrix_all_rows[15] == 0x5aU) &&
               (g_kbs_matrix_all_rows[16] == 0xa5U) &&
               (g_kbs_matrix_all_rows[18] == 0x3cU),
               "g_kbs_matrix_rows[0..15] & g_kbs_ext_matrix_rows[0..2] contiguous 19B array");

    g_delay_flag_lo = 0x11U;
    g_delay_flag_hi = 0x22U;
    g_delay_ms_cnt  = 0x33U;
    sim_record((g_kbs_db_row == 0x11U) &&
               (g_kbs_db_col == 0x22U) &&
               (g_kbs_db_timer == 0x33U),
               "g_delay_flag_lo/hi/g_delay_ms_cnt alias g_kbs_db_row/col/timer (IRAM 0x62..0x64)");

    g_kbs_ksi_inv = 0x12U;
    g_kbs_ksi_hit = 0x34U;
    g_kbs_matrix_byte = 0x56U;
    g_smb_slave_io_a = 0xaaU;
    g_smb_slave_io_b = 0xbbU;
    g_smb_slave_copy_idx = 0xccU;
    sim_record((g_kbs_ksi_inv == 0x12U) && (g_kbs_ksi_hit == 0x34U) &&
               (g_kbs_matrix_byte == 0x56U) && (g_smb_slave_io_a == 0xaaU) &&
               (g_smb_slave_io_b == 0xbbU) && (g_smb_slave_copy_idx == 0xccU),
               "KBS vs SMBus IRAM 0x65..0x67 globals are isolated in XDATA");

    /* 8. All 24 empty RET stubs in src/ec_stubs.c execute cleanly without side effects */
    g_pwr_flags = 0xa7U;
    g_ec_state_reg = 0x5eU;
    intc_isr3_bit0_hook();
    intc_isr3_bit3_hook();
    intc_post_dispatch_hook();
    intc_pre_dispatch_hook();
    pmc2_isr3_bit1_hook();
    ps2_ch1_irq_handler();
    ps2_ch2_irq_handler();
    ps2_ch3_irq_handler();
    kbc_dispatch_pending_byte(0x42U);
    main_loop_hook_a033();
    main_loop_hook_a037();
    tick_even_preamble_9fec();
    tick_hid_hook_9fea();
    tick_odd_handler_9f60();
    tick_outer_case2_a022();
    tick_outer_case4_a024();
    tick_outer_handler_a021();
    tick_phase4_handler();
    tick_phase6_handler();
    tick_phase8_even_handler();
    boot_pre_ram_init_hook();
    boot_post_ram_init_hook();
    boot_irq_post_hook_ec70();
    tick_pre_hook_9f61();
    sim_record((g_pwr_flags == 0xa7U) && (g_ec_state_reg == 0x5eU),
               "All 24 ec_stubs.c RET hooks return cleanly with zero side effects");

    sim_done();
}
"""


# ---------------------------------------------------------------------------
# Unit Test Suite 18: spi_recovery.c (CRC-16, S0/SLP lockout & JEDEC gate)
# ---------------------------------------------------------------------------

TEST_SPI_RECOVERY_C = r"""
#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"
#include "sim_harness.h"

extern uint16_t spi_recovery_crc16_update(uint16_t crc, uint8_t byte_val);
extern void spi_recovery_enter(void);

static __xdata uint8_t m_tx_buf[16];
static __xdata uint8_t m_tx_len;
static __xdata uint8_t m_irq_dis_cnt;
static __xdata uint8_t m_irq_en_cnt;
static __xdata uint8_t m_mode_flag_cnt;
static __xdata uint8_t m_mode_flag_last;
static __xdata uint8_t m_dispatch_cnt;
static __xdata uint8_t m_dispatch_last_op;
static __xdata uint8_t m_dispatch_flhctrl3;
static __xdata uint8_t m_dispatch_gpdrj;
static __xdata uint8_t m_mock_jedec[3];

void disable_global_irqs(void) { m_irq_dis_cnt++; }
void enable_global_irqs(void)  { m_irq_en_cnt++; }

void uart2_tx_byte(uint8_t ch)
{
    if (m_tx_len < 16U) {
        m_tx_buf[m_tx_len++] = ch;
    }
}

void smfi_set_mode_flag(uint8_t mode)
{
    m_mode_flag_cnt++;
    m_mode_flag_last = mode;
    g_smfi_cmd_mode = (mode == 0U) ? 0x4fU : 0x0fU;
}

void smfi_rom_op_dispatch(uint8_t op)
{
    m_dispatch_cnt++;
    m_dispatch_last_op = op;
    m_dispatch_flhctrl3 = ITE_SMFI_FLHCTRL3;
    m_dispatch_gpdrj = ITE_GPIO_GPDRJ;
    if (op == (uint8_t)SPI_OP_READ_JEDEC_ID) {
        g_smfi_flash_id[0] = m_mock_jedec[0];
        g_smfi_flash_id[1] = m_mock_jedec[1];
        g_smfi_flash_id[2] = m_mock_jedec[2];
    }
}

static void reset_mocks(void)
{
    m_tx_len = 0U;
    m_irq_dis_cnt = 0U;
    m_irq_en_cnt = 0U;
    m_mode_flag_cnt = 0U;
    m_mode_flag_last = 0xffU;
    m_dispatch_cnt = 0U;
    m_dispatch_last_op = 0xffU;
    m_dispatch_flhctrl3 = 0xffU;
    m_dispatch_gpdrj = 0xffU;
}

void main(void)
{
    static const __code uint8_t vec_123456789[9] = {
        '1', '2', '3', '4', '5', '6', '7', '8', '9'
    };
    uint16_t crc;
    uint8_t i;

    /* 1. CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) standard check value */
    crc = 0xffffU;
    for (i = 0U; i < 9U; i++) {
        crc = spi_recovery_crc16_update(crc, vec_123456789[i]);
    }
    sim_record(crc == 0x29b1U, "CRC-16/CCITT-FALSE('123456789') == 0x29B1");

    crc = spi_recovery_crc16_update(0xffffU, 0x00U);
    sim_record(crc == 0xe1f0U, "CRC-16/CCITT-FALSE(0x00) == 0xE1F0");

    /* 2. S0 lockout: rejects with NAK 0x15 0x04 without touching SPI bus/mux */
    reset_mocks();
    ITE_SMFI_FLHCTRL3 = 0x01U;
    ITE_GPIO_GPDRJ = 0x24U;
    ITE_UART2_LSR = 0x60U;
    g_sys_power_state = PWR_STATE_S0;
    ITE_GPIO_GPDRH = 0x01U;
    ITE_GPIO_GPDRB = 0x20U;
    spi_recovery_enter();
    sim_record((m_tx_len == 2U) && (m_tx_buf[0] == 0x15U) && (m_tx_buf[1] == 0x04U) &&
               (ITE_SMFI_FLHCTRL3 == 0x01U) && (ITE_GPIO_GPDRJ == 0x24U) &&
               (m_dispatch_cnt == 0U) && (m_irq_dis_cnt == 0U),
               "S0 lockout: sends NAK 15 04 and leaves FLHCTRL3/GPDRJ/SPI/IRQs untouched");

    /* 3. STR (S3) lockout */
    reset_mocks();
    g_sys_power_state = PWR_STATE_STR;
    spi_recovery_enter();
    sim_record((m_tx_len == 2U) && (m_tx_buf[0] == 0x15U) && (m_tx_buf[1] == 0x04U) &&
               (m_dispatch_cnt == 0U),
               "STR lockout: sends NAK 15 04 without touching SPI bus");

    /* 4. G3PP with SOC_SLP3=0 or SOC_SLP5=0 lockout */
    reset_mocks();
    g_sys_power_state = PWR_STATE_G3PP;
    ITE_GPIO_GPDRH = 0x00U; /* SOC_SLP3 active (low) */
    ITE_GPIO_GPDRB = 0x20U;
    spi_recovery_enter();
    sim_record((m_tx_len == 2U) && (m_tx_buf[0] == 0x15U) && (m_tx_buf[1] == 0x04U) &&
               (m_dispatch_cnt == 0U),
               "G3PP + SOC_SLP3=0 lockout: sends NAK 15 04");

    reset_mocks();
    g_sys_power_state = PWR_STATE_G3PP;
    ITE_GPIO_GPDRH = 0x01U;
    ITE_GPIO_GPDRB = 0x00U; /* SOC_SLP5 active (low) */
    spi_recovery_enter();
    sim_record((m_tx_len == 2U) && (m_tx_buf[0] == 0x15U) && (m_tx_buf[1] == 0x04U) &&
               (m_dispatch_cnt == 0U),
               "G3PP + SOC_SLP5=0 lockout: sends NAK 15 04");

    /* 5. G3PP + SLP3=1 + SLP5=1 + JEDEC mismatch -> clears GPDRJ.5 & FLHCTRL3.0, checks ID, restores & NAK 15 05 */
    reset_mocks();
    g_sys_power_state = PWR_STATE_G3PP;
    ITE_GPIO_GPDRH = 0x01U;
    ITE_GPIO_GPDRB = 0x20U;
    ITE_GPIO_GPDRJ = 0x24U; /* bit 5 = 1 (SoC mux), bit 2 = 1 (preserved) */
    ITE_SMFI_FLHCTRL3 = 0x05U;
    ITE_UART2_FCR = 0x00U;
    ITE_UART2_LSR = 0x60U;
    m_mock_jedec[0] = 0xefU;
    m_mock_jedec[1] = 0x40U; /* mismatch (expected 0x60) */
    m_mock_jedec[2] = 0x17U;
    spi_recovery_enter();
    sim_record((m_irq_dis_cnt == 1U) && (m_irq_en_cnt == 1U) &&
               (m_mode_flag_cnt == 1U) && (m_mode_flag_last == 1U) &&
               (m_dispatch_cnt == 1U) && (m_dispatch_last_op == (uint8_t)SPI_OP_READ_JEDEC_ID) &&
               ((m_dispatch_flhctrl3 & 0x01U) == 0U) &&
               ((m_dispatch_gpdrj & 0x20U) == 0U) &&
               (ITE_UART2_FCR == 0xc7U) &&
               (ITE_SMFI_FLHCTRL3 == 0x05U) &&
               (ITE_GPIO_GPDRJ == 0x24U) &&
               (m_tx_len == 2U) && (m_tx_buf[0] == 0x15U) && (m_tx_buf[1] == 0x05U),
               "JEDEC mismatch: clears GPDRJ.5 & FLHCTRL3.0, flushes FIFO, selects ext mode, restores mux/bus, NAK 15 05, re-enables EA");

    sim_done();
}
"""


def test_tables_stubs_init_oracle() -> Tuple[bool, int, int, List[str]]:
    """Verify linked ec_fw_sdcc.bin/map & include/c_initseg.h against stock ec_fw.bin."""
    notes: List[str] = []
    passed = 0
    failed = 0

    def rec(cond: bool, msg: str) -> None:
        nonlocal passed, failed
        if cond:
            passed += 1
            notes.append(f"  [PASS] {msg}")
        else:
            failed += 1
            notes.append(f"  [FAIL] {msg}")

    fw_bin_path = BUILD_DIR / "ec_fw_sdcc.bin"
    oracle_path = ROOT_DIR / "ec_fw.bin"
    if not fw_bin_path.is_file() or not FW_MAP.is_file() or not oracle_path.is_file():
        rec(False, "Missing build/ec_fw_sdcc.bin, build/ec_fw_sdcc.map, or ec_fw.bin")
        return False, passed, failed, notes

    sdcc_bin = fw_bin_path.read_bytes()
    oracle = oracle_path.read_bytes()
    syms = parse_map_file(FW_MAP)

    # 1. Verify all 8 ROM tables live in COMMON (< 0x8000) and match ec_fw.bin
    exact_tables = [
        ("_g_pwr_state_names", 0x3f25, 30),
        ("_g_smbus_ctl_tbl", 0x25aa, 126),
        ("_g_smbus_chan_reg_tbl", 0x2628, 90),
        ("_g_kbs_std_keymap", 0x35fb, 384),
        ("_g_kbs_ext_keymap", 0x377b, 176),
    ]
    for sym, stock_off, length in exact_tables:
        addr = syms.get(sym, 0xFFFF)
        in_common = (addr < 0x8000) and (addr + length <= 0x8000)
        exact = in_common and (sdcc_bin[addr:addr + length] == oracle[stock_off:stock_off + length])
        rec(exact, f"{sym} @ 0x{addr:04x} (COMMON) matches ec_fw.bin @ 0x{stock_off:04x} ({length}B)")

    # ADC table: bytes +0..+11 of 8 channels + 16-byte tail match; +12..+14 intentionally zeroed
    adc_addr = syms.get("_g_adc_chan_desc_tbl", 0xFFFF)
    adc_ok = (adc_addr < 0x8000) and (adc_addr + 136 <= 0x8000)
    if adc_ok:
        for ch in range(8):
            c_row = sdcc_bin[adc_addr + ch * 15:adc_addr + (ch + 1) * 15]
            f_row = oracle[0x62df + ch * 15:0x62df + (ch + 1) * 15]
            if c_row[:12] != f_row[:12] or c_row[12:] != b"\x00\x00\x00":
                adc_ok = False
        if sdcc_bin[adc_addr + 120:adc_addr + 136] != oracle[0x62df + 120:0x62df + 136]:
            adc_ok = False
    rec(adc_ok, f"_g_adc_chan_desc_tbl @ 0x{adc_addr:04x} (COMMON) matches 0x62df (+12..+14 zeroed)")

    # SMBus poll & state tables: prefix bytes match ec_fw.bin and compact callback IDs match
    poll_addr = syms.get("_g_smbus_poll_desc_tbl", 0xFFFF)
    poll_ok = (poll_addr < 0x8000) and (poll_addr + 66 <= 0x8000)
    if poll_ok:
        for ch in range(6):
            c_row = sdcc_bin[poll_addr + ch * 11:poll_addr + (ch + 1) * 11]
            f_row = oracle[0x3afa + ch * 13:0x3afa + (ch + 1) * 13]
            if c_row[:8] != f_row[:8] or c_row[8:10] != b"\x01\x02" or c_row[10] != f_row[12]:
                poll_ok = False
    rec(poll_ok, f"_g_smbus_poll_desc_tbl @ 0x{poll_addr:04x} (COMMON) matches 0x3afa (6x11B)")

    state_addr = syms.get("_g_smbus_state_desc_tbl", 0xFFFF)
    state_ok = (state_addr < 0x8000) and (state_addr + 78 <= 0x8000)
    if state_ok:
        for ch in range(6):
            c_row = sdcc_bin[state_addr + ch * 13:state_addr + (ch + 1) * 13]
            f_row = oracle[0x3b48 + ch * 14:0x3b48 + (ch + 1) * 14]
            if c_row[:12] != f_row[:12] or c_row[12] != (ch + 1):
                state_ok = False
    rec(state_ok, f"_g_smbus_state_desc_tbl @ 0x{state_addr:04x} (COMMON) matches 0x3b48 (6x13B)")

    # 2. Verify all 24 stubs in src/ec_stubs.c are 0x22 (RET) in both ec_fw_sdcc.bin (COMMON) and ec_fw.bin
    stubs_src = (ROOT_DIR / "src" / "ec_stubs.c").read_text(encoding="utf-8")
    stub_pat = re.compile(r"/\*\s*bank0:([0-9a-fA-F]+).*?\*/\s*void\s+(\w+)\s*\(", re.S)
    stubs = stub_pat.findall(stubs_src)
    stubs_ok = (len(stubs) == 24)
    for addr_s, name in stubs:
        stock_foff = 0x08000 + (int(addr_s, 16) - 0x8000)
        sdcc_addr = syms.get(f"_{name}", 0xFFFF)
        if sdcc_addr >= 0x8000 or sdcc_bin[sdcc_addr] != 0x22 or oracle[stock_foff] != 0x22:
            stubs_ok = False
    rec(stubs_ok, f"All {len(stubs)} ec_stubs.c hooks are 1-byte RET (0x22) in COMMON & stock ec_fw.bin")

    # 3. Verify ec_globals.c placement (DSEG < __start__stack, XSEG in 0x8A00..0x8DFF, XISEG/XINIT == 0)
    #    and zero XDATA_REG/ARR overlap with XSEG (0x8A00..0x8DFF) or MMIO (0x1000..0x2FFF)
    gc_src = (ROOT_DIR / "src" / "ec_globals.c").read_text(encoding="utf-8")
    map_txt = FW_MAP.read_text(encoding="utf-8", errors="replace")
    xdata_syms_map = {
        m.group(2): int(m.group(1), 16)
        for m in re.finditer(r"^\s*D:\s+([0-9A-Fa-f]{8})\s+([A-Za-z_][A-Za-z0-9_$]*)\b", map_txt, re.M)
    }
    stack_start = syms.get("__start__stack", 0)
    data_syms = re.findall(r"^volatile\s+__data\s+uint8_t\s+(\w+)", gc_src, re.M)
    xdata_syms = re.findall(r"^volatile\s+__xdata\s+uint8_t\s+(\w+)", gc_src, re.M)
    data_ok = (len(data_syms) == 15) and all(
        0x08 <= syms.get(f"_{n}", 0xFF) < stack_start for n in data_syms
    )
    xdata_ok = (len(xdata_syms) == 59) and all(
        0x8A00 <= xdata_syms_map.get(f"_{n}", 0) <= 0x8DFF for n in xdata_syms
    )
    rec(data_ok and xdata_ok,
        f"ec_globals.c placement: {len(data_syms)} __data < SSEG(0x{stack_start:02x}), {len(xdata_syms)} __xdata in XSEG(0x8A00..0x8DFF)")

    gh_src = (ROOT_DIR / "include" / "ec_globals.h").read_text(encoding="utf-8")
    no_xseg_mmio_hit = True
    for m in re.finditer(r"#define\s+\w+\s+XDATA_(?:REG|ARR)\([^,]+,\s*(0x[0-9a-fA-F]+)\)", gh_src):
        addr = int(m.group(1), 16)
        if (0x1000 <= addr <= 0x2FFF) or (0x8A00 <= addr <= 0x8DFF):
            no_xseg_mmio_hit = False
    rec(no_xseg_mmio_hit, "Zero include/ec_globals.h XDATA macros overlap XSEG (0x8A00..0x8DFF) or MMIO (0x1000..0x2FFF)")

    # 4. Verify include/c_initseg.h matches stock ?C_INITSEG (0x0736..0x09e0, 81 entries, 683B)
    pos = 0x0736
    stock_recs = []
    while True:
        tag = oracle[pos]
        if tag == 0:
            end_pos = pos
            break
        pos += 1
        space = (tag >> 6) & 3
        if tag & 0x20:
            length = ((tag & 0x1f) << 8) | oracle[pos]
            pos += 1
        else:
            length = tag & 0x1f
        addr = (oracle[pos] << 8) | oracle[pos + 1]
        pos += 2
        stock_recs.append((space, addr, length, oracle[pos:pos + length]))
        pos += length

    c_init_src = (ROOT_DIR / "include" / "c_initseg.h").read_text(encoding="utf-8")
    h_recs = []
    for line in c_init_src.splitlines():
        m1 = re.match(r"xdata uint8_t init_xdata_([0-9a-fA-F]+)\[(\d+)\]\s*=\s*\{([^}]*)\};", line)
        m2 = re.match(r"xdata uint8_t init_xdata_([0-9a-fA-F]+)\s*=\s*(0x[0-9a-fA-F]+);", line)
        if m1:
            bs = bytes(int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]+", m1.group(3)))
            h_recs.append((1, int(m1.group(1), 16), int(m1.group(2)), bs))
        elif m2:
            h_recs.append((1, int(m2.group(1), 16), 1, bytes([int(m2.group(2), 16)])))

    rec(
        (len(stock_recs) == 81) and ((end_pos - 0x0736 + 1) == 683) and (stock_recs == h_recs) and
        all(0x8000 <= a and a + ln <= 0x9800 for _, a, ln, _ in stock_recs),
        "include/c_initseg.h matches stock ?C_INITSEG (0x0736..0x09e0, 683B, 81 XDATA entries) 100%",
    )

    return (failed == 0 and passed > 0), passed, failed, notes


def compile_rel(src_c: Path, out_rel: Path, extra_inc: Path, use_banked: bool = False) -> None:
    cflags = [f for f in SDCC_UNIT_CFLAGS if not (use_banked and f == "-DBANKED=")]
    cmd = [SDCC_BIN, *cflags, f"-I{extra_inc}", "-c", str(src_c), "-o", str(out_rel)]
    proc = subprocess.run(cmd, text=True, capture_output=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"SDCC compile failed for {src_c}:\n{proc.stderr}\n{proc.stdout}")


def assemble_rel(src_asm: Path, out_rel: Path) -> None:
    cmd = [SDAS_BIN, "-plosgff", "-o", str(out_rel), str(src_asm)]
    proc = subprocess.run(cmd, text=True, capture_output=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"SDAS assemble failed for {src_asm}:\n{proc.stderr}\n{proc.stdout}")


def run_unit_suite(
    name: str,
    driver_src: str,
    prod_sources: List[Path],
    shared_rels: List[Path],
    timeout: float = 15.0,
    extra_asm_texts: Optional[List[Tuple[str, str]]] = None,
    extra_ldflags: Optional[List[str]] = None,
    use_banked: bool = False,
) -> Tuple[bool, int, int, str]:
    """Compile a standalone 8052 unit test with SDCC and execute in ucsim_51."""
    suite_dir = SIM_TEST_DIR / name
    suite_dir.mkdir(parents=True, exist_ok=True)

    driver_c = suite_dir / f"test_{name}.c"
    driver_c.write_text(driver_src, encoding="utf-8")

    rels: List[Path] = []
    # Driver first so main() / IVT is cleanly placed
    driver_rel = suite_dir / f"test_{name}.rel"
    compile_rel(driver_c, driver_rel, SIM_TEST_DIR, use_banked=use_banked)
    rels.append(driver_rel)

    for src in prod_sources:
        rel = suite_dir / f"{src.stem}.rel"
        if src.suffix == ".asm":
            assemble_rel(src, rel)
        else:
            compile_rel(src, rel, SIM_TEST_DIR, use_banked=use_banked)
        rels.append(rel)

    for asm_name, asm_body in (extra_asm_texts or []):
        asm_path = suite_dir / asm_name
        asm_path.write_text(asm_body, encoding="utf-8")
        rel = suite_dir / f"{asm_path.stem}.rel"
        assemble_rel(asm_path, rel)
        rels.append(rel)

    rels.extend(shared_rels)

    ihx_out = suite_dir / f"test_{name}.ihx"
    map_out = suite_dir / f"test_{name}.map"
    link_cmd = [
        SDCC_BIN,
        *SDCC_UNIT_LDFLAGS,
        *(extra_ldflags or []),
        *[str(r) for r in rels],
        "-o",
        str(ihx_out),
    ]
    proc = subprocess.run(link_cmd, text=True, capture_output=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"SDCC link failed for suite {name}:\n{proc.stderr}\n{proc.stdout}")

    syms = parse_map_file(map_out)
    if "_sim_done" not in syms:
        raise RuntimeError(f"Symbol `_sim_done` not found in {map_out}")
    done_addr = syms["_sim_done"]

    # Step 1: run until _sim_done, dump telemetry header (8 bytes) + log
    cmds = [
        f"break 0x{done_addr:04x}",
        "run",
        # Step past sim_done prologue into the infinite loop so telemetry writes finish:
        # Actually set breakpoint on the infinite loop? Even cleaner: run 100 steps inside sim_done!
        "step 60",
        f"dump xram 0x{SIM_TELEM_BASE:04x} 0x{SIM_TELEM_BASE + 7:04x}",
        f"dump xram 0x{SIM_LOG_BASE:04x} 0x{SIM_LOG_BASE + SIM_LOG_MAX - 1:04x}",
    ]
    out = run_ucsim(ihx_out, cmds, timeout=timeout)

    hdr = parse_xram_dump(out, SIM_TELEM_BASE, 8)
    if hdr[0] != SIM_MAGIC_HI or hdr[1] != SIM_MAGIC_LO:
        raise RuntimeError(
            f"Suite {name} did not reach completion sentinel (got 0x{hdr[0]:02x}{hdr[1]:02x}, expected 0xa55a)"
        )

    passed = (hdr[2] << 8) | hdr[3]
    failed = (hdr[4] << 8) | hdr[5]
    log_len = min((hdr[6] << 8) | hdr[7], SIM_LOG_MAX)

    raw_log = parse_xram_dump(out, SIM_LOG_BASE, log_len) if log_len > 0 else b""
    log_text = raw_log.decode("ascii", errors="replace").rstrip("\n")
    return (failed == 0 and passed > 0), passed, failed, log_text


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(description="Headless ucsim_51 firmware & unit test harness")
    parser.add_argument("--timeout", type=float, default=15.0, help="Per-simulation timeout in seconds")
    args = parser.parse_args()

    print("=" * 72)
    print("ucsim_51 (8052) Simulation & Unit Test Harness")
    print("=" * 72)

    all_ok = True

    # 1. Full firmware boot smoke test
    print("\n[Suite 0] Full firmware boot smoke test (build/ec_fw_sdcc.ihx)")
    boot_ok, boot_notes = test_firmware_boot(timeout=args.timeout)
    for line in boot_notes:
        print(line)
    if not boot_ok:
        all_ok = False

    # 2. Prepare shared standalone objects under build/sim_tests/
    if SIM_TEST_DIR.exists():
        shutil.rmtree(SIM_TEST_DIR)
    SIM_TEST_DIR.mkdir(parents=True, exist_ok=True)
    (SIM_TEST_DIR / "sim_harness.h").write_text(SIM_HARNESS_H, encoding="utf-8")

    ec_globals_rel = SIM_TEST_DIR / "ec_globals.rel"
    ec_rom_tables_rel = SIM_TEST_DIR / "ec_rom_tables.rel"
    compile_rel(ROOT_DIR / "src" / "ec_globals.c", ec_globals_rel, SIM_TEST_DIR)
    compile_rel(ROOT_DIR / "src" / "ec_rom_tables.c", ec_rom_tables_rel, SIM_TEST_DIR)

    suites = [
        (
            "vformat",
            "ec_vformat (src/uart_log.c)",
            TEST_VFORMAT_C,
            [ROOT_DIR / "src" / "uart_log.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "pwm",
            "pwm_solve_and_apply (src/fan_thermal.c)",
            TEST_PWM_C,
            [ROOT_DIR / "src" / "fan_thermal.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
        (
            "adc_temp",
            "adc_read_temp_channel + exponent guard (src/adc_sensors.c)",
            TEST_ADC_C,
            [ROOT_DIR / "src" / "adc_sensors.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "ite_bank",
            "ite_bank.asm trampolines (__sdcc_banked_call/ret/jump)",
            TEST_ITE_BANK_C,
            [ROOT_DIR / "src" / "ite_bank.asm"],
            [],
            [("bank_probe.asm", TEST_ITE_BANK_PROBE_ASM)],
            ["-Wl-bGSINIT0=0x0070"],
            False,
        ),
        (
            "power",
            "power.c state machine, polarity, init, reset & backup",
            TEST_POWER_C,
            [ROOT_DIR / "src" / "power.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "intc_gctrl",
            "intc_gctrl.c INTC/WUC/GCTRL/EC2I + INT1 ISR banking safety",
            TEST_INTC_GCTRL_C,
            [ROOT_DIR / "src" / "intc_gctrl.c", ROOT_DIR / "src" / "ite_bank.asm"],
            [ec_globals_rel, ec_rom_tables_rel],
            [("intc_isr_probe.asm", TEST_INTC_ISR_PROBE_ASM)],
            ["-Wl-bGSINIT0=0x0070"],
            True,
        ),
        (
            "wuc_enable",
            "ite_wuc_enable_pin (src/gpio.c) WUBEMR guard, W1C ISR & IER enable",
            TEST_WUC_ENABLE_C,
            [ROOT_DIR / "src" / "gpio.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "timers",
            "timers.c + ec_misc.c HW/SW timers, ETWD math & busy_wait_nop_loops",
            TEST_TIMERS_C,
            [ROOT_DIR / "src" / "timers.c", ROOT_DIR / "src" / "ec_misc.c", ROOT_DIR / "src" / "ite_bank.asm"],
            [ec_globals_rel],
            None,
            ["-Wl-bGSINIT0=0x0070"],
            False,
        ),
        (
            "pmic",
            "pmic.c framing, bitmasks/polarities, retries, error paths & BE/LE",
            TEST_PMIC_C,
            [ROOT_DIR / "src" / "pmic.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
        (
            "host_cmd",
            "host_cmd.c dispatch/bounds, BE packing, ACPI events & sanity GPCR",
            TEST_HOST_CMD_C,
            [ROOT_DIR / "src" / "host_cmd.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
        (
            "battery",
            "battery.c SMBus LE/BE, protection polarity, RSOC/ALS & failed reads",
            TEST_BATTERY_C,
            [ROOT_DIR / "src" / "battery.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "smbus_i2c",
            "smbus_i2c.c *hosaddr R/W bit, readback & async wrappers",
            TEST_SMBUS_I2C_C,
            [ROOT_DIR / "src" / "smbus_i2c.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "flash_smfi",
            "flash_smfi.c BE buf_ptr, FBC/size cfg, hdr fallback & SMFI ops",
            TEST_FLASH_SMFI_C,
            [ROOT_DIR / "src" / "flash_smfi.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
        (
            "pd",
            "pd.c I2C lengths/payloads, PDO/RDO, max-power product & FW update",
            TEST_PD_C,
            [ROOT_DIR / "src" / "pd.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
        (
            "greenpak_ec_misc",
            "greenpak.c + ec_misc.c NVM verify/addr/delay, mode switch & backup flash",
            TEST_GREENPAK_EC_MISC_C,
            [ROOT_DIR / "src" / "greenpak.c", ROOT_DIR / "src" / "ec_misc.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
        (
            "kbc_hid",
            "kbc_hid.c FIFO, KSO/bit-0x69, ext debounce/action, repeat, ghost & Fn bitmap",
            TEST_KBC_HID_C,
            [ROOT_DIR / "src" / "kbc_hid.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "tables_stubs_init",
            "ec_rom_tables.c + ec_stubs.c + ec_globals.c + c_initseg.h parity",
            TEST_TABLES_STUBS_INIT_C,
            [ROOT_DIR / "src" / "ec_stubs.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
            False,
        ),
        (
            "spi_recovery",
            "spi_recovery.c CRC-16/CCITT-FALSE, S0/SLP lockout & JEDEC gate",
            TEST_SPI_RECOVERY_C,
            [ROOT_DIR / "src" / "spi_recovery.c"],
            [ec_globals_rel],
            None,
            None,
            False,
        ),
    ]

    total_pass = 0
    total_fail = 0
    for idx, (sname, title, src_code, prod_srcs, shared, extra_asms, extra_ld, use_bk) in enumerate(suites, 1):
        print(f"\n[Suite {idx}] {title}")
        try:
            ok, n_pass, n_fail, log_text = run_unit_suite(
                sname,
                src_code,
                prod_srcs,
                shared,
                timeout=args.timeout,
                extra_asm_texts=extra_asms,
                extra_ldflags=extra_ld,
                use_banked=use_bk,
            )
            total_pass += n_pass
            total_fail += n_fail
            if log_text:
                print(log_text)
            if sname == "tables_stubs_init":
                o_ok, o_pass, o_fail, o_notes = test_tables_stubs_init_oracle()
                total_pass += o_pass
                total_fail += o_fail
                n_pass += o_pass
                n_fail += o_fail
                for line in o_notes:
                    print(line)
                if not o_ok:
                    ok = False
            print(f"  => {n_pass} passed, {n_fail} failed")
            if not ok:
                all_ok = False
        except Exception as exc:
            all_ok = False
            total_fail += 1
            print(f"  [ERROR] {exc}")

    print("\n" + "=" * 72)
    print(f"Boot smoke test : {'PASS' if boot_ok else 'FAIL'}")
    print(f"Unit assertions : {total_pass} passed, {total_fail} failed")
    print(f"OVERALL RESULT  : {'PASS' if all_ok else 'FAIL'}")
    print("=" * 72)
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
