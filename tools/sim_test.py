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
#include "ec_globals.h"
#include "sim_harness.h"

extern int ec_vformat(char *dst, uint8_t max_len, const char *fmt, va_list ap);
extern int ec_format_str(char *dst, uint8_t max_len, const char *fmt, ...);

/* Minimal stubs for unrelated externs referenced by other functions in src/uart_log.c */
void gpio_poll_port_j_alw_pg(void) {}
void os_host_cmd_handler(void) {}
void sanity_cmd_handler(void) {}
void kbc_periodic_poll(void) {}
void hid_log_packet(void) {}
uint8_t kbc_read_status_byte(void) { return 0U; }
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
void tick_outer_case2_a022(void) {}
void tick_outer_case4_a024(void) {}
void tick_hid_hook_9fea(void) {}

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

/* Minimal stubs for unrelated externs in src/fan_thermal.c */
void ec_log_printf(uint8_t enable, const char *fmt, ...) { (void)enable; (void)fmt; }
void busy_wait_nop_loops(uint16_t loops) { (void)loops; }
uint8_t smbus_csu_write_cmd(uint8_t ch, uint8_t addr, const uint8_t *buf, uint16_t len)
{
    (void)ch; (void)addr; (void)buf; (void)len; return 0U;
}
uint8_t rCsuPM(uint16_t *out_value) { *out_value = 0U; return 0U; }
float adc_read_temp_channel(uint8_t channel) { (void)channel; return 0.0f; }
void ec_backup_regs_sync(uint32_t code_value) { (void)code_value; }
void ite_etwd_watchdog_init(uint32_t timeout_ms) { (void)timeout_ms; }
void ec_power_state_handler(void) {}
void bat_poll_status_and_protect(void) {}
void wPM_reg(uint8_t reg_addr) { (void)reg_addr; }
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

extern float adc_read_temp_channel(uint8_t channel);

/* Minimal stubs for unrelated externs in src/adc_sensors.c */
void ec_log_printf(uint8_t enable, const char *fmt, ...) { (void)enable; (void)fmt; }
void adc_channels_enable_mask(uint8_t mask) { (void)mask; }
uint8_t i2c_ch5_write_byte(uint8_t reg, uint8_t value) { (void)reg; (void)value; return 0U; }
uint8_t i2c_ch5_read_byte(uint8_t reg, __xdata uint8_t *out_val) { (void)reg; *out_val = 0U; return 0U; }
void pwm_set_duty_pct(uint8_t channel, uint8_t duty_pct) { (void)channel; (void)duty_pct; }

#define ITE_ADC_VCH1DATM  XDATA_REG(uint8_t, 0x1908)
#define ITE_ADC_VCH1DATL  XDATA_REG(uint8_t, 0x1907)
#define ITE_ADC_VCH2DATM  XDATA_REG(uint8_t, 0x190b)
#define ITE_ADC_VCH2DATL  XDATA_REG(uint8_t, 0x190a)
#define ITE_ADC_VCH3DATM  XDATA_REG(uint8_t, 0x190e)
#define ITE_ADC_VCH3DATL  XDATA_REG(uint8_t, 0x190d)
#define ITE_ADC_VCH6DATM  XDATA_REG(uint8_t, 0x1919)
#define ITE_ADC_VCH6DATL  XDATA_REG(uint8_t, 0x1918)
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
     *   SDCC's reentrant C logf(x) returns 0.0f for x <= 0.0f (rather than
     *   NaN/-inf) -> temp_c = 298.5 - 273.5 = 25.0f (0x41c80000), and C
     *   ___fsdiv(24.0f, 0.0f) saturates to FLT_MAX -> temp_c ~= -232.2f.
     *   In both C-libm and IEEE-754 ASM-libm (NaN/+-inf) cases, the guarded
     *   ch_temp from fan_control_update() stays strictly below thermtrip (85 C). */

    /* 1. ch=0 (invalid channel -> raw=0): r_ntc=0 -> logf(0) */
    t = adc_read_temp_channel(0U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 0U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=0 (raw=0, r_ntc=0 -> logf(0)): no thermtrip");
    log_sample("ch0_raw0", t, bits, g);

    /* 2. ch=1, raw=0x0000: matches ch=0 raw=0 path via VCH1DATM/L */
    ITE_ADC_VCH1DATM = 0x00U;
    ITE_ADC_VCH1DATL = 0x00U;
    t = adc_read_temp_channel(1U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 0U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=1 raw=0x0000: g_adc_raw_cache=0, guarded safe");
    log_sample("ch1_raw0", t, bits, g);

    /* 3. ch=1, raw=0x0001: 1.0f - raw_f == 0.0f (div0 -> FLT_MAX or +inf) */
    ITE_ADC_VCH1DATM = 0x00U;
    ITE_ADC_VCH1DATL = 0x01U;
    t = adc_read_temp_channel(1U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 1U) && (g <= 0) && (g < 85),
               "ch=1 raw=0x0001 (div0): guarded <= 0, no thermtrip");
    log_sample("ch1_raw1", t, bits, g);

    /* 4. ch=2, raw=0x0002: r_ntc = -48.0f -> logf(<0) */
    ITE_ADC_VCH2DATM = 0x00U;
    ITE_ADC_VCH2DATL = 0x02U;
    t = adc_read_temp_channel(2U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 2U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=2 raw=0x0002 (neg r_ntc -> logf(<0)): guarded safe");
    log_sample("ch2_raw2", t, bits, g);

    /* 5. ch=3, raw=0x0200 (mid-scale 512): neg r_ntc -> logf(<0) */
    ITE_ADC_VCH3DATM = 0x02U;
    ITE_ADC_VCH3DATL = 0x00U;
    t = adc_read_temp_channel(3U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 512U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=3 raw=0x0200 (512 -> neg r_ntc): guarded safe");
    log_sample("ch3_raw512", t, bits, g);

    /* 6. ch=6, raw=0x03ff (full-scale 1023): neg r_ntc -> logf(<0) */
    ITE_ADC_VCH6DATM = 0x03U;
    ITE_ADC_VCH6DATL = 0xffU;
    t = adc_read_temp_channel(6U);
    bits = float_to_bits(t);
    g = fan_guard_temp(t);
    sim_record((g_adc_raw_cache == 1023U) && ((bits == 0x41c80000UL && g == 25) || ((bits & 0x7f800000UL) == 0x7f800000UL && g == 0)),
               "ch=6 raw=0x03ff (1023 -> neg r_ntc): guarded safe");
    log_sample("ch6_raw1023", t, bits, g);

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
void smbus_slave_ab_init(uint8_t sub_a, uint8_t sub_b, uint8_t addr_arg)
{
    (void)sub_a; (void)sub_b; (void)addr_arg;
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

def compile_rel(src_c: Path, out_rel: Path, extra_inc: Path) -> None:
    cmd = [SDCC_BIN, *SDCC_UNIT_CFLAGS, f"-I{extra_inc}", "-c", str(src_c), "-o", str(out_rel)]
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
) -> Tuple[bool, int, int, str]:
    """Compile a standalone 8052 unit test with SDCC and execute in ucsim_51."""
    suite_dir = SIM_TEST_DIR / name
    suite_dir.mkdir(parents=True, exist_ok=True)

    driver_c = suite_dir / f"test_{name}.c"
    driver_c.write_text(driver_src, encoding="utf-8")

    rels: List[Path] = []
    # Driver first so main() / IVT is cleanly placed
    driver_rel = suite_dir / f"test_{name}.rel"
    compile_rel(driver_c, driver_rel, SIM_TEST_DIR)
    rels.append(driver_rel)

    for src in prod_sources:
        rel = suite_dir / f"{src.stem}.rel"
        if src.suffix == ".asm":
            assemble_rel(src, rel)
        else:
            compile_rel(src, rel, SIM_TEST_DIR)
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
        ),
        (
            "pwm",
            "pwm_solve_and_apply (src/fan_thermal.c)",
            TEST_PWM_C,
            [ROOT_DIR / "src" / "fan_thermal.c"],
            [ec_globals_rel],
            None,
            None,
        ),
        (
            "adc_temp",
            "adc_read_temp_channel + exponent guard (src/adc_sensors.c)",
            TEST_ADC_C,
            [ROOT_DIR / "src" / "adc_sensors.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
        ),
        (
            "ite_bank",
            "ite_bank.asm trampolines (__sdcc_banked_call/ret/jump)",
            TEST_ITE_BANK_C,
            [ROOT_DIR / "src" / "ite_bank.asm"],
            [],
            [("bank_probe.asm", TEST_ITE_BANK_PROBE_ASM)],
            ["-Wl-bGSINIT0=0x0070"],
        ),
        (
            "power",
            "power.c state machine, polarity, init, reset & backup",
            TEST_POWER_C,
            [ROOT_DIR / "src" / "power.c"],
            [ec_globals_rel, ec_rom_tables_rel],
            None,
            None,
        ),
    ]

    total_pass = 0
    total_fail = 0
    for idx, (sname, title, src_code, prod_srcs, shared, extra_asms, extra_ld) in enumerate(suites, 1):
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
            )
            total_pass += n_pass
            total_fail += n_fail
            if log_text:
                print(log_text)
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
