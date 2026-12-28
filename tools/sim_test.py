#!/usr/bin/env python3
"""Automated headless ucsim_51 (8052) simulation & unit test harness.

Runs with Python 3 stdlib + /usr/bin/ucsim_51 (no external dependencies):
  1. Full-firmware boot smoke test on build/ec_fw_sdcc.ihx:
       - Parses symbol addresses dynamically from build/ec_fw_sdcc.map.
       - Verifies reset reaches _main, _ec_main_entry, and _ec_warm_boot_entry.
       - Asserts SP == __start__stack + 1 at each entry point.
       - Verifies ec_init_xdata_defaults() unpacked g_ec_version_str in XRAM.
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
SIM_LOG_MAX = 0x0800  # 2048 bytes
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
        m = re.match(r"^\s*0x([0-9A-Fa-f]{4,6})\s+(.*)$", line)
        if not m:
            continue
        base = int(m.group(1), 16)
        if base < (start_addr & ~0x7) or base > end_addr:
            continue
        # ucsim_51 dump lines show up to 8 hex bytes followed by ASCII gutter:
        #   0x9109                      45 43 20 56 31 2e 31 33 EC V1.13
        # Extract leading space-separated two-hex-digit tokens before ASCII column.
        rest = m.group(2)
        # Note: ucsim pads alignment with spaces before the first byte on unaligned starts.
        toks = re.findall(r"(?:^|\s)([0-9a-fA-F]{2})(?=\s)", rest)
        # At most 8 bytes per ucsim dump line (and stop before ASCII gutter)
        hex_part = re.match(r"^\s*((?:[0-9a-fA-F]{2}\s+){1,8})", rest)
        if not hex_part:
            continue
        byte_strs = hex_part.group(1).split()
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
        "dump xram 0x9109 0x911e",     # g_ec_version_str[22]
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

    # Verify ec_init_xdata_defaults() unpacked g_ec_version_str at XDATA 0x9109
    ver_bytes = parse_xram_dump(out, 0x9109, 22)
    exp_ver = b"EC V1.13-0123456789AB\x00"
    if ver_bytes == exp_ver:
        notes.append(f"  [PASS] XDATA 0x9109 defaults  g_ec_version_str={ver_bytes[:-1].decode('ascii')!r}")
    else:
        ok = False
        notes.append(f"  [FAIL] XDATA 0x9109 defaults  got={ver_bytes!r} exp={exp_ver!r}")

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
#define SIM_LOG_CAP        2048U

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
# Standalone SDCC unit test builder & runner
# ---------------------------------------------------------------------------

def compile_rel(src_c: Path, out_rel: Path, extra_inc: Path) -> None:
    cmd = [SDCC_BIN, *SDCC_UNIT_CFLAGS, f"-I{extra_inc}", "-c", str(src_c), "-o", str(out_rel)]
    proc = subprocess.run(cmd, text=True, capture_output=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"SDCC compile failed for {src_c}:\n{proc.stderr}\n{proc.stdout}")


def run_unit_suite(
    name: str,
    driver_src: str,
    prod_sources: List[Path],
    shared_rels: List[Path],
    timeout: float = 15.0,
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
        compile_rel(src, rel, SIM_TEST_DIR)
        rels.append(rel)

    rels.extend(shared_rels)

    ihx_out = suite_dir / f"test_{name}.ihx"
    map_out = suite_dir / f"test_{name}.map"
    link_cmd = [SDCC_BIN, *SDCC_UNIT_LDFLAGS, *[str(r) for r in rels], "-o", str(ihx_out)]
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
        ),
        (
            "pwm",
            "pwm_solve_and_apply (src/fan_thermal.c)",
            TEST_PWM_C,
            [ROOT_DIR / "src" / "fan_thermal.c"],
            [ec_globals_rel],
        ),
        (
            "adc_temp",
            "adc_read_temp_channel + exponent guard (src/adc_sensors.c)",
            TEST_ADC_C,
            [ROOT_DIR / "src" / "adc_sensors.c"],
            [ec_globals_rel, ec_rom_tables_rel],
        ),
    ]

    total_pass = 0
    total_fail = 0
    for idx, (sname, title, src_code, prod_srcs, shared) in enumerate(suites, 1):
        print(f"\n[Suite {idx}] {title}")
        try:
            ok, n_pass, n_fail, log_text = run_unit_suite(
                sname, src_code, prod_srcs, shared, timeout=args.timeout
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
