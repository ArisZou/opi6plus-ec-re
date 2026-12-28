#!/usr/bin/env python3
"""Safely splice a 128 KiB IT5570E EC image into an 8 MiB Orange Pi 6 Plus SPI dump.

Layout of the shared 8 MiB SPI NOR flash:
  0x000000..0x00FFFF : preserved byte-for-byte
  0x010000..0x02FFFF : EC firmware slot (131,072 B; verified against stock V1.13 SHA-256)
    0x010040..0x01006F : 48-byte ITE mirror header (ITEHDR)
  0x030000..0x7FFFFF : preserved byte-for-byte (includes 0x100000+ SoC secure boot chain)
"""

from __future__ import annotations

import argparse
import hashlib
import os
from pathlib import Path
import string
import sys
import tempfile

SPI_DUMP_SIZE = 8 * 1024 * 1024  # 8,388,608 B (0x800000)
EC_OFFSET = 0x10000
EC_SIZE = 128 * 1024  # 131,072 B (0x20000)
EC_END = EC_OFFSET + EC_SIZE  # 0x30000 (exclusive)

ITEHDR_OFFSET = 0x0040
ITEHDR_SIZE = 48
ITEHDR_END = ITEHDR_OFFSET + ITEHDR_SIZE  # 0x0070 (exclusive)

SECURE_BOOT_OFFSET = 0x100000

STOCK_V113_EC_SHA256 = (
    "07a81289f4d15b143a2cd44fa8d9d44e7081de24d6124670bba8e8a2dddff68f"
)

HEX_CHARS = set(string.hexdigits)


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def fail(msg: str) -> None:
    print(f"ERROR: {msg}", file=sys.stderr)
    sys.exit(1)


def is_valid_sha256(value: str) -> bool:
    return len(value) == 64 and all(c in HEX_CHARS for c in value)


def format_hex_lines(data: bytes, base_offset: int, width: int = 16) -> str:
    lines = []
    for i in range(0, len(data), width):
        chunk = data[i : i + width]
        hex_part = " ".join(f"{b:02x}" for b in chunk)
        lines.append(f"  0x{base_offset + i:04x}: {hex_part}")
    return "\n".join(lines)


def write_and_verify_atomic(
    out_path: Path,
    dump_data: bytes,
    ec_data: bytes,
) -> bytes:
    """Write spliced image to a temp file, read back from disk, verify, then replace."""
    spliced = dump_data[:EC_OFFSET] + ec_data + dump_data[EC_END:]
    if len(spliced) != SPI_DUMP_SIZE:
        fail(f"internal error: assembled size {len(spliced)} != {SPI_DUMP_SIZE}")

    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb",
            dir=out_path.parent,
            prefix=f".{out_path.name}.",
            suffix=".tmp",
            delete=False,
        ) as tmp:
            tmp_path = Path(tmp.name)
            tmp.write(spliced)
            tmp.flush()
            os.fsync(tmp.fileno())

        written = tmp_path.read_bytes()
        if len(written) != SPI_DUMP_SIZE:
            fail(f"read-back size mismatch: {len(written)} != {SPI_DUMP_SIZE}")
        if written[:EC_OFFSET] != dump_data[:EC_OFFSET]:
            fail("read-back verification failed: prefix 0x000000..0x00FFFF differs")
        if written[EC_OFFSET:EC_END] != ec_data:
            fail("read-back verification failed: spliced EC slice 0x010000..0x02FFFF differs")
        if written[EC_END:] != dump_data[EC_END:]:
            fail("read-back verification failed: suffix 0x030000..0x7FFFFF differs")
        if written[SECURE_BOOT_OFFSET:] != dump_data[SECURE_BOOT_OFFSET:]:
            fail("read-back verification failed: secure boot region 0x100000+ differs")

        os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, out_path)
        tmp_path = None
        return written
    finally:
        if tmp_path is not None and tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Verify an 8 MiB SPI NOR dump's EC slot and splice a 128 KiB EC firmware "
            "image into a new copy."
        )
    )
    parser.add_argument("dump", type=Path, help="Input 8 MiB stock SPI NOR dump")
    parser.add_argument(
        "ec_bin", type=Path, help="Input 128 KiB EC firmware (e.g. build/ec_fw_sdcc.bin)"
    )
    parser.add_argument(
        "output",
        type=Path,
        nargs="?",
        default=None,
        help="Output path for the spliced 8 MiB image (optional with --dry-run)",
    )
    parser.add_argument(
        "--expected-ec-sha256",
        default=STOCK_V113_EC_SHA256,
        help=f"Expected SHA-256 of dump 0x10000..0x2FFFF (default: stock V1.13 {STOCK_V113_EC_SHA256})",
    )
    parser.add_argument(
        "--allow-nonstock-dump",
        action="store_true",
        help="Skip the dump 0x10000..0x2FFFF SHA-256 check (ITEHDR is still checked)",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="Allow overwriting an existing output file (never overwrites dump or ec_bin)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Run all validation checks without writing an output file",
    )
    args = parser.parse_args()
    if not args.dry_run and args.output is None:
        parser.error("output path is required unless --dry-run is specified")
    return args


def main() -> None:
    args = parse_args()
    dump_path: Path = args.dump
    ec_path: Path = args.ec_bin
    out_path: Path | None = args.output
    expected_sha = args.expected_ec_sha256.strip().lower()

    if not args.allow_nonstock_dump and not is_valid_sha256(expected_sha):
        fail(f"--expected-ec-sha256 must be 64 hex characters, got: {args.expected_ec_sha256!r}")

    if not dump_path.is_file():
        fail(f"dump file not found: {dump_path}")
    if not ec_path.is_file():
        fail(f"EC image not found: {ec_path}")

    if out_path is not None:
        if out_path.is_dir():
            fail(f"output path is a directory: {out_path}")
        if out_path.exists():
            if os.path.samefile(out_path, dump_path) or os.path.samefile(out_path, ec_path):
                fail("output path must not be the same file as dump or ec_bin")
            if not args.dry_run and not args.force:
                fail(f"output file already exists: {out_path} (pass --force to overwrite)")
        elif not args.dry_run and not out_path.parent.is_dir():
            fail(f"output parent directory does not exist: {out_path.parent}")

    dump_data = dump_path.read_bytes()
    ec_data = ec_path.read_bytes()

    if len(dump_data) != SPI_DUMP_SIZE:
        fail(f"{dump_path}: expected exactly {SPI_DUMP_SIZE} bytes (8 MiB), got {len(dump_data)}")
    if len(ec_data) != EC_SIZE:
        fail(f"{ec_path}: expected exactly {EC_SIZE} bytes (128 KiB), got {len(ec_data)}")

    stock_slice = dump_data[EC_OFFSET:EC_END]
    stock_slice_sha = sha256_hex(stock_slice)
    ec_sha = sha256_hex(ec_data)
    dump_sha = sha256_hex(dump_data)

    if args.allow_nonstock_dump:
        print(
            f"WARNING: skipping stock EC SHA-256 check; dump slice is {stock_slice_sha}",
            file=sys.stderr,
        )
    elif stock_slice_sha != expected_sha:
        fail(
            f"dump slice 0x{EC_OFFSET:05x}..0x{EC_END - 1:05x} SHA-256 mismatch:\n"
            f"  expected: {expected_sha}\n"
            f"  actual:   {stock_slice_sha}\n"
            "  (refusing to splice onto an unexpected or shifted dump; pass "
            "--allow-nonstock-dump only if intentional)"
        )

    stock_hdr = stock_slice[ITEHDR_OFFSET:ITEHDR_END]
    new_hdr = ec_data[ITEHDR_OFFSET:ITEHDR_END]
    blank_patterns = (b"\x00" * ITEHDR_SIZE, b"\xff" * ITEHDR_SIZE)
    if stock_hdr in blank_patterns:
        fail(
            f"dump ITEHDR at 0x{EC_OFFSET + ITEHDR_OFFSET:05x}..0x{EC_OFFSET + ITEHDR_END - 1:05x} "
            "is blank (all 0x00 or all 0xFF)"
        )
    if new_hdr != stock_hdr:
        first = next(i for i, (a, b) in enumerate(zip(stock_hdr, new_hdr)) if a != b)
        fail(
            f"48-byte ITEHDR mismatch at EC+0x{ITEHDR_OFFSET + first:04x} "
            f"(SPI+0x{EC_OFFSET + ITEHDR_OFFSET + first:05x}): "
            f"stock=0x{stock_hdr[first]:02x}, new=0x{new_hdr[first]:02x}\n"
            f"Stock ITEHDR (dump 0x{EC_OFFSET + ITEHDR_OFFSET:05x}):\n"
            f"{format_hex_lines(stock_hdr, ITEHDR_OFFSET)}\n"
            f"New ITEHDR (ec_bin 0x{ITEHDR_OFFSET:04x}):\n"
            f"{format_hex_lines(new_hdr, ITEHDR_OFFSET)}"
        )

    changed_bytes = sum(a != b for a, b in zip(stock_slice, ec_data))
    prefix_sha = sha256_hex(dump_data[:EC_OFFSET])
    suffix_sha = sha256_hex(dump_data[EC_END:])
    secboot_sha = sha256_hex(dump_data[SECURE_BOOT_OFFSET:])
    hdr_sha = sha256_hex(new_hdr)

    print(f"Input dump : {dump_path} ({len(dump_data)} B, sha256 {dump_sha})")
    print(f"  0x10000..0x2FFFF : {stock_slice_sha} ({'SKIPPED' if args.allow_nonstock_dump else 'OK: matches expected'})")
    print(f"  ITEHDR 0x40..0x6F: {hdr_sha} (OK: 48 B exact match)")
    print(f"New EC bin : {ec_path} ({len(ec_data)} B, sha256 {ec_sha})")
    print(f"  Delta vs dump    : {changed_bytes} / {EC_SIZE} bytes changed")
    if changed_bytes == 0:
        print("  NOTE: new EC image is byte-for-byte identical to the slice in the dump.")

    if args.dry_run:
        print("Dry run complete; no file written.")
        return

    assert out_path is not None
    written = write_and_verify_atomic(out_path, dump_data, ec_data)
    out_sha = sha256_hex(written)

    print(f"Output file: {out_path} ({len(written)} B, sha256 {out_sha})")
    print(f"  0x000000..0x00FFFF : OK (65,536 B untouched, sha256 {prefix_sha})")
    print(f"  0x010000..0x02FFFF : OK (131,072 B verified on read-back)")
    print(f"  0x030000..0x7FFFFF : OK (8,192,000 B untouched, sha256 {suffix_sha})")
    print(f"  0x100000..0x7FFFFF : OK (7,340,032 B untouched, sha256 {secboot_sha})")


if __name__ == "__main__":
    main()
