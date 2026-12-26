#!/usr/bin/env python3
"""Byte-matching verifier for ec_fw.bin (128 KiB ITE IT5570 8051 banked firmware)."""
import argparse
import hashlib
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_ORACLE = os.path.join(ROOT, "ec_fw.bin")
DEFAULT_FUNCS = os.path.join(ROOT, "tools", "functions.json")
EXPECTED_SIZE = 131072
EXPECTED_SHA256 = "07a81289f4d15b143a2cd44fa8d9d44e7081de24d6124670bba8e8a2dddff68f"

BANKS = [
    ("common", 0x00000, 0x08000, 0x0000),
    ("bank0",  0x08000, 0x10000, 0x8000),
    ("bank1",  0x10000, 0x18000, 0x8000),
    ("bank2",  0x18000, 0x20000, 0x8000),
]

# Standard 8051 instruction lengths (opcode 0x00..0xFF)
OP_LEN_8051 = [
    # 0x00..0x0F
    1, 2, 3, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x10..0x1F
    3, 2, 3, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x20..0x2F
    3, 2, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x30..0x3F
    3, 2, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x40..0x4F
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x50..0x5F
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x60..0x6F
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0x70..0x7F
    2, 2, 2, 1, 2, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    # 0x80..0x8F
    2, 2, 2, 1, 1, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    # 0x90..0x9F
    3, 2, 2, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0xA0..0xAF
    2, 2, 2, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    # 0xB0..0xBF
    2, 2, 2, 1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
    # 0xC0..0xCF
    2, 2, 2, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0xD0..0xDF
    2, 2, 2, 1, 1, 3, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2,
    # 0xE0..0xEF
    1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    # 0xF0..0xFF
    1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
]
assert len(OP_LEN_8051) == 256

# 3-byte opcodes whose +1,+2 operand bytes are 16-bit absolute addresses:
#   0x02 LJMP addr16, 0x12 LCALL addr16, 0x90 MOV DPTR,#data16
RELOC_OPCODES_16 = {0x02, 0x12, 0x90}


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def extract_func_bytes(oracle, entry):
    if "ranges" in entry:
        chunks = []
        for r in entry["ranges"]:
            fo = int(r["file_offset"], 16)
            sz = r["size"]
            chunks.append(oracle[fo:fo + sz])
        return b"".join(chunks)
    fo = int(entry["file_offset"], 16)
    sz = entry["size"]
    return oracle[fo:fo + sz]


def build_reloc_mask(code_bytes):
    """Return boolean list where True means byte is masked (16-bit LCALL/LJMP/MOV DPTR operand)."""
    n = len(code_bytes)
    mask = [False] * n
    i = 0
    while i < n:
        op = code_bytes[i]
        ln = OP_LEN_8051[op]
        if op in RELOC_OPCODES_16 and i + 2 < n:
            mask[i + 1] = True
            mask[i + 2] = True
        i += ln
    return mask


def check_oracle(oracle_path, funcs_path):
    if not os.path.isfile(oracle_path):
        print(f"FAIL: oracle file not found: {oracle_path}")
        return 1
    with open(oracle_path, "rb") as f:
        oracle = f.read()

    size_ok = len(oracle) == EXPECTED_SIZE
    sha = sha256_bytes(oracle)
    sha_ok = sha == EXPECTED_SHA256

    print(f"Oracle : {oracle_path}")
    print(f"Size   : {len(oracle)} bytes (expected {EXPECTED_SIZE}) -> {'OK' if size_ok else 'FAIL'}")
    print(f"SHA-256: {sha}")
    print(f"Expect : {EXPECTED_SHA256} -> {'OK' if sha_ok else 'FAIL'}")
    if not (size_ok and sha_ok):
        return 1

    with open(funcs_path, "r", encoding="utf-8") as f:
        meta = json.load(f)

    funcs = meta["functions"]
    contig_ok = 0
    contig_fail = 0
    noncontig_ok = 0
    noncontig_fail = 0
    asm_missing = 0
    failures = []

    for key, entry in funcs.items():
        raw = extract_func_bytes(oracle, entry)
        got_sha = sha256_bytes(raw)
        ok = (len(raw) == entry["size"]) and (got_sha == entry["sha256"])
        if entry.get("is_contiguous", True):
            if ok:
                contig_ok += 1
            else:
                contig_fail += 1
                failures.append((key, entry["name"], "contiguous", entry["sha256"], got_sha))
        else:
            if ok:
                noncontig_ok += 1
            else:
                noncontig_fail += 1
                failures.append((key, entry["name"], "non-contiguous", entry["sha256"], got_sha))
        asm_path = os.path.join(ROOT, entry["asm_path"])
        if not os.path.isfile(asm_path):
            asm_missing += 1

    print(f"Contiguous functions checked    : {contig_ok} OK, {contig_fail} FAIL")
    print(f"Non-contiguous functions checked: {noncontig_ok} OK, {noncontig_fail} FAIL")
    print(f"ASM split files missing         : {asm_missing}")
    if failures:
        for fitem in failures[:10]:
            print(f"  MISMATCH {fitem[0]} ({fitem[1]}, {fitem[2]}): expected {fitem[3][:16]}.. got {fitem[4][:16]}..")
        return 1
    if asm_missing:
        return 1
    print("ORACLE CHECK PASSED.")
    return 0


def resolve_func(funcs, query, bank=None):
    # Exact key match (e.g. bank0:0x8000)
    if query in funcs:
        return [funcs[query]]
    ql = query.lower()
    for k, v in funcs.items():
        if k.lower() == ql:
            return [v]
    # Exact name match
    by_name = [v for v in funcs.values() if v["name"] == query and (bank is None or v["bank"] == bank.lower())]
    if by_name:
        return by_name
    # Address match (0xXXXX or XXXX)
    hex_str = ql[2:] if ql.startswith("0x") else ql
    try:
        target = int(hex_str, 16)
    except ValueError:
        return []
    target_hex = f"0x{target:04x}"
    return [v for v in funcs.values() if v["vaddr"].lower() == target_hex and (bank is None or v["bank"] == bank.lower())]


def diff_func(oracle_path, funcs_path, query, bin_path, reloc_aware=False, bank=None, offset=0, length=None):
    with open(oracle_path, "rb") as f:
        oracle = f.read()
    with open(funcs_path, "r", encoding="utf-8") as f:
        meta = json.load(f)
    matches = resolve_func(meta["functions"], query, bank=bank)
    if not matches:
        print(f"ERROR: function '{query}' not found in {funcs_path}")
        return 2
    if len(matches) > 1:
        cands = ", ".join(f"{m['bank']}:{m['vaddr']}({m['name']})" for m in matches)
        print(f"ERROR: ambiguous query '{query}'; pass --bank. Candidates: {cands}")
        return 2
    entry = matches[0]
    expected = extract_func_bytes(oracle, entry)

    with open(bin_path, "rb") as f:
        raw_bin = f.read()
    actual = raw_bin[offset:] if length is None else raw_bin[offset:offset + length]

    mask = build_reloc_mask(expected) if reloc_aware else [False] * len(expected)
    mode = "reloc-aware (masking 16-bit LCALL/LJMP/MOV DPTR operands)" if reloc_aware else "strict exact"
    print(f"Function: {entry['name']} ({entry['bank']}:{entry['vaddr']}, file {entry['file_offset']}, {len(expected)} bytes)")
    print(f"Candidate: {bin_path} ({len(actual)} bytes)  Mode: {mode}")

    if len(actual) != len(expected):
        print(f"LENGTH MISMATCH: expected {len(expected)} bytes, got {len(actual)} bytes")

    cmp_len = min(len(expected), len(actual))
    diffs = []
    masked_count = 0
    for i in range(cmp_len):
        if mask[i]:
            masked_count += 1
            continue
        if expected[i] != actual[i]:
            diffs.append((i, expected[i], actual[i]))

    if reloc_aware:
        print(f"Masked bytes: {masked_count}")

    if not diffs and len(actual) == len(expected):
        print("MATCH!")
        return 0

    print(f"MISMATCH: {len(diffs)} differing byte(s) within common {cmp_len} bytes")
    for idx, eb, ab in diffs[:32]:
        vaddr = int(entry["vaddr"], 16) + idx
        print(f"  +0x{idx:04x} (0x{vaddr:04x}): expected 0x{eb:02x}, got 0x{ab:02x}")
    if len(diffs) > 32:
        print(f"  ... ({len(diffs) - 32} more differing bytes)")
    return 1


def verify_full(oracle_path, bin_path):
    with open(oracle_path, "rb") as f:
        oracle = f.read()
    with open(bin_path, "rb") as f:
        actual = f.read()

    if len(oracle) != EXPECTED_SIZE:
        print(f"ERROR: oracle size is {len(oracle)}, expected {EXPECTED_SIZE}")
        return 2
    if len(actual) != EXPECTED_SIZE:
        print(f"FAIL: rebuilt binary size is {len(actual)}, expected {EXPECTED_SIZE}")
        return 1

    o_sha = sha256_bytes(oracle)
    a_sha = sha256_bytes(actual)
    print(f"Oracle : {o_sha}")
    print(f"Actual : {a_sha}")

    total_match = sum(1 for i in range(EXPECTED_SIZE) if oracle[i] == actual[i])
    print(f"Overall: {total_match} / {EXPECTED_SIZE} bytes matched ({100.0 * total_match / EXPECTED_SIZE:.4f}%)")
    print("Per-bank:")
    for bname, start, end, vbase in BANKS:
        bm = sum(1 for i in range(start, end) if oracle[i] == actual[i])
        blen = end - start
        print(f"  {bname:<6}: {bm:5d} / {blen} ({100.0 * bm / blen:.4f}%)")

    diffs = []
    for i in range(EXPECTED_SIZE):
        if oracle[i] != actual[i]:
            diffs.append((i, oracle[i], actual[i]))
            if len(diffs) >= 20:
                break
    if diffs:
        print("First differing offsets:")
        for off, ob, ab in diffs:
            bname, vaddr = "?", off
            for bn, st, en, vb in BANKS:
                if st <= off < en:
                    bname = bn
                    vaddr = vb + (off - st)
                    break
            print(f"  file 0x{off:05x} ({bname}:0x{vaddr:04x}): expected 0x{ob:02x}, got 0x{ab:02x}")
        return 1

    print("FULL 128 KiB EXACT MATCH!")
    return 0


def main():
    parser = argparse.ArgumentParser(description="Verify ec_fw.bin oracle, single functions, or full rebuilt binary.")
    parser.add_argument("--oracle", default=DEFAULT_ORACLE, help="Path to oracle ec_fw.bin.")
    parser.add_argument("--functions", default=DEFAULT_FUNCS, help="Path to tools/functions.json.")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--check-oracle", action="store_true", help="Verify oracle size, SHA-256, and every function hash.")
    group.add_argument("--func", help="Function name, key (bank:0xXXXX), or vaddr to diff.")
    group.add_argument("--full", help="Path to full 128 KiB rebuilt binary to compare against oracle.")
    parser.add_argument("--bin", help="Compiled function binary path (required with --func).")
    parser.add_argument("--bank", help="Bank disambiguator for --func when using vaddr.")
    parser.add_argument("--offset", type=lambda x: int(x, 0), default=0, help="Byte offset inside --bin (default: 0).")
    parser.add_argument("--size", type=lambda x: int(x, 0), default=None, help="Byte length to slice from --bin.")
    parser.add_argument("--reloc-aware", action="store_true", help="Mask 16-bit LCALL/LJMP/MOV DPTR operand bytes.")
    args = parser.parse_args()

    if args.check_oracle:
        sys.exit(check_oracle(args.oracle, args.functions))
    if args.func:
        if not args.bin:
            parser.error("--func requires --bin <path>")
        sys.exit(diff_func(args.oracle, args.functions, args.func, args.bin,
                           reloc_aware=args.reloc_aware, bank=args.bank,
                           offset=args.offset, length=args.size))
    if args.full:
        sys.exit(verify_full(args.oracle, args.full))


if __name__ == "__main__":
    main()
