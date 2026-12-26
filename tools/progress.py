#!/usr/bin/env python3
"""Tier 1-3 decompilation cleanliness and oracle progress tracker."""
import argparse
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FUNCS_JSON = os.path.join(ROOT, "tools", "functions.json")
ORACLE_BIN = os.path.join(ROOT, "ec_fw.bin")
SRC_DIR = os.path.join(ROOT, "src")

# Tier 1: Ghidra locals / decompiler artifacts
TIER1_PATTERNS = [
    ("uVar", re.compile(r"\buVar\d+\b")),
    ("bVar", re.compile(r"\bbVar\d+\b")),
    ("cVar", re.compile(r"\bcVar\d+\b")),
    ("iVar", re.compile(r"\biVar\d+\b")),
    ("p*Var", re.compile(r"\bp[a-z]+Var\d+\b")),
    ("param_", re.compile(r"\bparam_\d+\b")),
    ("CONCAT", re.compile(r"\bCONCAT\d+\b")),
    ("ZEXT", re.compile(r"\bZEXT\d+\b")),
    ("SEXT", re.compile(r"\bSEXT\d+\b")),
    ("CARRY", re.compile(r"\bCARRY\d+\b")),
    ("undefined", re.compile(r"\bundefined\d*\b")),
    ("in_REG", re.compile(r"\bin_[A-Z0-9]+\b")),
    ("extraout_", re.compile(r"\bextraout_")),
]

# Tier 2: Raw addresses / un-named Ghidra symbols / placeholders
TIER2_PATTERNS = [
    ("FUN_", re.compile(r"\bFUN_")),
    ("fn_Bx_", re.compile(r"\bfn_B[0-2]_")),
    ("DAT_", re.compile(r"\bDAT_")),
    ("EXTMEM", re.compile(r"\b[ubc]EXTMEM[0-9a-fA-F]+\b")),
    ("stub_Bx_", re.compile(r"\bstub_B[0-2]_")),
    ("intc_c_", re.compile(r"\bintc_c_")),
    ("unclassified", re.compile(r"\bunclassified\b|unclassified")),
]

# Function definition matcher (conservative C function header)
FUNC_DEF_RE = re.compile(
    r"^(?:static\s+|extern\s+|inline\s+|__reentrant\s+|reentrant\s+)*"
    r"[A-Za-z_][A-Za-z0-9_\s\*]*?\b([A-Za-z_][A-Za-z0-9_]*)\s*\([^;{}]*\)\s*(?:interrupt\s+\d+\s*)?(?:using\s+\d+\s*)?\{",
    re.MULTILINE,
)
EXTERN_RE = re.compile(r"^\s*extern\b")
PREPROC_RE = re.compile(r"^\s*#")
TYPEDEF_RE = re.compile(r"^\s*typedef\b")
FWD_DECL_RE = re.compile(
    r"^\s*(?:const\s+|volatile\s+|xdata\s+|idata\s+|pdata\s+|code\s+|bit\s+|sbit\s+|sfr\s+|sfr16\s+|unsigned\s+|signed\s+|struct\s+|union\s+|enum\s+)*"
    r"[A-Za-z_][A-Za-z0-9_\s\*]*?\b[A-Za-z_][A-Za-z0-9_]*\s*\([^;{}]*\)\s*;\s*$"
)
C_KEYWORDS = {
    "if", "else", "for", "while", "do", "switch", "case", "default",
    "return", "break", "continue", "goto", "sizeof",
}


def strip_c_comments_and_strings(text):
    """Replace comments and string/char literal bodies with spaces while preserving newlines."""
    out = []
    i = 0
    n = len(text)
    state = "code"
    while i < n:
        c = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if state == "code":
            if c == "/" and nxt == "*":
                out.append("  ")
                i += 2
                state = "block_comment"
            elif c == "/" and nxt == "/":
                out.append("  ")
                i += 2
                state = "line_comment"
            elif c == '"':
                out.append('"')
                i += 1
                state = "string"
            elif c == "'":
                out.append("'")
                i += 1
                state = "char"
            else:
                out.append(c)
                i += 1
        elif state == "block_comment":
            if c == "*" and nxt == "/":
                out.append("  ")
                i += 2
                state = "code"
            else:
                out.append("\n" if c == "\n" else " ")
                i += 1
        elif state == "line_comment":
            if c == "\n":
                out.append("\n")
                i += 1
                state = "code"
            else:
                out.append(" ")
                i += 1
        elif state == "string":
            if c == "\\" and i + 1 < n:
                out.append(" ")
                out.append("\n" if nxt == "\n" else " ")
                i += 2
            elif c == '"':
                out.append('"')
                i += 1
                state = "code"
            else:
                out.append("\n" if c == "\n" else " ")
                i += 1
        elif state == "char":
            if c == "\\" and i + 1 < n:
                out.append(" ")
                out.append("\n" if nxt == "\n" else " ")
                i += 2
            elif c == "'":
                out.append("'")
                i += 1
                state = "code"
            else:
                out.append("\n" if c == "\n" else " ")
                i += 1
    return "".join(out)


def count_non_empty_bytes(oracle, entry):
    if "ranges" in entry:
        total = 0
        for r in entry["ranges"]:
            fo = int(r["file_offset"], 16)
            sz = r["size"]
            total += sum(1 for b in oracle[fo:fo + sz] if b not in (0x00, 0xFF))
        return total
    fo = int(entry["file_offset"], 16)
    sz = entry["size"]
    return sum(1 for b in oracle[fo:fo + sz] if b not in (0x00, 0xFF))


def analyze_c_file(path, known_names):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        raw = f.read()
    stripped = strip_c_comments_and_strings(raw)
    lines = stripped.splitlines()

    code_lines = 0
    extern_boilerplate_lines = 0
    t1_clean_lines = 0
    t2_clean_lines = 0
    t3_clean_lines = 0
    t1_hits = {}
    t2_hits = {}
    defined_funcs = []

    brace_depth = 0
    # Scan top-level function definitions using stripped text
    for m in FUNC_DEF_RE.finditer(stripped):
        fname = m.group(1)
        if fname not in C_KEYWORDS and fname in known_names:
            defined_funcs.append(fname)

    for line in lines:
        s = line.strip()
        if not s:
            continue
        is_boilerplate = (
            bool(PREPROC_RE.match(s))
            or bool(EXTERN_RE.match(s))
            or (brace_depth == 0 and (bool(TYPEDEF_RE.match(s)) or bool(FWD_DECL_RE.match(s))))
        )
        brace_depth += s.count("{") - s.count("}")
        if brace_depth < 0:
            brace_depth = 0

        if is_boilerplate:
            extern_boilerplate_lines += 1
            continue

        code_lines += 1
        line_t1_dirty = False
        line_t2_dirty = False

        for label, rx in TIER1_PATTERNS:
            hits = len(rx.findall(s))
            if hits:
                line_t1_dirty = True
                t1_hits[label] = t1_hits.get(label, 0) + hits

        for label, rx in TIER2_PATTERNS:
            hits = len(rx.findall(s))
            if hits:
                line_t2_dirty = True
                t2_hits[label] = t2_hits.get(label, 0) + hits

        if not line_t1_dirty:
            t1_clean_lines += 1
            if not line_t2_dirty:
                t2_clean_lines += 1
                # Tier 3: T1+T2 clean code line with real named symbols
                t3_clean_lines += 1

    def pct(n, d):
        return round(100.0 * n / d, 2) if d > 0 else 100.0

    rel_path = os.path.relpath(path, ROOT)
    return {
        "file": rel_path,
        "code_lines": code_lines,
        "extern_boilerplate_lines": extern_boilerplate_lines,
        "t1_clean_lines": t1_clean_lines,
        "t2_clean_lines": t2_clean_lines,
        "t3_clean_lines": t3_clean_lines,
        "t1_pct": pct(t1_clean_lines, code_lines),
        "t2_pct": pct(t2_clean_lines, code_lines),
        "t3_pct": pct(t3_clean_lines, code_lines),
        "t1_hits": t1_hits,
        "t2_hits": t2_hits,
        "defined_functions": defined_funcs,
    }


def main():
    parser = argparse.ArgumentParser(description="Track Tier 1-3 cleanliness and oracle matching progress.")
    parser.add_argument("--json", action="store_true", help="Output structured JSON.")
    parser.add_argument("--dirty", nargs="?", const=10, type=int, default=None,
                        help="Show top N dirtiest files by Tier 3 percentage (default: 10).")
    parser.add_argument("--src", default=SRC_DIR, help="Source directory to scan (default: src/).")
    parser.add_argument("--functions", default=FUNCS_JSON, help="Path to tools/functions.json.")
    parser.add_argument("--oracle", default=ORACLE_BIN, help="Path to ec_fw.bin.")
    args = parser.parse_args()

    with open(args.functions, "r", encoding="utf-8") as f:
        meta = json.load(f)
    with open(args.oracle, "rb") as f:
        oracle = f.read()

    funcs = meta["functions"]
    name_to_key = {v["name"]: k for k, v in funcs.items()}
    known_names = set(name_to_key.keys())

    # Scan src/
    src_files = []
    if os.path.isdir(args.src):
        for dirpath, _, filenames in os.walk(args.src):
            for fn in sorted(filenames):
                if fn.endswith(".c"):
                    src_files.append(os.path.join(dirpath, fn))
    src_files.sort()

    file_reports = [analyze_c_file(p, known_names) for p in src_files]
    funcs_in_src = set()
    for fr in file_reports:
        for fn in fr["defined_functions"]:
            funcs_in_src.add(fn)

    # Oracle & status counts
    total_funcs = len(funcs)
    total_code_bytes = 0
    total_non_empty_bytes = 0
    matched_bytes = 0
    matched_non_empty_bytes = 0
    matched_count = 0
    non_matching_count = 0
    asm_count = 0

    for k, entry in funcs.items():
        sz = entry["size"]
        ne = count_non_empty_bytes(oracle, entry)
        total_code_bytes += sz
        total_non_empty_bytes += ne
        status = entry.get("status", "asm")
        if status == "matched":
            matched_count += 1
            matched_bytes += sz
            matched_non_empty_bytes += ne
        elif status == "non_matching" or entry["name"] in funcs_in_src:
            non_matching_count += 1
        else:
            asm_count += 1

    # Aggregate cleanliness stats
    tot_code_lines = sum(fr["code_lines"] for fr in file_reports)
    tot_boilerplate = sum(fr["extern_boilerplate_lines"] for fr in file_reports)
    tot_t1 = sum(fr["t1_clean_lines"] for fr in file_reports)
    tot_t2 = sum(fr["t2_clean_lines"] for fr in file_reports)
    tot_t3 = sum(fr["t3_clean_lines"] for fr in file_reports)
    agg_t1_hits = {}
    agg_t2_hits = {}
    for fr in file_reports:
        for k, v in fr["t1_hits"].items():
            agg_t1_hits[k] = agg_t1_hits.get(k, 0) + v
        for k, v in fr["t2_hits"].items():
            agg_t2_hits[k] = agg_t2_hits.get(k, 0) + v

    def pct(n, d):
        return round(100.0 * n / d, 2) if d > 0 else 0.0

    report = {
        "oracle_progress": {
            "matched_non_empty_bytes": matched_non_empty_bytes,
            "total_non_empty_code_bytes": total_non_empty_bytes,
            "matched_non_empty_pct": pct(matched_non_empty_bytes, total_non_empty_bytes),
            "matched_bytes": matched_bytes,
            "total_code_bytes": total_code_bytes,
            "matched_pct": pct(matched_bytes, total_code_bytes),
            "total_functions": total_funcs,
            "matched_functions": matched_count,
            "non_matching_functions": non_matching_count,
            "asm_only_functions": asm_count,
        },
        "cleanliness": {
            "src_dir": os.path.relpath(args.src, ROOT),
            "src_file_count": len(file_reports),
            "code_lines": tot_code_lines,
            "extern_boilerplate_lines": tot_boilerplate,
            "tier1_clean_lines": tot_t1,
            "tier1_pct": pct(tot_t1, tot_code_lines),
            "tier2_clean_lines": tot_t2,
            "tier2_pct": pct(tot_t2, tot_code_lines),
            "tier3_clean_lines": tot_t3,
            "tier3_pct": pct(tot_t3, tot_code_lines),
            "tier1_artifact_hits": agg_t1_hits,
            "tier2_artifact_hits": agg_t2_hits,
        },
    }

    sorted_dirty = sorted(file_reports, key=lambda r: (r["t3_pct"], -r["code_lines"], r["file"]))
    if args.dirty is not None:
        report["dirty_files"] = sorted_dirty[: max(0, args.dirty)]

    if args.json:
        print(json.dumps(report, indent=2))
        return

    op = report["oracle_progress"]
    cl = report["cleanliness"]
    print("=== Oracle Progress ===")
    print(f"Matched bytes (non-empty): {op['matched_non_empty_bytes']:,} / {op['total_non_empty_code_bytes']:,} ({op['matched_non_empty_pct']:.2f}%)")
    print(f"Matched bytes (all code) : {op['matched_bytes']:,} / {op['total_code_bytes']:,} ({op['matched_pct']:.2f}%)")
    print(f"Functions                : {op['matched_functions']} matched | {op['non_matching_functions']} non_matching | {op['asm_only_functions']} asm-only ({op['total_functions']} total)")
    print()
    print("=== Tier 1-3 Cleanliness ===")
    if cl["src_file_count"] == 0:
        print(f"No .c files found in {cl['src_dir']}/ yet (0 code lines, 0 extern/boilerplate lines).")
    else:
        print(f"Files scanned            : {cl['src_file_count']} ({cl['code_lines']:,} code lines, {cl['extern_boilerplate_lines']:,} extern/boilerplate lines)")
        print(f"Tier 1 (No Ghidra locals): {cl['tier1_clean_lines']:,} / {cl['code_lines']:,} ({cl['tier1_pct']:.2f}%)")
        print(f"Tier 2 (No raw offsets)  : {cl['tier2_clean_lines']:,} / {cl['code_lines']:,} ({cl['tier2_pct']:.2f}%)")
        print(f"Tier 3 (Fully named)     : {cl['tier3_clean_lines']:,} / {cl['code_lines']:,} ({cl['tier3_pct']:.2f}%)")
        if agg_t1_hits:
            top1 = ", ".join(f"{k}={v}" for k, v in sorted(agg_t1_hits.items(), key=lambda kv: -kv[1]))
            print(f"  T1 hits                : {top1}")
        if agg_t2_hits:
            top2 = ", ".join(f"{k}={v}" for k, v in sorted(agg_t2_hits.items(), key=lambda kv: -kv[1]))
            print(f"  T2 hits                : {top2}")

    if args.dirty is not None:
        print()
        print(f"=== Top {args.dirty} Dirtiest Files (by Tier 3 %) ===")
        if not sorted_dirty:
            print("  (none — src/ has no .c files)")
        else:
            for fr in sorted_dirty[: max(0, args.dirty)]:
                print(f"  {fr['t3_pct']:6.2f}%  T1={fr['t1_pct']:6.2f}%  T2={fr['t2_pct']:6.2f}%  "
                      f"code={fr['code_lines']:4d}  boil={fr['extern_boilerplate_lines']:3d}  {fr['file']}")


if __name__ == "__main__":
    main()
