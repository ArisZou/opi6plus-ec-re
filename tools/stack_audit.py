#!/usr/bin/env python3
"""Static stack usage & call-graph analyzer for SDCC 4.6.0 MCS-51 (--stack-auto).

Parses build/*.asm and build/ec_fw_sdcc.mem to compute:
  - Per-function exact stack usage (_bp, local frame, DPTR saves, inc/dec sp,
    pushed call args, saved regs, banked 3B vs unbanked 2B return address,
    ISR 2B hardware PC push + saved context).
  - Complete call graph from _main AND all 5 ISRs:
      _isr_timer0, _isr_timer1, _isr_timer2, _isr_ext1_intc,
      _isr_uart0_clear_flags
    Explicitly reports all ISR-reachable functions (reentrancy safety check).
  - Top 10 deepest main-thread call chains + worst-case single ISR depth +
    total peak (max_main + max_isr) vs available SSEG bytes.
  - Exits non-zero if max_main + max_isr > SSEG - MARGIN (default 32 bytes).
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

ISRS = [
    "_isr_timer0",
    "_isr_timer1",
    "_isr_timer2",
    "_isr_ext1_intc",
    "_isr_uart0_clear_flags",
]

# SDCC library helpers called via lcall/acall that do not appear in build/*.asm.
# Conservative upper bounds for stack usage (bytes pushed inside helper, excl. 2B ret).
LIB_STACK_BYTES: Dict[str, int] = {
    "__sdcc_banked_call": 3,   # transient: 2B target addr + 1B IE (note: callee edge already counts 1B P1)
    "__sdcc_banked_ret": 1,    # transient: 1B IE
    "__sdcc_banked_jump": 3,   # transient: 2B target addr + 1B IE
    "__sdcc_call_dptr": 0,     # indirect jump to dptr; 0B extra beyond caller's lcall (2B)
    "__gptrget": 0,
    "__gptrput": 0,
    "__mulint": 0,
    "__divuint": 0,
    "__divsint": 2,
    "__moduint": 0,
    "__mullong": 4,
    "__divulong": 4,
    "___uchar2fs": 2,
    "___uint2fs": 2,
    "___ulong2fs": 4,
    "___fs2uchar": 2,
    "___fs2uint": 2,
    "___fs2sint": 2,
    "___fs2ulong": 4,
    "___fsadd": 6,
    "___fssub": 6,
    "___fsmul": 6,
    "___fsdiv": 6,
    "___fslt": 4,
}


@dataclass
class CallEdge:
    callee: str
    sp_at_call: int
    ret_bytes: int  # 2 for lcall/acall, 3 for __sdcc_banked_call, 0 for tail ljmp
    is_banked: bool
    is_tail: bool
    is_indirect: bool = False
    line: str = ""


@dataclass
class FuncInfo:
    name: str
    asm_file: str
    area: str
    is_isr: bool = False
    has_bp: bool = False
    local_frame: int = 0
    bp_saved: int = 0
    dptr_saves: int = 0
    saved_regs: int = 0
    pushed_args_or_temps: int = 0
    hw_pc_push: int = 0
    max_internal_sp: int = 0
    calls: List[CallEdge] = field(default_factory=list)
    indirect_calls: int = 0
    is_recursive: bool = False


def parse_mem_file(mem_path: str) -> Tuple[int, int, int, int]:
    """Return (sseg_avail, xseg_used, xseg_max, rom_used) from ec_fw_sdcc.mem."""
    sseg_avail = 208
    xseg_used = 0
    xseg_max = 3584
    rom_used = 0
    if not os.path.exists(mem_path):
        return sseg_avail, xseg_used, xseg_max, rom_used
    with open(mem_path, "r", encoding="utf-8", errors="replace") as f:
        text = f.read()
    m = re.search(r"with\s+(\d+)\s+bytes\s+available", text)
    if m:
        sseg_avail = int(m.group(1))
    m = re.search(r"EXTERNAL RAM\s+0x[0-9a-fA-F]+\s+0x[0-9a-fA-F]+\s+(\d+)\s+(\d+)", text)
    if m:
        xseg_used = int(m.group(1))
        xseg_max = int(m.group(2))
    m = re.search(r"ROM/EPROM/FLASH\s+0x[0-9a-fA-F]+\s+0x[0-9a-fA-F]+\s+(\d+)", text)
    if m:
        rom_used = int(m.group(1))
    return sseg_avail, xseg_used, xseg_max, rom_used


def parse_imm(token: str) -> Optional[int]:
    t = token.strip().lstrip("#")
    if re.fullmatch(r"0x[0-9a-fA-F]+", t):
        val = int(t, 16)
    elif re.fullmatch(r"-?\d+", t):
        val = int(t, 10)
    else:
        return None
    # Interpret 8-bit signed immediate for SP adjustments
    if 0x80 <= val <= 0xFF:
        val -= 0x100
    return val


def is_local_label(lbl: str) -> bool:
    return bool(re.fullmatch(r"\d+\$", lbl))


def strip_comment(line: str) -> str:
    idx = line.find(";")
    if idx >= 0:
        return line[:idx].strip()
    return line.strip()


def parse_asm_functions(asm_dir: str) -> Dict[str, FuncInfo]:
    funcs: Dict[str, FuncInfo] = {}
    asm_files = sorted(glob.glob(os.path.join(asm_dir, "*.asm")))

    # Pass 1: collect all function raw instruction slices
    raw_funcs: Dict[str, Tuple[str, str, List[str]]] = {}
    for path in asm_files:
        base = os.path.basename(path)
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()

        cur_area = "CSEG"
        in_code = False
        cur_name: Optional[str] = None
        cur_lines: List[str] = []

        def flush():
            nonlocal cur_name, cur_lines
            if cur_name and cur_lines:
                raw_funcs[cur_name] = (base, cur_area, cur_lines)
            cur_name = None
            cur_lines = []

        for line in lines:
            s = strip_comment(line)
            if not s:
                # Track function comment headers only to delimit? No, labels delimit.
                continue

            m_area = re.match(r"^\.area\s+(\S+)", s)
            if m_area:
                flush()
                cur_area = m_area.group(1)
                in_code = cur_area in ("HOME", "CSEG", "BANK0", "BANK1", "BANK2", "BANK3") or cur_area.startswith("GSINIT")
                continue

            if not in_code:
                continue

            # Global function label: _foo: or _foo::
            m_lbl = re.match(r"^(_[A-Za-z0-9_]+)::?$", s)
            if m_lbl:
                lbl = m_lbl.group(1)
                # Ignore internal __sdcc / __start / vector labels if already a function
                if lbl.startswith("__") and lbl != "__start__stack":
                    continue
                flush()
                cur_name = lbl
                cur_lines = []
                continue

            if cur_name is not None:
                cur_lines.append(line.rstrip("\n"))

        flush()

    # Pass 2: analyze each function with CFG-aware SP tracking
    all_func_names = set(raw_funcs.keys())
    for fname, (asm_file, area, flines) in raw_funcs.items():
        info = analyze_function(fname, asm_file, area, flines, all_func_names)
        funcs[fname] = info

    return funcs


def analyze_function(
    fname: str,
    asm_file: str,
    area: str,
    raw_lines: List[str],
    all_func_names: Set[str],
) -> FuncInfo:
    is_isr = fname in ISRS
    info = FuncInfo(
        name=fname,
        asm_file=asm_file,
        area=area,
        is_isr=is_isr,
        hw_pc_push=2 if is_isr else 0,
    )

    # Extract clean instructions and local label map
    insns: List[Tuple[str, str]] = []  # (code, raw_comment_or_line)
    labels: Dict[str, int] = {}

    for line in raw_lines:
        code = strip_comment(line)
        if not code:
            continue
        # Label definition at start of line
        m_lbl = re.match(r"^(\d+\$|[A-Za-z0-9_]+):$", code)
        if m_lbl:
            labels[m_lbl.group(1)] = len(insns)
            continue
        # Label + instruction on same line
        m_lbl_i = re.match(r"^(\d+\$|[A-Za-z0-9_]+):\s+(.*)$", code)
        if m_lbl_i:
            labels[m_lbl_i.group(1)] = len(insns)
            code = m_lbl_i.group(2).strip()
        if code.startswith("."):
            continue
        insns.append((code, line.strip()))

    if not insns:
        info.max_internal_sp = info.hw_pc_push
        return info

    # Symbolic SP state per instruction index: (sp_from_entry, bp_sp_or_None)
    # Use worklist BFS taking max SP observed at each reachable instruction.
    # For convergence on loops with unbalanced SP (shouldn't exist in C), cap visits.
    n = len(insns)
    best_sp: List[Optional[int]] = [None] * n
    best_bp: List[Optional[int]] = [None] * n
    visits: List[int] = [0] * n

    init_sp = info.hw_pc_push
    worklist: List[Tuple[int, int, Optional[int], str, str, str]] = [(0, init_sp, None, "", "", "")]
    max_sp = init_sp
    max_local_alloc = 0
    max_pushed = 0
    bp_saved = 0
    dptr_saves = 0
    saved_regs = 0

    # Track calls deduplicated by instruction index (keep max sp_at_call)
    call_map: Dict[int, CallEdge] = {}

    # Track last seen r0/r1/r2 immediate loads for __sdcc_banked_call/jump
    # Worklist carries (idx, sp, bp, r0_sym, r1_sym, r2_sym)
    while worklist:
        idx, sp, bp, r0_s, r1_s, r2_s = worklist.pop()
        if idx < 0 or idx >= n:
            continue
        if best_sp[idx] is not None and sp <= best_sp[idx]:
            # Only revisit if we don't yet have a higher SP
            continue
        if visits[idx] > 8:
            continue
        visits[idx] += 1
        best_sp[idx] = sp
        if bp is not None:
            best_bp[idx] = bp

        if sp > max_sp:
            max_sp = sp

        code, raw = insns[idx]
        low = code.lower()

        # Track banked call target symbol loaded into r0/r1/r2
        m_r0 = re.match(r"^mov\s+r0\s*,\s*#(_[A-Za-z0-9_]+)$", code)
        if m_r0:
            r0_s = m_r0.group(1)
        m_r1 = re.match(r"^mov\s+r1\s*,\s*#\((_[A-Za-z0-9_]+)\s*>>\s*8\)$", code)
        if m_r1:
            r1_s = m_r1.group(1)
        m_r2 = re.match(r"^mov\s+r2\s*,\s*#\((_[A-Za-z0-9_]+)\s*>>\s*16\)$", code)
        if m_r2:
            r2_s = m_r2.group(1)

        # Stack modifications
        m_push = re.match(r"^push\s+(\S+)$", low)
        if m_push:
            op = m_push.group(1)
            sp += 1
            if op == "_bp":
                bp = sp
                info.has_bp = True
                bp_saved = max(bp_saved, 1)
            elif op in ("dpl", "dph"):
                dptr_saves += 1 if idx == 0 or visits[idx] == 1 else 0
            elif is_isr and idx < 20 and op in ("bits", "acc", "b", "psw", "(0+0)", "(0+1)", "(0+2)", "(0+3)", "(0+4)", "(0+5)", "(0+6)", "(0+7)"):
                saved_regs = max(saved_regs, sp - info.hw_pc_push)
            if sp > max_sp:
                max_sp = sp
            if not is_isr and sp > max_pushed:
                max_pushed = sp
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        m_pop = re.match(r"^pop\s+(\S+)$", low)
        if m_pop:
            sp = max(info.hw_pc_push, sp - 1)
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        if re.fullmatch(r"inc\s+sp", low):
            sp += 1
            if sp > max_sp:
                max_sp = sp
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        if re.fullmatch(r"dec\s+sp", low):
            sp = max(info.hw_pc_push, sp - 1)
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        if re.fullmatch(r"mov\s+sp\s*,\s*_bp", low):
            if bp is not None:
                sp = bp
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        if re.fullmatch(r"mov\s+sp\s*,\s*a", low):
            # Look back at previous instruction(s) for add/subb a, #imm
            delta = 0
            if idx >= 1:
                prev = insns[idx - 1][0].lower()
                m_add = re.match(r"^add\s+a\s*,\s*(#\S+)$", prev)
                if m_add:
                    imm = parse_imm(m_add.group(1))
                    if imm is not None:
                        delta = imm
                else:
                    m_sub = re.match(r"^subb\s+a\s*,\s*(#\S+)$", prev)
                    if m_sub:
                        imm = parse_imm(m_sub.group(1))
                        if imm is not None:
                            delta = -imm
            if delta > 0:
                max_local_alloc = max(max_local_alloc, delta)
            sp = max(info.hw_pc_push, sp + delta)
            if sp > max_sp:
                max_sp = sp
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        # Handle SDCC prologue setting _bp from sp: mov _bp, sp
        if re.fullmatch(r"mov\s+_bp\s*,\s*sp", low):
            bp = sp
            info.has_bp = True
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        # Returns terminate this path
        if low in ("ret", "reti"):
            continue

        # Calls
        m_call = re.match(r"^(lcall|acall)\s+(\S+)$", code)
        if m_call:
            target = m_call.group(2)
            if target == "__sdcc_banked_call":
                callee = r0_s or r1_s or r2_s or "<unknown_banked>"
                edge = CallEdge(
                    callee=callee,
                    sp_at_call=sp,
                    ret_bytes=3,  # 2B ret addr + 1B saved P1
                    is_banked=True,
                    is_tail=False,
                    line=raw,
                )
            elif target == "__sdcc_call_dptr":
                edge = CallEdge(
                    callee="__sdcc_call_dptr",
                    sp_at_call=sp,
                    ret_bytes=2,
                    is_banked=False,
                    is_tail=False,
                    is_indirect=True,
                    line=raw,
                )
            else:
                edge = CallEdge(
                    callee=target,
                    sp_at_call=sp,
                    ret_bytes=2,
                    is_banked=False,
                    is_tail=False,
                    line=raw,
                )
            prev_e = call_map.get(idx)
            if prev_e is None or edge.sp_at_call > prev_e.sp_at_call:
                call_map[idx] = edge
            # Note: callers using __sdcc_banked_call may leave caller-save regs dirty
            worklist.append((idx + 1, sp, bp, "", "", ""))
            continue

        # Unconditional jumps
        m_jmp = re.match(r"^(ljmp|ajmp|sjmp)\s+(\S+)$", code)
        if m_jmp:
            target = m_jmp.group(2)
            if target == "__sdcc_banked_ret":
                continue
            if target == "__sdcc_banked_jump":
                callee = r0_s or r1_s or r2_s or "<unknown_banked_jmp>"
                edge = CallEdge(
                    callee=callee,
                    sp_at_call=sp,
                    ret_bytes=0,
                    is_banked=True,
                    is_tail=True,
                    line=raw,
                )
                prev_e = call_map.get(idx)
                if prev_e is None or edge.sp_at_call > prev_e.sp_at_call:
                    call_map[idx] = edge
                continue
            if target in labels:
                worklist.append((labels[target], sp, bp, r0_s, r1_s, r2_s))
                continue
            # Tail call to another function
            if target in all_func_names or target.startswith("_"):
                edge = CallEdge(
                    callee=target,
                    sp_at_call=sp,
                    ret_bytes=0,
                    is_banked=False,
                    is_tail=True,
                    line=raw,
                )
                prev_e = call_map.get(idx)
                if prev_e is None or edge.sp_at_call > prev_e.sp_at_call:
                    call_map[idx] = edge
            continue

        # Conditional branches
        m_cond = re.match(r"^(jc|jnc|jz|jnz|jb|jnb|jbc|cjne|djnz)\s+(.*)$", low)
        if m_cond:
            op = m_cond.group(1)
            args = [a.strip() for a in m_cond.group(2).split(",")]
            tgt = args[-1]
            # Preserve original case for label lookup
            orig_tgt = code.split(",")[-1].strip()
            if orig_tgt in labels:
                worklist.append((labels[orig_tgt], sp, bp, r0_s, r1_s, r2_s))
            elif tgt in labels:
                worklist.append((labels[tgt], sp, bp, r0_s, r1_s, r2_s))
            worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))
            continue

        # Jump table (jmp @a+dptr) — usually followed by sjmp/ljmp labels
        if re.match(r"^jmp\s+@a\+dptr$", low):
            # Look ahead at subsequent ljmp/ajmp/sjmp instructions inside table
            for j in range(idx + 1, min(n, idx + 40)):
                jc = insns[j][0]
                mj = re.match(r"^(ljmp|ajmp|sjmp)\s+(\S+)$", jc)
                if mj and mj.group(2) in labels:
                    worklist.append((labels[mj.group(2)], sp, bp, r0_s, r1_s, r2_s))
                elif not mj:
                    break
            continue

        # Normal fallthrough instruction
        worklist.append((idx + 1, sp, bp, r0_s, r1_s, r2_s))

    info.local_frame = max_local_alloc
    info.bp_saved = bp_saved
    info.dptr_saves = dptr_saves
    info.saved_regs = saved_regs
    info.max_internal_sp = max_sp
    info.pushed_args_or_temps = max(0, max_sp - info.hw_pc_push - bp_saved - max_local_alloc - saved_regs)
    info.calls = list(call_map.values())
    info.indirect_calls = sum(1 for e in info.calls if e.is_indirect)
    return info


def collect_reachable(roots: List[str], funcs: Dict[str, FuncInfo]) -> Set[str]:
    visited: Set[str] = set()
    stack = list(roots)
    while stack:
        fn = stack.pop()
        if fn in visited:
            continue
        visited.add(fn)
        info = funcs.get(fn)
        if not info:
            continue
        for edge in info.calls:
            if edge.callee not in visited and edge.callee in funcs:
                stack.append(edge.callee)
    return visited


def find_top_chains(
    root: str,
    funcs: Dict[str, FuncInfo],
    top_k: int = 10,
    max_depth: int = 24,
) -> Tuple[List[Tuple[int, List[Tuple[str, int, int, bool]]]], Set[str]]:
    """Return (top_chains, recursive_funcs).

    Each chain entry is (total_bytes, [(func_name, sp_contrib, ret_bytes, is_banked), ...]).
    For the leaf function, sp_contrib = max_internal_sp (incl. lib helper overhead if callee is lib).
    For non-leaf, sp_contrib = edge.sp_at_call, ret_bytes = edge.ret_bytes.
    """
    recursive_funcs: Set[str] = set()
    best_by_leaf_and_len: List[Tuple[int, List[Tuple[str, int, int, bool]]]] = []

    # Memoize max depth from a function to prune obviously dominated paths when exploring
    # Actually DFS with cycle detection and top-K pruning of unique chains is fast enough
    # for ~300 functions; cap total expansions safely.
    expansions = 0
    max_expansions = 100000

    # First compute exact DP max-depth for acyclic graph (ignoring cycles)
    # so we can cleanly extract the true top-K deepest chains!
    memo: Dict[str, Tuple[int, List[Tuple[str, int, int, bool]]]] = {}
    visiting: Set[str] = set()

    def worst_from(fn: str, path_set: Set[str]) -> Tuple[int, List[Tuple[str, int, int, bool]]]:
        if fn in memo and fn not in path_set:
            return memo[fn]
        info = funcs.get(fn)
        if not info:
            lib_b = LIB_STACK_BYTES.get(fn, 0)
            return lib_b, [(fn, lib_b, 0, False)]

        best_total = info.max_internal_sp
        best_chain: List[Tuple[str, int, int, bool]] = [(fn, info.max_internal_sp, 0, False)]

        # Deduplicate callee edges by (callee, is_banked, is_tail), keeping max sp_at_call
        best_edges: Dict[Tuple[str, bool, bool], CallEdge] = {}
        for e in info.calls:
            key = (e.callee, e.is_banked, e.is_tail)
            if key not in best_edges or e.sp_at_call > best_edges[key].sp_at_call:
                best_edges[key] = e

        for e in best_edges.values():
            if e.callee in path_set:
                recursive_funcs.add(e.callee)
                continue
            sub_total, sub_chain = worst_from(e.callee, path_set | {e.callee})
            # Transient __sdcc_banked_call pushes 2B target + 1B IE briefly while caller P1 (1B)
            # is already on stack; callee frame uses sp_at_call + ret_bytes.
            total = e.sp_at_call + e.ret_bytes + sub_total
            if total > best_total:
                best_total = total
                best_chain = [(fn, e.sp_at_call, e.ret_bytes, e.is_banked)] + sub_chain

        # Only memoize if no cycle was hit inside this subtree
        if not any(f in recursive_funcs for f, _, _, _ in best_chain):
            memo[fn] = (best_total, best_chain)
        return best_total, best_chain

    # Collect worst chain per distinct callee-of-root / deep branch to show top-K diverse chains
    worst_total, worst_chain = worst_from(root, {root})
    results: Dict[Tuple[str, ...], Tuple[int, List[Tuple[str, int, int, bool]]]] = {}
    results[tuple(x[0] for x in worst_chain)] = (worst_total, worst_chain)

    # Also gather worst chain going through every reachable function to rank top-K distinct chains
    def enum_top(fn: str, acc: int, chain: List[Tuple[str, int, int, bool]], seen: Set[str]):
        nonlocal expansions
        if expansions >= max_expansions or len(chain) > max_depth:
            return
        expansions += 1
        info = funcs.get(fn)
        if not info:
            lib_b = LIB_STACK_BYTES.get(fn, 0)
            tot = acc + lib_b
            full = chain + [(fn, lib_b, 0, False)]
            key = tuple(x[0] for x in full)
            if key not in results or tot > results[key][0]:
                results[key] = (tot, full)
            return

        # Record stopping here
        leaf_tot = acc + info.max_internal_sp
        leaf_chain = chain + [(fn, info.max_internal_sp, 0, False)]
        if len(results) < top_k or leaf_tot >= min(v[0] for v in results.values()):
            key = tuple(x[0] for x in leaf_chain)
            if key not in results or leaf_tot > results[key][0]:
                results[key] = (leaf_tot, leaf_chain)

        # Deduplicate edges keeping max sp_at_call
        best_edges: Dict[Tuple[str, bool, bool], CallEdge] = {}
        for e in info.calls:
            k = (e.callee, e.is_banked, e.is_tail)
            if k not in best_edges or e.sp_at_call > best_edges[k].sp_at_call:
                best_edges[k] = e

        # Order by upper bound descending for good pruning
        scored = []
        for e in best_edges.values():
            if e.callee in seen:
                recursive_funcs.add(e.callee)
                continue
            ub_sub = memo[e.callee][0] if e.callee in memo else LIB_STACK_BYTES.get(e.callee, 0)
            ub = acc + e.sp_at_call + e.ret_bytes + ub_sub
            scored.append((ub, e))
        scored.sort(key=lambda x: x[0], reverse=True)

        for ub, e in scored:
            if len(results) >= top_k * 3:
                thresh = sorted((v[0] for v in results.values()), reverse=True)[top_k - 1]
                if ub < thresh:
                    break
            enum_top(
                e.callee,
                acc + e.sp_at_call + e.ret_bytes,
                chain + [(fn, e.sp_at_call, e.ret_bytes, e.is_banked)],
                seen | {e.callee},
            )

    enum_top(root, 0, [], {root})
    ranked = sorted(results.values(), key=lambda x: x[0], reverse=True)[:top_k]
    return ranked, recursive_funcs


def format_chain(chain: List[Tuple[str, int, int, bool]]) -> str:
    parts = []
    for i, (fn, sp_c, ret_b, is_banked) in enumerate(chain):
        if i == len(chain) - 1:
            parts.append(f"{fn}({sp_c})")
        else:
            tag = "B" if is_banked else ""
            parts.append(f"{fn}({sp_c}+{ret_b}{tag})")
    return " -> ".join(parts)


def main() -> int:
    parser = argparse.ArgumentParser(description="Static SDCC MCS-51 stack auditor")
    parser.add_argument("--build-dir", default="build", help="Directory with *.asm and ec_fw_sdcc.mem")
    parser.add_argument("--margin", type=int, default=32, help="Required minimum SSEG safety margin in bytes")
    parser.add_argument("--top", type=int, default=10, help="Number of deepest main-thread chains to show")
    args = parser.parse_args()

    mem_path = os.path.join(args.build_dir, "ec_fw_sdcc.mem")
    sseg_avail, xseg_used, xseg_max, rom_used = parse_mem_file(mem_path)
    funcs = parse_asm_functions(args.build_dir)

    if not funcs:
        print(f"ERROR: No functions found in {args.build_dir}/*.asm", file=sys.stderr)
        return 2

    # 1. Analyze all 5 ISRs
    isr_reachable: Set[str] = set()
    isr_results: List[Tuple[str, int, List[Tuple[str, int, int, bool]]]] = []
    all_recursive: Set[str] = set()

    for isr in ISRS:
        if isr not in funcs:
            isr_results.append((isr, 0, []))
            continue
        chains, rec = find_top_chains(isr, funcs, top_k=1)
        all_recursive |= rec
        if chains:
            isr_results.append((isr, chains[0][0], chains[0][1]))
        else:
            isr_results.append((isr, funcs[isr].max_internal_sp, [(isr, funcs[isr].max_internal_sp, 0, False)]))
        isr_reachable |= collect_reachable([isr], funcs)

    max_isr_name, max_isr_bytes, max_isr_chain = max(isr_results, key=lambda x: x[1])

    # 2. Analyze main thread
    main_chains, main_rec = find_top_chains("_main", funcs, top_k=args.top)
    all_recursive |= main_rec
    max_main_bytes = main_chains[0][0] if main_chains else 0

    total_peak = max_main_bytes + max_isr_bytes
    margin = sseg_avail - total_peak
    limit = sseg_avail - args.margin

    print("=" * 72)
    print("SDCC 4.6.0 MCS-51 Static Stack Audit (--stack-auto)")
    print("=" * 72)
    print(f"Build dir      : {args.build_dir}")
    print(f"Functions      : {len(funcs)}")
    print(f"SSEG available : {sseg_avail} bytes (limit w/ {args.margin}B margin: {limit} bytes)")
    print(f"XSEG used      : {xseg_used} / {xseg_max} bytes ({xseg_max - xseg_used} bytes free)")
    print(f"ROM used       : {rom_used} bytes")
    print(f"Recursive      : {sorted(all_recursive) if all_recursive else 'none'}")
    print()

    print("--- Interrupt Service Routines (incl. 2B hw PC push) ---")
    for isr_name, isr_b, isr_ch in sorted(isr_results, key=lambda x: x[1], reverse=True):
        reach = sorted(collect_reachable([isr_name], funcs)) if isr_name in funcs else []
        print(f"  {isr_b:3d}B  {isr_name:<26s}  chain: {format_chain(isr_ch)}")
        if len(reach) > 1:
            print(f"        reachable ({len(reach)}): {', '.join(reach)}")
    print(f"  ==> All ISR-reachable ({len(isr_reachable)}): {', '.join(sorted(isr_reachable))}")
    print()

    print(f"--- Top {len(main_chains)} Deepest Main-Thread Call Chains (from _main) ---")
    for i, (depth, chain) in enumerate(main_chains, 1):
        with_isr = depth + max_isr_bytes
        flag = "  [OVER]" if with_isr > limit else ""
        print(f"  #{i:2d}: {depth:3d}B (+{max_isr_bytes}B ISR = {with_isr:3d}B){flag}")
        print(f"       {format_chain(chain)}")
    print()

    print("--- Top 15 Largest Individual Stack Frames (non-ISR vs ISR-reachable) ---")
    ranked_funcs = sorted(
        funcs.values(),
        key=lambda fi: (fi.max_internal_sp, fi.local_frame),
        reverse=True,
    )[:15]
    for fi in ranked_funcs:
        tag = "ISR-REACHABLE" if fi.name in isr_reachable else "main-only    "
        rec_tag = " [RECURSIVE]" if fi.name in all_recursive else ""
        max_call_sp = max((e.sp_at_call for e in fi.calls), default=0)
        print(
            f"  {fi.max_internal_sp:3d}B max ({max_call_sp:2d}B @call, "
            f"local={fi.local_frame:2d}B, bp={fi.bp_saved}B, "
            f"push/args={fi.pushed_args_or_temps:2d}B)  "
            f"[{tag}]{rec_tag}  {fi.name} ({fi.asm_file}, {fi.area})"
        )
    print()

    print("--- Indirect Calls (__sdcc_call_dptr) ---")
    ind_sites = [(fi.name, fi.asm_file, fi.indirect_calls) for fi in funcs.values() if fi.indirect_calls]
    for fn, af, cnt in sorted(ind_sites):
        tag = "ISR-REACHABLE" if fn in isr_reachable else "main-only"
        print(f"  {fn} ({af}): {cnt} site(s) [{tag}]")
    if not ind_sites:
        print("  none")
    print()

    print("=" * 72)
    print(f"Worst-case main-thread depth : {max_main_bytes:3d} B")
    print(f"Worst-case ISR depth         : {max_isr_bytes:3d} B ({max_isr_name})")
    print(f"Total peak (main + ISR)      : {total_peak:3d} B / {sseg_avail:3d} B SSEG")
    print(f"Safety margin                : {margin:3d} B (required >= {args.margin} B)")
    if margin < args.margin:
        print(f"RESULT: FAIL ({args.margin - margin} B over safe budget)")
        print("=" * 72)
        return 1
    print("RESULT: PASS")
    print("=" * 72)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
