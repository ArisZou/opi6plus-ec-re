#!/usr/bin/env python3
"""Pack extended Intel HEX (SDCC -Wl-r) into a 128 KiB IT5570 banked EC binary.

Hardware bank mapping verified against stock ec_fw.bin (L51_SWITCH @ 0x2a00):
  - COMMON: linear 0x00000..0x07FFF -> file 0x00000..0x07FFF (always mapped)
  - BANK0 : linear 0x18000..0x1FFFF -> file 0x08000..0x0FFFF (P1[2:0] = 0b001)
  - BANK1 : linear 0x28000..0x2FFFF -> file 0x10000..0x17FFF (P1[2:0] = 0b010)
  - BANK2 : linear 0x38000..0x3FFFF -> file 0x18000..0x1FFFF (P1[2:0] = 0b011)
"""

import os
import re
import sys

IMAGE_SIZE = 131072  # 4 x 32 KiB
BANK_SIZE = 32768

# (name, linear_start, linear_end_excl, file_offset)
BANK_WINDOWS = [
    ("COMMON", 0x00000, 0x08000, 0x00000),
    ("BANK0",  0x18000, 0x20000, 0x08000),
    ("BANK1",  0x28000, 0x30000, 0x10000),
    ("BANK2",  0x38000, 0x40000, 0x18000),
]

EXPECTED_ITE_HDR = (
    bytes.fromhex("a5a5a5a5a5a5a59585125a5aaa7e5555")
    + b"ITE EC-V00.1   \x00"
    + b"ITE 128K       \x00"
)
assert len(EXPECTED_ITE_HDR) == 48

REQUIRED_LJMP_VECTORS = {
    0x0000: "RESET",
    0x000B: "TIMER0 (int 1)",
    0x0013: "EXT1/INTC (int 2)",
    0x001B: "TIMER1 (int 3)",
    0x0023: "UART0 (int 4)",
    0x002B: "TIMER2 (int 5)",
}

# Active 1 KiB internal flash backup page erased via 0xD7 by ec_backup_regs_sync()
# (physical 0x1FC00..0x1FFFF = BANK2 linear 0x3FC00..0x3FFFF).
BACKUP_PAGE_START = 0x1FC00
BACKUP_PAGE_END = 0x20000

SCAR0_REQUIRED_SYMS = (
    "_smfi_flash_write_status",
    "_smfi_flash_read_jedec_id",
    "_smfi_flash_erase_addr",
    "_smfi_flash_write_enable",
    "_smfi_flash_write_disable_wait",
    "_smfi_flash_page_program_256",
    "_smfi_flash_program_one_byte",
    "_smfi_flash_aai_word_program",
    "_smfi_flash_aai_byte_program",
    "_smfi_flash_fast_read_256",
    "_smfi_int_flash_write_enable",
    "_smfi_int_flash_write_disable",
    "_smfi_int_flash_program_byte",
    "_smfi_flash_checksum_range",
    "_smfi_flash_sum_endpoints",
)


def map_linear_addr(addr):
    for name, start, end, foff in BANK_WINDOWS:
        if start <= addr < end:
            return name, foff + (addr - start)
    return None, None


def parse_ihx(path):
    """Parse Intel HEX records (00, 01, 02, 04) into (linear_addr, byte_val) stream."""
    image = bytearray([0xFF] * IMAGE_SIZE)
    written = bytearray(IMAGE_SIZE)  # overlap detector (1 = written)
    bank_bounds = {name: [None, None, 0] for name, _, _, _ in BANK_WINDOWS}
    sub_bounds = {"IVT": [None, None, 0], "ITEHDR": [None, None, 0], "CODE": [None, None, 0]}

    base_addr = 0
    saw_eof = False

    with open(path, "r", encoding="ascii") as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.strip()
            if not line:
                continue
            if not line.startswith(":"):
                raise ValueError(f"{path}:{lineno}: invalid IHX line")
            rec = bytes.fromhex(line[1:])
            if len(rec) < 5:
                raise ValueError(f"{path}:{lineno}: truncated IHX record")
            length = rec[0]
            offset = (rec[1] << 8) | rec[2]
            rtype = rec[3]
            payload = rec[4:4 + length]
            if len(payload) != length or len(rec) != length + 5:
                raise ValueError(f"{path}:{lineno}: length mismatch")
            if (sum(rec) & 0xFF) != 0:
                raise ValueError(f"{path}:{lineno}: checksum error")

            if rtype == 0x00:
                for i, b in enumerate(payload):
                    laddr = base_addr + offset + i
                    bname, foff = map_linear_addr(laddr)
                    if bname is None:
                        raise ValueError(
                            f"{path}:{lineno}: address 0x{laddr:05X} outside valid 4x32 KiB bank windows "
                            "(bank overflow or unmapped area)"
                        )
                    if written[foff]:
                        raise ValueError(
                            f"{path}:{lineno}: overlap at linear 0x{laddr:05X} (file offset 0x{foff:05X})"
                        )
                    written[foff] = 1
                    image[foff] = b

                    # Track bank extents
                    bb = bank_bounds[bname]
                    if bb[0] is None or laddr < bb[0]:
                        bb[0] = laddr
                    if bb[1] is None or laddr > bb[1]:
                        bb[1] = laddr
                    bb[2] += 1

                    # Track common-area subregions
                    if bname == "COMMON":
                        if laddr < 0x0040:
                            sb = sub_bounds["IVT"]
                        elif laddr < 0x0070:
                            sb = sub_bounds["ITEHDR"]
                        else:
                            sb = sub_bounds["CODE"]
                        if sb[0] is None or laddr < sb[0]:
                            sb[0] = laddr
                        if sb[1] is None or laddr > sb[1]:
                            sb[1] = laddr
                        sb[2] += 1
            elif rtype == 0x01:
                saw_eof = True
                break
            elif rtype == 0x02:
                if length != 2:
                    raise ValueError(f"{path}:{lineno}: bad type 02 length")
                base_addr = ((payload[0] << 8) | payload[1]) << 4
            elif rtype == 0x04:
                if length != 2:
                    raise ValueError(f"{path}:{lineno}: bad type 04 length")
                base_addr = ((payload[0] << 8) | payload[1]) << 16
            elif rtype in (0x03, 0x05):
                continue
            else:
                raise ValueError(f"{path}:{lineno}: unsupported IHX record type 0x{rtype:02X}")

    if not saw_eof:
        raise ValueError(f"{path}: missing EOF record (:00000001FF)")

    return image, written, bank_bounds, sub_bounds


# Standard 8051 instruction lengths (0x00..0xFF) for exact CRT0 opcode scanning
INSN_LEN_8051 = (
    1, 2, 3, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 00..0F
    3, 2, 3, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 10..1F
    3, 2, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 20..2F
    3, 2, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 30..3F
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 40..4F
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 50..5F
    2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 60..6F
    2, 2, 2, 1, 2, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,  # 70..7F
    2, 2, 2, 1, 1, 3, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,  # 80..8F
    3, 2, 2, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # 90..9F
    2, 2, 2, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,  # A0..AF
    2, 2, 2, 1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,  # B0..BF
    2, 2, 2, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # C0..CF
    2, 2, 2, 1, 1, 3, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2,  # D0..DF
    1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # E0..EF
    1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,  # F0..FF
)


def validate_scar0_and_backup(image, written, ihx_path, errors):
    # 4. Reserve 1 KiB internal flash backup page (0x1FC00..0x1FFFF, erased by 0xD7)
    backup_used = sum(written[BACKUP_PAGE_START:BACKUP_PAGE_END])
    if backup_used != 0:
        errors.append(
            f"Backup flash page 0x{BACKUP_PAGE_START:05X}..0x{BACKUP_PAGE_END-1:05X} "
            f"(BANK2 0x3FC00..0x3FFFF) is not empty ({backup_used} bytes written)"
        )

    # 5. Verify all 15 SCAR0-dispatched flash routines stay inside single 1 KiB pages
    map_path = os.path.splitext(ihx_path)[0] + ".map"
    if not os.path.isfile(map_path):
        errors.append(f"Missing linker map {map_path} for SCAR0 alignment check")
        return

    with open(map_path, "r", encoding="ascii", errors="replace") as f:
        map_txt = f.read()

    # Collect BANK2 symbol addresses in flash_smfi (sorted) to bound each function
    sym_addrs = []
    for m in re.finditer(r"C:\s+([0-9A-Fa-f]{8})\s+(\S+)\s+flash_smfi\b", map_txt):
        addr = int(m.group(1), 16)
        if 0x38000 <= addr < 0x40000:
            sym_addrs.append((addr, m.group(2)))
    sym_addrs.sort()
    by_name = {name: (idx, addr) for idx, (addr, name) in enumerate(sym_addrs)}

    for name in SCAR0_REQUIRED_SYMS:
        if name not in by_name:
            errors.append(f"SCAR0 symbol {name} not found in {map_path}")
            continue
        idx, addr = by_name[name]
        if not (0x38000 <= addr < 0x3FC00):
            errors.append(f"SCAR0 symbol {name} @ 0x{addr:05X} outside BANK2 non-backup range 0x38000..0x3FBFF")
            continue
        # End is bounded by the next symbol in flash_smfi (skipping 0-byte align labels)
        nxt_addr = None
        for j in range(idx + 1, len(sym_addrs)):
            if sym_addrs[j][0] > addr:
                nxt_addr = sym_addrs[j][0]
                break
        if nxt_addr is None:
            errors.append(f"SCAR0 symbol {name} @ 0x{addr:05X}: cannot determine end address")
            continue
        lo_page = (addr & 0xFFFF) >> 10
        hi_page = ((nxt_addr - 1) & 0xFFFF) >> 10
        if lo_page != hi_page:
            errors.append(
                f"SCAR0 symbol {name} @ 0x{addr:05X}..0x{nxt_addr-1:05X} crosses 1 KiB page boundary!"
            )

    # 6. Verify XISEG == 0, XINIT == 0, PSEG == 0 and CRT0 has zero P2 / MOVX @Ri ops
    area_info = {}
    for m in re.finditer(r"^([A-Z0-9_]+)\s+([0-9A-Fa-f]{8})\s+([0-9A-Fa-f]{8})\s*=", map_txt, re.M):
        area_info[m.group(1)] = (int(m.group(2), 16), int(m.group(3), 16))
    for zero_area in ("XISEG", "XINIT", "PSEG"):
        _, sz = area_info.get(zero_area, (0, 0))
        if sz != 0:
            errors.append(
                f"Area {zero_area} must be 0 bytes (got {sz} B); remove explicit __xdata/=0 initializers!"
            )
    if "GSINIT0" in area_info and "GSFINAL" in area_info:
        gs_start = area_info["GSINIT0"][0]
        gs_end = area_info["GSFINAL"][0] + area_info["GSFINAL"][1]
        pc = gs_start
        while pc < gs_end:
            op = image[pc]
            ilen = INSN_LEN_8051[op]
            if op in (0xE2, 0xE3, 0xF2, 0xF3):
                errors.append(f"CRT0 @ 0x{pc:04X}: forbidden MOVX @R0/@R1 opcode 0x{op:02X}")
            elif op in (0x05, 0x75, 0xF5) and pc + 1 < gs_end and image[pc + 1] == 0xA0:
                errors.append(f"CRT0 @ 0x{pc:04X}: forbidden P2 (0xA0) write opcode 0x{op:02X} 0xA0")
            pc += ilen


def validate_image(image, written, bank_bounds, sub_bounds, oracle_path, ihx_path):
    errors = []

    # 1. Bank bounds checks
    for name, start, end, _ in BANK_WINDOWS:
        lo, hi, cnt = bank_bounds[name]
        if cnt > BANK_SIZE:
            errors.append(f"{name}: {cnt} bytes exceeds 32 KiB limit")
        if lo is not None and (lo < start or hi >= end):
            errors.append(f"{name}: range 0x{lo:05X}..0x{hi:05X} out of window 0x{start:05X}..0x{end-1:05X}")

    # Common subregion non-overlap / containment
    ivt_lo, ivt_hi, _ = sub_bounds["IVT"]
    hdr_lo, hdr_hi, hdr_cnt = sub_bounds["ITEHDR"]
    if ivt_hi is not None and ivt_hi >= 0x0040:
        errors.append(f"IVT spills past 0x003F (max=0x{ivt_hi:04X})")
    if hdr_cnt != 48 or hdr_lo != 0x0040 or hdr_hi != 0x006F:
        errors.append(f"ITEHDR must occupy exactly 0x0040..0x006F (48B), got {hdr_cnt}B")

    # 2. IVT vector checks (0x0000..0x003F)
    for vec_addr, label in REQUIRED_LJMP_VECTORS.items():
        if not (written[vec_addr] and written[vec_addr + 1] and written[vec_addr + 2]):
            errors.append(f"IVT {label} @ 0x{vec_addr:04X}: missing bytes")
            continue
        op = image[vec_addr]
        target = (image[vec_addr + 1] << 8) | image[vec_addr + 2]
        if op != 0x02:
            errors.append(f"IVT {label} @ 0x{vec_addr:04X}: expected LJMP (0x02), got 0x{op:02X}")
        elif target >= 0x8000:
            errors.append(f"IVT {label} @ 0x{vec_addr:04X}: target 0x{target:04X} is in banked space!")

    # 3. ITE mirror signature check (0x0040..0x006F)
    actual_hdr = bytes(image[0x0040:0x0070])
    if actual_hdr != EXPECTED_ITE_HDR:
        errors.append("ITE mirror signature mismatch at 0x0040..0x006F")
    if oracle_path and os.path.isfile(oracle_path):
        with open(oracle_path, "rb") as f:
            f.seek(0x0040)
            stock_hdr = f.read(48)
        if actual_hdr != stock_hdr:
            errors.append(f"ITE mirror signature does not match {oracle_path} @ 0x0040..0x006F")

    validate_scar0_and_backup(image, written, ihx_path, errors)

    if errors:
        for e in errors:
            print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(1)


def main():
    if len(sys.argv) < 3 or len(sys.argv) > 4:
        print(f"Usage: {sys.argv[0]} <input.ihx> <output.bin> [ec_fw.bin]", file=sys.stderr)
        sys.exit(2)

    ihx_path = sys.argv[1]
    out_path = sys.argv[2]
    oracle_path = sys.argv[3] if len(sys.argv) == 4 else "ec_fw.bin"

    image, written, bank_bounds, sub_bounds = parse_ihx(ihx_path)
    validate_image(image, written, bank_bounds, sub_bounds, oracle_path, ihx_path)

    with open(out_path, "wb") as f:
        f.write(image)

    print(f"Packed {out_path}: {len(image)} bytes (0x{len(image):05X})")
    for name, _, _, _ in BANK_WINDOWS:
        lo, hi, cnt = bank_bounds[name]
        if lo is None:
            print(f"  {name:<6}: empty (0 / {BANK_SIZE} bytes)")
        else:
            span = hi - lo + 1
            pct = 100.0 * span / BANK_SIZE
            print(f"  {name:<6}: 0x{lo:05X}..0x{hi:05X}  used={cnt:5d} B  span={span:5d} B ({pct:5.1f}% of 32 KiB)")
    print("  IVT   : 0x0000..0x003F validated (RESET + INT1..INT5 LJMPs in unbanked COMMON)")
    print("  ITEHDR: 0x0040..0x006F verified byte-for-byte against stock 48-byte signature")


if __name__ == "__main__":
    main()
