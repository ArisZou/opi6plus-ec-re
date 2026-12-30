#!/usr/bin/env python3
"""UART2-to-SPI BIOS recovery client for Orange Pi 6 Plus EC (IT5570E).

Talks to the EC's v1 Stop-and-Wait SPI recovery mode (115200 8N1) to inspect,
erase, program, and verify the external 8 MiB Winbond W25Q64.W (EF 60 17).
"""

import argparse
import os
import struct
import sys
import time

try:
    import serial
except ImportError:
    serial = None

FLASH_SIZE = 0x800000  # 8 MiB (W25Q64.W)
SECTOR_SIZE = 4096
PAGE_SIZE = 256
VERIFY_CHUNK_SIZE = 65536

ENTER_MAGIC = b"E\x00\xf0SPIR\x00C"
FRAME_SYNC = 0xAA
RESP_ACK = 0x06
RESP_NAK = 0x15

CMD_GET_INFO = 0x01
CMD_ERASE_4K = 0x02
CMD_WRITE_PAGE = 0x03
CMD_READ_PAGE = 0x04
CMD_CHECKSUM = 0x05
CMD_EXIT_RESET = 0x07

ERR_NAMES = {
    0x01: "BAD_CRC",
    0x02: "BAD_CMD",
    0x03: "BAD_ADDR",
    0x04: "SOC_NOT_OFF",
    0x05: "JEDEC_MISMATCH",
    0x06: "TIMEOUT",
}

RETRYABLE_ERRS = {0x01, 0x06}
MAX_RETRIES = 3


class RecoveryError(RuntimeError):
    def __init__(self, message: str, err_code: int = 0):
        super().__init__(message)
        self.err_code = err_code


def crc16_ccitt_false(data: bytes, init: int = 0xFFFF) -> int:
    """Bitwise CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no final XOR)."""
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def checksum16_twos_comp(data: bytes) -> int:
    """16-bit two's-complement byte sum matching EC 0x05 CHECKSUM."""
    total = sum(data) & 0xFFFF
    return ((~total) + 1) & 0xFFFF


def pack_u24(val: int) -> bytes:
    if not (0 <= val <= 0xFFFFFF):
        raise ValueError(f"Address/length out of 24-bit range: 0x{val:x}")
    return bytes(((val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF))


class EcSpiRecoveryClient:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 2.0):
        if serial is None:
            raise RuntimeError("pyserial is required (pip install pyserial)")
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _read_exact(self, n: int, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        buf = bytearray()
        while len(buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self.ser.timeout = min(rem, 0.25)
            chunk = self.ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)

    def enter_recovery(self) -> None:
        """Send 'E'|0x00|0xF0|'S'|'P'|'I'|'R'|0x00|'C' to enter recovery mode."""
        self.ser.reset_input_buffer()
        self.ser.write(ENTER_MAGIC)
        self.ser.flush()
        time.sleep(0.1)
        pending = self.ser.read(self.ser.in_waiting or 0)
        # Check for immediate NAK (e.g., 0x15 0x04 SoC not off, 0x15 0x05 JEDEC mismatch)
        nak_idx = pending.find(bytes((RESP_NAK,)))
        if nak_idx != -1 and nak_idx + 1 < len(pending):
            err = pending[nak_idx + 1]
            name = ERR_NAMES.get(err, f"0x{err:02x}")
            raise RecoveryError(f"EC rejected recovery entry: NAK {name} (0x{err:02x})", err)
        self.ser.reset_input_buffer()

    def send_cmd(self, cmd: int, payload: bytes = b"", resp_len: int = 0,
                 timeout: float = 2.5) -> bytes:
        """Send one framed command with up to MAX_RETRIES on transient errors."""
        body = struct.pack(">BH", cmd, len(payload)) + payload
        crc = crc16_ccitt_false(body)
        frame = bytes((FRAME_SYNC,)) + body + struct.pack(">H", crc)

        last_err = None
        for attempt in range(1, MAX_RETRIES + 1):
            self.ser.reset_input_buffer()
            self.ser.write(frame)
            self.ser.flush()

            hdr = self._read_exact(1, timeout)
            if not hdr:
                last_err = RecoveryError(
                    f"cmd 0x{cmd:02x}: timeout waiting for ACK/NAK (attempt {attempt}/{MAX_RETRIES})",
                    0x06,
                )
                continue

            status = hdr[0]
            if status == RESP_NAK:
                err_b = self._read_exact(1, 0.5)
                err = err_b[0] if err_b else 0xFF
                name = ERR_NAMES.get(err, f"0x{err:02x}")
                last_err = RecoveryError(
                    f"cmd 0x{cmd:02x}: EC NAK {name} (0x{err:02x}) (attempt {attempt}/{MAX_RETRIES})",
                    err,
                )
                if err in RETRYABLE_ERRS:
                    time.sleep(0.02)
                    continue
                raise last_err

            if status != RESP_ACK:
                last_err = RecoveryError(
                    f"cmd 0x{cmd:02x}: unexpected status byte 0x{status:02x} (attempt {attempt}/{MAX_RETRIES})"
                )
                time.sleep(0.02)
                continue

            if resp_len == 0:
                return b""

            tail = self._read_exact(resp_len + 2, timeout)
            if len(tail) != resp_len + 2:
                last_err = RecoveryError(
                    f"cmd 0x{cmd:02x}: truncated response ({len(tail)}/{resp_len + 2} B, "
                    f"attempt {attempt}/{MAX_RETRIES})",
                    0x06,
                )
                continue

            data = tail[:-2]
            rx_crc = struct.unpack(">H", tail[-2:])[0]
            calc_crc = crc16_ccitt_false(data)
            if rx_crc != calc_crc:
                last_err = RecoveryError(
                    f"cmd 0x{cmd:02x}: response CRC mismatch (got 0x{rx_crc:04x}, "
                    f"exp 0x{calc_crc:04x}, attempt {attempt}/{MAX_RETRIES})",
                    0x01,
                )
                continue

            return data

        assert last_err is not None
        raise last_err

    def get_info(self) -> tuple:
        data = self.send_cmd(CMD_GET_INFO, b"", resp_len=5, timeout=2.0)
        return data[0:3], data[3], data[4]

    def erase_4k(self, addr: int) -> None:
        self.send_cmd(CMD_ERASE_4K, pack_u24(addr), resp_len=0, timeout=3.0)

    def write_page(self, addr: int, page: bytes) -> None:
        if len(page) != PAGE_SIZE:
            raise ValueError(f"Page must be {PAGE_SIZE} bytes")
        self.send_cmd(CMD_WRITE_PAGE, pack_u24(addr) + page, resp_len=0, timeout=2.0)

    def read_page(self, addr: int) -> bytes:
        return self.send_cmd(CMD_READ_PAGE, pack_u24(addr), resp_len=PAGE_SIZE, timeout=2.0)

    def checksum(self, addr: int, length: int) -> int:
        # Allow generous timeout for large ranges (e.g., 64 KiB takes ~0.5s)
        tmo = max(3.0, (length / 16384.0) + 2.0)
        data = self.send_cmd(CMD_CHECKSUM, pack_u24(addr) + pack_u24(length),
                             resp_len=2, timeout=tmo)
        return struct.unpack(">H", data)[0]

    def exit_reset(self) -> None:
        self.send_cmd(CMD_EXIT_RESET, b"", resp_len=0, timeout=2.0)


def parse_int(val: str) -> int:
    return int(val, 0)


def do_flash(client: EcSpiRecoveryClient, path: str, offset: int) -> None:
    if offset % SECTOR_SIZE != 0:
        raise ValueError(f"Flash offset 0x{offset:x} must be 4 KiB aligned")
    with open(path, "rb") as f:
        raw = f.read()
    if not raw:
        raise ValueError("Input file is empty")
    if offset + len(raw) > FLASH_SIZE:
        raise ValueError(
            f"Image ({len(raw)} B) at offset 0x{offset:x} exceeds 8 MiB flash (0x{FLASH_SIZE:x})"
        )

    padded_len = ((len(raw) + SECTOR_SIZE - 1) // SECTOR_SIZE) * SECTOR_SIZE
    if padded_len != len(raw):
        print(f"Padding image from {len(raw)} B to {padded_len} B (4 KiB boundary) with 0xFF")
        data = raw + b"\xff" * (padded_len - len(raw))
    else:
        data = raw

    total_sectors = len(data) // SECTOR_SIZE
    total_pages = len(data) // PAGE_SIZE
    skipped_pages = 0
    written_pages = 0
    blank_page = b"\xff" * PAGE_SIZE
    t0 = time.monotonic()

    for s_idx in range(total_sectors):
        sec_addr = offset + s_idx * SECTOR_SIZE
        client.erase_4k(sec_addr)
        for p_in_sec in range(SECTOR_SIZE // PAGE_SIZE):
            page_off = s_idx * SECTOR_SIZE + p_in_sec * PAGE_SIZE
            page = data[page_off:page_off + PAGE_SIZE]
            if page == blank_page:
                skipped_pages += 1
                continue
            client.write_page(offset + page_off, page)
            written_pages += 1

        pct = ((s_idx + 1) * 100.0) / total_sectors
        elapsed = time.monotonic() - t0
        sys.stdout.write(
            f"\rFlashing: sector {s_idx + 1}/{total_sectors} ({pct:5.1f}%) "
            f"written={written_pages} skipped_ff={skipped_pages} [{elapsed:.1f}s]"
        )
        sys.stdout.flush()

    elapsed = time.monotonic() - t0
    print(
        f"\nFlash complete: {total_pages} pages ({written_pages} written, "
        f"{skipped_pages} all-0xFF skipped) in {elapsed:.1f}s"
    )


def do_verify(client: EcSpiRecoveryClient, path: str, offset: int,
              full_read: bool = False) -> None:
    with open(path, "rb") as f:
        data = f.read()
    if not data:
        raise ValueError("Verify file is empty")
    if offset + len(data) > FLASH_SIZE:
        raise ValueError(
            f"Verify range ({len(data)} B @ 0x{offset:x}) exceeds 8 MiB flash"
        )

    t0 = time.monotonic()
    if full_read:
        if (offset % PAGE_SIZE != 0) or (len(data) % PAGE_SIZE != 0):
            raise ValueError("--read-verify requires 256 B aligned offset and length")
        total_pages = len(data) // PAGE_SIZE
        for p_idx in range(total_pages):
            addr = offset + p_idx * PAGE_SIZE
            got = client.read_page(addr)
            exp = data[p_idx * PAGE_SIZE:(p_idx + 1) * PAGE_SIZE]
            if got != exp:
                for j, (a, b) in enumerate(zip(got, exp)):
                    if a != b:
                        raise RecoveryError(
                            f"Verify mismatch at 0x{addr + j:06x}: flash=0x{a:02x}, file=0x{b:02x}"
                        )
            if (p_idx + 1) % 32 == 0 or (p_idx + 1) == total_pages:
                pct = ((p_idx + 1) * 100.0) / total_pages
                sys.stdout.write(f"\rVerifying (read): {p_idx + 1}/{total_pages} pages ({pct:5.1f}%)")
                sys.stdout.flush()
        print(f"\nVerify OK (page readback, {len(data)} B in {time.monotonic() - t0:.1f}s)")
        return

    # Fast checksum verification in 64 KiB chunks
    pos = 0
    total = len(data)
    while pos < total:
        chunk_len = min(VERIFY_CHUNK_SIZE, total - pos)
        addr = offset + pos
        exp_csum = checksum16_twos_comp(data[pos:pos + chunk_len])
        got_csum = client.checksum(addr, chunk_len)
        if got_csum != exp_csum:
            raise RecoveryError(
                f"Checksum mismatch at 0x{addr:06x}..0x{addr + chunk_len:06x}: "
                f"flash=0x{got_csum:04x}, file=0x{exp_csum:04x}"
            )
        pos += chunk_len
        pct = (pos * 100.0) / total
        sys.stdout.write(f"\rVerifying (checksum): 0x{offset + pos:06x} ({pct:5.1f}%)")
        sys.stdout.flush()

    print(f"\nVerify OK ({total} B @ 0x{offset:06x} in {time.monotonic() - t0:.1f}s)")


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Orange Pi 6 Plus EC UART2-to-SPI BIOS recovery tool (v1, 115200 8N1)"
    )
    ap.add_argument("-p", "--port", required=True, help="UART2 serial port (e.g. /dev/ttyUSB0)")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    ap.add_argument("--no-enter", action="store_true",
                    help="Skip sending 'E\\x00\\xf0SPIR\\x00C' entry magic (already in recovery)")
    ap.add_argument("--info", action="store_true", help="Query flash JEDEC ID, proto rev, SR1")
    ap.add_argument("--flash", metavar="FILE", help="Erase and flash FILE to external SPI flash")
    ap.add_argument("--offset", type=parse_int, default=0,
                    help="Start flash offset in bytes (hex or dec, default: 0x0)")
    ap.add_argument("--verify", nargs="?", const=True, default=None, metavar="FILE",
                    help="Verify flash against FILE (defaults to --flash FILE when omitted)")
    ap.add_argument("--read-verify", action="store_true",
                    help="With --verify, read back every 256 B page instead of 64 KiB checksums")
    ap.add_argument("--exit-reset", action="store_true",
                    help="Release SPI bus and trigger clean EC watchdog reset after operations")
    args = ap.parse_args()

    if not any((args.info, args.flash, args.verify is not None, args.exit_reset)):
        ap.error("Specify at least one action: --info, --flash, --verify, or --exit-reset")

    verify_file = None
    if args.verify is True:
        if not args.flash:
            ap.error("--verify without FILE requires --flash FILE")
        verify_file = args.flash
    elif isinstance(args.verify, str):
        verify_file = args.verify

    with EcSpiRecoveryClient(args.port, args.baud) as client:
        if not args.no_enter:
            client.enter_recovery()

        if args.info or args.flash or verify_file:
            jedec, rev, sr1 = client.get_info()
            print(
                f"EC SPI Recovery: JEDEC={jedec[0]:02X} {jedec[1]:02X} {jedec[2]:02X} "
                f"proto_rev=0x{rev:02X} SR1=0x{sr1:02X}"
            )
            if jedec != b"\xef\x60\x17":
                raise RecoveryError(
                    f"Unexpected JEDEC ID {jedec.hex(' ').upper()} (expected EF 60 17)"
                )

        if args.flash:
            do_flash(client, args.flash, args.offset)

        if verify_file:
            do_verify(client, verify_file, args.offset, full_read=args.read_verify)

        if args.exit_reset:
            client.exit_reset()
            print("EC released SPI bus and triggered watchdog reset.")

    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RecoveryError, ValueError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
