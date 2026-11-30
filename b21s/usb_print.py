#!/usr/bin/env python3
"""Niimbot B21S driver over USB-CDC serial (tested on B21S, model id 777, fw 40.x).

Based on niimbluelib (https://github.com/MultiMote/niimbluelib), which maps the
B21S to its "D110" print task, with two B21S-specific fixes found on hardware:

  Connect(0xC1, 0x03-prefixed)
  SetDensity(0x21) -> SetLabelType(0x23) -> PrintStart(0x01)
  PageStart(0x03) -> SetPageSize 6b(0x13) [rows, cols, copies]
  rows: 0x84 empty / 0x83 indexed (<=6 dots) / 0x85 bitmap, identical rows merged
  PageEnd(0xE3) -> poll PrintStatus(0xA3) until page == copies -> PrintEnd(0xF3)

B21S quirks:
  * PrintClear (0x20) before PageStart makes the printer stop answering
    -> paper feeds but nothing prints. Not sent (--clear re-enables it).
  * 4-byte SetPageSize + PrintQuantity (0x15): quantity is ignored and the
    printer keeps printing copies until PrintEnd (extra blank / 2 mm stub
    labels). The 6-byte SetPageSize with copies fixes it (--size4 = old way).
  * Row headers need REAL black-pixel counts: [0x00, total_lo, total_hi]
    ("total" mode). All-zero counts -> blank labels.

Image: 1 px = 1 dot (203 dpi, 8 dots/mm), max 384 px wide. A 50x30 mm label
is 384x240 px. Dark pixels (< 128) are printed.

Usage:
  usb_print.py --test                           # connect + printer info, no print
  usb_print.py --solid [--density 5]            # solid black 384x240 diagnostic
  usb_print.py IMAGE.png [--density 3] [--qty 1] [--port /dev/cu.usbmodemXXXX]
  usb_print.py IMAGE.png --dry-run out.hex      # encode only, no printer
  USB_DEBUG=1 usb_print.py ...                  # hex log of every packet
Port is auto-detected from /dev/cu.usbmodem* (macOS); pass --port elsewhere.
Requires: pyserial, Pillow.
"""
import argparse
import glob
import os
import struct
import sys
import time

from PIL import Image

DEBUG = bool(os.environ.get("USB_DEBUG"))
PRINTHEAD_PX = 384

# Request -> expected response command id (from niimbluelib commandsMap)
CONNECT, PRINT_START, PAGE_START, SET_PAGE_SIZE, PRINT_QUANTITY = 0xC1, 0x01, 0x03, 0x13, 0x15
PRINT_CLEAR, SET_DENSITY, SET_LABEL_TYPE = 0x20, 0x21, 0x23
PAGE_END, PRINT_END, PRINT_STATUS, HEARTBEAT, PRINTER_INFO = 0xE3, 0xF3, 0xA3, 0xDC, 0x40
ROW_INDEXED, ROW_EMPTY, ROW_BITMAP = 0x83, 0x84, 0x85
RESPONSES = {
    CONNECT: {0xC2}, PRINT_START: {0x02}, PAGE_START: {0x04}, SET_PAGE_SIZE: {0x14},
    PRINT_QUANTITY: {0x16}, PRINT_CLEAR: {0x30}, SET_DENSITY: {0x31}, SET_LABEL_TYPE: {0x33},
    PAGE_END: {0xE4}, PRINT_END: {0xF4}, PRINT_STATUS: {0xB3},
    HEARTBEAT: {0xDD, 0xDE, 0xDF, 0xD9},
}


# --------------------------------------------------------------------------- packets
def packet(cmd, data=b"\x01"):
    data = bytes(data)
    chk = cmd ^ len(data)
    for b in data:
        chk ^= b
    raw = bytes((0x55, 0x55, cmd, len(data))) + data + bytes((chk, 0xAA, 0xAA))
    return (b"\x03" + raw) if cmd == CONNECT else raw


def u16(v):
    return struct.pack(">H", v)


def counts_bytes(row, mode):
    total = sum(bin(b).count("1") for b in row)
    if mode == "zero":
        return bytes(3), total
    if mode == "split":
        chunk = PRINTHEAD_PX // 8 // 3  # 16 bytes per third
        parts = [sum(bin(b).count("1") for b in row[i * chunk:(i + 1) * chunk]) for i in range(3)]
        return bytes(min(p, 255) for p in parts), total
    # "total": niimbluelib -> [0, b, c] where [c, b] = u16ToBytes(total) (big endian)
    hi, lo = u16(total)
    return bytes((0, lo, hi)), total


def encode_image(img):
    """Return (rows, cols, list of row dicts) — same algorithm as niimbluelib ImageEncoder."""
    g = img.convert("L")
    w, h = g.size
    if w > PRINTHEAD_PX:
        raise SystemExit(f"Image is {w}px wide; B21S head is {PRINTHEAD_PX}px. Rotate/resize first.")
    cols = (w + 7) // 8 * 8
    px = g.load()
    out = []
    for y in range(h):
        row = bytearray(cols // 8)
        n = 0
        for x in range(w):
            if px[x, y] < 128:  # dark pixel = ink
                row[x // 8] |= 0x80 >> (x % 8)
                n += 1
        kind = "void" if n == 0 else "pixels"
        last = out[-1] if out else None
        if last and last["kind"] == kind and last["repeat"] < 255 and (kind == "void" or last["data"] == row):
            last["repeat"] += 1
        else:
            out.append({"kind": kind, "row": y, "repeat": 1, "data": bytes(row), "black": n})
    return h, cols, out


def row_packets(rows_data, counts_mode="total", use_index=True):
    for r in rows_data:
        if r["kind"] == "void":
            yield packet(ROW_EMPTY, u16(r["row"]) + bytes((r["repeat"],)))
            continue
        cnt, total = counts_bytes(r["data"], counts_mode)
        head = u16(r["row"]) + cnt + bytes((r["repeat"],))
        if use_index and total <= 6:
            idx = b"".join(u16(i * 8 + bit) for i, b in enumerate(r["data"])
                           for bit in range(8) if b & (0x80 >> bit))
            yield packet(ROW_INDEXED, head + idx)
        else:
            yield packet(ROW_BITMAP, head + r["data"])


# --------------------------------------------------------------------------- transport
def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        raise SystemExit("No /dev/cu.usbmodem* found — is the B21S plugged in and switched on?")
    return ports[0]


class Printer:
    def __init__(self, port=None):
        import serial
        self.port = port or find_port()
        self.ser = serial.Serial(self.port, 115200, timeout=0.05)
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.buf = b""

    def close(self):
        self.ser.close()

    def write(self, raw):
        if DEBUG:
            print(f"  >> {raw.hex()}")
        self.ser.write(raw)
        self.ser.flush()
        time.sleep(0.01)  # niimbluelib packetIntervalMs = 10

    def _read_any(self, timeout):
        end = time.time() + timeout
        while time.time() < end:
            self.buf += self.ser.read(256)
            i = self.buf.find(b"\x55\x55")
            if i < 0:
                self.buf = self.buf[-1:]
                continue
            self.buf = self.buf[i:]
            if len(self.buf) < 4:
                continue
            total = 4 + self.buf[3] + 3
            if len(self.buf) < total:
                continue
            raw, self.buf = self.buf[:total], self.buf[total:]
            cmd, ln, data = raw[2], raw[3], raw[4:4 + raw[3]]
            chk = cmd ^ ln
            for b in data:
                chk ^= b
            if raw[-2:] != b"\xaa\xaa" or chk != raw[-3]:
                continue
            if DEBUG:
                print(f"  << {raw.hex()}")
            return cmd, data
        return None

    def send(self, cmd, data=b"\x01", timeout=3.0):
        """Send and wait for the matching response; return its data (or None)."""
        self.write(packet(cmd, data))
        want = RESPONSES.get(cmd)
        end = time.time() + timeout
        while time.time() < end:
            r = self._read_any(end - time.time())
            if r is None:
                break
            if want is None or r[0] in want:
                return r[1]
            print(f"  (ignored unrelated response 0x{r[0]:02x} {r[1].hex()})")
        print(f"  !! no response to 0x{cmd:02x}")
        return None

    # ----------------------------------------------------------------------
    def connect(self):
        r = self.send(CONNECT)
        print(f"Connect -> {r.hex() if r is not None else 'no answer'}")

    def info(self):
        def get(key):
            self.write(packet(PRINTER_INFO, bytes((key,))))
            r = self._read_any(2)
            return None if r is None else r[1]
        model = get(8)
        print(f"model id: {int.from_bytes(model, 'big') if model else '?'} (B21S = 777)")
        for name, key in (("serial", 11), ("soft version", 9), ("hard version", 12), ("battery", 10)):
            v = get(key)
            print(f"{name}: {v.hex() if v else '?'}  {v!r}")
        hb = self.send(HEARTBEAT)
        print(f"heartbeat: {hb.hex() if hb else '?'}")

    def print_image(self, img, density=3, qty=1, label_type=1, counts="total", use_index=True, clear=False, size6=True):
        rows, cols, rows_data = encode_image(img)
        pkts = list(row_packets(rows_data, counts, use_index))
        ink = sum(r["black"] * r["repeat"] for r in rows_data)
        print(f"Image {cols}x{rows}, {ink} ink dots, {len(pkts)} row packets, counts={counts}")

        self.send(SET_DENSITY, bytes((density,)))
        self.send(SET_LABEL_TYPE, bytes((label_type,)))
        self.send(PRINT_START)
        if clear:
            self.send(PRINT_CLEAR)
        self.send(PAGE_START)
        # B21S ignores PrintQuantity (0x15) and treats a 4-byte page size as
        # "copies = unlimited" -> it keeps printing until PrintEnd. The 6-byte
        # form [rows, cols, copies] fixes it (niimprint issue #33).
        if size6:
            self.send(SET_PAGE_SIZE, u16(rows) + u16(cols) + u16(qty))
        else:
            self.send(SET_PAGE_SIZE, u16(rows) + u16(cols))
            self.send(PRINT_QUANTITY, u16(qty))
        for p in pkts:
            self.write(p)
        self.send(PAGE_END, timeout=5)

        # Wait for the page(s) to be physically printed, then end the job.
        t0 = time.time()
        while time.time() - t0 < 60:
            time.sleep(0.1)
            st = self.send(PRINT_STATUS, timeout=2)
            if st and len(st) >= 4:
                page, prog, feed = int.from_bytes(st[:2], "big"), st[2], st[3]
                print(f"  status: page {page}/{qty} print {prog}% feed {feed}%")
                # The B21S ignores PrintQuantity and keeps printing pages until
                # PrintEnd arrives, so end the job the moment page == qty.
                if page >= qty:
                    break
        else:
            print("  !! timed out waiting for print status")
        r = self.send(PRINT_END)
        print(f"PrintEnd -> {r.hex() if r is not None else 'no answer'}")


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", nargs="?")
    ap.add_argument("--test", action="store_true", help="connect and read printer info")
    ap.add_argument("--solid", action="store_true", help="print a solid black 384x240 block")
    ap.add_argument("--density", type=int, default=3, choices=range(1, 6))
    ap.add_argument("--qty", type=int, default=1)
    ap.add_argument("--label-type", type=int, default=1, help="1=gap, 2=black mark, 3=continuous")
    ap.add_argument("--counts", choices=("total", "split", "zero"), default="total")
    ap.add_argument("--no-index", action="store_true", help="never use 0x83 indexed rows")
    ap.add_argument("--no-connect", action="store_true", help="skip the 0xC1 Connect handshake")
    ap.add_argument("--clear", action="store_true", help="send PrintClear 0x20 (hangs B21S fw 40.x)")
    ap.add_argument("--size4", action="store_true", help="4-byte SetPageSize + PrintQuantity (runs away on B21S)")
    ap.add_argument("--port")
    ap.add_argument("--dry-run", metavar="OUT", help="write packets as hex to OUT, no printer")
    a = ap.parse_args()

    if a.solid:
        img = Image.new("L", (PRINTHEAD_PX, 240), 0)
    elif a.image:
        img = Image.open(a.image)
    elif not a.test:
        ap.print_help()
        sys.exit(1)

    if a.dry_run:
        rows, cols, rd = encode_image(img)
        with open(a.dry_run, "w") as f:
            for p in row_packets(rd, a.counts, not a.no_index):
                f.write(p.hex() + "\n")
        print(f"wrote {a.dry_run} ({cols}x{rows})")
        return

    p = Printer(a.port)
    print(f"Port {p.port}")
    try:
        if not a.no_connect:
            p.connect()
        if a.test:
            p.info()
            return
        p.print_image(img, a.density, a.qty, a.label_type, a.counts, not a.no_index, a.clear, not a.size4)
    finally:
        p.close()


if __name__ == "__main__":
    main()
