#!/usr/bin/env python3
"""frames2png.py WxH out.png -- read raw RGB frames (wp_cam --format rgb) from stdin,
keep the last complete one and save it as a PNG. Standard library only."""
import struct, sys, zlib

w, h = (int(v) for v in sys.argv[1].lower().split("x"))
out = sys.argv[2]
n = w * h * 3
last, buf, k = None, b"", 0
while True:
    d = sys.stdin.buffer.read(n - len(buf))
    if not d:
        break
    buf += d
    if len(buf) == n:
        last, buf, k = buf, b"", k + 1
if last is None:
    sys.exit("no complete frame received (is the camera busy, or the size wrong?)")

def chunk(tag, body):
    return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

rows = b"".join(b"\x00" + last[y * w * 3:(y + 1) * w * 3] for y in range(h))
png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
       + chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b""))
open(out, "wb").write(png)
print(f"{out}: last of {k} frames")
