#!/usr/bin/env python3
"""Fail when a picture is flat: nearly all one brightness (a white night, a black screen). An uncompressed 24- or
32-bit BMP in, so it needs nothing but Python: tools/metal-frames.sh converts with macOS's own sips."""
import struct
import sys

# A drawn street spreads its brightness over tens of levels of 255; an all-white or all-black frame over none.
MIN_SPREAD = 4.0
SAMPLES = 40000


def spread(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:2] != b"BM":
        raise SystemExit(f"{path}: not a BMP")
    start, = struct.unpack_from("<I", data, 10)
    width, height = struct.unpack_from("<ii", data, 18)
    bits, = struct.unpack_from("<H", data, 28)
    if bits not in (24, 32):
        raise SystemExit(f"{path}: {bits} bits a pixel, wanted 24 or 32")
    height = abs(height)
    step = bits // 8
    row = (width * step + 3) // 4 * 4
    stride = max(1, width * height // SAMPLES)
    values = []
    for i in range(0, width * height, stride):
        at = start + (i // width) * row + (i % width) * step
        b, g, r = data[at], data[at + 1], data[at + 2]
        values.append(0.2126 * r + 0.7152 * g + 0.0722 * b)
    mean = sum(values) / len(values)
    return mean, (sum((v - mean) ** 2 for v in values) / len(values)) ** 0.5


if __name__ == "__main__":
    mean, dev = spread(sys.argv[1])
    flat = dev < MIN_SPREAD
    print(f"{'FAIL' if flat else 'ok  '} {sys.argv[2]}: mean brightness {mean:.1f}, spread {dev:.1f} of 255"
          + (" -- a flat frame" if flat else ""))
    sys.exit(1 if flat else 0)
