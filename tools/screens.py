"""Join PPM images side by side and save them as one PNG. Standard library only.

    python tools/screens.py driving.ppm obstacle.ppm nolink.ppm docs/images/remote-screens.png
"""
import struct
import sys
import zlib

GAP, SCALE = 24, 2
BACKGROUND = (110, 118, 129)  # readable on GitHub's light and dark theme


def read_ppm(path):
    data = open(path, "rb").read()
    magic, width, height, _ = data.split(None, 4)[:4]
    assert magic == b"P6", path
    width, height = int(width), int(height)
    return width, height, data[-width * height * 3:]


def main(*paths):
    *sources, target = paths
    images = [read_ppm(path) for path in sources]
    height = images[0][1]
    border = bytes(BACKGROUND) * GAP * SCALE
    total = sum(width for width, _, _ in images) + GAP * (len(images) + 1)
    blank = bytes(BACKGROUND) * total * SCALE

    rows = [blank] * (GAP * SCALE)
    for y in range(height):
        row = border
        for width, _, pixels in images:
            line = pixels[y * width * 3:(y + 1) * width * 3]
            row += b"".join(line[i:i + 3] * SCALE for i in range(0, len(line), 3)) + border
        rows += [row] * SCALE
    rows += [blank] * (GAP * SCALE)

    def chunk(kind, body):
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    header = struct.pack(">IIBBBBB", total * SCALE, len(rows), 8, 2, 0, 0, 0)
    raw = b"".join(b"\0" + row for row in rows)
    with open(target, "wb") as file:
        file.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


if __name__ == "__main__":
    main(*sys.argv[1:])
