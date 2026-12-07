#!/usr/bin/env python3
"""Pack the 24 px APRS symbol PNGs into one file embedded in the firmware.

Usage: tools/pack_symbols.py <Symbols dir> data_embed/symbols24.bin
<Symbols dir> holds primary/XX.png and alternate/XX.png (XX = symbol code in hex),
the same layout as /LoRa_Tracker/Symbols on the SD card.

Format (little-endian):
  "SYM1"            4 bytes
  count             uint16
  count entries:    table (uint8: '/' or '\\'), code (uint8), offset (uint32), length (uint32)
  PNG data          offsets are from the start of the file
"""
import struct
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    items = []
    for sub, table in (("primary", ord("/")), ("alternate", ord("\\"))):
        for png in sorted((src / sub).glob("*.png")):
            code = int(png.stem, 16)
            items.append((table, code, png.read_bytes()))
    header = 4 + 2 + len(items) * 10
    index, blobs, offset = b"", b"", header
    for table, code, data in items:
        index += struct.pack("<BBII", table, code, offset, len(data))
        blobs += data
        offset += len(data)
    out.write_bytes(b"SYM1" + struct.pack("<H", len(items)) + index + blobs)
    print(f"{len(items)} symbols, {offset} bytes -> {out}")


if __name__ == "__main__":
    main()
