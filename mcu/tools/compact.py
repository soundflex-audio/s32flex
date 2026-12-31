#!/usr/bin/env python3
"""Convert the link-only S32 image into a raw application for the stock packer."""
import argparse
from pathlib import Path
import struct

MAGIC = b"S32INIT1"
APP_MAX_BYTES = 112 * 1024
RAM_BYTES = 20 * 1024
BLOCK_BYTES = 2048


def header(image):
    pos = image.find(MAGIC)
    if pos < 0 or pos % 4 or image.count(MAGIC) != 1 or pos + 16 > len(image):
        raise ValueError("missing or ambiguous S32 initialization header")
    size, used = struct.unpack_from("<II", image, pos + 8)
    start = pos + 16
    if not 0 < size <= RAM_BYTES or size % 4 or not used or used % 4 or start + used != len(image):
        raise ValueError("invalid initialization lengths or unexpected trailing sections")
    return start, size


def expand(image):
    """Mirror Reset_Handler, checking every source and destination before writing."""
    pos, size = header(image)
    data = bytearray(size)
    previous = 0
    while pos < len(image):
        offset, length = struct.unpack_from("<HH", image, pos)
        pos += 4
        if (offset < previous or not length or (offset | length) % 4
                or offset + length > size or pos + length > len(image)):
            raise ValueError("invalid initialization run")
        data[offset:offset + length] = image[pos:pos + length]
        previous = offset + length
        pos += length
    return data


def compact(raw):
    start, size = header(raw)
    if struct.unpack_from("<HH", raw, start) != (0, size) or len(raw) != start + 4 + size:
        raise ValueError("expected an unpacked linker template")
    template = raw[start + 4:]
    encoded = bytearray()
    # Keep gaps of a single word within a run: splitting also costs one word.
    first = last = None
    for offset in range(0, size, 4):
        if template[offset:offset + 4] == bytes(4):
            continue
        if first is not None and offset - last > 4:
            encoded += struct.pack("<HH", first, last - first) + template[first:last]
            first = None
        if first is None:
            first = offset
        last = offset + 4
    if first is None:
        raise ValueError("missing RAM-resident flash routines")
    encoded += struct.pack("<HH", first, last - first) + template[first:last]
    image = raw[:start - 4] + struct.pack("<I", len(encoded)) + encoded
    padded = (len(image) + BLOCK_BYTES - 1) // BLOCK_BYTES * BLOCK_BYTES
    if padded > APP_MAX_BYTES:
        raise ValueError(f"application requires {padded} bytes including padding, limit {APP_MAX_BYTES}")
    if expand(image) != template:
        raise ValueError("initialization round-trip failed")
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("template", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    raw = args.template.read_bytes()
    try:
        image = compact(raw)
    except ValueError as exc:
        parser.error(str(exc))
    args.output.write_bytes(image)
    print(f"MCU: {len(raw)} -> {len(image)} bytes (limit {APP_MAX_BYTES})")


if __name__ == "__main__":
    main()
