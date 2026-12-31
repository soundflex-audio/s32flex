#!/usr/bin/env python3
"""Behringer S32 MCU firmware image packer and verifier.

Implements the stock S32 USB-HID bootloader image format:
  - Reserved vector-table words at 0x1C..0x2B carry:
      0x1C: 4-byte ASCII tag (default b"S32 ")
      0x20: u32 LE payload byte length (word-aligned)
      0x24: u32 LE STM32 hardware CRC-32 (poly 0x04C11DB7, init 0xFFFFFFFF, MSB-first per word)
            computed over plain[0x00..0x20] + [tag_word, marker_word] + plain[0x28..aligned_len]
      0x28: u32 LE marker 0x5A547962 (b"byTZ")
  - Image is zero-padded to whole 2048-byte flash erase blocks (max 112 KiB;
    the 128 KiB layout reserves the last 8 KiB for configuration).
  - Encrypted update file XORs each 2048-byte block from offset 0 with the user-supplied key.
"""
import argparse
import struct
import sys
from pathlib import Path

HDR_OFF = 0x1C
BLOCK_SIZE = 2048
APP_MAX_BYTES = 112 * 1024
LEGACY_MAX_BYTES = 244 * 1024
MARKER = 0x5A547962


def stm32_crc32(words) -> int:
    crc = 0xFFFFFFFF
    for w in words:
        crc ^= w
        for _ in range(32):
            if crc & 0x80000000:
                crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF
            else:
                crc = (crc << 1) & 0xFFFFFFFF
    return crc


def compute_image_crc(plain: bytes, tag_word: int, length: int) -> int:
    end = (length + 3) & ~3
    buf = plain[:0x20] + struct.pack("<II", tag_word, MARKER) + plain[0x28:end]
    return stm32_crc32(w for (w,) in struct.iter_unpack("<I", buf))


def xor_blocks(data: bytes, key: bytes) -> bytes:
    if not key:
        raise ValueError("key file must not be empty")
    klen = len(key)
    out = bytearray(len(data))
    for i, b in enumerate(data):
        out[i] = b ^ key[(i % BLOCK_SIZE) % klen]
    return bytes(out)


def cmd_pack(args) -> int:
    raw = Path(args.raw).read_bytes()
    key = Path(args.key).read_bytes()
    tag = args.tag.encode("ascii")
    if len(tag) != 4:
        sys.exit(f"error: --tag must be 4 ASCII bytes, got {tag!r}")
    if len(raw) < 0x100 or len(raw) > APP_MAX_BYTES:
        sys.exit(f"error: raw image size {len(raw)} B outside 0x100..{APP_MAX_BYTES}")
    if raw[HDR_OFF:HDR_OFF + 16] != bytes(16):
        sys.exit("error: raw image reserved header words 0x1C..0x2B must be zero")

    padded_len = ((len(raw) + BLOCK_SIZE - 1) // BLOCK_SIZE) * BLOCK_SIZE
    if padded_len > APP_MAX_BYTES:
        sys.exit(f"error: padded image size {padded_len} B exceeds {APP_MAX_BYTES}")
    plain = bytearray(padded_len)
    plain[:len(raw)] = raw

    tag_word = struct.unpack("<I", tag)[0]
    struct.pack_into("<4sIII", plain, HDR_OFF, tag, len(raw), 0, MARKER)
    crc = compute_image_crc(plain, tag_word, len(raw))
    struct.pack_into("<I", plain, HDR_OFF + 8, crc)
    plain_bytes = bytes(plain)

    cipher = xor_blocks(plain_bytes, key)
    if xor_blocks(cipher, key) != plain_bytes:
        sys.exit("error: XOR round-trip verification failed")

    Path(args.out).write_bytes(cipher)
    if args.plain:
        Path(args.plain).write_bytes(plain_bytes)

    print(
        f"ok: tag={tag!r} len={len(raw):#x} crc={crc:#010x} "
        f"-> {args.out} ({len(cipher):#x} B) [round-trip verified]"
    )
    return 0


def cmd_verify(args) -> int:
    plain = Path(args.plain).read_bytes()
    if len(plain) < 0x100 or len(plain) > LEGACY_MAX_BYTES:
        sys.exit(f"error: image size {len(plain)} B outside 0x100..{LEGACY_MAX_BYTES}")
    tag, length, stored_crc, marker = struct.unpack_from("<4sIII", plain, HDR_OFF)
    if marker != MARKER:
        sys.exit(f"error: bad marker {marker:#010x}, expected {MARKER:#010x}")
    if length < 0x100 or length > LEGACY_MAX_BYTES or ((length + 3) & ~3) > len(plain):
        sys.exit(f"error: invalid length {length:#x} for image size {len(plain):#x}")
    tag_word = struct.unpack("<I", tag)[0]
    calc_crc = compute_image_crc(plain, tag_word, length)
    if calc_crc != stored_crc:
        sys.exit(f"error: crc mismatch stored={stored_crc:#010x} calc={calc_crc:#010x}")
    print(f"{args.plain}: tag={tag!r} len={length:#x} crc={stored_crc:#010x} -> OK")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Behringer S32 MCU firmware image packer/verifier")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_pack = sub.add_parser("pack", help="stamp header CRC and XOR-encrypt raw .bin")
    p_pack.add_argument("raw", help="raw flat binary linked at 0x08002000")
    p_pack.add_argument("key", help="user-supplied XOR key file (never committed)")
    p_pack.add_argument("out", help="output encrypted image path")
    p_pack.add_argument("--tag", default="S32 ", help="4-byte device tag (default: 'S32 ')")
    p_pack.add_argument("--plain", help="optional path to also write the unencrypted stamped image")
    p_pack.set_defaults(func=cmd_pack)

    p_ver = sub.add_parser("verify", help="verify header tag, marker, and STM32 CRC-32 of a plain image")
    p_ver.add_argument("plain", help="unencrypted stamped image path")
    p_ver.set_defaults(func=cmd_verify)

    args = ap.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
