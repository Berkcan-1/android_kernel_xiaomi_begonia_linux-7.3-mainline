#!/usr/bin/env python3
"""Wrap an ARM64 Linux kernel Image with the MediaTek LK entry stub for begonia.

MediaTek LK on Redmi Note 8 Pro (begonia / MT6785) jumps to 0x40080000 while
expecting x0 to hold the FDT address. Prepending a 0x180000-byte stub whose
first instruction is an unconditional branch (B +0x180000) preserves x0 and
places the mainline ARM64 Image at a 2 MiB-aligned offset before gzipping.
"""

import argparse
import gzip
import hashlib
import struct
import sys
from pathlib import Path

LK_KERNEL_ADDR = 0x40080000
LK_RAMDISK_ADDR = 0x47C80000
LK_PAD = 0x180000
LK_TEXT_OFFSET = 0x80000


def wrap_image_for_lk(kernel: bytes) -> bytes:
    if len(kernel) < 64:
        raise ValueError(f"Kernel Image too small ({len(kernel)} bytes)")
    off, size, flags = struct.unpack_from("<QQQ", kernel, 8)
    magic = kernel[56:60]
    if magic != b"ARMd":
        raise ValueError(f"Invalid ARM64 Image magic: {magic!r} (expected b'ARMd')")
    if off != 0:
        raise ValueError(f"Unexpected text_offset in raw Image: {off:#x} (expected 0x0)")
    if size < len(kernel):
        raise ValueError(f"Header image_size ({size}) < file size ({len(kernel)})")
    if LK_KERNEL_ADDR + LK_PAD + size >= LK_RAMDISK_ADDR:
        raise ValueError(
            f"Kernel overlaps ramdisk: end={LK_KERNEL_ADDR + LK_PAD + size:#x} >= {LK_RAMDISK_ADDR:#x}"
        )

    branch_insn = 0x14000000 | (LK_PAD // 4)
    prefix = struct.pack(
        "<IIQQQ24x4sI",
        branch_insn,
        0,
        LK_TEXT_OFFSET,
        size + LK_PAD,
        flags,
        b"ARMd",
        0,
    )
    return prefix.ljust(LK_PAD, b"\0") + kernel


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path, help="Input raw arch/arm64/boot/Image")
    parser.add_argument("--output", required=True, type=Path, help="Output gzipped Image.lk.gz")
    parser.add_argument("--raw-out", type=Path, help="Optional uncompressed Image.lk output path")
    args = parser.parse_args()

    kernel = args.input.read_bytes()
    wrapped = wrap_image_for_lk(kernel)

    if args.raw_out is not None:
        args.raw_out.parent.mkdir(parents=True, exist_ok=True)
        args.raw_out.write_bytes(wrapped)

    gz = gzip.compress(wrapped, mtime=0)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(gz)

    print(
        f"Image.lk.gz written: {args.output} "
        f"(raw={len(wrapped)} bytes, gz={len(gz)} bytes, sha256={hashlib.sha256(gz).hexdigest()})"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
