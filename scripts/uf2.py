#!/usr/bin/env python3
"""
Wraps a flash image in UF2, for the boot ROM's USB drive:

    python3 scripts/uf2.py firmware.bin firmware.uf2

The chip it is for is read from the image: RP2350 has a block (src/image_def.cpp)
in the first 4 KB, RP2040 does not.
"""

import struct
import sys
from pathlib import Path

FLASH = 0x10000000
RP2040, RP2350_ARM_S = 0xe48bff56, 0xe48bff59
BLOCK_START, BLOCK_END = b'\xd3\xde\xff\xff', b'\x79\x35\x12\xab'


def family(image: bytes) -> int:
    head = image[:4096]
    start = head.find(BLOCK_START)
    return RP2350_ARM_S if start >= 0 and head.find(BLOCK_END, start) >= 0 else RP2040


def uf2(image: bytes) -> bytes:
    pages = [image[i:i + 256].ljust(256, b'\0') for i in range(0, len(image), 256)]
    return b''.join(
        struct.pack('<8I', 0x0a324655, 0x9e5d5157, 0x2000, FLASH + 256 * n, 256, n,
                    len(pages), family(image))
        + page.ljust(476, b'\0') + struct.pack('<I', 0x0ab16f30)
        for n, page in enumerate(pages))


if __name__ == '__main__':
    Path(sys.argv[2]).write_bytes(uf2(Path(sys.argv[1]).read_bytes()))
