# UF2 and boot2 checksum self-check, stdlib only: python3 tests/images_test.py
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'scripts'))
import boot2  # noqa: E402
import uf2  # noqa: E402

# CRC-32/MPEG-2's published check value.
assert boot2.crc32(b'123456789') == 0x0376e6e7
image = boot2.padded(b'\x01\x02')
assert len(image) == 256 and image[:3] == b'\x01\x02\x00'
assert boot2.crc32(image[:252]) == int.from_bytes(image[252:], 'little')
try:
    boot2.padded(bytes(253))
except SystemExit:
    pass
else:
    raise AssertionError('a boot2 that is too long was not rejected')

rp2040 = bytes(range(256)) * 2 + b'end'
blocks = uf2.uf2(rp2040)
assert len(blocks) == 3 * 512
for n in range(3):
    block = blocks[512 * n:512 * (n + 1)]
    start0, start1, flags, addr, size, number, count, family = struct.unpack('<8I', block[:32])
    assert (start0, start1, block[-4:]) == (0x0a324655, 0x9e5d5157, b'\x30\x6f\xb1\x0a')
    assert (flags, addr, size, number, count) == (0x2000, 0x10000000 + 256 * n, 256, n, 3)
    assert family == 0xe48bff56
    assert block[32:288] == rp2040[256 * n:256 * (n + 1)].ljust(256, b'\0')

block = bytes.fromhex('d3deffff 42012110 ff010000 00000000 793512ab')
assert uf2.family(bytes(272) + block) == 0xe48bff59
assert uf2.family(bytes(5000) + block) == 0xe48bff56  # where the ROM does not look
