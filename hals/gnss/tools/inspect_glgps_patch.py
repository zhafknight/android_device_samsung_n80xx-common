#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Inspect the N80xx glgps patch table without copying firmware into the tree."""

import argparse
import hashlib
import struct
from pathlib import Path

PATCH_OFFSET = 0x1C1818
PATCH_LENGTH = 0x115E
EXPECTED_SHA256 = "c5db0d2e8fa1dd7f329e0a47b2b0ff9e6055669dcfdd588766d746fc6c632559"


def inspect(data: bytes) -> list[tuple[int, int, int, str]]:
    if hashlib.sha256(data).hexdigest() != EXPECTED_SHA256:
        raise ValueError("glgps build differs from the analysed N80xx binary")
    records = []
    end = PATCH_OFFSET + PATCH_LENGTH
    offset = PATCH_OFFSET
    while offset < end:
        if offset + 8 > end:
            raise ValueError("truncated patch record header")
        length, marker, target = struct.unpack_from("<HHI", data, offset)
        if not 8 <= length <= 2044 or offset + length > end or marker != 0x1111:
            raise ValueError(f"invalid patch record at 0x{offset:x}")
        body = data[offset + 8 : offset + length]
        records.append((offset, length, target, hashlib.sha256(body).hexdigest()))
        offset += length
    return records


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("glgps", type=Path)
    args = parser.parse_args()
    for offset, length, target, digest in inspect(args.glgps.read_bytes()):
        print(f"offset=0x{offset:x} length={length} target=0x{target:08x} payload_sha256={digest}")


if __name__ == "__main__":
    main()
