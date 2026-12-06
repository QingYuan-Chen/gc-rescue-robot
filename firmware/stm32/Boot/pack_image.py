"""将 AXI SRAM 应用 BIN 封装为 QSPI 镜像。"""

import argparse
from pathlib import Path
import struct
import zlib


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    app = args.source.read_bytes()
    if not 1024 <= len(app) <= 320 * 1024:
        parser.error("应用镜像大小超出允许范围")
    stack, reset = struct.unpack_from("<II", app)
    if stack != 0x24080000 or not reset & 1 or not 0x24000000 <= reset < 0x24000000 + len(app):
        parser.error("应用向量表与 AXI SRAM 布局不符")
    header = struct.pack("<4sIII", b"GCQ1", len(app), zlib.crc32(app), 0)
    args.output.write_bytes(header + app)


if __name__ == "__main__":
    main()
