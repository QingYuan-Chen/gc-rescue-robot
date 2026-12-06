"""用 CMSIS-DAP 和 SRAM 调试引导读写应用分区。"""

import argparse
from pathlib import Path
import struct
import subprocess
import zlib


STM32 = Path(__file__).resolve().parents[1]
BUILD = STM32.parents[1] / "build"
APP = BUILD / "stm32-ram"
BOOT = BUILD / "stm32-boot-ram"


def run_swd(commands, uid):
    script = ["init", "reset halt",
              'if {([lindex [read_memory 0x5C001000 32 1] 0] & 0xFFF) != 0x450} {error "MCU mismatch"}']
    if uid:
        script.append("set uid [read_memory 0x1FF1E800 32 3]")
        for index, word in enumerate(uid):
            script.append(f'if {{[lindex $uid {index}] != {word:#x}}} {{error "UID mismatch"}}')
    subprocess.run(["openocd", "-f", str(STM32 / "stm32h750vbt6.cfg"),
                    "-c", "; ".join(script + commands + ["shutdown"])],
                   check=True, timeout=120)


def load_bin(path, address):
    return [f"load_image {{{path.as_posix()}}} {address:#x} bin",
            f"verify_image {{{path.as_posix()}}} {address:#x} bin"]


def launch(path, base, stack_top):
    stack, reset = struct.unpack_from("<II", path.read_bytes())
    if stack != stack_top or not reset & 1 or not base <= reset < base + path.stat().st_size:
        raise ValueError(f"镜像向量与目标地址不符：{path}")
    return [f"mww 0xE000ED08 {base:#x}", f"reg msp {stack:#x}", f"resume {reset & ~1:#x}"]


def boot_stage(request, before=()):
    boot = BOOT / "qspi_boot.bin"
    # D2 SRAM1 供 SRAM 引导和调试请求字使用。
    return ["mww 0x580244DC [expr {[lindex [read_memory 0x580244DC 32 1] 0] | 0x20000000}]",
            *load_bin(boot, 0x30000000), *before, f"mww 0x3001FFF0 {request:#x}",
            *launch(boot, 0x30000000, 0x20020000)]


def wait_status(value, wait_ms):
    symbols = subprocess.check_output(["arm-none-eabi-nm", str(BOOT / "qspi_boot.elf")], text=True)
    address = int(next(line.split()[0] for line in symbols.splitlines()
                       if line.endswith(" boot_status")), 16)
    return [f"sleep {wait_ms}", "halt", f"set status [lindex [read_memory {address:#x} 32 1] 0]",
            'echo "boot_status=$status"',
            f'if {{$status != {value}}} {{error "Unexpected boot status"}}']


def backed_up_write(image, backup, uid, force_slot=False):
    written = backup.with_suffix(".written.bin")
    if written.exists():
        raise FileExistsError(written)
    blob = image.read_bytes()
    magic, size, crc32, reserved = struct.unpack_from("<4sIII", blob)
    if magic != b"GCQ1" or reserved or size != len(blob) - 16 or zlib.crc32(blob[16:]) != crc32:
        raise ValueError("QSPI 镜像头、长度或 CRC 不符")
    dump_slot(backup, uid)
    previous = backup.read_bytes()
    if not force_slot and previous[:4] != b"GCQ1" and previous != b"\xff" * len(previous):
        raise ValueError(f"分区已有未知或中断残留数据，已备份到 {backup}；确认无误后可加 --force-slot 定向恢复")
    verify = [f"dump_image {{{written.as_posix()}}} 0x24000000 {len(blob):#x}"]
    run_swd(boot_stage(0x51535057, load_bin(image, 0x24000000)) + wait_status(11, 8000), uid)
    run_swd(boot_stage(0x51535052) + wait_status(8, 1800) + verify, uid)
    if written.read_bytes() != blob:
        raise RuntimeError("QSPI 独立回读与输入镜像不符")


def dump_slot(path, uid):
    if path.exists():
        raise FileExistsError(path)
    run_swd(boot_stage(0x51535052) + wait_status(8, 1800) + [
        f"dump_image {{{path.as_posix()}}} 0x24000000 0x7f000"], uid)
    if path.stat().st_size != 0x7F000:
        raise RuntimeError("QSPI 分区备份长度不符")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("ram", "read", "write", "boot"))
    parser.add_argument("--backup", type=Path, help="read 或 write 的分区备份文件，须为新路径")
    parser.add_argument("--force-slot", action="store_true",
                        help="write 备份后允许覆盖无有效 GCQ1 头的单槽中断残留分区（定向恢复用）")
    parser.add_argument("--uid", nargs=3, type=lambda v: int(v, 16), metavar="HEX")
    args = parser.parse_args()
    if args.action in ("read", "write") and args.backup is None:
        parser.error("read 和 write 需要 --backup")
    if args.action == "ram":
        raw = APP / "rescue.bin"
        run_swd(load_bin(raw, 0x24000000) + launch(raw, 0x24000000, 0x24080000), args.uid)
    elif args.action == "read":
        dump_slot(args.backup.resolve(), args.uid)
    elif args.action == "write":
        backed_up_write(APP / "rescue.qspi.bin", args.backup.resolve(), args.uid,
                        force_slot=args.force_slot)
    else:
        run_swd(boot_stage(0), args.uid)


if __name__ == "__main__":
    main()
