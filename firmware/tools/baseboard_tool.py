#!/usr/bin/env python3
# =============================================================================
# @file    baseboard_tool.py
# @brief   MicroDuck V1 底板台架诊断工具（支持 UART 0xAA 0x55 协议压测与 WCH-LinkE SWD 内存探测）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""MicroDuck V1 Baseboard 台架诊断与排障工具（串口 0xAA55 与 WCH-LinkE SWD）。

常用示例:
  python tools/baseboard_tool.py serial --port /dev/ttyAMA0 ping
  python tools/baseboard_tool.py serial --port /dev/ttyAMA0 scan
  python tools/baseboard_tool.py serial --port /dev/ttyAMA0 bench --count 200
  python tools/baseboard_tool.py swd imu
  python tools/baseboard_tool.py swd scan
  python tools/baseboard_tool.py swd poll --id 14
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List

ROOT = Path(__file__).resolve().parent.parent / "ch32v203_baseboard"


def _find_default_openocd() -> tuple[Path, Path]:
    """按环境变量或 PATH 自动定位 MounRiver OpenOCD 可执行文件与 wch-riscv.cfg。"""
    mrs_root = os.environ.get("MOUNRIVER_HOME", "")
    if mrs_root:
        bin_dir = Path(mrs_root) / "resources/app/resources/win32/components/WCH/OpenOCD/OpenOCD/bin"
        return bin_dir / "openocd.exe", bin_dir / "wch-riscv.cfg"
    found = shutil.which("openocd")
    if found:
        p = Path(found)
        return p, p.parent / "wch-riscv.cfg"
    return Path("openocd"), Path("wch-riscv.cfg")


DEFAULT_OPENOCD, DEFAULT_CFG = _find_default_openocd()

# 与 App/app_protocol.h 对齐的二进制帧常量
PROTO_SOF = b"\xAA\x55"
CMD_SYNC = 0x01
CMD_ARM = 0x02
CMD_PING = 0x03
RSP_SYNC = 0x81
RSP_ARM = 0x82
RSP_PING = 0x83
FB_FLAG_VALID = 0x10
FB_FLAG_ERROR = 0x20
FB_FLAG_WARNING = 0x40


def crc16_ccitt(data: bytes) -> int:
    """计算底板协议 CRC16-CCITT 校验值 (poly=0x1021, init=0xFFFF)。

    参数:
        data: 待校验字节序列（从 cmd 字段至 payload 末尾）。
    返回:
        16 位无符号 CRC 校验码。
    """
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF) if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def build_proto_frame(cmd: int, seq: int, flags: int, count: int, payload: bytes = b"") -> bytes:
    """按 0xAA 0x55 二进制格式组装一帧下行请求。

    参数:
        cmd: 命令码 (CMD_SYNC / CMD_ARM / CMD_PING)。
        seq: 8 位帧序号。
        flags: 命令标志位。
        count: 舵机条目数量。
        payload: 紧随帧头后的负载字节。
    返回:
        带帧头与末尾小端 CRC16 的完整字节帧。
    """
    body = struct.pack("<BBBB", cmd, seq & 0xFF, flags & 0xFF, count & 0xFF) + payload
    return PROTO_SOF + body + struct.pack("<H", crc16_ccitt(body))


def read_proto_frame(ser, expected_cmd: int, expected_len: int) -> bytes:
    """在 350 ms 超时内从串口重同步并读取指定应答码与长度的合法帧。

    参数:
        ser: 已打开的 pyserial.Serial 实例。
        expected_cmd: 期望的应答码 (RSP_*)。
        expected_len: 期望的完整帧字节数。
    返回:
        通过 CRC16 校验的完整应答帧。
    """
    buf = bytearray()
    deadline = time.monotonic() + 0.35
    while time.monotonic() < deadline:
        chunk = ser.read(max(1, expected_len - len(buf)))
        if chunk:
            buf.extend(chunk)
        idx = buf.find(PROTO_SOF)
        if idx > 0:
            del buf[:idx]
        elif idx < 0 and len(buf) > 1:
            del buf[:-1]
        if len(buf) >= expected_len:
            frame = bytes(buf[:expected_len])
            calc = crc16_ccitt(frame[2:-2])
            got = struct.unpack("<H", frame[-2:])[0]
            if frame[2] == expected_cmd and calc == got:
                return frame
            del buf[0]
    raise TimeoutError(f"Timeout waiting for rsp 0x{expected_cmd:02X} (got {len(buf)} bytes)")


def cmd_serial(args: argparse.Namespace) -> int:
    """执行串口模式子命令：ping（握手信息）、scan（扫舵机+IMU）或 bench（吞吐率压测）。

    参数:
        args: argparse 解析得到的命令行参数。
    返回:
        进程退出码（0 表示成功）。
    """
    import serial

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    try:
        ser.reset_input_buffer()
        if args.action == "ping":
            ser.write(build_proto_frame(CMD_PING, 1, 0, 0))
            rsp = read_proto_frame(ser, RSP_PING, 28)
            fw, whoami, pflags, clk, reqs, reps, errs = struct.unpack("<HBBIIII", rsp[6:26])
            print(
                f"PING OK | fw=v{fw >> 8}.{fw & 0xFF} | clk={clk / 1e6:.1f} MHz | "
                f"WHO_AM_I=0x{whoami:02X} | flags=0x{pflags:02X} "
                f"(armed={pflags & 1}, imu={(pflags >> 1) & 1}, hse={(pflags >> 2) & 1}) | "
                f"req={reqs} rep={reps} err={errs}"
            )
            return 0

        ids = list(range(15)) if args.ids is None else [int(x) for x in args.ids.split(",")]
        payload = b"".join(struct.pack("<BBhhihh", i, 0, 0, 0, 0, 0, 0) for i in ids)
        exp_len = 6 + 20 + 14 * len(ids) + 2

        if args.action == "scan":
            t0 = time.monotonic()
            ser.write(build_proto_frame(CMD_SYNC, 1, 0, len(ids), payload))
            rsp = read_proto_frame(ser, RSP_SYNC, exp_len)
            dt_ms = (time.monotonic() - t0) * 1000.0
            ts_us, ax, ay, az, gx, gy, gz, temp_raw, mask = struct.unpack("<I7hH", rsp[6:26])
            print(
                f"SYNC OK ({dt_ms:.2f} ms) | ts={ts_us} us | mask=0x{mask:04X} | "
                f"IMU a=({ax / 8192.0:+.3f},{ay / 8192.0:+.3f},{az / 8192.0:+.3f})g "
                f"g=({gx / 65.536:+.2f},{gy / 65.536:+.2f},{gz / 65.536:+.2f})dps "
                f"T={25.0 + temp_raw / 128.0:.1f}C"
            )
            online = []
            for k in range(len(ids)):
                off = 26 + k * 14
                sid, st, ctemp, vraw, trq, spd, pos, opw = struct.unpack("<BBbBhhiH", rsp[off : off + 14])
                if st & FB_FLAG_VALID:
                    online.append(sid)
                    out_rad = (opw & 0x1FFF) * 2.0 * math.pi / 8192.0
                    print(
                        f"  ID {sid:2d}: ONLINE  V={vraw / 2.0:4.1f}V  T={ctemp:2d}C  "
                        f"out={out_rad:.3f}rad  err={int(bool(st & FB_FLAG_ERROR))}  warn={opw >> 13}"
                    )
                else:
                    print(f"  ID {sid:2d}: MISS")
            print(f"Online ({len(online)}/{len(ids)}): {online}")
            return 0

        if args.action == "bench":
            # 未显式指定 --ids 时先扫一次在线列表，仅压测在线舵机以测真实同步频率
            if args.ids is None:
                ser.write(build_proto_frame(CMD_SYNC, 0, 0, len(ids), payload))
                rsp = read_proto_frame(ser, RSP_SYNC, exp_len)
                mask = struct.unpack("<H", rsp[24:26])[0]
                ids = [i for i in range(15) if mask & (1 << i)] or ids
                payload = b"".join(struct.pack("<BBhhihh", i, 0, 0, 0, 0, 0, 0) for i in ids)
                exp_len = 6 + 20 + 14 * len(ids) + 2

            dts: List[float] = []
            ok = 0
            t_start = time.monotonic()
            for seq in range(args.count):
                t0 = time.monotonic()
                ser.write(build_proto_frame(CMD_SYNC, seq, 0, len(ids), payload))
                try:
                    read_proto_frame(ser, RSP_SYNC, exp_len)
                    ok += 1
                except TimeoutError:
                    pass
                dts.append((time.monotonic() - t0) * 1000.0)
            elapsed = time.monotonic() - t_start
            dts.sort()
            p95 = dts[max(0, int(len(dts) * 0.95) - 1)]
            print(
                f"BENCH {len(ids)} servos x {args.count} frames: ok={ok}/{args.count}, "
                f"rate={args.count / elapsed:.1f} Hz, min={dts[0]:.2f}ms, "
                f"avg={sum(dts) / len(dts):.2f}ms, p95={p95:.2f}ms, max={dts[-1]:.2f}ms"
            )
            return 0 if ok == args.count else 1
    finally:
        ser.close()
    return 0


def load_swd_symbols() -> Dict[str, int]:
    """从 build/ 目录加载固件导出的 SWD 调试符号地址表。

    优先读取 build.ps1 生成的 build/microduck_v1.mailbox 与 build/microduck_v1.swd，
    并向后兼容旧版 build/swd_symbols.json。
    返回:
        符号名到 32 位 RAM 地址的映射字典。
    """
    build_dir = ROOT / "build"
    syms: Dict[str, int] = {}

    mailbox_file = build_dir / "microduck_v1.mailbox"
    swd_file = build_dir / "microduck_v1.swd"
    if mailbox_file.exists():
        syms["imu_mailbox"] = int(mailbox_file.read_text(encoding="utf-8").strip(), 16)
    if swd_file.exists():
        for line in swd_file.read_text(encoding="utf-8").splitlines():
            parts = line.strip().split()
            if len(parts) >= 3:
                syms[parts[2]] = int(parts[0], 16)
    if syms:
        return syms

    legacy_file = build_dir / "swd_symbols.json"
    if legacy_file.exists():
        raw = json.loads(legacy_file.read_text(encoding="utf-8"))
        return {k: int(v, 16) for k, v in raw.items()}

    raise FileNotFoundError(
        f"Missing SWD symbol manifests under {build_dir}; run build.ps1 first."
    )


def run_openocd(commands: List[str], openocd: Path, cfg: Path) -> str:
    """执行一组 OpenOCD 批处理指令并返回合并后的标准输出与标准错误。

    参数:
        commands: 传给 OpenOCD `-c` 的命令列表（自动包裹 init 与 shutdown）。
        openocd: openocd.exe 可执行文件路径。
        cfg: WCH-LinkE 接口配置文件 (wch-riscv.cfg) 路径。
    返回:
        OpenOCD 输出文本。
    """
    argv = [str(openocd), "-f", str(cfg), "-c", "init"]
    for c in commands:
        argv.extend(["-c", c])
    argv.extend(["-c", "shutdown"])
    res = subprocess.run(argv, capture_output=True, text=True, timeout=20, check=False)
    return res.stdout + "\n" + res.stderr


def parse_mdw(text: str, count: int) -> List[int]:
    """解析 OpenOCD `mdw` 内存转储输出中的 32 位十六进制字列表。

    参数:
        text: OpenOCD 输出文本。
        count: 期望提取的最大 32 位字数。
    返回:
        按地址顺序排列的 32 位无符号整数列表。
    """
    vals: List[int] = []
    for line in text.splitlines():
        m = re.match(r"^0x[0-9a-fA-F]+:\s+(.+)$", line.strip())
        if m:
            for tok in m.group(1).split():
                if re.fullmatch(r"[0-9a-fA-F]{8}", tok):
                    vals.append(int(tok, 16))
    return vals[:count]


def cmd_swd(args: argparse.Namespace) -> int:
    """执行 WCH-LinkE SWD 调试子命令：imu（读遥测邮箱）、scan/poll（触发单舵机探测）。

    参数:
        args: argparse 解析得到的命令行参数。
    返回:
        进程退出码（0 表示成功）。
    """
    syms = load_swd_symbols()
    if args.action == "imu":
        out = run_openocd([f"mdw 0x{syms['imu_mailbox']:08x} 20"], args.openocd, args.cfg)
        words = parse_mdw(out, 20)
        if len(words) < 20:
            print("Failed to read imu_mailbox:\n", out)
            return 1
        raw = b"".join(struct.pack("<I", w) for w in words)
        # 严格匹配 App/app_control.h 中 telemetry_t (80B) 的字段顺序
        (
            guard, magic, version, sample, sample_us, whoami, flags,
            ax, ay, az, gx, gy, gz, temp,
            reqs, reps, errs, armed, clock_hz, end_guard,
        ) = struct.unpack("<IIIIIIIiiiiiiiIIIIII", raw)
        print(
            f"SWD IMU | magic=0x{magic:08X} ver={version} clk={clock_hz / 1e6:.1f}MHz "
            f"WHO_AM_I=0x{whoami:02X} flags={flags} armed={armed} sample={sample} "
            f"ts={sample_us}us guard={guard}/{end_guard} "
            f"a=({ax / 8192.0:+.3f},{ay / 8192.0:+.3f},{az / 8192.0:+.3f})g "
            f"g=({gx / 65.536:+.2f},{gy / 65.536:+.2f},{gz / 65.536:+.2f})dps "
            f"T={25.0 + temp / 128.0:.1f}C | req={reqs} rep={reps} err={errs}"
        )
        return 0

    ids = [args.id] if args.action == "poll" else list(range(15))
    online: List[int] = []
    for sid in ids:
        # 写入 SWD_MAGIC_STOP ("STP\0" | id) 触发底板 swd_probe_poll() 执行零力矩探测
        req_word = 0x53545000 | (sid & 0x0F)
        out = run_openocd(
            [
                f"mww 0x{syms['swd_servo_result']:08x} 0",
                f"mww 0x{syms['swd_servo_request']:08x} 0x{req_word:08x}",
                "sleep 30",
                f"mdw 0x{syms['swd_servo_result']:08x} 1",
                f"mdw 0x{syms['swd_servo_reply']:08x} 7",
            ],
            args.openocd,
            args.cfg,
        )
        words = parse_mdw(out, 8)
        if len(words) >= 8 and words[0] == 2:
            pkt = b"".join(struct.pack("<I", w) for w in words[1:8])[:26]
            temp, _wind, vol, _tor, _vel, _pos, err, out_w, _ = struct.unpack("<bBBhhiIHH", pkt[3:22])
            online.append(sid)
            print(
                f"  ID {sid:2d}: ONLINE  V={vol / 2.0:4.1f}V  T={temp:2d}C  "
                f"out={(out_w & 0x1FFF) * 2 * math.pi / 8192.0:.3f}rad  err={err} warn={out_w >> 13}"
            )
        else:
            print(f"  ID {sid:2d}: MISS (result={words[0] if words else 'N/A'})")
    print(f"Online ({len(online)}/{len(ids)}): {online}")
    return 0


def main() -> int:
    """命令行主入口：分发 serial 串口模式与 swd 调试器模式。"""
    parser = argparse.ArgumentParser(description="MicroDuck V1 Baseboard Bench Tool")
    sub = parser.add_subparsers(dest="mode", required=True)

    p_ser = sub.add_parser("serial", help="Communicate via UART 0xAA 0x55 protocol")
    p_ser.add_argument("--port", default="/dev/ttyAMA0")
    p_ser.add_argument("--baud", type=int, default=921600)
    p_ser.add_argument("--ids", default=None, help="Comma-separated servo IDs (default 0..14)")
    p_ser.add_argument("--count", type=int, default=200, help="Frame count for bench")
    p_ser.add_argument("action", choices=["ping", "scan", "bench"])

    p_swd = sub.add_parser("swd", help="Inspect baseboard via WCH-LinkE OpenOCD SWD")
    p_swd.add_argument("--openocd", type=Path, default=DEFAULT_OPENOCD)
    p_swd.add_argument("--cfg", type=Path, default=DEFAULT_CFG)
    p_swd.add_argument("--id", type=int, default=14)
    p_swd.add_argument("action", choices=["imu", "scan", "poll"])

    args = parser.parse_args()
    return cmd_serial(args) if args.mode == "serial" else cmd_swd(args)


if __name__ == "__main__":
    sys.exit(main())
