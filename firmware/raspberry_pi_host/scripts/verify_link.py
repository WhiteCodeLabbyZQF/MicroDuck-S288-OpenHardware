#!/usr/bin/env python3
# =============================================================================
# @file    verify_link.py
# @brief   树莓派 <-> 底板链路握手、15 轴舵机扫描与 >=50 Hz 同步压测工具 (run_duck.sh verify)
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""三步验证树莓派至 CH32V203 底板链路健康度：PING 握手 -> 扫 0..14 舵机与 IMU -> 连续压测 >=50 Hz。"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

HOST_ROOT = Path(__file__).resolve().parent.parent
if str(HOST_ROOT) not in sys.path:
    sys.path.insert(0, str(HOST_ROOT))

from microduck_host.baseboard_client import BaseboardClient
from microduck_host.config import load_host_config
from microduck_host.imu_estimator import ACCEL_SCALE_M_S2, GRAVITY_M_S2, GYRO_SCALE_RAD_S


def main() -> int:
    """执行链路验证与吞吐率基准测试，速率达标返回 0，否则返回非零错误码。"""
    parser = argparse.ArgumentParser(description="Verify MicroDuck V1 baseboard UART link and >=50Hz throughput")
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--port", default=None)
    parser.add_argument("--baud", type=int, default=None)
    parser.add_argument("--frames", type=int, default=200, help="Number of SYNC_EXCHANGE frames for throughput test")
    args = parser.parse_args()

    cfg = load_host_config(args.config)
    port = args.port or cfg.serial.port
    baud = args.baud or cfg.serial.baudrate

    print(f"[1/3] Connecting to baseboard on {port} @ {baud} bps...", flush=True)
    with BaseboardClient(port, baud, cfg.serial.timeout_s) as client:
        info = client.ping()
        print(
            f"      PING OK: fw=v{info.fw_major}.{info.fw_minor} | clk={info.clock_hz / 1e6:.1f} MHz | "
            f"WHO_AM_I=0x{info.imu_whoami:02X} | imu_ready={info.imu_ready} | hse_ok={info.hse_ok} | "
            f"armed={info.armed}",
            flush=True,
        )
        if not (info.imu_ready and info.hse_ok):
            print("ERROR: Baseboard IMU or 144 MHz HSE not ready!", file=sys.stderr)
            return 1

        print("[2/3] Scanning S288 servos ID 0..14 (4 Mbps) + ICM-42670-P IMU...", flush=True)
        scan = client.poll_servos(list(range(15)))
        ax_g = scan.imu.ax_raw * ACCEL_SCALE_M_S2 / GRAVITY_M_S2
        ay_g = scan.imu.ay_raw * ACCEL_SCALE_M_S2 / GRAVITY_M_S2
        az_g = scan.imu.az_raw * ACCEL_SCALE_M_S2 / GRAVITY_M_S2
        anorm_g = math.sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g)
        gx_dps = scan.imu.gx_raw * GYRO_SCALE_RAD_S * 180.0 / math.pi
        gy_dps = scan.imu.gy_raw * GYRO_SCALE_RAD_S * 180.0 / math.pi
        gz_dps = scan.imu.gz_raw * GYRO_SCALE_RAD_S * 180.0 / math.pi
        temp_c = 25.0 + scan.imu.temp_raw / 128.0
        print(
            f"      IMU: a=({ax_g:+.3f}, {ay_g:+.3f}, {az_g:+.3f})g |a|={anorm_g:.3f}g | "
            f"g=({gx_dps:+.2f}, {gy_dps:+.2f}, {gz_dps:+.2f})dps | T={temp_c:.1f}C",
            flush=True,
        )

        online = []
        missing = []
        for fb in scan.feedbacks:
            if fb.valid:
                online.append(fb.motor_id)
                print(
                    f"      ID {fb.motor_id:2d}: ONLINE  V={fb.voltage_v:4.1f}V  T={fb.case_temp_c:2d}C  "
                    f"out={fb.output_abs_rad:.3f}rad  err={int(fb.has_error)} warn={fb.warning_code}",
                    flush=True,
                )
            else:
                missing.append(fb.motor_id)
                print(f"      ID {fb.motor_id:2d}: MISS", flush=True)
        print(f"      Summary: online={len(online)}/15 {online} | missing={missing}", flush=True)

        # 仅压测已扫描到的在线舵机（若全离线则默认测 0..13）
        bench_ids = online if online else list(range(14))
        print(
            f"[3/3] Benchmarking {args.frames} consecutive SYNC frames ({len(bench_ids)} servos + IMU)...",
            flush=True,
        )
        rtts = []
        ok = 0
        t0 = time.monotonic()
        for idx in range(args.frames):
            st = client.poll_servos(bench_ids)
            rtts.append(st.rtt_ms)
            if sum(1 for fb in st.feedbacks if fb.valid) == len(bench_ids):
                ok += 1
            if (idx + 1) % 50 == 0:
                print(f"      progress: {idx + 1}/{args.frames} frames...", flush=True)
        elapsed = time.monotonic() - t0
        rtts.sort()
        rate_hz = args.frames / elapsed
        p95 = rtts[max(0, int(len(rtts) * 0.95) - 1)]
        print(
            f"RESULT: {ok}/{args.frames} complete | rate={rate_hz:.1f} Hz | "
            f"rtt min={rtts[0]:.2f}ms avg={sum(rtts) / len(rtts):.2f}ms p95={p95:.2f}ms max={rtts[-1]:.2f}ms",
            flush=True,
        )
        if rate_hz < 50.0:
            print(f"FAIL: Achieved rate {rate_hz:.1f} Hz < 50 Hz target", file=sys.stderr)
            return 2
        print("PASS: Link healthy and exceeds 50 Hz RL control requirement.", flush=True)
        return 0


if __name__ == "__main__":
    sys.exit(main())
