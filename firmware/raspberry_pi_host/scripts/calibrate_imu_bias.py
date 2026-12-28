#!/usr/bin/env python3
# =============================================================================
# @file    calibrate_imu_bias.py
# @brief   板载 ICM-42670-P 静止陀螺仪零偏标定与直立重力对齐检查工具 (run_duck.sh calibrate-imu)
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""在静止无力矩状态下采集底板 ICM-42670-P 数据，计算陀螺零偏并可选原子写回配置。"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HOST_ROOT = Path(__file__).resolve().parent.parent
if str(HOST_ROOT) not in sys.path:
    sys.path.insert(0, str(HOST_ROOT))

from microduck_host.baseboard_client import BaseboardClient
from microduck_host.config import DEFAULT_CONFIG_PATH, load_host_config
from microduck_host.imu_estimator import ACCEL_SCALE_M_S2, GRAVITY_M_S2, GYRO_SCALE_RAD_S


def main() -> int:
    """采集静止 IMU 样本，校核抖动与重力方向，按需原子写回 gyro_bias_rad_s 与校验标志。"""
    parser = argparse.ArgumentParser(description="Calibrate stationary ICM-42670-P gyro bias via baseboard")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH)
    parser.add_argument("--seconds", type=float, default=5.0, help="Stationary sampling duration")
    parser.add_argument("--save", action="store_true", help="Write measured gyro_bias_rad_s back to config file")
    parser.add_argument(
        "--mark-verified",
        action="store_true",
        help="Mark imu.orientation_verified=true if upright gravity aligns within 15 deg of [0, 0, -1]",
    )
    args = parser.parse_args()

    cfg = load_host_config(args.config)
    print(f"Keep the duck completely stationary for {args.seconds:.1f} s...", flush=True)

    accels = []
    gyros = []
    with BaseboardClient(cfg.serial.port, cfg.serial.baudrate, cfg.serial.timeout_s) as client:
        client.ping()
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.seconds:
            st = client.poll_servos([])
            a_s = np.array([st.imu.ax_raw, st.imu.ay_raw, st.imu.az_raw], dtype=np.float64) * ACCEL_SCALE_M_S2
            g_s = np.array([st.imu.gx_raw, st.imu.gy_raw, st.imu.gz_raw], dtype=np.float64) * GYRO_SCALE_RAD_S
            accels.append(cfg.imu.body_from_sensor @ a_s)
            gyros.append(cfg.imu.body_from_sensor @ g_s)
            time.sleep(0.01)

    arr_a = np.asarray(accels)
    arr_g = np.asarray(gyros)
    mean_a = arr_a.mean(axis=0)
    mean_g = arr_g.mean(axis=0)
    std_g = arr_g.std(axis=0)
    anorm = float(np.linalg.norm(mean_a))
    gravity_body = -mean_a / max(anorm, 1e-9)
    upright_err_deg = math.degrees(math.acos(min(1.0, max(-1.0, -float(gravity_body[2])))))

    print(f"Samples        : {len(accels)}")
    print(f"Accel body (g) : {np.round(mean_a / GRAVITY_M_S2, 4).tolist()}  (|a|={anorm / GRAVITY_M_S2:.4f} g)")
    print(f"Gravity body   : {np.round(gravity_body, 4).tolist()}  (expected upright: [0, 0, -1], tilt={upright_err_deg:.1f} deg)")
    print(f"Gyro bias rad/s: {np.round(mean_g, 6).tolist()}  (std={np.round(std_g, 6).tolist()})")

    if float(np.max(std_g)) > 0.05:
        print("WARNING: High gyro variance detected; robot was moving during calibration!", file=sys.stderr)
        return 1

    if args.save:
        raw = json.loads(cfg.source_path.read_text(encoding="utf-8"))
        raw["imu"]["gyro_bias_rad_s"] = [round(float(x), 6) for x in mean_g]
        if args.mark_verified:
            if upright_err_deg > 15.0:
                print(
                    f"ERROR: Cannot mark orientation_verified; upright tilt is {upright_err_deg:.1f} deg > 15 deg. "
                    "Adjust imu.body_from_sensor in config/baseboard_rl.json first.",
                    file=sys.stderr,
                )
                return 2
            raw["imu"]["orientation_verified"] = True
        # 使用临时文件原子替换，防止写盘中断损坏配置文件
        tmp = cfg.source_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(raw, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        tmp.replace(cfg.source_path)
        print(f"Saved updated IMU calibration to {cfg.source_path}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
