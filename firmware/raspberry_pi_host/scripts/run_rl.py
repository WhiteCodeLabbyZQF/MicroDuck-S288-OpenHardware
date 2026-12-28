#!/usr/bin/env python3
# =============================================================================
# @file    run_rl.py
# @brief   树莓派底板 ONNX 闭环强化学习主命令行入口 (由 run_duck.sh run 调用)
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""MicroDuck V1 底板 ONNX 闭环强化学习运行脚本（默认安全零力矩 monitor 模式）。"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

HOST_ROOT = Path(__file__).resolve().parent.parent
if str(HOST_ROOT) not in sys.path:
    sys.path.insert(0, str(HOST_ROOT))

from microduck_host.config import load_host_config
from microduck_host.controller import MicroDuckRLController


def main() -> int:
    """解析命令行参数、创建 MicroDuckRLController 并输出本次运行统计摘要。"""
    parser = argparse.ArgumentParser(description="MicroDuck V1 Baseboard RL Controller (50+ Hz)")
    parser.add_argument("--config", type=Path, default=None, help="Path to baseboard_rl.json")
    parser.add_argument(
        "--mode",
        choices=["monitor", "stand", "walk"],
        default="monitor",
        help="monitor=safe zero-torque live RL dry-run (default), stand=hold home, walk=live RL gait",
    )
    parser.add_argument("--model", default=None, help="ONNX model key from manifest.json (default: locomotion)")
    parser.add_argument("--arm", action="store_true", help="Explicitly arm baseboard motors (required for stand/walk)")
    parser.add_argument(
        "--allow-unverified-imu",
        action="store_true",
        help="Bypass imu.orientation_verified safety check when arming",
    )
    parser.add_argument("--hz", type=float, default=None, help="Control loop frequency in Hz (default from config: 50)")
    parser.add_argument("--seconds", type=float, default=None, help="Run duration in seconds (default: until Ctrl+C)")
    parser.add_argument("--vx", type=float, default=0.0, help="Forward velocity command (m/s) for walk mode")
    parser.add_argument("--vy", type=float, default=0.0, help="Lateral velocity command (m/s) for walk mode")
    parser.add_argument("--wz", type=float, default=0.0, help="Yaw rate command (rad/s) for walk mode")
    parser.add_argument("--kp", type=float, default=None, help="Override upper-body output Kp (Nm/rad)")
    parser.add_argument("--leg-kp", type=float, default=None, help="Override leg output Kp (Nm/rad)")
    parser.add_argument("--kd", type=float, default=None, help="Override output Kd (Nm*s/rad)")
    parser.add_argument("--log-interval", type=float, default=1.0, help="Telemetry log interval in seconds")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    cfg = load_host_config(args.config)
    ctrl = MicroDuckRLController(
        cfg,
        model_name=args.model,
        kp_override=args.kp,
        leg_kp_override=args.leg_kp,
        kd_override=args.kd,
    )
    stats = ctrl.run(
        mode=args.mode,
        arm=args.arm,
        allow_unverified_imu=args.allow_unverified_imu,
        rate_hz=args.hz,
        duration_s=args.seconds,
        command=(args.vx, args.vy, args.wz),
        log_interval_s=args.log_interval,
    )
    print(
        f"\nSUMMARY | ticks={stats.ticks} | elapsed={stats.elapsed_s:.2f}s | "
        f"rate={stats.achieved_hz:.2f} Hz | comm_err={stats.comm_errors} | "
        f"rtt avg={stats.rtt_ms_avg:.2f}ms p95={stats.rtt_ms_p95:.2f}ms max={stats.rtt_ms_max:.2f}ms | "
        f"onnx avg={stats.infer_ms_avg:.2f}ms max={stats.infer_ms_max:.2f}ms | "
        f"online={list(stats.online_ids)} missing={list(stats.missing_ids)}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
