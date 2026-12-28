# =============================================================================
# @file    axis_check.py
# @brief   底板 ICM-42670-P 两姿态零力矩方向校验与静止零偏写入工具 (keys.sh --axes)
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""V1 底板底面贴装 ICM-42670-P 的零力矩两姿态（直立 + 前倾 10°）方向校验脚本。"""

from __future__ import annotations

import json
import math
import time

import numpy as np

from .baseboard_client import BaseboardClient
from .config import load_host_config
from .imu_estimator import GRAVITY_M_S2, BaseboardImuEstimator
from .motion_keys import CONFIG


def sample(client: BaseboardClient, rot: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """在零力矩状态下连续采样 180 帧 (~1.8 s) IMU，校验静止性并返回平均重力方向与陀螺零偏。

    参数:
        client: 已连接的 BaseboardClient 实例。
        rot: (3, 3) 传感器系到机体系的旋转矩阵。
    返回:
        二元组 (gravity_unit[3], gyro_bias_rad_s[3])。
    """
    imu = BaseboardImuEstimator(rot)
    readings = []
    for _ in range(180):
        state = client.poll_servos([])
        if state.armed or not state.imu_ready or not state.hse_ok:
            raise RuntimeError("Board not ready")
        accel, gyro, _ = imu.raw_to_body(state.imu)
        readings.append(np.r_[accel / GRAVITY_M_S2, gyro])
        time.sleep(0.01)
    data = np.array(readings)
    a = data[:, :3].mean(0)
    # 拒绝合加速度偏离 1g 超过 ±7% 或采样期间存在晃动的样本
    if not 0.93 < np.linalg.norm(a) < 1.07 or data.std(0).max() > 0.035:
        raise RuntimeError("Hold still and retry")
    return -a / np.linalg.norm(a), data[:, 3:].mean(0)


def angles(g: np.ndarray) -> tuple[float, float]:
    """由机体系单位重力向量换算显示用的俯仰角与横滚角（单位：度）。

    参数:
        g: 机体系单位重力向量 [gx, gy, gz]。
    返回:
        (pitch_deg, roll_deg)。
    """
    return math.degrees(math.atan2(g[0], -g[2])), math.degrees(math.atan2(-g[1], -g[2]))


def verify_forward(g: np.ndarray, forward: np.ndarray) -> tuple[float, float]:
    """比对直立态与前倾态的相对俯仰/横滚变化，确认前向正符号且不引入安装倾角偏置。

    参数:
        g: 直立姿态下的单位重力向量。
        forward: 躯干向前轻倾约 10° 后的单位重力向量。
    返回:
        相对角度变化量 (delta_pitch_deg, delta_roll_deg)。
    """
    pitch, roll = angles(g)
    p1, r1 = angles(forward)
    dp, dr = p1 - pitch, r1 - roll
    # 校验判据：直立接近 [0,0,-1]、前倾后俯仰正增量在 [6°, 18°] 且伴随横滚偏移足够小
    if not (g[2] < -0.99 and forward[2] < -0.9 and 6 <= dp <= 18 and abs(dr) <= min(4, dp / 2)):
        raise RuntimeError(
            f"方向未通过，俯仰变化 {dp:+.1f}°，横滚变化 {dr:+.1f}°。请检查前倾方向与侧倾。"
        )
    return dp, dr


def main() -> None:
    """交互式执行两姿态方向核验，全部通过后原子更新本版 config/keyboard.json。"""
    cfg = load_host_config(CONFIG / "keyboard.json")
    with BaseboardClient(cfg.serial.port, cfg.serial.baudrate, cfg.serial.timeout_s) as client:
        if client.ping().armed:
            raise RuntimeError("Already armed")
        input("请将机身托稳直立，保持静止，不需要 HOME。按 Enter: ")
        g, b = sample(client, cfg.imu.body_from_sensor)
        p, r = angles(g)
        print(f"直立实测  俯仰 {p:+.2f}°  横滚 {r:+.2f}°")
        if g[2] > -0.99 or abs(b).max() > 0.15:
            raise RuntimeError("Check upright pose")

        input("请将整个机身向前轻倾约 10°，保持静止。按 Enter: ")
        g1, b1 = sample(client, cfg.imu.body_from_sensor)
        if abs(b1 - b).max() > 0.035:
            raise RuntimeError("采样期间机身在转动，请保持静止")

        dp, dr = verify_forward(g, g1)
        print(f"相对直立姿态  俯仰变化 {dp:+.2f}°  横滚变化 {dr:+.2f}°")

        # 通过临时文件原子替换写回配置，避免断电损坏 keyboard.json
        raw = json.loads(cfg.source_path.read_text(encoding="utf-8"))
        raw["imu"].update(
            orientation_verified=True,
            gyro_bias_rad_s=b.tolist(),
            note="Two-pose check passed",
        )
        tmp = cfg.source_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(raw, indent=2) + "\n", encoding="utf-8")
        tmp.replace(cfg.source_path)
        print("方向校验通过，请托稳恢复直立。舵机未上力。")


if __name__ == "__main__":
    main()
