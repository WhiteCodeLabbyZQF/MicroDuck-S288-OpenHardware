# =============================================================================
# @file    imu_estimator.py
# @brief   板载 ICM-42670-P 物理量换算与 Mahony 四元数重力姿态解算模块
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""将底板回传的 ICM-42670-P 原始采样换算至机体系并融合解算重力向量与欧拉角。

机体坐标系约定 (与 MuJoCo 及 V8 RL 契约严格一致):
  +X 朝前、+Y 朝左、+Z 朝上；直立静止时单位重力向量 gravity_body = [0, 0, -1]。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .protocol import RawImuHeader

GRAVITY_M_S2 = 9.80665
# 刻度与底板 Drivers/drv_icm42670p.c 保持一致：±4g (8192 LSB/g), ±500 dps (65.536 LSB/dps)
ACCEL_SCALE_M_S2 = GRAVITY_M_S2 / 8192.0
GYRO_SCALE_RAD_S = (math.pi / 180.0) / 65.536


@dataclass(frozen=True)
class ImuState:
    """单个控制周期融合得到的机体系 IMU 姿态与传感器状态。"""

    gravity_body: np.ndarray  # (3,) float64 机体系单位重力向量，直立为 [0, 0, -1]
    gyro_body: np.ndarray     # (3,) float64 扣除零偏后的机体系角速度 (rad/s)
    accel_body: np.ndarray    # (3,) float64 机体系比力加速度 (m/s^2)
    temp_c: float             # IMU 芯片温度 (°C)
    yaw_rad: float            # 相对偏航角 (rad，无磁力计会缓慢漂移)
    pitch_rad: float          # 机身俯仰角 (rad，正值表示鸭嘴前倾)
    roll_rad: float           # 机身横滚角 (rad，正值表示向右倾)
    timestamp_us: int         # MCU 微秒采样时间戳


def _quat_rotation(q: np.ndarray) -> np.ndarray:
    """将单位四元数 (w, x, y, z) 转换为 3x3 机体到世界旋转矩阵 R_wb。"""
    w, x, y, z = q
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _quat_propagate(q: np.ndarray, omega: np.ndarray, dt: float) -> np.ndarray:
    """按机体系角速度 omega 对姿态四元数执行一阶微分积分并重新归一化。

    参数:
        q: 当前单位四元数 [w, x, y, z]。
        omega: 融合修正后的机体系角速度 (rad/s)。
        dt: 积分时间步长 (s)。
    返回:
        更新并单位化后的四元数。
    """
    w, x, y, z = q
    ox, oy, oz = omega
    dq = 0.5 * np.array(
        [
            -x * ox - y * oy - z * oz,
            w * ox + y * oz - z * oy,
            w * oy - x * oz + z * ox,
            w * oz + x * oy - y * ox,
        ],
        dtype=np.float64,
    )
    qn = q + dq * dt
    norm = float(np.linalg.norm(qn))
    return qn / norm if norm > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)


class BaseboardImuEstimator:
    """基于 Mahony 互补滤波的板载 ICM-42670-P 姿态解算器。"""

    def __init__(
        self,
        body_from_sensor: np.ndarray | None = None,
        gyro_bias_rad_s: np.ndarray | None = None,
        fusion_gain: float = 1.5,
    ) -> None:
        """初始化传感器坐标映射矩阵、陀螺仪零偏与加速度融合增益。

        参数:
            body_from_sensor: (3, 3) 传感器系到机体系的旋转矩阵；None 时取单位阵。
            gyro_bias_rad_s: (3,) 机体系静止陀螺仪零偏 (rad/s)；None 时取零向量。
            fusion_gain: 加速度向量叉乘反馈比例增益，默认 1.5。
        """
        self.rot = (
            np.eye(3, dtype=np.float64)
            if body_from_sensor is None
            else np.asarray(body_from_sensor, dtype=np.float64)
        )
        self.gyro_bias = (
            np.zeros(3, dtype=np.float64)
            if gyro_bias_rad_s is None
            else np.asarray(gyro_bias_rad_s, dtype=np.float64)
        )
        self.gain = float(fusion_gain)
        self._q: np.ndarray | None = None
        self._prev_ts_us: int | None = None

    def reset(self) -> None:
        """重置内部四元数与时间戳状态，下次 update 将用加速度重新初始化倾角。"""
        self._q = None
        self._prev_ts_us = None

    def raw_to_body(self, hdr: RawImuHeader) -> tuple[np.ndarray, np.ndarray, float]:
        """将底板回传的原始定点 IMU 数据换算为机体系物理量。

        参数:
            hdr: 底板同步头 RawImuHeader。
        返回:
            三元组 (accel_body [m/s^2], gyro_body [rad/s], temp_c [°C])。
        """
        accel_sensor = np.array([hdr.ax_raw, hdr.ay_raw, hdr.az_raw], dtype=np.float64) * ACCEL_SCALE_M_S2
        gyro_sensor = np.array([hdr.gx_raw, hdr.gy_raw, hdr.gz_raw], dtype=np.float64) * GYRO_SCALE_RAD_S
        accel_body = self.rot @ accel_sensor
        gyro_body = (self.rot @ gyro_sensor) - self.gyro_bias
        temp_c = 25.0 + hdr.temp_raw / 128.0
        return accel_body, gyro_body, temp_c

    def _init_from_accel(self, accel_body: np.ndarray) -> np.ndarray:
        """利用首帧比力加速度估计初始横滚/俯仰四元数（偏航角初始化为 0）。"""
        ax, ay, az = accel_body
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.hypot(ay, az))
        cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
        cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        q = np.array([cr * cp, sr * cp, cr * sp, -sr * sp], dtype=np.float64)
        return q / float(np.linalg.norm(q))

    def update(self, hdr: RawImuHeader, fallback_dt_s: float = 0.02) -> ImuState:
        """输入最新一帧 RawImuHeader，推进 Mahony 互补滤波并输出机体系姿态。

        参数:
            hdr: 当前控制周期底板回传的 IMU 头。
            fallback_dt_s: 当 MCU 时间戳间隔异常 (<=0 或 >=100 ms) 时的备用步长 (s)。
        返回:
            融合后的 ImuState（含重力向量、角速度、加速度、温度与欧拉角）。
        """
        accel_body, gyro_body, temp_c = self.raw_to_body(hdr)

        if self._q is None:
            self._q = self._init_from_accel(accel_body)
            self._prev_ts_us = hdr.timestamp_us
        else:
            assert self._prev_ts_us is not None
            # 32 位微秒时间戳无符号做差，自动兼容约 71.5 分钟回卷
            dt_us = (hdr.timestamp_us - self._prev_ts_us) & 0xFFFFFFFF
            dt = dt_us * 1e-6 if 0 < dt_us < 100_000 else fallback_dt_s
            dt = min(max(dt, 1e-4), 0.05)
            self._prev_ts_us = hdr.timestamp_us

            rot_wb = _quat_rotation(self._q)
            up_body = rot_wb.T @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
            omega = gyro_body.copy()
            anorm = float(np.linalg.norm(accel_body))
            # 仅当合加速度接近 1 g (±15%) 时启用重力修正，避免迈步冲击干扰姿态
            if 0.85 * GRAVITY_M_S2 < anorm < 1.15 * GRAVITY_M_S2:
                omega = omega + self.gain * np.cross(accel_body / anorm, up_body)
            self._q = _quat_propagate(self._q, omega, dt)

        rot_wb = _quat_rotation(self._q)
        # rot_wb[2] 为世界 +Z 在机体系中的投影；取负号得到直立为 [0, 0, -1] 的重力方向
        gravity_body = -rot_wb[2].copy()
        gx, gy, gz = gravity_body
        pitch = math.atan2(gx, -gz)
        roll = math.atan2(-gy, -gz)
        yaw = math.atan2(rot_wb[1, 0], rot_wb[0, 0])

        return ImuState(
            gravity_body=gravity_body,
            gyro_body=gyro_body,
            accel_body=accel_body,
            temp_c=temp_c,
            yaw_rad=yaw,
            pitch_rad=pitch,
            roll_rad=roll,
            timestamp_us=hdr.timestamp_us,
        )
