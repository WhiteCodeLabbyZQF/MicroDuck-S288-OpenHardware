# =============================================================================
# @file    config.py
# @brief   底板上位机 JSON 配置与 14 轴关节标定 (calibration.json) 加载校验模块
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""MicroDuck 底板上位机配置加载、旋转矩阵正交性检验与 S288 关节标定映射。"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

HOST_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG_PATH = HOST_ROOT / "config" / "baseboard_rl.json"


@dataclass(frozen=True)
class SerialConfig:
    """底板通信串口参数（对接 CH32V203 USART2）。"""

    port: str       # 树莓派串口设备路径，通常为 /dev/ttyAMA0
    baudrate: int   # 波特率，固定 921600 bps
    timeout_s: float  # 单帧接收超时时长 (s)


@dataclass(frozen=True)
class ControlConfig:
    """50 Hz 控制循环增益、限步与缓升参数。"""

    rate_hz: float                   # 控制频率 (Hz)，须为 50.0
    default_model: str               # 默认策略名（ONNX 模式如 locomotion，V10 为 motion_v10）
    kp_output_nm_per_rad: float      # 头颈等上身关节输出端刚度 (N·m/rad)
    leg_kp_output_nm_per_rad: float  # 10 个腿部关节输出端刚度 (N·m/rad)
    kd_output_nm_s_per_rad: float    # 关节输出端阻尼 (N·m·s/rad)
    ramp_in_s: float                 # 启动缓升至 HOME 的过渡时长 (s)
    max_step_rad: float              # 单周期最大关节目标变化量 (rad/tick)
    use_v8_stability: bool           # ONNX 模式是否叠加 V8Stability 姿态微调


@dataclass(frozen=True)
class PathsConfig:
    """部署模型与标定文件路径配置。"""

    deployment_dir: Path    # ONNX 或运动配置目录
    calibration_file: Path  # 树莓派实机标定文件 calibration.json 路径


@dataclass(frozen=True)
class ImuConfig:
    """板载 ICM-42670-P 坐标变换、零偏与方向核验状态。"""

    fusion_gain: float            # Mahony 互补滤波加速度修正增益
    body_from_sensor: np.ndarray  # (3, 3) 右手正交旋转矩阵：传感器系 -> 机体系
    gyro_bias_rad_s: np.ndarray   # (3,) 机体系静止陀螺仪零偏 (rad/s)
    orientation_verified: bool    # 是否已通过两姿态/直立方向人工校验


@dataclass(frozen=True)
class SafetyConfig:
    """实机运行安全阈值配置。"""

    min_voltage_v: float             # 最低允许端电压 (V)，低于此值拦截上力或停机
    max_voltage_v: float             # 最高允许端电压 (V)
    max_case_temp_c: int             # 舵机壳体最高允许温度 (°C)
    max_feedback_torque_nm: float    # 单轴输出端最大反馈力矩保护阈值 (N·m)
    max_tilt_deg: float              # 机身最大允许倾角 (°)
    max_consecutive_comm_errors: int  # 连续串口通信错误触发停机次数
    enable_servo_timeout_flag: bool  # 解锁下发时是否启用 S288 硬件 1 s 超时保护


@dataclass(frozen=True)
class HostConfig:
    """上位机顶层聚合配置对象。"""

    serial: SerialConfig
    control: ControlConfig
    paths: PathsConfig
    imu: ImuConfig
    safety: SafetyConfig
    source_path: Path


@dataclass(frozen=True)
class MotorCalibration:
    """单颗 S288 舵机与 MuJoCo 策略关节之间的标定映射与换算方法。"""

    motor_id: int
    joint: str
    sign: int                              # +1 或 -1：模型正方向与舵机输出端正方向的符号关系
    zero_abs_rad: float                    # 模型 0 rad 对应的 13-bit 输出端绝对编码器角度 [0, 2pi)
    min_rad: float                         # 实机标定最小安全软限位 (rad)
    max_rad: float                         # 实机标定最大安全软限位 (rad)
    zero_rotor_equiv_rad: float | None = None

    def model_angle(self, output_abs_rad: float) -> float:
        """将 S288 输出端 13-bit 绝对编码器角 [0, 2pi) 折返换算为模型关节角 (rad)。

        参数:
            output_abs_rad: 舵机反馈的输出端绝对角度 (rad)。
        返回:
            带符号且按 (-pi, pi] 折返后的模型关节角 (rad)。
        """
        wrapped = (output_abs_rad - self.zero_abs_rad + math.pi) % (2.0 * math.pi) - math.pi
        return float(self.sign * wrapped)

    def model_velocity(self, output_vel_rad_s: float) -> float:
        """将舵机输出端角速度换算为模型关节角速度 (rad/s)。

        参数:
            output_vel_rad_s: 舵机反馈的输出端角速度 (rad/s)。
        返回:
            与模型方向对齐的关节角速度 (rad/s)。
        """
        return float(self.sign * output_vel_rad_s)

    def clamp_model_target(self, q_target: float) -> float:
        """将期望模型关节角钳位在实机标定安全软限位 [min_rad, max_rad] 内。

        参数:
            q_target: 期望模型关节角 (rad)。
        返回:
            限幅后的安全目标角 (rad)。
        """
        return float(min(max(q_target, self.min_rad), self.max_rad))

    def rotor_command_target(
        self,
        q_target: float,
        current_output_abs_rad: float,
        current_rotor_equiv_rad: float,
    ) -> float:
        """基于当前绝对编码器与多圈转子位置，将模型目标角映射为 S288 转子等效输出角 (rad)。

        参数:
            q_target: 期望模型关节角 (rad)。
            current_output_abs_rad: 当前输出端绝对编码器角度 (rad)。
            current_rotor_equiv_rad: 当前多圈转子折算输出端角度 (rad)。
        返回:
            下发给 S288 位置环的目标等效输出角 (rad)。
        """
        q_clamped = self.clamp_model_target(q_target)
        q_actual = self.model_angle(current_output_abs_rad)
        return float(current_rotor_equiv_rad + self.sign * (q_clamped - q_actual))


def _validate_rotation(matrix: Sequence[Sequence[float]]) -> np.ndarray:
    """校验 3x3 旋转矩阵是否有限、正交 (R^T R = I) 且为右手坐标系 (det = +1)。

    参数:
        matrix: 配置文件中声明的 3x3 嵌套数组。
    返回:
        float64 类型的 (3, 3) 旋转矩阵。
    """
    rot = np.asarray(matrix, dtype=np.float64)
    if rot.shape != (3, 3) or not np.isfinite(rot).all():
        raise ValueError("imu.body_from_sensor must be a finite 3x3 matrix")
    if not np.allclose(rot.T @ rot, np.eye(3), atol=1e-3):
        raise ValueError("imu.body_from_sensor must be orthonormal (R^T R = I)")
    det = float(np.linalg.det(rot))
    if abs(det - 1.0) > 1e-2:
        raise ValueError(f"imu.body_from_sensor must be right-handed (det=+1), got {det:.4f}")
    return rot


def load_host_config(path: Path | str | None = None) -> HostConfig:
    """加载并校验上位机 JSON 配置文件（baseboard_rl.json 或 keyboard.json）。

    参数:
        path: 配置文件路径；为 None 时默认读取 host/config/baseboard_rl.json。
    返回:
        完成类型转换与旋转矩阵校验的 HostConfig 对象。
    """
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    raw = json.loads(cfg_path.read_text(encoding="utf-8"))

    ser = raw["serial"]
    ctrl = raw["control"]
    paths = raw["paths"]
    imu = raw["imu"]
    safe = raw["safety"]

    rot = _validate_rotation(imu["body_from_sensor"])
    bias = np.asarray(imu.get("gyro_bias_rad_s", [0.0, 0.0, 0.0]), dtype=np.float64)
    if bias.shape != (3,) or not np.isfinite(bias).all():
        raise ValueError("imu.gyro_bias_rad_s must be a finite 3-vector")

    return HostConfig(
        serial=SerialConfig(
            port=str(ser["port"]),
            baudrate=int(ser["baudrate"]),
            timeout_s=float(ser.get("timeout_s", 0.08)),
        ),
        control=ControlConfig(
            rate_hz=float(ctrl.get("rate_hz", 50.0)),
            default_model=str(ctrl.get("default_model", "locomotion")),
            kp_output_nm_per_rad=float(ctrl.get("kp_output_nm_per_rad", 2.0)),
            leg_kp_output_nm_per_rad=float(ctrl.get("leg_kp_output_nm_per_rad", 2.5)),
            kd_output_nm_s_per_rad=float(ctrl.get("kd_output_nm_s_per_rad", 0.15)),
            ramp_in_s=float(ctrl.get("ramp_in_s", 1.2)),
            max_step_rad=float(ctrl.get("max_step_rad", 0.08)),
            use_v8_stability=bool(ctrl.get("use_v8_stability", True)),
        ),
        paths=PathsConfig(
            deployment_dir=Path(paths["deployment_dir"]).expanduser(),
            calibration_file=Path(paths["calibration_file"]).expanduser(),
        ),
        imu=ImuConfig(
            fusion_gain=float(imu.get("fusion_gain", 1.5)),
            body_from_sensor=rot,
            gyro_bias_rad_s=bias,
            orientation_verified=bool(imu.get("orientation_verified", False)),
        ),
        safety=SafetyConfig(
            min_voltage_v=float(safe.get("min_voltage_v", 9.5)),
            max_voltage_v=float(safe.get("max_voltage_v", 13.0)),
            max_case_temp_c=int(safe.get("max_case_temp_c", 70)),
            max_feedback_torque_nm=float(safe.get("max_feedback_torque_nm", 1.5)),
            max_tilt_deg=float(safe.get("max_tilt_deg", 45.0)),
            max_consecutive_comm_errors=int(safe.get("max_consecutive_comm_errors", 3)),
            enable_servo_timeout_flag=bool(safe.get("enable_servo_timeout_flag", True)),
        ),
        source_path=cfg_path,
    )


def load_calibration(
    path: Path | str,
    policy_joint_names: Sequence[str],
) -> Tuple[List[MotorCalibration], Dict[int, MotorCalibration]]:
    """加载实机标定文件 calibration.json 并按策略关节顺序重新排列。

    参数:
        path: calibration.json 文件路径。
        policy_joint_names: 14 维策略关节名称顺序列表。
    返回:
        二元组 (ordered, by_id)：前者按策略顺序排列，后者按电机总线 ID 索引。
    """
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if raw.get("schema") != 1 or raw.get("position_source") != "output_abs_wrapped":
        raise ValueError(f"Unsupported calibration schema in {path}")

    by_joint: Dict[str, MotorCalibration] = {}
    by_id: Dict[int, MotorCalibration] = {}
    for entry in raw["motors"]:
        mid = int(entry["id"])
        joint = entry.get("joint")
        if joint is None:
            continue
        sign = int(entry["sign"])
        if sign not in (-1, 1):
            raise ValueError(f"Motor ID {mid} ({joint}) has invalid sign {sign}")
        mc = MotorCalibration(
            motor_id=mid,
            joint=str(joint),
            sign=sign,
            zero_abs_rad=float(entry["zero_abs_rad"]),
            min_rad=float(entry["min_rad"]),
            max_rad=float(entry["max_rad"]),
            zero_rotor_equiv_rad=(
                float(entry["zero_rotor_equiv_rad"])
                if entry.get("zero_rotor_equiv_rad") is not None
                else None
            ),
        )
        by_joint[mc.joint] = mc
        by_id[mc.motor_id] = mc

    ordered: List[MotorCalibration] = []
    for name in policy_joint_names:
        if name not in by_joint:
            raise KeyError(f"Policy joint '{name}' missing from calibration file {path}")
        ordered.append(by_joint[name])
    return ordered, by_id
