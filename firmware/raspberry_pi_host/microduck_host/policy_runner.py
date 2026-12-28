# =============================================================================
# @file    policy_runner.py
# @brief   底板 ONNX 闭环策略加载器、53 维观测构建器、陷波滤波器与 V8 稳定补偿器
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""与 MicroDuck_S288_RL 完全对齐的 ONNX 策略银行、53D 观测拼装与 V8 步态后处理。

对应契约：
  - deployment/manifest.json（关节顺序、HOME、限位与 ONNX SHA-256）
  - raspberry_pi/observation.py（53 维 SI 观测向量）
  - raspberry_pi/motion_manager.py（1 阶 LPF + 25 Hz 奈奎斯特陷波 + 步进限幅）
  - raspberry_pi/v8_stability.py（有限幅姿态补偿）
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np
import onnxruntime as ort

OBS_DIM = 53
ACT_DIM = 14
DEFAULT_GAIT_FREQ_HZ = 1.260252

# 与训练动力学一致的动作一阶低通滤波系数与每 20 ms 周期最大目标变化量 (rad/tick)
MODE_ACTION_LPF: Dict[str, float] = {
    "locomotion": 0.45,
}
MODE_STEP_LIMIT: Dict[str, float] = {
    "locomotion": 0.08,
    "sitstand": 0.12,
    "balance_left": 0.14,
    "balance_right": 0.14,
    "roulade": 0.18,
    "self_right": 0.18,
}


def build_observation(
    gravity: np.ndarray,
    gyro: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    last_target: np.ndarray,
    home: np.ndarray,
    command: Sequence[float] = (0.0, 0.0, 0.0),
    phase: Sequence[float] = (0.0, 0.0),
) -> np.ndarray:
    """按 53 维国际单位契约拼接单步 ONNX Actor 输入向量 (float32)。

    参数:
        gravity: (3,) 机体系单位重力向量，直立为 [0, 0, -1]。
        gyro: (3,) 机体系角速度 (rad/s)，裁剪至 ±12 rad/s。
        q: (14,) 当前实测模型关节角 (rad)。
        dq: (14,) 当前实测模型关节角速度 (rad/s)，裁剪至 ±15 rad/s。
        last_target: (14,) 上一周期指令目标角 (rad)。
        home: (14,) HOME 参考关节角 (rad)。
        command: (3,) 速度指令 [vx, vy, wz]。
        phase: (2,) 步态相位编码 [sin(2*pi*phi), cos(2*pi*phi)]。
    返回:
        形状为 (53,) 的 float32 观测向量。
    """
    obs = np.empty(OBS_DIM, dtype=np.float32)
    obs[0:3] = gravity
    obs[3:6] = np.clip(gyro, -12.0, 12.0)
    obs[6:20] = np.asarray(q, dtype=np.float32) - home
    obs[20:34] = np.clip(dq, -15.0, 15.0)
    obs[34:48] = np.asarray(last_target, dtype=np.float32) - home
    obs[48:51] = command
    obs[51:53] = phase
    return obs


@dataclass(frozen=True)
class StabilitySettings:
    """V8 闭环姿态补偿器的已标定超参数集合。"""

    pitch_kp: float = 0.275186
    pitch_kd: float = 0.117006
    roll_kp: float = 0.3
    roll_kd: float = 0.023
    pitch_ref_deg: float = 0.920372
    pitch_trim_deg: float = -0.936203
    walk_feedback: float = 0.153287
    cadence_scale: float = 1.024651
    idle_hip_roll_flatten: float = 0.360241
    forward_shift_deg: float = 9.961838
    walk_shift_fraction: float = 0.822828
    shift_kp: float = 0.192743
    shift_kd: float = 0.027237
    foot_flatten: float = 0.217839


class V8StabilityFilter:
    """有限幅 IMU 姿态补偿器（与 MicroDuck_S288_RL/raspberry_pi/v8_stability.py 数学等价）。"""

    def __init__(
        self,
        joint_names: Sequence[str],
        home: np.ndarray,
        lo: np.ndarray,
        hi: np.ndarray,
        settings: StabilitySettings = StabilitySettings(),
    ) -> None:
        """定位踝/髋俯仰/膝/髋滚转关节索引并保存限位与补偿参数。"""
        self.settings = settings
        self.pitch_axes = [joint_names.index(f"{s}_ankle") for s in ("left", "right")]
        self.hip_pitch_axes = [joint_names.index(f"{s}_hip_pitch") for s in ("left", "right")]
        self.knee_axes = [joint_names.index(f"{s}_knee") for s in ("left", "right")]
        self.roll_axes = [joint_names.index(f"{s}_hip_roll") for s in ("left", "right")]
        self.home = np.asarray(home, dtype=np.float64)
        self.lo = np.asarray(lo, dtype=np.float64)
        self.hi = np.asarray(hi, dtype=np.float64)
        self.reset()

    def reset(self) -> None:
        """清零三通道补偿状态与陀螺低通滤波器。"""
        self.trim = np.zeros(3, dtype=np.float64)
        self.filtered_gyro: np.ndarray | None = None

    def apply(
        self,
        target: np.ndarray,
        gravity: np.ndarray,
        gyro: np.ndarray,
        dt: float,
        *,
        motion: float = 0.0,
        rise: float = 1.0,
    ) -> np.ndarray:
        """向 14 维目标角叠加俯仰/横滚/前移重心补偿与行走鞋底放平微调。

        参数:
            target: 经步态滤波后的 14 维目标角 (rad)。
            gravity: (3,) 机体系单位重力向量。
            gyro: (3,) 机体系角速度 (rad/s)。
            dt: 控制步长 (s)。
            motion: 运动权重 [0=站立, 1=行走]。
            rise: 启动缓升权重 [0, 1]。
        返回:
            限幅在 [lo, hi] 内的最终 14 维关节目标角 (rad)。
        """
        cfg = self.settings
        gx, gy, gz = gravity
        pitch = math.atan2(gx, -gz)
        roll = math.atan2(-gy, -gz)

        sample = np.asarray(gyro[:2], dtype=np.float64)
        if self.filtered_gyro is None:
            self.filtered_gyro = sample.copy()
        self.filtered_gyro += 0.40 * (sample - self.filtered_gyro)
        gx_rate, gy_rate = self.filtered_gyro

        weight = (1.0 - motion * (1.0 - cfg.walk_feedback)) * rise
        pitch_req = weight * (
            math.radians(cfg.pitch_trim_deg)
            + cfg.pitch_kp * (pitch - math.radians(cfg.pitch_ref_deg))
            + cfg.pitch_kd * gy_rate
        )
        roll_req = weight * (cfg.roll_kp * roll + cfg.roll_kd * gx_rate)
        shift = rise * (1.0 - motion * (1.0 - cfg.walk_shift_fraction))
        shift_req = shift * (
            math.radians(cfg.forward_shift_deg)
            + cfg.shift_kp * (math.radians(cfg.pitch_ref_deg) - pitch)
            - cfg.shift_kd * gy_rate
        )

        # 对三通道修正量同时施加绝对幅值与 1.5 rad/s 变化率限制
        bounds = np.deg2rad([8.0, 5.0, 12.0])
        req = np.clip([pitch_req, roll_req, shift_req], -bounds, bounds)
        self.trim += np.clip(req - self.trim, -1.5 * dt, 1.5 * dt)

        out = np.asarray(target, dtype=np.float64).copy()
        mirror = np.array([1.0, -1.0], dtype=np.float64)
        ankle = float(np.clip(self.trim[0] - self.trim[2], -math.radians(16.0), math.radians(16.0)))
        out[self.pitch_axes] += ankle * mirror
        out[self.hip_pitch_axes] += self.trim[2] * mirror
        if cfg.foot_flatten:
            rel = out - self.home
            sole_pitch = pitch + mirror * (
                rel[self.hip_pitch_axes] - rel[self.knee_axes] + rel[self.pitch_axes]
            )
            foot_trim = np.clip(cfg.foot_flatten * sole_pitch, -math.radians(2.5), math.radians(2.5))
            out[self.pitch_axes] -= motion * foot_trim * mirror
        out[self.roll_axes] += (
            self.trim[1] - (1.0 - motion) * rise * cfg.idle_hip_roll_flatten * self.home[self.roll_axes]
        )
        return np.clip(out, self.lo, self.hi)


class PolicyBank:
    """加载 deployment/manifest.json 声明的 ONNX 模型并强制校验 SHA-256。"""

    def __init__(self, deployment_dir: Path | str, models_to_load: Sequence[str] | None = None) -> None:
        """初始化单线程 CPU ONNX Runtime 推理会话集合。

        参数:
            deployment_dir: 包含 manifest.json 与 .onnx 权重的目录路径。
            models_to_load: 仅加载指定模型名集合；None 表示加载 manifest 中全部模型。
        """
        self.directory = Path(deployment_dir)
        self.manifest = json.loads((self.directory / "manifest.json").read_text(encoding="utf-8"))
        self.joint_names: List[str] = list(self.manifest["joint_names"])
        self.home = np.asarray(self.manifest["home"], dtype=np.float32)
        limits = np.asarray(self.manifest["limits"], dtype=np.float32)
        self.lo = limits[:, 0].copy()
        self.hi = limits[:, 1].copy()
        self.control_hz = float(self.manifest.get("control_hz", 50.0))
        self.gait_freq_hz = float(self.manifest.get("gait_freq_hz", DEFAULT_GAIT_FREQ_HZ))

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL

        wanted = set(models_to_load) if models_to_load is not None else set(self.manifest["models"].keys())
        self.sessions: Dict[str, ort.InferenceSession] = {}
        for name, item in self.manifest["models"].items():
            if name not in wanted:
                continue
            model_path = self.directory / item["file"]
            raw = model_path.read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            if digest != item["sha256"]:
                raise ValueError(f"SHA-256 mismatch for model '{name}' ({model_path})")
            self.sessions[name] = ort.InferenceSession(raw, opts, providers=["CPUExecutionProvider"])

        if not self.sessions:
            raise ValueError("No ONNX models loaded from manifest")

    def run(self, model_name: str, obs: np.ndarray) -> np.ndarray:
        """对指定模型执行一次前向推理并校核 14 维输出全部有限。

        参数:
            model_name: 已加载的策略名称（如 'locomotion'）。
            obs: (53,) 观测向量。
        返回:
            (14,) float64 绝对目标关节角 (rad)。
        """
        sess = self.sessions[model_name]
        inp_name = sess.get_inputs()[0].name
        out = sess.run(None, {inp_name: obs.reshape(1, OBS_DIM).astype(np.float32)})[0][0]
        arr = np.asarray(out, dtype=np.float64)
        if arr.shape != (ACT_DIM,) or not np.isfinite(arr).all():
            raise RuntimeError(f"Invalid non-finite output from model '{model_name}'")
        return arr


class PolicyRunner:
    """带相位时钟、动作低通、25 Hz 陷波与 V8 稳定器的 50 Hz 有状态策略步进器。"""

    def __init__(
        self,
        bank: PolicyBank,
        model_name: str = "locomotion",
        *,
        cal_min: np.ndarray | None = None,
        cal_max: np.ndarray | None = None,
        use_v8_stability: bool = True,
        max_step_rad: float | None = None,
    ) -> None:
        """构造策略步进器，并将策略软限位与实机标定限位取交集。

        参数:
            bank: 已加载模型的 PolicyBank。
            model_name: 使用的策略名称。
            cal_min: 可选实机标定下限 (14,)。
            cal_max: 可选实机标定上限 (14,)。
            use_v8_stability: 是否启用 V8StabilityFilter（仅对 locomotion 生效）。
            max_step_rad: 单周期步进限幅覆盖值 (rad/tick)。
        """
        if model_name not in bank.sessions:
            raise KeyError(f"Model '{model_name}' not loaded in PolicyBank (available: {list(bank.sessions)})")
        self.bank = bank
        self.model_name = model_name
        self.home = bank.home.astype(np.float64).copy()
        self.lo = bank.lo.astype(np.float64).copy()
        self.hi = bank.hi.astype(np.float64).copy()
        if cal_min is not None:
            self.lo = np.maximum(self.lo, np.asarray(cal_min, dtype=np.float64))
        if cal_max is not None:
            self.hi = np.minimum(self.hi, np.asarray(cal_max, dtype=np.float64))

        self.max_step_rad = max_step_rad
        self.stability = (
            V8StabilityFilter(bank.joint_names, self.home, self.lo, self.hi)
            if (use_v8_stability and model_name == "locomotion")
            else None
        )
        self.reset(self.home)

    def reset(self, initial_q: np.ndarray | None = None) -> None:
        """用初始关节角重置内部滤波历史、步态相位与稳定器状态。"""
        start = self.home if initial_q is None else np.clip(np.asarray(initial_q, dtype=np.float64), self.lo, self.hi)
        self.previous = start.copy()
        self._notch_prev = start.copy()
        self.phase = 0.0
        self.t = 0.0
        if self.stability is not None:
            self.stability.reset()

    def step(
        self,
        gravity: np.ndarray,
        gyro: np.ndarray,
        q: np.ndarray,
        dq: np.ndarray,
        command: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        dt: float = 0.02,
        *,
        rise: float = 1.0,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """推进一个 50 Hz RL 策略控制周期。

        参数:
            gravity: (3,) 机体系单位重力向量。
            gyro: (3,) 机体系角速度 (rad/s)。
            q: (14,) 实测关节角 (rad)。
            dq: (14,) 实测关节速度 (rad/s)。
            command: (vx, vy, wz) 速度指令。
            dt: 周期步长 (s)。
            rise: 启动缓升权重 [0, 1]。
        返回:
            二元组 (filtered_target_rad, raw_policy_target_rad)。
        """
        vx, vy, wz = command
        moving = (abs(vx) > 1e-4) or (abs(vy) > 1e-4) or (abs(wz) > 1e-4)
        if self.model_name == "locomotion" and moving:
            cadence = self.stability.settings.cadence_scale if self.stability is not None else 1.0
            self.phase = (self.phase + dt * self.bank.gait_freq_hz * cadence) % 1.0
            phase_obs = (math.sin(2.0 * math.pi * self.phase), math.cos(2.0 * math.pi * self.phase))
        else:
            self.phase = 0.0
            phase_obs = (0.0, 0.0)

        obs = build_observation(
            gravity=gravity,
            gyro=gyro,
            q=q,
            dq=dq,
            last_target=self.previous,
            home=self.bank.home,
            command=(vx, vy, wz),
            phase=phase_obs,
        )
        raw_target = self.bank.run(self.model_name, obs)
        clipped = np.clip(raw_target, self.lo, self.hi)

        # 1 阶低通滤波 + 步进限幅
        lpf = MODE_ACTION_LPF.get(self.model_name, 1.0)
        step_lim = self.max_step_rad if self.max_step_rad is not None else MODE_STEP_LIMIT.get(self.model_name, 0.08)
        self.previous = np.clip(
            self.previous + np.clip(lpf * (clipped - self.previous), -step_lim, step_lim),
            self.lo,
            self.hi,
        )

        if self.model_name == "locomotion":
            # 2-tap 精确 25 Hz 奈奎斯特陷波滤波：消除舵机逐帧抖动且几乎不衰减步态基频
            out = 0.5 * (self.previous + self._notch_prev)
            self._notch_prev = self.previous.copy()
            if self.stability is not None:
                out = self.stability.apply(
                    out, gravity, gyro, dt, motion=1.0 if moving else 0.0, rise=rise
                )
        else:
            self._notch_prev = self.previous.copy()
            out = self.previous.copy()

        self.t += dt
        return np.clip(out, self.lo, self.hi), raw_target
