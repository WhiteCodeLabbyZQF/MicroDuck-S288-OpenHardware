# =============================================================================
# @file    __init__.py
# @brief   MicroDuck V1 底板树莓派上位机核心包入口（延迟导出 ONNX 策略类以减少 V10 依赖）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""MicroDuck V1 底板树莓派上位机包。

为避免 V10 开环键盘控制模式在导入包时强制加载 onnxruntime，
PolicyBank 与 PolicyRunner 采用 PEP 562 `__getattr__` 按需延迟导入。
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

from .baseboard_client import BaseboardClient, PingInfo, SyncState
from .config import HostConfig, MotorCalibration, load_calibration, load_host_config
from .imu_estimator import BaseboardImuEstimator, ImuState
from .protocol import (
    PROTO_MAX_SERVOS,
    S288_MODE_FOC,
    S288_MODE_STOP,
    ServoCommand,
    ServoFeedback,
)

if TYPE_CHECKING:
    from .policy_runner import PolicyBank, PolicyRunner

__all__ = [
    "BaseboardClient",
    "BaseboardImuEstimator",
    "HostConfig",
    "ImuState",
    "MotorCalibration",
    "PROTO_MAX_SERVOS",
    "PingInfo",
    "PolicyBank",
    "PolicyRunner",
    "S288_MODE_FOC",
    "S288_MODE_STOP",
    "ServoCommand",
    "ServoFeedback",
    "SyncState",
    "load_calibration",
    "load_host_config",
]


def __getattr__(name: str) -> Any:
    """按需延迟导入依赖 onnxruntime 的策略推理类，保持顶层导入向后兼容。"""
    if name in ("PolicyBank", "PolicyRunner"):
        from . import policy_runner

        return getattr(policy_runner, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
