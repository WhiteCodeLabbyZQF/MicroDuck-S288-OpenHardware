# =============================================================================
# @file    test_motion.py
# @brief   V10 轨迹连续性、单次动作防重入与供电/限位守卫离线单元测试
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""离线运动轨迹与安全守卫回归测试（不打开串口）。"""

from __future__ import annotations

import unittest
from types import SimpleNamespace

import numpy as np

from microduck_host.motion_keys import CONFIG, Player, guard, load_host_config


class MotionTest(unittest.TestCase):
    """验证 motion.npz 轨迹在任意相位收步无跳变、单次动作不连发以及硬件告警拦截。"""

    def test_release(self) -> None:
        """验证 W/A/D 在任意步态相位松键收步时每步变化量均 < 0.18 rad 且精确回到 HOME。"""
        p = Player()
        for key in ("w", "a", "d"):
            for duration in [1, 4, 15, *range(100, 125)]:
                path = np.array([p.step(k) for k in key * duration + "-" * 17])
                self.assertLess(np.max(np.abs(np.diff(path, axis=0))), 0.18)
                np.testing.assert_allclose(path[-1], p.home)
                self.assertEqual(p.active, "-")

    def test_latch(self) -> None:
        """验证持续按住 B/F/R 不会自动重复触发第二次过渡动作。"""
        p = Player()
        for key in ("b", "f", "r"):
            path = np.array([p.step(key) for _ in range(len(p.data[key]) + 100)])
            self.assertLess(np.max(abs(np.diff(path, axis=0))), 0.18)
            self.assertLess(np.max(abs(path[-99:] - p.home)), 1e-7)
            self.assertEqual(p.active, "-")
            p.step("-")

    def test_power_and_limits(self) -> None:
        """验证 guard 准确检出低电压 (7.0 V)、颈俯仰超限与 IMU 方向未校验三类典型故障。"""
        cfg = load_host_config(CONFIG / "keyboard.json")
        f = SimpleNamespace(
            valid=True,
            has_warning=False,
            has_error=False,
            case_temp_c=36,
            velocity_rad_s=0.0,
            torque_nm=0.0,
            voltage_v=7.0,
        )
        state = SimpleNamespace(hse_ok=True, imu_ready=True, armed=False, feedbacks=[f])
        motor = SimpleNamespace(min_rad=-1.4, max_rad=1.012, joint="neck_pitch")
        imu = SimpleNamespace(gravity_body=[0, 0, -1], gyro_body=[0, 0, 0], accel_body=[0, 0, 9.81])
        errors = guard(state, [motor], np.array([1.62]), imu, cfg, False)
        self.assertTrue(any("power" in e for e in errors))
        self.assertTrue(any("neck_pitch" in e for e in errors))
        self.assertTrue(any("IMU" in e for e in errors))
