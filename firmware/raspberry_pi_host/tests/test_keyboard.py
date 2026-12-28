# =============================================================================
# @file    test_keyboard.py
# @brief   V10 键盘控制、心跳租约、终端转义与自动站立互锁离线单元测试
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""离线回归测试：不打开串口，覆盖点按锁存、ANSI 终端解析、160 ms 心跳租约与上力互锁。"""

import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from microduck_host.axis_check import verify_forward
from microduck_host.motion_keys import (
    CONFIG,
    Link,
    Player,
    StandBalance,
    arm_blockers,
    auto_start,
    command,
    load_host_config,
)
from microduck_host.terminal import Terminal


class KeyboardTest(unittest.TestCase):
    """验证 V10 键盘会话与自动站立模式的全部安全边界条件。"""

    def test_stand_interlocks(self) -> None:
        """验证 auto_start 遇到任意按键、心跳中断、硬件告警或倾角过大立即中止退出。"""
        link = SimpleNamespace(gaps=0, enter_until=0, wait_since=0.1)
        self.assertEqual(auto_start(0, "-", [], link, 1), 0)
        link.wait_since = None
        self.assertEqual(auto_start(99, "-", [], link, 1), 100)
        for key, errors, up in [
            ("stop", [], 1),
            ("w", [], 1),
            ("-", ["power"], 1),
            ("-", ["IMU_axis_pending"], 1),
            ("-", [], 0.1),
        ]:
            with self.assertRaises(SystemExit):
                auto_start(99, key, errors, link, up)
        link.gaps = 1
        with self.assertRaises(SystemExit):
            auto_start(99, "-", [], link, 1)

    def test_stand_trim_and_ramp(self) -> None:
        """验证 StandBalance 缓升平滑、左右镜像/平行符号关系以及 ±0.055 rad 饱和限幅。"""
        p = Player()
        b = StandBalance(p.meta["joint_names"])
        imu = SimpleNamespace(pitch_rad=0.03, roll_rad=0.02, gyro_body=[0, 0, 0])
        q = p.home.copy()
        q[5] += 0.3
        prev = q
        for i in range(75):
            target, gain = b.ramp(q, p.home, imu, (i + 1) / 75)
            self.assertGreater(gain, 0)
            self.assertLessEqual(gain, 1)
            self.assertLess(abs(target - prev).max(), 0.02)
            prev = target
        np.testing.assert_allclose(target, b.apply(p.home, imu))
        delta = target - p.home
        self.assertAlmostEqual(delta[5], 0)
        self.assertAlmostEqual(delta[4], -delta[13])
        self.assertAlmostEqual(delta[1], delta[10])
        self.assertGreater(delta[2] + delta[4], 0)
        imu.gyro_body = [-100, 100, 0]
        for _ in range(100):
            b.apply(p.home, imu)
        self.assertLessEqual(np.max(abs(b.trim)), 0.055)

    def test_wait_reasons(self) -> None:
        """验证 arm_blockers 正确拦截低电压、超限、未校验 IMU、未静止满 20 帧与晃动。"""
        cfg = load_host_config(CONFIG / "keyboard.json")
        cal = [
            SimpleNamespace(
                motor_id=3, joint="neck_pitch", min_rad=math.radians(-80), max_rad=math.radians(58)
            )
        ]
        home = np.radians([20])
        imu = SimpleNamespace(
            gravity_body=[0.23, 0.06, -0.97], accel_body=[0, 0, 9.8], gyro_body=[0, 0, 0]
        )
        errors = ["IMU_axis_pending", "power=6.5..7.0V", "neck_pitch=95.0deg"]
        reasons = arm_blockers(errors, cal, np.radians([95.0]), home, imu, cfg, 0, False)
        for item in ["--axes", "6.5..7.0V", "9.5", "95.0°", "58°", "75.0°", "70.0°"]:
            self.assertIn(item, " ".join(reasons))
        self.assertFalse(arm_blockers([], cal, home, home, imu, cfg, 20, False))
        self.assertTrue(arm_blockers([], cal, home, home, imu, cfg, 19, False))
        self.assertTrue(arm_blockers([], cal, home, home, imu, cfg, 20, True))
        imu.gyro_body = [0, 0, 1]
        self.assertTrue(arm_blockers([], cal, home, home, imu, cfg, 20, False))

    @patch("microduck_host.motion_keys.os.set_blocking")
    @patch("microduck_host.motion_keys.os.write", side_effect=lambda fd, buf: len(buf))
    @patch("microduck_host.motion_keys.sys")
    def test_enter_is_never_queued(self, system, write, _) -> None:
        """验证 WAIT 期间按下的 Enter 绝不会被缓存并在切到 READY 后自动上力。"""
        link = Link()
        read = system.stdin.buffer.raw.read

        def tick(now, status, data):
            read.return_value = data
            return link.poll(now, status)

        tick(1.0, "WAIT -", None)
        tick(1.02, "WAIT -", b"1 -\n")
        self.assertEqual(tick(1.04, "WAIT -", b"1.02 enter\n"), "-")
        self.assertEqual(tick(1.06, "READY -", b"1.04 enter\n"), "-")
        self.assertIn("已收到 Enter", write.call_args.args[1].decode())
        self.assertEqual(tick(1.08, "READY -", b"1.06 -\n"), "-")
        self.assertEqual(tick(1.10, "READY -", b"1.08 enter\n"), "enter")

        terminal = Terminal()
        terminal.frame(1, "WAIT -")
        self.assertEqual(terminal.parse(b"\r", 1.02, False), b"0 enter\n")
        terminal.frame(2, "READY -")
        self.assertEqual(terminal.parse(b"\x1b[1;2R", 2.03, False), b"2 -\n")
        terminal.frame(3, "READY -")
        self.assertEqual(terminal.parse(b"\n\x1b[1;3R", 3.04, False), b"3 enter\n")

    def test_forward_axis(self) -> None:
        """验证 verify_forward 仅放行前倾 6°~18° 且侧倾受控的样本。"""
        def pose(pitch, roll=0):
            p, r = map(math.radians, (pitch, roll))
            v = np.array([math.tan(p), -math.tan(r), -1.0])
            return v / np.linalg.norm(v)

        upright = pose(0.72, -1.68)
        np.testing.assert_allclose(verify_forward(upright, pose(10.72, -1.68)), [10, 0], atol=1e-8)
        for invalid in (upright, pose(-10), pose(0, 10), pose(10, 10), pose(30)):
            with self.assertRaises(RuntimeError):
                verify_forward(upright, invalid)

    def test_tap_space(self) -> None:
        """验证点按 W/A/D 持续锁存步态，按空格后在 16 周期内平稳收步至静止。"""
        for key in "wad":
            p = Player()
            p.step(command(p, key))
            for _ in range(200):
                p.step(command(p, "-"))
                self.assertEqual(p.active, key)
            p.step(command(p, "stop", live=True))
            for _ in range(15):
                p.step(command(p, "-", live=True))
            self.assertEqual(p.active, "-")
            p.step(command(p, "-"))
            self.assertEqual(p.active, "-")

    def test_interrupt(self) -> None:
        """验证上力期间翻滚/起身或 HOME 回位中按空格立即抛出 KeyboardInterrupt 急停卸力。"""
        for key in "rbfwad":
            p = Player()
            p.step(command(p, key))
            if key in "rbf":
                with self.assertRaises(KeyboardInterrupt):
                    command(p, "stop", live=True)
            p.step(command(p, "stop"))
            self.assertEqual(p.active, "-")
        with self.assertRaises(KeyboardInterrupt):
            command(p, "stop", live=True, homing=True)

    def test_terminal(self) -> None:
        """验证 Terminal 处理跨块 ANSI 光标序列、空格覆盖优先与 q 退出。"""
        t = Terminal()
        t.frame(1, "")
        self.assertEqual(t.parse(b"\x1b[1;", 1.01, False), b"")
        self.assertEqual(t.parse(b"1R", 1.02, False), b"1 -\n")
        t.frame(2, "")
        self.assertEqual(t.parse(b"w\x1b[1;2R", 2.01, False), b"2 w\n")
        self.assertEqual(t.parse(b" r", 2.02, False), b"0 stop\n")
        self.assertEqual(t.parse(b"\x1b[1;2R", 2.03, False), b"")
        t.frame(3, "")
        self.assertEqual(t.parse(b"f\x1b[1;3R", 3.02, True), b"3 -\n")
        with self.assertRaises(KeyboardInterrupt):
            t.parse(b"q", 3.03, False)

    @patch("microduck_host.motion_keys.os.set_blocking")
    @patch("microduck_host.motion_keys.os.write", side_effect=lambda fd, buf: len(buf))
    @patch("microduck_host.motion_keys.sys")
    def test_lease(self, system, *_) -> None:
        """验证 Link 160 ms 心跳租约、超时恢复期间屏蔽动作键以及 LIVE 超时直接异常中止。"""
        link = Link()
        read = system.stdin.buffer.raw.read

        def tick(now, data, live=False):
            read.return_value = data
            return link.poll(now, "TEST", live)

        self.assertEqual(tick(1, None), "-")
        self.assertEqual(tick(1.02, b"1 -\n"), "-")
        self.assertEqual(tick(1.04, b"1.02 w\n"), "w")
        self.assertEqual(tick(1.06, b"1.04 -\n"), "-")
        self.assertEqual(tick(1.40, b"1.06 w\n"), "-")
        self.assertEqual(tick(1.42, b"1.4 enter\n"), "-")
        self.assertIsNotNone(link.wait_since)
        self.assertEqual(tick(1.44, b"1.42 -\n"), "-")
        self.assertIsNone(link.wait_since)
        self.assertEqual(tick(1.46, b"1.44 a\n0 stop\n1.45 d\n"), "stop")
        with self.assertRaises(TimeoutError):
            tick(1.8, b"1.7 -\n", True)
