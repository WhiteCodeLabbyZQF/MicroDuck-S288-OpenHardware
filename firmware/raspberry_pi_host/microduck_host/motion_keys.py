# =============================================================================
# @file    motion_keys.py
# @brief   V10 自制底板 50 Hz 键盘/自动站立实机控制主程序（轨迹播放、站立平衡与多重互锁）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""基于单条已鉴权 SSH stdio/PTY 通道的 50 Hz S288 键盘与自动站立控制会话。

核心安全原则：
  1. 启动默认上锁（PREVIEW / WAIT）；仅在全部供电、限位、姿态、IMU 校验与心跳通过后方可上力；
  2. 上力瞬间一次性锚定多圈转子偏置 (ref_rotor/ref_model)，消除 288:1 齿轮回差导致的 50 Hz 振荡；
  3. 每周期叠加 ±0.45 rad 领先限幅、±0.18 rad 步进限幅、0.85 rad 跟随误差保护与 160 ms 心跳租约；
  4. 无论正常退出、按空格急停或发生异常，finally 均强制执行 safe_stop 并通过 PING 确认已上锁。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import signal
import sys
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from .baseboard_client import BaseboardClient
from .config import load_calibration, load_host_config
from .imu_estimator import BaseboardImuEstimator
from .protocol import S288_MODE_FOC, ServoCommand

CONFIG = Path(__file__).resolve().parents[1] / "config"
PERIOD = 0.020        # 50 Hz 控制周期 (20 ms)
LEASE = 0.16          # LIVE 上力状态下允许的最大键盘心跳间隔 (160 ms)
GAITS = ("w", "a", "d")  # 持续周期步态键：前进 / 左转 / 右转
ONCE = ("r", "b", "f")   # 单次过渡动作键：前滚接起身 / 仰卧起身 / 俯卧起身
STAND_TICKS = 100     # --stand 自动站立倒计时总周期 (100 * 20 ms = 2.0 s)


class StandBalance:
    """仅在直立双脚支撑期间生效的有限幅 IMU 姿态微调器（围绕 V10 HOME 站姿）。"""

    def __init__(self, names: list[str]) -> None:
        """根据 14 维策略关节名称定位参与平衡补偿的踝、髋横滚与髋俯仰索引。

        参数:
            names: motion.json 中的 14 轴关节名称列表。
        """
        self.axes = [
            names.index(name)
            for name in ("left_ankle", "right_ankle", "left_hip_roll", "right_hip_roll")
        ]
        self.trim = np.zeros(2)      # 经速率限制的 [pitch_trim, roll_trim] (rad)
        self.gyro_lpf = np.zeros(2)  # 经 1 阶低通滤波的 [gy_pitch, gx_roll] (rad/s)
        self.hips = [names.index(name) for name in ("left_hip_pitch", "right_hip_pitch")]

    def apply(self, home: np.ndarray, imu, weight: float = 1.0) -> np.ndarray:
        """根据机身俯仰/横滚角与滤波后角速度计算站立平衡关节目标。

        参数:
            home: 14 维基础站立参考关节角 (rad)。
            imu: 当前周期 ImuState（使用 pitch_rad, roll_rad, gyro_body）。
            weight: 平衡补偿权重 [0, 1]（缓升启动期间按平方渐进引入）。
        返回:
            叠加重心前移 3° 与有限幅姿态补偿后的 14 维目标角 (rad)。
        """
        # 对角速度做一阶低通滤波，抑制 288:1 减速箱在 50 Hz 下引入的高频机械振动反馈
        raw_gyro = np.array([imu.gyro_body[1], imu.gyro_body[0]], dtype=float)
        self.gyro_lpf += 0.35 * (raw_gyro - self.gyro_lpf)
        # V10 坐标系下左右踝俯仰互为镜像，左右髋横滚同向平行
        request = weight * np.array(
            [
                0.18 * imu.pitch_rad + 0.025 * self.gyro_lpf[0],
                0.16 * imu.roll_rad + 0.015 * self.gyro_lpf[1],
            ]
        )
        # 幅值钳位 ±0.055 rad (~3.15°)，单周期变化率钳位 ±0.004 rad/tick
        self.trim += np.clip(np.clip(request, -0.055, 0.055) - self.trim, -0.004, 0.004)
        pitch, roll = self.trim
        target = home.copy()
        # 髋俯仰与踝关节各施加相反 3° 偏置：将骨盆重心微移至足底中心上方且保持鞋底水平
        shift = math.radians(3.0) * weight
        target[self.hips] += [shift, -shift]
        target[self.axes] += [pitch - shift, -pitch + shift, roll, roll]
        return target

    def ramp(self, origin: np.ndarray, home: np.ndarray, imu, fraction: float) -> tuple[np.ndarray, float]:
        """在启动缓升期按三次 Hermite 平滑曲线同步过渡姿态、刚度与 IMU 平衡权重。

        参数:
            origin: 上力瞬间测得的 14 轴初始关节角 (rad)。
            home: 目标 HOME 关节角 (rad)。
            imu: 当前周期 ImuState。
            fraction: 缓升进度 (0, 1]。
        返回:
            二元组 (target_q[14], gain_scale)。
        """
        progress = fraction**2 * (3 - 2 * fraction)
        gain = 0.15 + 0.85 * progress
        imu_weight = progress * progress
        return self.apply(origin + progress * (home - origin), imu, imu_weight), gain


def auto_start(ticks: int, key: str, reasons: list[str], link: Link, up: float) -> int:
    """管理 `--stand` 自动站立模式的一次性启动倒计时：任何异常立即中止退出，绝不静默延后上力。

    参数:
        ticks: 当前已累计的连续健康倒计时周期数。
        key: 本周期按键事件（仅 '-' 允许继续）。
        reasons: arm_blockers() 返回的未满足上力条件列表。
        link: 终端心跳 Link 对象。
        up: 机身直立度 -gravity_body[2]。
    返回:
        更新后的倒计时周期数。
    """
    if key != "-" or link.enter_until:
        raise SystemExit("已取消自动站立，未上力")
    if link.gaps:
        raise SystemExit("启动时心跳超时，已取消自动站立")
    if up < 0.94:
        reasons = [*reasons, "自动站立只允许托稳直立启动"]
    if reasons:
        raise SystemExit("自动站立未上力，已退出。\n" + "\n".join(reasons))
    if link.wait_since is not None:
        return 0
    return ticks + 1


class Player:
    """V10 轨迹播放器：校验 motion.npz 完整性，支持周期步态平滑起停与边沿单次动作。"""

    def __init__(self, folder: Path = CONFIG) -> None:
        """加载并核验 motion.json 与 motion.npz（50 Hz、SHA-256、维度、有限性与限位）。

        参数:
            folder: 存放 motion.json 和 motion.npz 的配置目录。
        """
        self.meta = json.loads((folder / "motion.json").read_text(encoding="utf-8"))
        binary = folder / "motion.npz"
        if (
            self.meta["control_hz"] != 50
            or hashlib.sha256(binary.read_bytes()).hexdigest() != self.meta["sha256"]
        ):
            raise ValueError("Motion version or hash mismatch")
        with np.load(binary, allow_pickle=False) as data:
            self.data = dict(data)
        self.home = self.data["home"]
        self.low, self.high = self.data["limits"].T
        for key in (*GAITS, *ONCE, *[k + "_start" for k in GAITS]):
            q = self.data[key]
            if (
                q.ndim != 2
                or q.shape[1] != 14
                or not np.isfinite(q).all()
                or (q < self.low).any()
                or (q > self.high).any()
            ):
                raise ValueError("Invalid trajectory " + key)
        self.reset()

    def reset(self) -> None:
        """清除当前活动动作状态回到静止 HOME（无需重新加载轨迹文件）。"""
        self.active = "-"
        self.last = "-"
        self.index = 0
        self.stop = 0

    def step(self, key: str) -> np.ndarray:
        """推进 1 个 50 Hz 控制周期的轨迹播放；松键/停止时按训练同款 16 周期包络平滑收步。

        参数:
            key: 当前有效动作指令（'-' 或 'w'/'a'/'d'/'r'/'b'/'f'）。
        返回:
            14 维模型关节目标角 (rad)。
        """
        edge = key != self.last
        self.last = key
        if self.active == "-":
            if key in GAITS or (edge and key in ONCE):
                self.active = key
                self.index = 0
            else:
                return self.home
        name = self.active
        if name in ONCE:
            target = self.data[name][self.index]
            self.index += 1
            if self.index == len(self.data[name]):
                self.active = "-"
            return target
        # 周期步态收到停止指令后，按当前进度启动最多 16 周期的线性衰减回 HOME 包络
        if key != name and not self.stop:
            self.stop = min(16, self.index)
        phase = self.index % 25
        if self.stop:
            self.stop -= 1
            target = self.home + (self.data[name][phase] - self.home) * (self.stop / 16)
            if not self.stop:
                self.active = "-"
        elif self.index < 16:
            target = self.data[name + "_start"][self.index]
        else:
            target = self.data[name][phase]
        self.index += 1
        return target


class Link:
    """非阻塞 SSH 心跳租约管理器：仅接受针对树莓派最新时间戳的新鲜回包，拒绝陈旧缓存续命。"""

    def __init__(self, terminal=None) -> None:
        """配置标准输入/输出为非阻塞模式并初始化心跳状态。

        参数:
            terminal: Linux PTY 模式传入 Terminal 实例；Windows `--events` 管道模式为 None。
        """
        self.terminal = terminal
        os.set_blocking(0, False)
        os.set_blocking(1, False)
        self.buf = b""
        self.echo = 0.0         # 最近一次通过时间戳校验的有效回包时间
        self.key = "-"
        self.started = None
        self.wait_since = None  # 非 None 表示处于 LINK_WAIT 心跳等待/恢复期
        self.gaps = 0           # 累计心跳超时次数
        self.enter_until = 0.0  # WAIT 期间误按 Enter 的提示展示截止时间
        self.ready_since = None  # 进入 READY 且心跳健康的时间戳，防止提前按 Enter 被排队

    def poll(self, now: float, status: str, live: bool = False) -> str:
        """发出本周期时间戳挑战并排空对端回包；LIVE 态超过 160 ms 未收到新鲜回包立即抛出超时。

        参数:
            now: 当前单调时钟 (s)。
            status: 需展示给操作员的状态行。
            live: True 表示已上力，强制执行 160 ms 严格看门狗。
        返回:
            本周期解析出的有效事件 ('-', 'stop', 'enter', 或动作键)。
        """
        if self.started is None:
            self.started = self.wait_since = now
        self.key = "-"
        expired = now - self.echo > LEASE
        if expired and live:
            raise TimeoutError("LIVE 键盘心跳超过 160 ms，已中止控制，请检查网络后重新连接")
        if expired and self.wait_since is None:
            self.wait_since = now
            self.gaps += 1
            self.key = "-"
        if now - (self.echo or self.started) > 5:
            raise TimeoutError("连续 5 秒没有有效心跳。请检查网络并使用支持 ANSI 光标查询的 SSH 终端")

        age_ms = round(1000 * (now - self.echo)) if self.echo else 0
        prefix = "LINK_WAIT " if self.wait_since is not None else ""
        title, _, details = status.partition(" | ")
        if self.wait_since is not None or not title.startswith("READY "):
            self.ready_since = None
        elif self.ready_since is None:
            self.ready_since = now

        display = f"{prefix}{title} link={age_ms}ms gaps={self.gaps}"
        if not live and now < self.enter_until:
            display += " | 已收到 Enter，未上力。检查通过后请重新按键。"
        if details:
            display += " | " + details
        msg = self.terminal.frame(now, display) if self.terminal else f"{now:.6f} {display}\n".encode()
        if os.write(1, msg) != len(msg):
            raise OSError("Incomplete controller heartbeat")

        chunk = sys.stdin.buffer.raw.read(4096)
        if chunk == b"":
            raise EOFError("controller closed")
        if self.terminal and chunk:
            chunk = self.terminal.parse(chunk, now, self.wait_since is not None)
        if chunk:
            self.buf += chunk
            if len(self.buf) > 4096:
                raise ValueError("invalid input length")
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                stamp, key = line.decode("ascii").split()
                if key == "x":
                    raise KeyboardInterrupt
                if key == "stop":
                    self.key = "stop"
                    continue
                echoed = float(stamp)
                if key == "enter":
                    self.enter_until = now + 3.0
                    # 仅接受在 READY 之后发出并及时回显的 Enter，彻底杜绝排队上力
                    if self.ready_since is None or echoed < self.ready_since:
                        continue
                if key not in ("-", "enter", *GAITS, *ONCE):
                    raise ValueError("unknown key")
                if self.echo < echoed <= now and now - echoed < LEASE:
                    self.echo = echoed
                    if self.wait_since is not None:
                        if key != "-" or echoed < self.wait_since:
                            continue
                        self.wait_since = None
                    if key != "-" and self.key != "stop":
                        self.key = key
        return self.key


def command(player: Player, event: str, live: bool = False, homing: bool = False) -> str:
    """将终端事件映射为播放器输入：点按锁存步态、禁止动作排队、空格享有最高优先级。

    参数:
        player: 轨迹播放器实例。
        event: Link.poll() 返回的按键事件。
        live: 当前是否处于已上力状态。
        homing: 当前是否处于启动 HOME 缓升回位阶段。
    返回:
        传给 Player.step() 的动作键值。
    """
    if event == "stop":
        # 上力期间在回位或翻滚/起身中途按空格，直接抛出 KeyboardInterrupt 触发紧急卸力
        if live and (homing or player.active in ONCE):
            raise KeyboardInterrupt
        if not live or player.active in ONCE:
            player.reset()
        return "-"
    if player.active in GAITS:
        return "-" if player.stop else player.active
    if player.active in ONCE:
        return "-"
    return event


def test_link(terminal) -> None:
    """无串口、无上力能力的纯键盘与心跳链路自测模式 (`./keys.sh --test`)。"""
    player = Player()
    link = Link(terminal)
    deadline = time.monotonic()
    while True:
        now = time.monotonic()
        event = link.poll(now, f"TEST {player.active}  /  无串口，未上力")
        if link.wait_since is not None:
            player.reset()
        player.step(command(player, event))
        deadline = max(now, deadline + PERIOD)
        time.sleep(max(0, deadline - time.monotonic()))


def guard(state, cal, q: np.ndarray, imu, cfg, live: bool) -> list[str]:
    """独立核验底板状态、传感器完整性、供电电压、舵机故障/温升/力矩/速度与关节软限位。

    参数:
        state: 当前周期 SyncState。
        cal: 按策略顺序排列的 MotorCalibration 列表。
        q: 当前实测 14 轴模型关节角 (rad)。
        imu: 当前周期 ImuState。
        cfg: HostConfig 安全配置。
        live: True 表示已上力（关节软限位放宽 10° 运行动态裕度）。
    返回:
        异常项代号列表；空列表表示所有硬件守卫全部通过。
    """
    safe = cfg.safety
    errors = []
    if not state.hse_ok or not state.imu_ready or state.armed != live:
        errors.append("board_state")
    if (
        not np.isfinite(np.r_[q, imu.gravity_body, imu.gyro_body]).all()
        or np.linalg.norm(imu.accel_body) < 0.1
    ):
        errors.append("sensor")
    if not cfg.imu.orientation_verified:
        errors.append("IMU_axis_pending")
    low = min(f.voltage_v for f in state.feedbacks)
    high = max(f.voltage_v for f in state.feedbacks)
    if low < safe.min_voltage_v or high > safe.max_voltage_v:
        errors.append(f"power={low:.1f}..{high:.1f}V")
    for m, f, pos in zip(cal, state.feedbacks, q):
        why = []
        if not f.valid:
            why.append("invalid")
        if f.has_error:
            why.append("err")
        if f.has_warning:
            why.append(f"warn={f.warning_code}")
        if f.case_temp_c > safe.max_case_temp_c:
            why.append(f"T={f.case_temp_c}C>{safe.max_case_temp_c}C")
        if abs(f.torque_nm) > safe.max_feedback_torque_nm:
            why.append(f"trq={f.torque_nm:+.2f}Nm")
        if abs(f.velocity_rad_s) > 12:
            why.append(f"vel={f.velocity_rad_s:+.1f}")
        if why:
            errors.append(f"feedback_{m.motor_id}({','.join(why)})")
        margin = math.radians(10) if live else 0.0
        if not m.min_rad - margin <= pos <= m.max_rad + margin:
            errors.append(f"{m.joint}={math.degrees(pos):.1f}deg")
    return errors


def arm_blockers(
    errors: list[str],
    cal,
    q: np.ndarray,
    home: np.ndarray,
    imu,
    cfg,
    ready: int,
    waiting: bool,
    *,
    stand: bool = False,
) -> list[str]:
    """统一的上力互锁判定与中文原因说明（READY 放行判定与界面提示同源，杜绝不一致）。

    参数:
        errors: guard() 返回的硬件错误列表。
        cal: 14 轴标定对象列表。
        q: 当前 14 轴实测角 (rad)。
        home: 14 轴 HOME 角 (rad)。
        imu: 当前 ImuState。
        cfg: HostConfig。
        ready: 已连续静止稳定的帧数（非 --stand 模式需达到 20 帧）。
        waiting: 当前是否处于心跳等待期。
        stand: 是否为 --stand 自动站立模式。
    返回:
        阻断上力的中文原因列表；空列表表示允许进入 READY / 上力。
    """
    reasons = []
    limits = {m.joint: m for m in cal}
    for error in errors:
        name, _, value = error.partition("=")
        if name == "power":
            safe = cfg.safety
            reasons.append(
                f"舵机回报 {value}，允许 {safe.min_voltage_v:g}–{safe.max_voltage_v:g} V，请核对供电"
            )
        elif name in limits:
            m = limits[name]
            joint = "颈俯仰" if name == "neck_pitch" else name
            reasons.append(
                f"ID {m.motor_id} {joint} {value.replace('deg', '°')}，"
                f"允许 {math.degrees(m.min_rad):g}° 至 {math.degrees(m.max_rad):g}°"
            )
        elif name == "IMU_axis_pending":
            reasons.append("IMU 方向未校验。确认供电正常后单独执行 ./keys.sh --axes")
        else:
            reasons.append("请检查底板或传感器反馈 " + error)

    delta = np.abs(q - home)
    for idx, d in enumerate(delta):
        # ID 3 (neck_pitch) 断电后受重力自然前垂至约 +85° (HOME 为 +20°)，允许 70° 内平缓拉回
        max_delta = math.radians(70.0) if cal[idx].joint == "neck_pitch" else math.radians(55.0)
        if not np.isfinite(d) or d > max_delta:
            reasons.append(
                f"ID {cal[idx].motor_id} 距 HOME {math.degrees(d):.1f}°，上限 {math.degrees(max_delta):.1f}°"
            )

    if not (-imu.gravity_body[2] >= 0.94 or abs(imu.gravity_body[0]) >= 0.8):
        reasons.append("机身姿态不符合启动条件，请检查支撑和方向")
    if waiting:
        reasons.append("等待终端心跳恢复")
    if not reasons:
        if not (np.linalg.norm(imu.gyro_body) < 0.5 and 8 < np.linalg.norm(imu.accel_body) < 12):
            reasons.append("请托稳机身，检查 IMU 加速度和角速度")
        elif not stand and ready < 20:
            reasons.append(f"请保持静止并松开按键，连续稳定 {ready}/20 帧")
    return reasons


def schedule(tick: int) -> str:
    """`--bench` 零力矩全动作压测剧本：在 825 个 50 Hz 周期内依次覆盖全部 6 个按键与收步。"""
    for key, begin, end in [
        ("w", 10, 130),
        ("a", 160, 230),
        ("d", 260, 330),
        ("r", 365, 375),
        ("b", 585, 590),
        ("f", 700, 705),
    ]:
        if begin <= tick < end:
            return key
    return "-"


def run(drive: bool, bench: bool, terminal=None, *, stand: bool = False) -> None:
    """运行 50 Hz 底板控制主闭环（默认上锁预览；仅显式 `--drive`/`--stand` 且全检通过后可上力）。

    参数:
        drive: True 允许通过 Enter（或 `--stand` 倒计时）申请上力；False 为只读 PREVIEW。
        bench: True 执行 825 周期零力矩全动作基准测试并输出 JSON 统计。
        terminal: 交互式 Linux PTY 终端实例，或 None（`--events`/`--bench`）。
        stand: True 启用托稳直立自动倒计时回位与双支撑平衡保持模式。
    """
    if stand and (not drive or bench or terminal is None):
        raise ValueError("自动站立需要交互终端")
    cfg = load_host_config(CONFIG / "keyboard.json")
    if (
        cfg.control.rate_hz != 50
        or cfg.control.max_step_rad > 0.18
        or not cfg.safety.enable_servo_timeout_flag
    ):
        raise ValueError("Invalid S288 timing or protection")

    player = Player()
    balance = StandBalance(player.meta["joint_names"]) if stand else None
    countdown = 0
    if (
        hashlib.sha256(cfg.paths.calibration_file.read_bytes()).hexdigest()
        != player.meta["calibration_sha256"]
    ):
        raise ValueError("Calibration changed, verify mapping first")

    cal, _ = load_calibration(cfg.paths.calibration_file, player.meta["joint_names"])
    ids = [m.motor_id for m in cal]
    if ids != [5, 6, 7, 8, 9, 3, 2, 1, 0, 4, 10, 11, 12, 13]:
        raise ValueError("Motor order mismatch")

    lo = np.array([m.min_rad for m in cal])
    hi = np.array([m.max_rad for m in cal])
    if np.any(player.low < lo - 1e-6) or np.any(player.high > hi + 1e-6):
        raise ValueError("Limit mismatch")

    est = BaseboardImuEstimator(cfg.imu.body_from_sensor, cfg.imu.gyro_bias_rad_s, cfg.imu.fusion_gain)
    link = None if bench else Link(terminal)
    client = BaseboardClient(cfg.serial.port, cfg.serial.baudrate, cfg.serial.timeout_s)
    ping = client.ping()
    if ping.armed or ping.imu_whoami != 0x67 or not ping.hse_ok or not ping.imu_ready:
        raise RuntimeError(f"Board unavailable: {ping}")

    live = False
    ready = 0
    prev = player.home
    last_key = "-"
    ramp_ticks = round(cfg.control.ramp_in_s / PERIOD)
    age = 0
    tick = 0
    stats = []
    rtts = []
    counts = {}
    blockers = set()
    status = "LOCKED"

    try:
        state = client.poll_servos(ids)
        last = start = time.monotonic()
        started_down = False
        origin = player.home
        ref_rotor = np.zeros(len(ids), dtype=float)
        ref_model = player.home.copy()

        while not bench or tick < 825:
            now = time.monotonic()
            # 实时周期硬期限监控：单步超过 35 ms 或相对基准时钟漂移超过 12 ms 立即停机
            if (live or (stand and countdown)) and (
                now - last > 0.035 or now - start - tick * PERIOD > 0.012
            ):
                raise TimeoutError("control deadline")
            last = now
            if bench:
                stats.append(now)

            key = schedule(tick) if bench else link.poll(now, status, live)
            if not bench and link.wait_since is not None:
                ready = 0
                if player.active != "-":
                    player.reset()
            if [f.motor_id for f in state.feedbacks] != ids or state.imu.online_mask != 0x3FFF:
                raise RuntimeError(f"Missing servo, mask={state.imu.online_mask:#x}")

            imu = est.update(state.imu)
            q = np.array([m.model_angle(f.output_abs_rad) for m, f in zip(cal, state.feedbacks)])
            errors = guard(state, cal, q, imu, cfg, live)
            up = -float(imu.gravity_body[2])
            if bench:
                blockers.update(errors)
            if live and errors:
                raise RuntimeError(",".join(errors))
            if (
                live
                and age > 1
                and not all((not f.timeout_enabled) and f.mode == S288_MODE_FOC for f in state.feedbacks)
            ):
                # S288 手册 p.8 (RIS_Mode_t): 反馈帧 timeout 位 0=正常，1=触发舵机自身通信超时故障
                bad = [
                    f"ID{f.motor_id}(mode={f.mode},tmo={int(f.timeout_enabled)})"
                    for f in state.feedbacks
                    if f.timeout_enabled or f.mode != S288_MODE_FOC
                ]
                raise RuntimeError("Servo mode or timeout fault: " + " ".join(bad))

            reasons = []
            if drive and not live:
                reasons = arm_blockers(
                    errors,
                    cal,
                    q,
                    player.home,
                    imu,
                    cfg,
                    ready,
                    not stand and link.wait_since is not None,
                    stand=stand,
                )
                if stand:
                    countdown = auto_start(countdown, key, reasons, link, up)

            can_arm = drive and not live and not reasons
            requested = (
                countdown >= STAND_TICKS and ready >= 20
                if stand
                else key == "enter" and last_key != "enter"
            )
            if requested and can_arm:
                if not client.set_armed(True) & 1:
                    raise RuntimeError("No unlock ACK")
                live = True
                origin = q.copy()
                # 上力瞬间一次性锚定转子与模型角零偏，避免 288:1 齿轮回差在 50 Hz 外环引发自激振荡
                ref_rotor = np.array([f.rotor_equiv_rad for f in state.feedbacks], dtype=float)
                ref_model = q.copy()
                started_down = abs(imu.gravity_body[0]) >= 0.8
                prev = q.copy()
                age = 0

            last_key = key
            ready = (
                ready + 1
                if not errors
                and (bench or (link.wait_since is None and key == "-"))
                and np.linalg.norm(imu.gyro_body) < 0.5
                and 8 < np.linalg.norm(imu.accel_body) < 12
                else 0
            )
            if not bench:
                key = command(player, key, live, age < ramp_ticks)

            # ---- 目标角生成：启动缓升 HOME / 播放轨迹 / 站立平衡 ----
            if live and age < ramp_ticks:
                if key not in ("-", "enter"):
                    raise RuntimeError("Wait for HOME")
                if (not started_down and up < 0.707) or (
                    started_down and abs(imu.gravity_body[0]) < 0.7
                ):
                    raise RuntimeError("Unsupported side pose")
                gain = (age + 1) / ramp_ticks
                if stand:
                    if up < 0.94:
                        raise RuntimeError("回位时机身倾角过大，已中止")
                    target, gain = balance.ramp(origin, player.home, imu, gain)
                else:
                    target = origin + gain * (player.home - origin)
                mode = "HOME"
            else:
                gain = 1.0
                if drive and not live:
                    key = "-"
                if (
                    live
                    and player.active == "-"
                    and (key in GAITS or (key in ONCE and player.last != key))
                ):
                    gx = float(imu.gravity_body[0])
                    started_down = False
                    if (
                        key == "b"
                        and gx > -0.8
                        or key == "f"
                        and gx < 0.8
                        or key in (*GAITS, "r")
                        and up < 0.94
                    ):
                        raise RuntimeError("Wrong starting pose for " + key)
                target = player.step(key)
                mode = player.active
                if balance is not None and live:
                    if mode == "-" and up >= 0.94:
                        target = balance.apply(player.home, imu)
                        mode = "STAND"
                    else:
                        balance.trim.fill(0)
                if (
                    live
                    and mode not in ONCE
                    and up < math.cos(math.radians(cfg.safety.max_tilt_deg))
                    and (
                        not started_down
                        or age >= ramp_ticks + 200
                        or mode != "-"
                        or abs(imu.gravity_body[0]) < 0.8
                    )
                ):
                    raise RuntimeError("Tilt guard")

            # ---- 硬件目标守卫与底板同步交换 ----
            if live:
                if abs(q - prev).max() > 0.85:
                    raise RuntimeError("Following error")
                # 叠加 ±0.45 rad 领先限幅、±0.18 rad/tick 步进限幅与实机软限位
                target = np.clip(np.clip(target, q - 0.45, q + 0.45), prev - 0.18, prev + 0.18).clip(
                    lo, hi
                )
                if not np.isfinite(target).all() or abs(target - prev).max() > 0.181:
                    raise RuntimeError("Target guard")
                cmds = []
                for idx, (m, t) in enumerate(zip(cal, target)):
                    kp = (
                        cfg.control.leg_kp_output_nm_per_rad
                        if m.motor_id >= 4
                        else cfg.control.kp_output_nm_per_rad
                    )
                    rotor_pos = float(ref_rotor[idx] + m.sign * (m.clamp_model_target(t) - ref_model[idx]))
                    cmds.append(
                        ServoCommand(
                            m.motor_id,
                            S288_MODE_FOC,
                            position_rad=rotor_pos,
                            kp_nm_per_rad=kp * gain,
                            kd_nm_s_per_rad=cfg.control.kd_output_nm_s_per_rad * gain,
                        )
                    )
                state = client.sync_exchange(cmds, timeout_protect=True)
                age += 1
            else:
                state = client.poll_servos(ids)

            prev = target
            if bench:
                rtts.append(state.rtt_ms)
                counts[mode] = counts.get(mode, 0) + 1

            label = (
                "LIVE" if live else ("READY" if drive and can_arm else "WAIT" if drive else "PREVIEW")
            )
            if stand and not live:
                label = "START"
            status = (
                f"{label} {mode} {min(f.voltage_v for f in state.feedbacks):.1f}V "
                f"pitch={math.degrees(imu.pitch_rad):+.1f} roll={math.degrees(imu.roll_rad):+.1f}"
            )
            if label == "START":
                status += (
                    f" | 托稳机身，{(STAND_TICKS - countdown) * PERIOD:.1f} 秒后自动上力，空格取消"
                )
            elif label == "WAIT":
                status += " | " + " | ".join(reasons)
            elif label == "READY":
                status += " | 检查已通过，托稳后按 Enter 申请上力"
            else:
                status += " " + (" ".join(errors) or "OK")

            tick += 1
            delay = start + tick * PERIOD - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -PERIOD and not live and not bench:
                start = time.monotonic() - tick * PERIOD

        if bench:
            if state.armed or state.imu.online_mask != 0x3FFF:
                raise RuntimeError("Final state invalid")
            print(
                json.dumps(
                    {
                        "ticks": tick,
                        "hz": round((tick - 1) / (stats[-1] - stats[0]), 3),
                        "p99_ms": round(float(np.percentile(np.diff(stats), 99) * 1000), 3),
                        "max_ms": round(float(max(np.diff(stats)) * 1000), 3),
                        "rtt_ms": round(float(np.mean(rtts)), 3),
                        "status": status,
                        "blockers": sorted(blockers),
                        "modes": counts,
                        "armed": state.armed,
                    }
                )
            )
    finally:
        # 退出必执行安全卸力，并通过 PING 二次确认底板已进入上锁态
        client.safe_stop(ids)
        try:
            if client.ping().armed:
                raise RuntimeError("Disarm not confirmed")
        finally:
            client.close()


def main() -> None:
    """命令行主入口：解析运行模式、注册终止信号并在退出时完整恢复终端与卸力。"""
    parser = argparse.ArgumentParser(epilog="./keys.sh --axes   机身方向校验（不上力）")
    parser.add_argument("--events", action="store_true", help="Windows tap-to-run client")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--bench", action="store_true")
    group.add_argument("--drive", action="store_true")
    group.add_argument("--stand", action="store_true", help="托稳后自动上力，缓入 HOME 并保持平衡")
    group.add_argument("--test", action="store_true", help="keyboard only, no serial port")
    args = parser.parse_args()

    if args.stand and (args.events or not sys.stdin.isatty() or not sys.stdout.isatty()):
        parser.error("--stand 仅限交互终端")
    if not sys.stdin.isatty() and not (args.bench or args.events):
        parser.error("请分配 SSH 终端，或更新 Windows 按键程序")

    def stop(*_args: object) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGHUP, stop)
    try:
        session = nullcontext(None)
        if sys.stdin.isatty() and not args.bench:
            from .terminal import console

            session = console()
        with session as terminal:
            if args.test:
                test_link(terminal)
            else:
                run(args.drive or args.stand, args.bench, terminal, stand=args.stand)
    except TimeoutError as exc:
        raise SystemExit(str(exc)) from exc
    except (KeyboardInterrupt, EOFError):
        pass


if __name__ == "__main__":
    main()
