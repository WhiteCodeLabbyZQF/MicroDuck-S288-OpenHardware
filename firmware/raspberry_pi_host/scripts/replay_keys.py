# =============================================================================
# @file    replay_keys.py
# @brief   在 MuJoCo 中按树莓派实机护栏回放全部 6 个 V10 按键与自动平衡站立并渲染视频（仅 PC）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""用与树莓派完全一致的 Player、StandBalance 及 ±0.45/±0.18 rad 目标护栏执行 MuJoCo 验收回放。"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from export_motion import ROOT, Experiment, read
from fit_transitions import closed, start
from locomotion_v8.motion import attitude
from locomotion_v8.review import render

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from microduck_host.motion_keys import (
    CONFIG,
    PERIOD,
    Player,
    StandBalance,
    load_host_config,
)


def stand_trial(env: Experiment, stabilize: bool) -> np.ndarray:
    """仿真 20 s (1000 周期) 的启动缓升 HOME 过程与 4 次 1 N 水平短推力抗扰测试。

    参数:
        env: 多线程 MuJoCo Experiment 实例。
        stabilize: True 启用 StandBalance 姿态反馈，False 为纯开环固定 HOME 对照。
    返回:
        (1000, 42) 逐步物理状态序列。
    """
    p = Player()
    cfg = load_host_config(CONFIG / "keyboard.json")
    balance = StandBalance(p.meta["joint_names"])
    m = env.model
    d = mj.MjData(m)
    d.qpos[:] = env.initial[1:22]
    # 构造偏离 HOME 的初始蹲姿以测试缓升回位稳定性
    origin = p.home.copy()
    origin[[2, 3, 4, 5, 11, 12, 13]] += np.radians([4, 8, 4, 10, -4, -8, -4])
    d.qpos[7:] = origin
    prev = origin
    kp = m.actuator_gainprm[:, 0].copy()
    kd = -m.actuator_biasprm[:, 2].copy()
    ramp = round(cfg.control.ramp_in_s / PERIOD)
    states = []

    try:
        for i in range(1000):
            w, x, y, z = d.qpos[3:7]
            up = 1 - 2 * (x * x + y * y)
            imu = SimpleNamespace(
                pitch_rad=np.arctan2(2 * (w * y - x * z), up),
                roll_rad=np.arctan2(2 * (w * x + y * z), up),
                gyro_body=d.qvel[3:6],
            )
            gain = min(1.0, (i + 1) / ramp)
            if i < ramp and stabilize:
                target, gain = balance.ramp(origin, p.home, imu, gain)
            elif i < ramp:
                target = origin + gain**2 * (3 - 2 * gain) * (p.home - origin)
                gain = min(1.0, 3 * gain)
            else:
                target = balance.apply(p.home, imu) if stabilize else p.home
            m.actuator_gainprm[:, 0] = kp * gain
            m.actuator_biasprm[:, 1] = -kp * gain
            m.actuator_biasprm[:, 2] = -kd * gain

            q = d.qpos[7:]
            prev = np.clip(np.clip(target, q - 0.45, q + 0.45), prev - 0.18, prev + 0.18).clip(
                p.low, p.high
            )
            d.ctrl[:] = prev
            d.qfrc_applied[:] = 0
            # 在 t=4s/8s/12s/16s 分别施加前/后/左/右 1 N、持续 0.1 s 的外推扰动
            for onset, axis, force in [(200, 0, 1), (400, 0, -1), (600, 1, 1), (800, 1, -1)]:
                if onset <= i < onset + 5:
                    d.qfrc_applied[axis] = force
            mj.mj_step(m, d, nstep=env.sub)
            states.append(np.r_[d.time, d.qpos, d.qvel])
    finally:
        m.actuator_gainprm[:, 0] = kp
        m.actuator_biasprm[:, 1] = -kp
        m.actuator_biasprm[:, 2] = -kd
    return np.array(states)


def stand_review(run: Path) -> None:
    """对比无反馈与开启 StandBalance 后的 20 s 抗扰站立指标，并渲染 stand.mp4 与 stand.json。"""
    env = Experiment(read(run / "config.json"))
    dest = run / "baseboard"
    report = {"simulation_only": True, "ticks": 1000, "hz": 50, "push_N": 1, "push_seconds": 0.1}
    try:
        for enabled in (False, True):
            st = stand_trial(env, enabled)
            up, _, pitch = attitude(st)
            roll = np.arctan2(2 * (st[:, 4] * st[:, 5] + st[:, 6] * st[:, 7]), up)
            stats = {
                "pitch_peak_deg": float(np.degrees(abs(pitch[200:600])).max()),
                "roll_peak_deg": float(np.degrees(abs(roll[600:])).max()),
                "min_height_m": float(st[:, 3].min()),
                "min_up": float(up.min()),
            }
            report["feedback" if enabled else "fixed"] = stats
        print(report, flush=True)
        if up.min() < 0.94 or st[:, 3].min() < 0.1 or not np.isfinite(st).all():
            raise ValueError("Standing simulation failed")

        phases = [(0, "缓入 HOME"), (75, "平衡站立")]
        for i, direction in enumerate(("前", "后", "左", "右"), 1):
            phases.extend(
                [
                    (200 * i, "向" + direction + "扰动"),
                    (200 * i + 25, "恢复平衡"),
                    (200 * i + 95, "平衡站立"),
                ]
            )
        render(env, dest, "stand", [(st, phases)])
        (dest / "stand.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    finally:
        env.pool.close()


def replay(env: Experiment, run: Path, key: str) -> list:
    """使用打包好的 motion.npz 与 Player 按键序列在 MuJoCo 中回放单个按键的全部工况。

    参数:
        env: MuJoCo Experiment 实例。
        run: V10 训练输出目录。
        key: 按键代号 ('w'/'a'/'d'/'r'/'b'/'f')。
    返回:
        [(states, phase_labels), ...] 试验段列表，供渲染器直接消费。
    """
    player = Player()
    if key in ("w", "a", "d"):
        n = 1000 if key == "w" else 500
        keys = "-" * 25 + key * (n - 65) + "-" * 40
        path = np.array([player.step(k) for k in keys])
        st = closed(env, path[None], env.initial)[0]
        label = {"w": "前进", "a": "左转", "d": "右转"}[key]
        return [(st, [(0, "准备"), (25, label), (n - 40, "松键收步")])]

    task = {"r": "roll", "b": "rise", "f": "prone"}[key]
    cfg = read(run / f"{task}_config.json")
    count = 25 if key == "r" else cfg["fall_ticks"]
    seq = np.array([player.step(k) for k in key + "-" * (249 - count)])
    trials = []
    for angle in [1.1, 0.95, 1.2, 1.05]:
        init = start(env, dict(cfg, fall_pitch_rad=angle), task)[-count:]
        if key == "r":
            phases = [
                (0, "准备"),
                (count, "前滚"),
                (count + len(player.data["r"]) - len(player.data["b"]), "起身"),
            ]
        else:
            phases = [(0, "后倒" if key == "b" else "前倒"), (count, "起身")]
        phases.append((count + len(player.data[key]) - cfg["settle_ticks"], "站稳观察"))
        st = closed(env, seq[None], init[-1])[0]
        trials.append((np.vstack([init, st]), phases))
    return trials


def main(run: Path) -> None:
    """回放验证全部 6 个按键动作的位移/转角/翻滚/起身判据，渲染底板版视频并输出 replay.json。"""
    env = Experiment(read(run / "config.json"))
    dest = run / "baseboard"
    report = {"sha256": Player().meta["sha256"], "simulated": True}
    try:
        for task, keys in [("roll", "r"), ("prone", "f"), ("rise", "b"), ("walk", "w"), ("turn", "ad")]:
            trials = []
            for key in keys:
                cases = replay(env, run, key)
                results = []
                for st, _ in cases:
                    up, yaw, pitch = attitude(st)
                    ok = up[-10:].min() > 0.97
                    if key in "wad":
                        ok = ok and up.min() > 0.85
                    if key == "w":
                        ok = ok and st[-1, 1] > 0.5 and abs(st[-1, 2]) < 0.12
                    if key in "ad":
                        ok = ok and yaw[-1] * (1 if key == "a" else -1) > 1.5
                    if key == "r":
                        ok = ok and abs(pitch[-1] - 2 * np.pi) < 0.1 and up.min() < -0.9
                    if key in "bf":
                        ok = ok and abs(pitch[60]) > 1.3 and up[-50:].min() > 0.97
                    if not ok:
                        raise ValueError(f"{key} did not complete")
                    results.append(
                        {
                            "x_m": st[-1, 1],
                            "y_m": st[-1, 2],
                            "pitch_deg": np.rad2deg(pitch[-1]),
                            "yaw_deg": np.rad2deg(yaw[-1]) if key in "wad" else None,
                        }
                    )
                report[key] = results
                trials.extend(cases)
            render(env, dest, task, trials)
            print(task, "OK", flush=True)
        (dest / "replay.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    finally:
        env.pool.close()


if __name__ == "__main__":
    if sys.argv[1:] == ["--stand"]:
        stand_review(ROOT / "output/microduck_mujoco_v8/motion_v10_20261215")
        raise SystemExit
    main(
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else ROOT / "output/microduck_mujoco_v8/motion_v10_20261215"
    )
