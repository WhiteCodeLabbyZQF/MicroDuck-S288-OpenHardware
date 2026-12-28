# =============================================================================
# @file    fit_transitions.py
# @brief   面向底板舵机 0.175/0.18 rad 限速约束的翻滚与起身轨迹 CMA-ES 重拟合脚本（仅 PC 运行）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""在 V10 接触模型中叠加实机领先限幅 (0.45 rad) 与变化率限幅 (0.18 rad/tick) 重新拟合过渡动作。"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from cmaes import CMA
from export_motion import Experiment, read
from locomotion_v8.ground import controls, start
from locomotion_v8.motion import attitude

LIMIT = 0.175  # 留出安全裕度的单周期最大关节目标变化量 (rad/tick, 严格小于实机 0.18 护栏)


def bounded(home: np.ndarray, targets: np.ndarray) -> np.ndarray:
    """对批量关节轨迹按单周期 ±LIMIT rad 执行前向速率限制，确保平滑起止于 HOME。

    参数:
        home: (14,) 起始参考关节角 (rad)。
        targets: (N, T, 14) 原始插值目标轨迹。
    返回:
        (N, T, 14) 速率受限后的轨迹张量。
    """
    prev = home
    result = np.empty_like(targets)
    for i in range(targets.shape[1]):
        prev = prev + np.clip(targets[:, i] - prev, -LIMIT, LIMIT)
        result[:, i] = prev
    return result


def solve(env: Experiment, run: Path, task: str, initial: np.ndarray, seed: int) -> np.ndarray:
    """用 CMA-ES 在限速约束下搜索能够稳定收敛至目标姿态（翻滚 270° 落背 / 起身 0° 直立）的轨迹。

    参数:
        env: 多线程 MuJoCo Experiment 实例。
        run: V10 训练输出目录。
        task: 动作名 ('rise' / 'prone' / 'roll')。
        initial: 初始物理状态向量 (42,)。
        seed: CMA-ES 随机种子。
    返回:
        满足末端稳定判据的最优限速轨迹 (T, 14)。
    """
    cfg = read(run / f"{task}_config.json")
    mean = np.array(read(run / f"{task}.json")["knots_deg"])
    opt = CMA(np.zeros(mean.size), sigma=1, seed=seed, population_size=20)
    target = 1.5 * np.pi if task == "roll" else 0.0
    best = 1e6

    for gen in range(80):
        pop = np.array([opt.ask() for _ in range(opt.population_size)])
        poses = mean + pop.reshape(-1, *mean.shape) * np.array(cfg["scale_deg"]) * 0.8
        if gen == 0:
            poses[0] = mean
        paths = bounded(env.home, controls(env, cfg, poses))
        st, _ = env.simulate(paths, initial)
        up, _, pitch = attitude(st)
        err = abs(pitch - target)
        cost = err[:, -15:].mean(1) + err.min(1) * 1.2 + err[:, -1] + 0.003 * (pop**2).mean(1)
        if task == "roll":
            cost += np.abs(up[:, -1]) + 2 * np.maximum(target - pitch.max(1), 0)
        else:
            cost += 1 - up[:, -15:].mean(1)
        opt.tell(list(zip(pop, cost)))

        for k in np.argsort(cost)[:3]:
            if cost[k] >= best:
                break
            best = cost[k]
            print(task, gen, round(best, 4), round(np.rad2deg(pitch[k, -1])), flush=True)
            if best < 0.28:
                # 追跑 65 周期 HOME 静置确认末端稳态与轨迹精确收尾至 HOME
                idle = np.tile(env.home, (1, 65, 1))
                check, _ = env.simulate(idle, st[k, -1])
                sign = 0 if task == "roll" else 1
                if (
                    np.max(abs(attitude(check)[0][0, -30:] - sign)) < 0.02
                    and np.max(abs(paths[k, -1] - env.home)) < 1e-5
                ):
                    return paths[k]
                best = 0.28
    raise RuntimeError(f"{task} failed")


def closed(env: Experiment, paths: np.ndarray, init: np.ndarray) -> np.ndarray:
    """以与树莓派 motion_keys.py 完全一致的逐帧闭环护栏（±0.45 领先 + ±0.18 步进）运行仿真。

    参数:
        env: 多线程 MuJoCo Experiment 实例。
        paths: (N, T, 14) 候选轨迹批量。
        init: (42,) 或 (N, 42) 初始物理状态。
    返回:
        (N, T, 42) 逐步物理状态轨迹。
    """
    st = np.broadcast_to(init, (len(paths), 42)).copy()
    last = env.home
    states = []
    for target in paths.transpose(1, 0, 2):
        last = np.clip(
            np.clip(target, st[:, 8:22] - 0.45, st[:, 8:22] + 0.45), last - 0.18, last + 0.18
        )
        st = env.simulate(last[:, None, :], st)[0][:, -1]
        states.append(st)
    return np.stack(states, axis=1)


def validate(env: Experiment, run: Path, dest: Path) -> None:
    """在 4 种跌倒初倾角 + 真实前滚落背状态上闭环复筛仰卧/俯卧起身轨迹，保存 *_validated.npy。

    参数:
        env: 多线程 MuJoCo Experiment 实例。
        run: V10 训练输出目录。
        dest: 底板版输出目录 (run/baseboard)。
    """
    roll = np.load(dest / "roll.npy")
    init = start(env, read(run / "roll_config.json"), "roll")[-1]
    back = closed(env, roll[None], init)[0, -1]
    print("roll landing", np.rad2deg(attitude(back[None])[2]), flush=True)

    for task in ["rise", "prone"]:
        cfg = read(run / f"{task}_config.json")
        starts = [start(env, dict(cfg, fall_pitch_rad=a), task)[-1] for a in (1.1, 0.95, 1.2, 1.05)]
        if task == "rise":
            # 仰卧起身必须同时覆盖前滚结束后的真实背部落地状态
            starts.append(back)
        mean = np.array(read(run / f"{task}.json")["knots_deg"])
        opt = CMA(np.zeros(mean.size), sigma=0.85, seed=20261218, population_size=18)
        for iteration in range(100):
            pop = np.array([opt.ask() for _ in range(opt.population_size)])
            poses = mean + pop.reshape(-1, *mean.shape) * np.array(cfg["scale_deg"])
            q = bounded(env.home, controls(env, cfg, poses))
            st = closed(env, q, starts[iteration % len(starts)])
            up, _, pitch = attitude(st)
            err = np.abs(pitch)
            cost = err[:, -15:].mean(1) + err.min(1) * 1.5 + err[:, -1] + 1 - up[:, -15:].mean(1)
            opt.tell(list(zip(pop, cost)))
            if iteration % 5 == 0:
                print(task, iteration, cost.min(), flush=True)
            winners = np.where(cost < 0.5)[0]
            if not len(winners):
                continue
            paths = np.repeat(q[winners], len(starts), axis=0)
            paths = np.concatenate([paths, np.tile(env.home, (len(paths), 45, 1))], axis=1)
            states = closed(env, paths, np.tile(starts, (len(winners), 1)))
            final = attitude(states)[0][:, -45:].min(1).reshape(len(winners), -1)
            valid = np.where(final.min(1) > 0.98)[0]
            if len(valid):
                k = valid[0]
                print(task, "validated", iteration, final[k], flush=True)
                np.save(dest / f"{task}_validated.npy", q[winners[k]])
                break
        else:
            raise RuntimeError(task + " failed recovery validation")


def main(run: Path) -> None:
    """生成底板限速版 roll/rise/prone 轨迹并完成全工况闭环复筛。"""
    env = Experiment(read(run / "config.json"))
    dest = run / "baseboard"
    dest.mkdir(exist_ok=True)
    try:
        for task in ("rise", "prone", "roll"):
            cfg = read(run / f"{task}_config.json")
            init = start(env, cfg, task)[-1]
            file = dest / f"{task}.npy"
            if file.exists():
                continue
            path = solve(env, run, task, init, 20261218)
            np.save(file, path)
        validate(env, run, dest)
    finally:
        env.pool.close()


if __name__ == "__main__":
    main(Path(sys.argv[1]))
