# =============================================================================
# @file    export_motion.py
# @brief   将 V10 MuJoCo 训练产物导出为树莓派可直接加载的 motion.npz 与 motion.json（仅 PC 运行）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""从 MicroDuck_S288_RL 训练目录导出精确的 50 Hz 关节轨迹表，使树莓派零训练依赖运行。"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

# 跨工程引入 MicroDuck_S288_RL/training 中的仿真实验与硬件限位模块
ROOT = Path(__file__).resolve().parents[4]
if str(ROOT / "MicroDuck_S288_RL/training") not in sys.path:
    sys.path.insert(0, str(ROOT / "MicroDuck_S288_RL/training"))

from locomotion_v8.limits import load_hardware_limits_and_xml
from locomotion_v8.motion import Experiment
from locomotion_v8.review import read


def export(run: Path, dest: Path) -> None:
    """将已验收通过的 2 Hz 周期步态与限速起身/翻滚轨迹打包为 motion.npz 及校验清单 motion.json。

    参数:
        run: V10 训练输出目录（含 config.json、*_eval.json、walk/turn.json 与 baseboard/*.npy）。
        dest: 输出配置目录（默认为 host/config）。
    """
    cfg = read(run / "config.json")
    env = Experiment(cfg)
    try:
        _, home, names, _ = load_hardware_limits_and_xml()
        paths = {"home": home.astype(float), "limits": np.stack([env.lo, env.hi], axis=1)}
        hashes = {}
        for task in ("walk", "turn", "rise", "prone", "roll"):
            if not read(run / f"{task}_eval.json")["passed"]:
                raise ValueError(f"{task} failed simulation")
            hashes[task] = hashlib.sha256((run / f"{task}.json").read_bytes()).hexdigest()
        if cfg["gait"]["frequency_hz"] != 2 or cfg["gait"]["ramp_ticks"] != 16:
            raise ValueError("Unsupported gait timing")

        # 周期步态 (w/a/d)：分离 16 周期起动段 (*_start) 与 25 周期稳态循环段，并校验严格周期性
        for key, direction in [("w", 0), ("a", 1), ("d", -1)]:
            model = "turn" if direction else "walk"
            w = np.array([read(run / f"{model}.json")["weights_deg"]])
            q = env.gait(w, 1000, direction)[0]
            paths[key] = q[50:75]
            np.testing.assert_allclose(q[50:950], np.tile(paths[key], (36, 1)), atol=1e-10)
            paths[key + "_start"] = q[25:41]

        # 单次过渡动作 (b=仰卧起身, f=俯卧起身, r=前滚翻+仰卧起身拼接)
        for key, task in [("b", "rise"), ("f", "prone"), ("r", "roll")]:
            path = np.load(run / "baseboard" / ("roll.npy" if key == "r" else f"{task}_validated.npy"))
            hashes[task + "_bounded"] = hashlib.sha256(path.tobytes()).hexdigest()
            paths[key] = np.vstack([path, paths["b"]]) if key == "r" else path

        # 硬核验：任意动作相邻控制帧的最大单轴目标跳变不得超过 0.18 rad 硬件安全门限
        for key in "wadbfr":
            q = paths[key]
            if key in "wad":
                q = np.vstack([paths[key + "_start"], q[16:], q])
            max_step = float(abs(np.diff(np.vstack([home, q]), axis=0)).max())
            if max_step > 0.18:
                raise ValueError(f"Unsafe step in {key}")
            print(key, len(q), "max step rad", round(max_step, 4))

        dest.mkdir(exist_ok=True, parents=True)
        binary = dest / "motion.npz"
        np.savez(binary, **paths)
        info = {
            "source": run.name,
            "sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
            "sources": hashes,
            "joint_names": names,
            "control_hz": 50,
            "calibration_sha256": "9cb3a07de503aec3947492a7e77c29225ee183469ac9a4157eb95ad2c5019a39",
        }
        (dest / "motion.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf8")
    finally:
        env.pool.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "config")
    args = parser.parse_args()
    export(args.run, args.out)
