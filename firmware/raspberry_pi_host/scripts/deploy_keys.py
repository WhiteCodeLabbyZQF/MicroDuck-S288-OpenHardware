# =============================================================================
# @file    deploy_keys.py
# @brief   V10 树莓派键盘控制版本的 SFTP 原子部署与回滚脚本生成器（仅 PC 运行）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""将 V10 键盘控制文件安全部署至树莓派 releases/ 目录并原子切换 motion_v10 软链接，绝不自动启动电机。"""

from __future__ import annotations

import hashlib
import io
import os
import re
import time
from getpass import getpass
from pathlib import Path

import paramiko
from keyboard_pc import HOST, USER, connect

BASE = os.environ.get("MICRODUCK_PI_BASE", f"/home/{USER}/microduck_baseboard_rl")
ROOT = Path(__file__).resolve().parents[1]
FILES = ["keys.sh", "README.md", "config/keyboard.json", "config/motion.npz", "config/motion.json"]


def execute(client: paramiko.SSHClient, cmd: str) -> str:
    """在树莓派上执行单条 SSH 命令并在非零退出时抛出错误，确保切换前及时中止。

    参数:
        client: 已鉴权的 Paramiko SSHClient。
        cmd: 远端执行的 Shell 命令字符串。
    返回:
        去除首尾空白的标准输出。
    """
    _, out, err = client.exec_command(cmd, timeout=25)
    result = out.read().decode()
    if out.channel.recv_exit_status():
        raise RuntimeError(err.read().decode())
    return result.strip()


def deploy(client: paramiko.SSHClient) -> str:
    """上传新版文件、回读校验、执行远端标定与播放器自检，全部通过后原子切换符号链接。

    参数:
        client: 已鉴权的 Paramiko SSHClient。
    返回:
        `<新软链接目标> <motion.npz SHA-256>` 摘要字符串。
    """
    version = time.strftime("keys_%Y%m%d_%H%M%S")
    folder = f"{BASE}/releases/{version}"
    old = execute(client, f"cd {BASE} && (readlink motion_v10 || true)")
    if old and not re.fullmatch(r"releases/keys_[0-9_]+", old):
        raise ValueError("Check existing release")
    execute(
        client,
        f"set -e; cd {BASE}; mkdir -p releases; mkdir {folder}; mkdir {folder}/config {folder}/microduck_host",
    )

    # 预先生成可一键切回上一版本的原子回滚脚本 rollback.sh
    rollback = f'#!/bin/sh\nset -eu\ncd {BASE}\ntest "$(readlink motion_v10)" = "releases/{version}"\n'
    if old:
        rollback += f"ln -s {old} .prev_{version}\nmv -Tf .prev_{version} motion_v10\n"
    else:
        rollback += "unlink motion_v10\n"

    files = {name: (ROOT / name).read_bytes() for name in FILES}
    for path in (ROOT / "microduck_host").glob("*.py"):
        files[path.relative_to(ROOT).as_posix()] = path.read_bytes()
    files["rollback.sh"] = rollback.encode()

    # SFTP 逐文件上传（.sh 自动转 LF 并赋 755 权限）并逐字节回读核验
    with client.open_sftp() as sftp:
        for name, data in files.items():
            if name.endswith(".sh"):
                data = data.replace(b"\r\n", b"\n")
            dest = f"{folder}/{name}"
            sftp.putfo(io.BytesIO(data), dest)
            with sftp.open(dest, "rb") as check:
                if check.read() != data:
                    raise OSError(name)
            if name.endswith(".sh"):
                sftp.chmod(dest, 0o755)

    # 在切换激活软链接之前，在树莓派新目录下执行零硬件自检（校验标定哈希、ID 顺序与 6 动作）
    check = """from microduck_host.motion_keys import Player,load_host_config,CONFIG,load_calibration,hashlib
p=Player()
cfg=load_host_config(CONFIG/"keyboard.json")
assert hashlib.sha256(cfg.paths.calibration_file.read_bytes()).hexdigest()==p.meta["calibration_sha256"]
cal,_=load_calibration(cfg.paths.calibration_file,p.meta["joint_names"])
assert [m.motor_id for m in cal]==[5,6,7,8,9,3,2,1,0,4,10,11,12,13]
for key in "wadbrf":
    assert Player().step(key).shape==(14,)
"""
    execute(
        client,
        f"set -e; cd {folder}; ~/microduck_pi4_deploy/.venv/bin/python -B - <<'PY'\n{check}\nPY",
    )
    digest = hashlib.sha256(files["config/motion.npz"]).hexdigest()
    # 通过临时软链接 + mv -Tf 实现 POSIX 原子切换
    link = execute(
        client,
        f"set -e; cd {BASE}; ln -s releases/{version} .next_{version}; mv -Tf .next_{version} motion_v10; readlink motion_v10",
    )
    return f"{link} {digest}"


if __name__ == "__main__":
    with connect(getpass(f"{USER}@{HOST} SSH password: ")) as client:
        print(deploy(client))
