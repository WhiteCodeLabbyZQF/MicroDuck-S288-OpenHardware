# =============================================================================
# @file    check_axes_pc.py
# @brief   Windows 端远程调用树莓派两姿态 IMU 方向校验脚本 (由 方向校验.cmd 调用)
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""通过固定公钥 SSH 启动树莓派 `./keys.sh --axes`（零力矩两姿态 IMU 方向校验）。"""

from __future__ import annotations

from getpass import getpass

from keyboard_pc import HOST, USER, connect


def main() -> None:
    """登录树莓派运行方向校验，按远端 `Enter: ` 提示依次引导直立与前倾 10° 采样。"""
    with connect(getpass(f"{USER}@{HOST} SSH password: ")) as client:
        stdin, stdout, stderr = client.exec_command(
            "cd ~/microduck_baseboard_rl/motion_v10 && exec ./keys.sh --axes"
        )
        for hint in (
            "请托稳机身，身体直立保持静止，按回车并等待采样",
            "请托住整个躯干，从直立向正前方轻倾约 10°，保持静止，按回车并等待采样",
        ):
            buf = b""
            while not buf.endswith(b"Enter: "):
                ch = stdout.read(1)
                if not ch:
                    raise RuntimeError(stderr.read().decode())
                buf += ch
            for line in buf.decode().splitlines()[:-1]:
                print(line)
            input(hint)
            stdin.write("\n")
            stdin.flush()
        print(stdout.read().decode())
        if stdout.channel.recv_exit_status() != 0:
            raise RuntimeError(stderr.read().decode())


if __name__ == "__main__":
    main()
