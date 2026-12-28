# =============================================================================
# @file    keyboard_pc.py
# @brief   Windows 前台键盘控制 GUI 客户端（Ed25519 公钥锁定 SSH + 50 Hz 心跳应答）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""Windows 前台按键发送器：通过公钥锁定 SSH 与树莓派 `keys.sh --events` 维持 50 Hz 心跳会话。

安全设计：
  - 仅在窗口位于 Windows 前台且未按 Esc 时响应树莓派时间戳挑战；
  - 窗口失焦、最小化、关闭或按 Esc 时立即退出并向树莓派发送 `0 x\\n` 触发卸力；
  - 密码由操作员每次现场输入，绝不落盘缓存。
"""

from __future__ import annotations

import argparse
import base64
import ctypes
import os
import socket
import threading
import time
import tkinter as tk
from collections.abc import Callable
from contextlib import suppress
from tkinter import messagebox, simpledialog

import paramiko

HOST = os.environ.get("MICRODUCK_PI_HOST", "raspberrypi.local")
USER = os.environ.get("MICRODUCK_PI_USER", "pi")
PIN = os.environ.get("MICRODUCK_PI_HOSTKEY_ED25519", "")
COMMAND = "cd ~/microduck_baseboard_rl/motion_v10 && exec ./keys.sh --events"
KEYS = {"w": "直行", "a": "左转", "d": "右转", "r": "前滚翻", "b": "仰卧起身", "f": "俯卧起身"}


def connect(password: str) -> paramiko.SSHClient:
    """建立防中间人攻击的 SSH 连接并开启 TCP_NODELAY 降低延迟。

    若设置环境变量 `MICRODUCK_PI_HOSTKEY_ED25519`，则强制锁定对应 Ed25519 主机公钥；
    否则加载本机 `~/.ssh/known_hosts` 进行主机校验。

    参数:
        password: 操作员现场输入的树莓派 SSH 密码。
    返回:
        已连接并鉴权成功的 Paramiko SSHClient。
    """
    client = paramiko.SSHClient()
    if PIN:
        client.get_host_keys().add(HOST, "ssh-ed25519", paramiko.Ed25519Key(data=base64.b64decode(PIN)))
    else:
        client.load_system_host_keys()
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect(
        HOST,
        username=USER,
        password=password,
        look_for_keys=False,
        allow_agent=False,
        timeout=8,
        auth_timeout=10,
    )
    client.get_transport().sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return client


def exchange(
    chan: paramiko.Channel,
    read_keys: Callable[[], list[str] | None],
    report: Callable[[str], None],
    stop: threading.Event,
) -> None:
    """在独立后台线程中持续应答树莓派时间戳挑战，避免 Tkinter 界面重绘阻塞 50 Hz 心跳。

    参数:
        chan: 已启动 `keys.sh --events` 的 SSH 通道。
        read_keys: 读取当前前台按键状态的回调（失焦或 Esc 返回 None）。
        report: 向主线程上报最新状态文本的回调。
        stop: 跨线程退出通知事件。
    """
    chan.settimeout(0.008)
    pending = b""
    deadline = time.monotonic() + 15
    neutral = False
    error = ""
    previous = time.monotonic()
    event = "-"

    while not stop.is_set():
        keys = read_keys()
        if keys is None:
            return
        if "stop" in keys:
            # 空格急停立即发出，不等待下一个挑战时间戳
            if event != "stop":
                chan.sendall(b"0 stop\n")
            event = "stop"
            neutral = False
        elif not keys:
            neutral = True
        elif neutral:
            # 仅在全键松开后的边沿上升瞬间捕获单个按键，防止连发
            if len(keys) == 1 and event == "-":
                event = keys[0]
            neutral = False

        try:
            data = chan.recv(16384)
        except TimeoutError:
            if time.monotonic() > deadline:
                raise TimeoutError(error or "树莓派长时间未返回状态，请检查网络连接")
            continue
        if not data:
            raise ConnectionError(error or "树莓派控制会话已关闭")

        pending += data
        if len(pending) > 65536:
            raise ValueError("树莓派状态包过长")
        token = None
        while b"\n" in pending:
            row, pending = pending.split(b"\n", 1)
            stamp, _, value = row.decode("utf8", "replace").partition(" ")
            try:
                float(stamp)
            except ValueError:
                error = row.decode("utf8", "replace")
                continue
            token, status = stamp, value
            if status.startswith("LINK_WAIT "):
                event = "-"
                neutral = not keys
        if not token:
            continue

        now = time.monotonic()
        if now - previous > 0.16:
            event = "-"
            neutral = not keys
        previous = now
        deadline = now + 5
        if stop.is_set():
            return
        chan.sendall(f"{token} {'-' if event == 'stop' else event}\n".encode())
        event = "-"
        report(status)


def main() -> None:
    """启动 Tkinter 前台控制面板并管理 SSH 心跳线程生命周期（失焦/Esc 自动卸力退出）。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--drive", action="store_true")
    args = parser.parse_args()

    root = tk.Tk()
    root.title("MicroDuck  ·  S288   /   50 Hz")
    root.configure(bg="#112330")
    root.geometry("740x420")

    def label(text: str, size: int, color: str = "#eef5fa") -> tk.Label:
        item = tk.Label(
            root,
            text=text,
            font=("Microsoft YaHei UI", size),
            fg=color,
            bg="#112330",
            wraplength=696,
        )
        item.pack(pady=8)
        return item

    label(
        "实机模式  ·  托稳后按 Enter 申请上力" if args.drive else "按键检查  ·  舵机不上力",
        19,
        "#ffb98d" if args.drive else "#6ae1ca",
    )
    label("点按持续，空格停止     W  前进     A  左转     D  右转", 14)
    label("单次触发     R  前滚翻     B  仰卧起身     F  俯卧起身", 14)
    label("空格停止所有动作，翻滚和起身中途会卸力。Esc / 失焦退出", 13, "#ffc493")
    status = label("正在连接树莓派…", 12)
    notice = label("", 11, "#f3d69b")

    password = simpledialog.askstring("SSH 登录", f"{USER}@{HOST} 的密码", show="*", parent=root)
    if not password:
        return

    client = None
    chan = None
    try:
        client = connect(password)
        del password
        chan = client.get_transport().open_session(timeout=6)
        chan.set_combine_stderr(True)
        chan.exec_command(COMMAND + (" --drive" if args.drive else ""))

        user = ctypes.windll.user32
        user.GetForegroundWindow.restype = ctypes.c_void_p
        user.GetWindowThreadProcessId.argtypes = (ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong))
        stop = threading.Event()
        latest = ""
        error = []
        root.focus_force()
        root.update()
        root.protocol("WM_DELETE_WINDOW", root.quit)

        def read_keys() -> list[str] | None:
            """通过 Win32 API 校验本窗口仍在前台并采样实时物理按键状态。"""
            pid = ctypes.c_ulong()
            user.GetWindowThreadProcessId(user.GetForegroundWindow(), ctypes.byref(pid))
            # 切出前台窗口或按下 Esc (VK=27) 立即返回 None 结束会话
            if pid.value != os.getpid() or user.GetAsyncKeyState(27) & 0x8000:
                return None
            if user.GetAsyncKeyState(32) & 0x8000:
                return ["stop"]
            keys = [k for k in KEYS if user.GetAsyncKeyState(ord(k.upper())) & 0x8000]
            if user.GetAsyncKeyState(13) & 0x8000:
                keys.append("enter")
            return keys

        def report(value: str) -> None:
            nonlocal latest
            latest = value

        def communicate() -> None:
            try:
                exchange(chan, read_keys, report, stop)
            except (OSError, EOFError, paramiko.SSHException, RuntimeError, ValueError) as exc:
                if not stop.is_set():
                    error.append(str(exc) or type(exc).__name__)
            finally:
                stop.set()
                with suppress(OSError, EOFError, paramiko.SSHException):
                    chan.sendall(b"0 x\n")
                    chan.shutdown_write()

        def update() -> None:
            if stop.is_set():
                root.quit()
                return
            value = latest
            if value:
                summary, *details = value.split(" | ")
                status.config(text=summary)
                if "LINK_WAIT " in value:
                    message = "等待键盘心跳，已暂停。请松开所有按键。"
                elif details:
                    message = "\n".join(details[:5])
                elif any(x in value for x in ("power=", "deg", "pending")):
                    message = "保护锁定，请检查电压、关节角和 IMU"
                else:
                    message = ""
                notice.config(text=message)
            root.after(80, update)

        worker = threading.Thread(target=communicate, daemon=True)
        worker.start()
        root.after(40, update)
        try:
            root.mainloop()
        finally:
            stop.set()
            worker.join(timeout=0.3)
        if error:
            raise RuntimeError(error[-1])
    except (OSError, EOFError, paramiko.SSHException, RuntimeError, ValueError, tk.TclError) as exc:
        messagebox.showerror("控制已中止", str(exc) or type(exc).__name__, parent=root)
    finally:
        if chan is not None:
            chan.close()
        if client:
            client.close()
        root.destroy()


if __name__ == "__main__":
    main()
