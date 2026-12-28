# =============================================================================
# @file    terminal.py
# @brief   Linux SSH PTY 裸终端管理、ANSI 光标回报心跳探测与中文 HUD 渲染模块
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""基于 ANSI 光标位置查询 (DSR 6n) 的独立 SSH 心跳与按键解析器（仅限 Linux PTY）。"""

from __future__ import annotations

import os
import re
import time
from collections.abc import Iterator
from contextlib import contextmanager

# 匹配终端返回的 ANSI 光标位置报告: ESC [ row ; col R
CURSOR = re.compile(rb"\x1b\[(\d{1,3});(\d{1,3})R")


@contextmanager
def console() -> Iterator[Terminal]:
    """进入裸终端模式与备用屏幕，退出时无论正常或异常均恢复操作员终端属性。"""
    import termios
    import tty

    saved = termios.tcgetattr(0)
    blocking = [os.get_blocking(fd) for fd in (0, 1)]
    try:
        tty.setraw(0)
        # 切换备用屏 + 隐藏光标 + 清屏
        os.write(1, b"\x1b[?1049h\x1b[?25l\x1b[2J")
        yield Terminal()
    finally:
        # 会话关闭后稍等 200 ms 再丢弃迟到的光标回报，避免污染退回后的 shell 提示符
        time.sleep(0.2)
        termios.tcsetattr(0, termios.TCSAFLUSH, saved)
        for fd, flag in enumerate(blocking):
            os.set_blocking(fd, flag)
        os.write(1, b"\x1b[?25h\x1b[?1049l")


class Terminal:
    """用 240 个滚动唯一光标坐标持续探测 SSH 链路活性，与操作员是否按键完全解耦。"""

    def __init__(self) -> None:
        self.sent: dict[tuple[int, int], float] = {}  # (row, col) -> 发出查询时的单调时间戳
        self.index = 0
        self.partial = b""       # 跨次 read() 拆分的半截 ANSI 转义序列缓存
        self.pending = "-"       # 待随下一条有效光标回报发出的按键事件
        self.redraw = 0.0        # 下次重绘文本界面的时间戳 (10 Hz)
        self.last_once = ""      # 防按键抖动/长按连发记录
        self.last_press = 0.0
        self.arm_prompt = False  # 仅在界面显示 READY 时才允许 Enter 透传为上力请求

    def frame(self, now: float, status: str) -> bytes:
        """生成本周期发往终端的字节流：每周期附带唯一光标查询，每 100 ms 重绘一次 HUD。

        参数:
            now: 当前单调时钟 (s)。
            status: 由 motion_keys 拼装的状态摘要与详细告警字符串。
        返回:
            UTF-8 编码的 ANSI 输出字节串。
        """
        row, col = divmod(self.index, 40)
        self.index = (self.index + 1) % 240
        pos = row + 1, col + 1
        self.sent[pos] = now
        text = ""
        if now >= self.redraw:
            self.redraw = now + 0.1
            self.arm_prompt = status.startswith("READY ")
            hint = "点按动作键，空格停止"
            if status.startswith("LINK_WAIT"):
                hint = "等待终端心跳，已暂停"
            elif status.startswith("WAIT "):
                hint = "未上力，请检查下方提示"
            elif status.startswith("START "):
                hint = "即将自动上力，空格取消"
            elif self.arm_prompt:
                hint = "托稳后按 Enter 申请上力"
            summary, *details = status.split(" | ")
            if len(details) > 8:
                details = [*details[:7], f"另有 {len(details) - 7} 项未通过"]
            lines = "\r\n".join([summary, *details])
            text = (
                "\x1b[H\x1b[JMicroDuck  /  50 Hz     "
                + hint
                + "\r\nW 前进   A 左转   D 右转   R 前滚翻   B 仰卧起身   F 俯卧起身"
                "\r\n空格 停止所有动作   Q 退出卸力"
                "\r\n翻滚、起身或 HOME 中途停止会卸力，请托稳。\r\n" + lines
            )
        return (text + f"\x1b[{pos[0]};{pos[1]}H\x1b[6n").encode()

    def parse(self, data: bytes, now: float, waiting: bool) -> bytes:
        """解析终端返回的原始字节流，转换为 Link 统一消费的 `<stamp> <key>\\n` 事件行。

        参数:
            data: 本次从标准输入读到的原始字节块。
            now: 当前单调时钟 (s)。
            waiting: True 表示当前处于 LINK_WAIT 等待心跳恢复期（忽略动作键）。
        返回:
            标准化的事件协议字节流；遇到 Q/Ctrl+C/Ctrl+D/未知转义序列时抛出 KeyboardInterrupt。
        """
        if waiting:
            self.pending = "-"
        data = self.partial + data
        self.partial = b""
        stamp = 0.0
        stop = False
        blocked_enter = False

        while data:
            if data.startswith(b"\x1b"):
                match = CURSOR.match(data)
                if not match:
                    # 保留未收完的合法光标回报前缀；其他未知 ESC 序列（如方向键/粘贴）按安全中断处理
                    if len(data) < 11 and re.fullmatch(rb"\x1b(?:\[\d{0,3}(?:;\d{0,3})?)?", data):
                        self.partial = data
                        break
                    raise KeyboardInterrupt
                pos = tuple(map(int, match.groups()))
                stamp = max(stamp, self.sent.pop(pos, 0.0))
                data = data[match.end() :]
                continue

            key, data = data[:1].lower(), data[1:]
            if key in (b"q", b"\x03", b"\x04"):
                raise KeyboardInterrupt
            if key == b" ":
                # 空格拥有同批次最高优先级，覆盖其他一切按键
                stop = True
            elif key in b"wadrbf\r\n":
                name = "enter" if key in (b"\r", b"\n") else key.decode()
                if name == "enter" and (waiting or not self.arm_prompt):
                    blocked_enter = True
                    self.pending = "-"
                elif not waiting and (name != self.last_once or now - self.last_press > 0.8):
                    self.pending = name
                self.last_once, self.last_press = name, now

        if stop:
            self.pending = "-"
            self.last_once = ""
        packet = b"0 stop\n" if stop else b""
        if blocked_enter and not stop:
            packet += b"0 enter\n"
        if stamp:
            packet += f"{stamp} {self.pending}\n".encode()
            self.pending = "-"
        return packet
