# =============================================================================
# @file    baseboard_client.py
# @brief   树莓派至 CH32V203 底板的高速串口同步客户端（断帧重同步与退出自动上锁）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""对接 CH32V203 MicroDuck V1 底板的线程安全串口通信客户端 (/dev/ttyAMA0 @ 921600 bps)。"""

from __future__ import annotations

import os
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Sequence

import serial

from .protocol import (
    PROTO_RSP_ARM_ACK,
    PROTO_RSP_PING_INFO,
    PROTO_RSP_SYNC_STATE,
    PROTO_SOF,
    PROTO_STATUS_ARMED,
    PROTO_STATUS_HSE_OK,
    PROTO_STATUS_IMU_READY,
    PingInfo,
    RawImuHeader,
    S288_MODE_STOP,
    ServoCommand,
    ServoFeedback,
    expected_sync_rsp_len,
    pack_arm_frame,
    pack_ping_frame,
    pack_sync_frame,
    unpack_arm_rsp,
    unpack_ping_rsp,
    unpack_sync_rsp,
    verify_frame_crc,
)


@dataclass(frozen=True)
class SyncState:
    """单周期 SYNC_EXCHANGE 返回的原子遥测快照（同帧 IMU + 全部舵机反馈 + 往返耗时）。"""

    seq: int
    status_flags: int
    imu: RawImuHeader
    feedbacks: List[ServoFeedback]
    host_monotonic_s: float  # 主机侧请求/应答中点单调时钟 (s)
    rtt_ms: float            # 单次全链路同步往返延迟 (ms)

    @property
    def armed(self) -> bool:
        """底板是否处于解锁状态。"""
        return bool(self.status_flags & PROTO_STATUS_ARMED)

    @property
    def imu_ready(self) -> bool:
        """板载 IMU 是否就绪。"""
        return bool(self.status_flags & PROTO_STATUS_IMU_READY)

    @property
    def hse_ok(self) -> bool:
        """底板 144 MHz HSE 时钟是否锁定。"""
        return bool(self.status_flags & PROTO_STATUS_HSE_OK)

    def by_id(self) -> Dict[int, ServoFeedback]:
        """返回按电机总线 ID 索引的反馈字典。"""
        return {fb.motor_id: fb for fb in self.feedbacks}


class BaseboardClient:
    """支持上下文管理器与线程安全的 CH32V203 底板二进制串口客户端。"""

    def __init__(
        self,
        port: str = "/dev/ttyAMA0",
        baudrate: int = 921600,
        timeout_s: float = 0.08,
    ) -> None:
        """打开底板串口（POSIX 下强制独占锁防止多进程争抢总线）并清空收发缓冲。

        参数:
            port: 串口设备路径（树莓派板载串口为 /dev/ttyAMA0）。
            baudrate: 波特率（底板固定 921600）。
            timeout_s: 单次等待应答帧的超时上限 (s)。
        """
        self.port = port
        self.baudrate = int(baudrate)
        self.timeout_s = float(timeout_s)
        self._lock = threading.RLock()
        self._seq = 0
        self._rx_buf = bytearray()
        self._ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=0.005,
            write_timeout=0.10,
            exclusive=True if os.name == "posix" else None,
        )
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()

    def _next_seq(self) -> int:
        """生成下一个 8 位滚动请求序号 (0..255)。"""
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _read_exact_frame(self, expected_cmd: int, expected_seq: int, expected_len: int) -> bytes:
        """在 timeout_s 内从串口流重同步提取匹配命令码、序号与 CRC16 的完整应答帧。

        参数:
            expected_cmd: 期望的应答码 (PROTO_RSP_*)。
            expected_seq: 期望匹配的请求序号（自动丢弃迟到的旧序号帧）。
            expected_len: 期望应答帧总字节数。
        返回:
            校验通过的原始应答帧字节。
        """
        deadline = time.monotonic() + self.timeout_s
        buf = self._rx_buf
        buf.clear()

        while time.monotonic() < deadline:
            need = max(1, expected_len - len(buf))
            waiting = self._ser.in_waiting
            chunk = self._ser.read(max(need, waiting) if waiting else need)
            if chunk:
                buf.extend(chunk)

            while len(buf) >= 2:
                sof = buf.find(PROTO_SOF)
                if sof < 0:
                    # 保留末尾 1 字节，防止 0xAA 0x55 跨 chunk 拆分
                    del buf[:-1]
                    break
                if sof > 0:
                    del buf[:sof]
                if len(buf) < expected_len:
                    break

                candidate = bytes(buf[:expected_len])
                if candidate[2] == expected_cmd and verify_frame_crc(candidate):
                    del buf[:expected_len]
                    if candidate[3] == expected_seq:
                        return candidate
                    # 序号不匹配的陈旧帧：丢弃并继续等待当前帧
                    continue
                # 负载内恰好出现伪帧头 0xAA 0x55：右移 1 字节重新搜索
                del buf[0]

        raise TimeoutError(
            f"Baseboard timeout waiting for rsp=0x{expected_cmd:02X} seq={expected_seq} "
            f"(received {len(buf)}/{expected_len} bytes)"
        )

    def ping(self, retries: int = 2) -> PingInfo:
        """向底板发送 PING_INFO 查询固件版本、时钟、IMU 就绪态与通信计数。

        参数:
            retries: 握手超时/错帧时的最大重试次数。
        返回:
            解析后的 PingInfo 对象。
        """
        with self._lock:
            last_exc: Exception | None = None
            for _ in range(max(1, retries)):
                seq = self._next_seq()
                self._ser.reset_input_buffer()
                self._ser.write(pack_ping_frame(seq))
                try:
                    frame = self._read_exact_frame(PROTO_RSP_PING_INFO, seq, 28)
                    _, _, info = unpack_ping_rsp(frame)
                    return info
                except (TimeoutError, ValueError) as exc:
                    last_exc = exc
            assert last_exc is not None
            raise last_exc

    def set_armed(self, armed: bool) -> int:
        """请求底板切换解锁/上锁状态并返回底板确认后的状态位图。

        参数:
            armed: True=解锁允许力矩输出（触发 500 ms MCU 看门狗），False=立即上锁。
        返回:
            底板应答的 status_flags 位图。
        """
        with self._lock:
            seq = self._next_seq()
            self._ser.reset_input_buffer()
            self._ser.write(pack_arm_frame(seq, armed))
            frame = self._read_exact_frame(PROTO_RSP_ARM_ACK, seq, 8)
            _, sflags = unpack_arm_rsp(frame)
            return sflags

    def sync_exchange(
        self,
        commands: Sequence[ServoCommand],
        *,
        timeout_protect: bool = True,
    ) -> SyncState:
        """单帧批量下发多颗舵机指令，并原子收回本轮 IMU 采样与舵机反馈。

        参数:
            commands: 本周期下发的舵机指令序列（空列表时仅采样 IMU）。
            timeout_protect: 是否要求底板向舵机开启 1 s 硬件通信超时保护。
        返回:
            本周期完整的 SyncState 遥测快照。
        """
        with self._lock:
            seq = self._next_seq()
            pkt = pack_sync_frame(seq, commands, timeout_protect=timeout_protect)
            exp_len = expected_sync_rsp_len(len(commands))
            t0 = time.monotonic()
            written = self._ser.write(pkt)
            if written != len(pkt):
                raise IOError(f"Short UART write: {written}/{len(pkt)}")
            frame = self._read_exact_frame(PROTO_RSP_SYNC_STATE, seq, exp_len)
            t1 = time.monotonic()
            rseq, sflags, imu_hdr, feedbacks = unpack_sync_rsp(frame, len(commands))
            return SyncState(
                seq=rseq,
                status_flags=sflags,
                imu=imu_hdr,
                feedbacks=feedbacks,
                host_monotonic_s=0.5 * (t0 + t1),
                rtt_ms=(t1 - t0) * 1000.0,
            )

    def poll_servos(self, motor_ids: Sequence[int]) -> SyncState:
        """只读零力矩轮询指定舵机 ID 列表与板载 IMU（不产生任何力矩输出）。

        参数:
            motor_ids: 需要读取的舵机 ID 序列（可为空列表以仅读 IMU）。
        返回:
            包含 IMU 与各舵机状态的 SyncState。
        """
        cmds = [ServoCommand(motor_id=int(mid), mode=S288_MODE_STOP) for mid in motor_ids]
        return self.sync_exchange(cmds, timeout_protect=False)

    def safe_stop(self, motor_ids: Sequence[int]) -> None:
        """尽力执行安全停机：先请求底板上锁，再向目标舵机刷入零力矩 STOP 查询。

        参数:
            motor_ids: 需要刷新 STOP 态的舵机 ID 列表。
        """
        try:
            self.set_armed(False)
        except Exception:
            pass
        if motor_ids:
            try:
                self.poll_servos(motor_ids)
            except Exception:
                pass

    def close(self) -> None:
        """退出前自动尽力发送上锁命令并安全关闭串口句柄。"""
        with self._lock:
            try:
                self.set_armed(False)
            except Exception:
                pass
            if self._ser.is_open:
                self._ser.close()

    def __enter__(self) -> BaseboardClient:
        """进入上下文管理器返回客户端实例。"""
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        """退出上下文管理器时自动上锁并关闭串口。"""
        self.close()
