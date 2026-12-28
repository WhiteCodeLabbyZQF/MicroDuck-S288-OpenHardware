# =============================================================================
# @file    protocol.py
# @brief   树莓派与 CH32V203 底板 0xAA 0x55 二进制批量同步协议编解码与 S288 SI 单位换算
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""与底板 App/app_protocol.h 严格对齐的 0xAA 0x55 二进制批量同步协议编解码器。

所有多字节整型均为小端序；CRC16-CCITT (poly=0x1021, init=0xFFFF) 覆盖帧字节 [2 .. len-3]
（从 cmd 字段至 payload 末尾，不含 0xAA 0x55 与末尾 2B CRC）。
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import List, Sequence, Tuple

PROTO_SOF = b"\xAA\x55"

# 命令码 (Pi -> Baseboard)
PROTO_CMD_SYNC_EXCHANGE = 0x01
PROTO_CMD_SET_ARM = 0x02
PROTO_CMD_PING_INFO = 0x03

# 应答码 (Baseboard -> Pi)
PROTO_RSP_SYNC_STATE = 0x81
PROTO_RSP_ARM_ACK = 0x82
PROTO_RSP_PING_INFO = 0x83

# 帧标志与状态位
PROTO_CMD_FLAG_TIMEOUT = 0x01

PROTO_STATUS_ARMED = 0x01
PROTO_STATUS_IMU_READY = 0x02
PROTO_STATUS_HSE_OK = 0x04

PROTO_FB_FLAG_VALID = 0x10
PROTO_FB_FLAG_ERROR = 0x20
PROTO_FB_FLAG_WARNING = 0x40

PROTO_MAX_SERVOS = 15

S288_MODE_STOP = 0
S288_MODE_FOC = 1

# 宇树 S288 精确减速比 (70070 / 243 ≈ 288.3539)
S288_RATIO = 70070.0 / 243.0
_TWO_PI = 2.0 * math.pi

# 预编译小端结构体，减少 50 Hz 控制循环下的 struct 解析开销
_HDR_STRUCT = struct.Struct("<BBBB")
_CRC_STRUCT = struct.Struct("<H")
_SERVO_CMD_STRUCT = struct.Struct("<BBhhihh")   # 14 字节下行命令项
_SERVO_FB_STRUCT = struct.Struct("<BBbBhhiH")   # 14 字节上行反馈项
_IMU_HDR_STRUCT = struct.Struct("<I7hH")        # 20 字节 IMU + 在线位图头
_PING_STRUCT = struct.Struct("<HBBIIII")        # 20 字节 PING 负载


def _build_crc16_table() -> Tuple[int, ...]:
    """预生成 256 项 CRC16-CCITT 查表，在树莓派上实现亚微秒级帧校验。"""
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF) if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
        table.append(crc)
    return tuple(table)


_CRC16_TABLE = _build_crc16_table()


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    """查表计算 CRC16-CCITT (poly=0x1021, init=0xFFFF)。

    参数:
        data: 待校验字节序列或切片视图。
    返回:
        16 位无符号校验码。
    """
    crc = 0xFFFF
    table = _CRC16_TABLE
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ table[((crc >> 8) ^ b) & 0xFF]
    return crc


@dataclass(frozen=True)
class ServoCommand:
    """单颗宇树 S288 舵机输出端 SI 国际单位命令。"""

    motor_id: int
    mode: int = S288_MODE_STOP
    torque_nm: float = 0.0
    velocity_rad_s: float = 0.0
    position_rad: float = 0.0
    kp_nm_per_rad: float = 0.0
    kd_nm_s_per_rad: float = 0.0

    def pack(self) -> bytes:
        """将输出端 SI 命令按 S288 减速比换算为转子侧定点并编码为 14 字节负载。

        返回:
            与 C 结构体 proto_servo_cmd_t 对齐的 14 字节二进制数据。
        """
        if not 0 <= self.motor_id < PROTO_MAX_SERVOS:
            raise ValueError(f"Invalid motor_id {self.motor_id}; must be 0..14")
        if self.mode not in (S288_MODE_STOP, S288_MODE_FOC):
            raise ValueError(f"Invalid mode {self.mode}; must be 0 or 1")
        if self.kp_nm_per_rad < 0.0 or self.kd_nm_s_per_rad < 0.0:
            raise ValueError("kp and kd must be non-negative")

        # 输出端 SI -> 转子侧定点（力矩/刚度/阻尼按减速比或其平方缩减，位置/速度按减速比放大）
        torque_raw = round(self.torque_nm / S288_RATIO * 256000.0)
        speed_raw = round(self.velocity_rad_s * S288_RATIO * 2.56 / _TWO_PI)
        pos_raw = round(self.position_rad * S288_RATIO * 32768.0 / _TWO_PI)
        kp_raw = round(self.kp_nm_per_rad / (S288_RATIO * S288_RATIO) * 1280000.0)
        kd_raw = round(self.kd_nm_s_per_rad / (S288_RATIO * S288_RATIO) * 128000000.0)

        # 严格拒绝溢出而非静默截断，防止发错位置或增益导致飞车
        if not (-32768 <= torque_raw <= 32767):
            raise ValueError(f"torque_raw out of int16 range: {torque_raw}")
        if not (-32768 <= speed_raw <= 32767):
            raise ValueError(f"speed_raw out of int16 range: {speed_raw}")
        if not (-2147483648 <= pos_raw <= 2147483647):
            raise ValueError(f"pos_raw out of int32 range: {pos_raw}")
        if not (0 <= kp_raw <= 32767 and 0 <= kd_raw <= 32767):
            raise ValueError(f"kp_raw={kp_raw} or kd_raw={kd_raw} out of int16 range")

        return _SERVO_CMD_STRUCT.pack(
            self.motor_id,
            self.mode,
            torque_raw,
            speed_raw,
            pos_raw,
            kp_raw,
            kd_raw,
        )


@dataclass(frozen=True)
class ServoFeedback:
    """解码后的单颗 S288 舵机反馈（输出端 SI 单位 + 原始编码器计数）。"""

    motor_id: int
    valid: bool                # 本轮 CRC32 校验是否通过
    mode: int                  # 当前舵机运行模式 (0=Stop, 1=FOC)
    timeout_enabled: bool      # S288 反馈中的超时故障位 (0=正常, 1=已超时故障)
    has_error: bool            # 舵机是否上报硬件故障码
    has_warning: bool          # 舵机是否上报警告码
    warning_code: int          # 3-bit 警告码
    case_temp_c: int           # 壳体温度 (°C)
    voltage_v: float           # 舵机端电压 (V)
    torque_nm: float           # 输出端等效实测力矩 (N·m)
    velocity_rad_s: float      # 输出端等效角速度 (rad/s)
    rotor_equiv_rad: float     # 多圈转子折算输出端角度 (rad)
    output_abs_rad: float      # 13-bit 输出端绝对编码器角度 [0, 2pi)
    raw_rotor_position: int    # 原始 32 位转子编码器计数
    raw_output_position: int   # 原始 13 位输出端编码器计数 [0..8191]


@dataclass(frozen=True)
class RawImuHeader:
    """SYNC_STATE 帧内携带的 20 字节板载 ICM-42670-P 原始数据与在线掩码。"""

    timestamp_us: int
    ax_raw: int
    ay_raw: int
    az_raw: int
    gx_raw: int
    gy_raw: int
    gz_raw: int
    temp_raw: int
    online_mask: int


@dataclass(frozen=True)
class PingInfo:
    """PING_INFO 应答解析后的底板健康信息与统计计数。"""

    fw_major: int
    fw_minor: int
    imu_whoami: int
    status_flags: int
    clock_hz: int
    requests: int
    replies: int
    errors: int

    @property
    def armed(self) -> bool:
        """底板当前是否处于解锁状态。"""
        return bool(self.status_flags & PROTO_STATUS_ARMED)

    @property
    def imu_ready(self) -> bool:
        """板载 ICM-42670-P 是否就绪。"""
        return bool(self.status_flags & PROTO_STATUS_IMU_READY)

    @property
    def hse_ok(self) -> bool:
        """MCU 系统时钟是否锁定在 144 MHz 外部晶振。"""
        return bool(self.status_flags & PROTO_STATUS_HSE_OK)


def build_frame(cmd: int, seq: int, flags: int, count: int, payload: bytes = b"") -> bytes:
    """组装完整 0xAA 0x55 二进制帧（帧头 + 4B 协议头 + payload + 2B 小端 CRC16）。

    参数:
        cmd: 命令码或应答码。
        seq: 8 位滚动序号。
        flags: 标志字节。
        count: 舵机条目数。
        payload: 负载字节流。
    返回:
        完整可发送字节帧。
    """
    body = _HDR_STRUCT.pack(cmd & 0xFF, seq & 0xFF, flags & 0xFF, count & 0xFF) + payload
    return PROTO_SOF + body + _CRC_STRUCT.pack(crc16_ccitt(body))


def pack_ping_frame(seq: int) -> bytes:
    """构造 8 字节 PING_INFO 查询帧。"""
    return build_frame(PROTO_CMD_PING_INFO, seq, 0, 0)


def pack_arm_frame(seq: int, armed: bool) -> bytes:
    """构造 8 字节 SET_ARM 解锁/上锁命令帧。

    参数:
        seq: 8 位帧序号。
        armed: True 表示解锁使能，False 表示立即上锁。
    """
    return build_frame(PROTO_CMD_SET_ARM, seq, 1 if armed else 0, 0)


def pack_sync_frame(
    seq: int,
    commands: Sequence[ServoCommand],
    *,
    timeout_protect: bool = True,
) -> bytes:
    """将多颗舵机命令打包为单帧 SYNC_EXCHANGE 批量同步请求。

    参数:
        seq: 8 位帧序号。
        commands: 最多 15 颗舵机的 ServoCommand 序列。
        timeout_protect: True 时置位 PROTO_CMD_FLAG_TIMEOUT，开启 S288 硬件 1 s 超时保护。
    返回:
        完整 SYNC_EXCHANGE 请求帧字节流。
    """
    if len(commands) > PROTO_MAX_SERVOS:
        raise ValueError(f"Too many servos ({len(commands)} > {PROTO_MAX_SERVOS})")
    payload = b"".join(cmd.pack() for cmd in commands)
    flags = PROTO_CMD_FLAG_TIMEOUT if timeout_protect else 0
    return build_frame(PROTO_CMD_SYNC_EXCHANGE, seq, flags, len(commands), payload)


def expected_sync_rsp_len(servo_count: int) -> int:
    """计算包含 servo_count 颗舵机反馈的 SYNC_STATE 应答帧精确字节长度。"""
    return 6 + _IMU_HDR_STRUCT.size + servo_count * _SERVO_FB_STRUCT.size + 2


def verify_frame_crc(frame: bytes) -> bool:
    """校验帧长度、0xAA 0x55 起始字节以及末尾小端 CRC16-CCITT。

    参数:
        frame: 完整候选字节帧。
    返回:
        合法返回 True，否则返回 False。
    """
    if len(frame) < 8 or frame[:2] != PROTO_SOF:
        return False
    got = _CRC_STRUCT.unpack_from(frame, len(frame) - 2)[0]
    return crc16_ccitt(memoryview(frame)[2:-2]) == got


def unpack_ping_rsp(frame: bytes) -> Tuple[int, int, PingInfo]:
    """解包 28 字节 PING_INFO 应答帧，返回 (seq, status_flags, PingInfo)。"""
    if len(frame) != 28 or not verify_frame_crc(frame):
        raise ValueError("Invalid PING response frame or CRC")
    rsp_cmd, seq, sflags, _ = _HDR_STRUCT.unpack_from(frame, 2)
    if rsp_cmd != PROTO_RSP_PING_INFO:
        raise ValueError(f"Unexpected PING rsp cmd 0x{rsp_cmd:02X}")
    fw_ver, whoami, pflags, clk, reqs, reps, errs = _PING_STRUCT.unpack_from(frame, 6)
    return seq, sflags, PingInfo(
        fw_major=(fw_ver >> 8) & 0xFF,
        fw_minor=fw_ver & 0xFF,
        imu_whoami=whoami,
        status_flags=pflags,
        clock_hz=clk,
        requests=reqs,
        replies=reps,
        errors=errs,
    )


def unpack_arm_rsp(frame: bytes) -> Tuple[int, int]:
    """解包 8 字节 ARM_ACK 应答帧，返回 (seq, status_flags)。"""
    if len(frame) != 8 or not verify_frame_crc(frame):
        raise ValueError("Invalid ARM response frame or CRC")
    rsp_cmd, seq, sflags, _ = _HDR_STRUCT.unpack_from(frame, 2)
    if rsp_cmd != PROTO_RSP_ARM_ACK:
        raise ValueError(f"Unexpected ARM rsp cmd 0x{rsp_cmd:02X}")
    return seq, sflags


def unpack_sync_rsp(
    frame: bytes,
    expected_count: int,
) -> Tuple[int, int, RawImuHeader, List[ServoFeedback]]:
    """解包 SYNC_STATE 批量同步应答帧，将定点数还原为输出端 SI 单位。

    参数:
        frame: 完整应答字节帧。
        expected_count: 期望包含的舵机反馈数量。
    返回:
        四元组 (seq, status_flags, RawImuHeader, list[ServoFeedback])。
    """
    exp_len = expected_sync_rsp_len(expected_count)
    if len(frame) != exp_len or not verify_frame_crc(frame):
        raise ValueError(f"Invalid SYNC response frame (len={len(frame)} expected={exp_len})")
    rsp_cmd, seq, sflags, count = _HDR_STRUCT.unpack_from(frame, 2)
    if rsp_cmd != PROTO_RSP_SYNC_STATE or count != expected_count:
        raise ValueError(f"Unexpected SYNC header cmd=0x{rsp_cmd:02X} count={count}")

    ts_us, ax, ay, az, gx, gy, gz, temp_raw, online_mask = _IMU_HDR_STRUCT.unpack_from(frame, 6)
    imu_hdr = RawImuHeader(ts_us, ax, ay, az, gx, gy, gz, temp_raw, online_mask)

    feedbacks: List[ServoFeedback] = []
    off = 6 + _IMU_HDR_STRUCT.size
    for _ in range(count):
        sid, st, ctemp, vraw, trq, spd, pos, opw = _SERVO_FB_STRUCT.unpack_from(frame, off)
        off += _SERVO_FB_STRUCT.size
        out_raw = opw & 0x1FFF
        feedbacks.append(
            ServoFeedback(
                motor_id=sid,
                valid=bool(st & PROTO_FB_FLAG_VALID),
                mode=st & 0x07,
                timeout_enabled=bool(st & 0x08),
                has_error=bool(st & PROTO_FB_FLAG_ERROR),
                has_warning=bool(st & PROTO_FB_FLAG_WARNING),
                warning_code=(opw >> 13) & 0x07,
                case_temp_c=ctemp,
                voltage_v=vraw * 0.5,
                torque_nm=trq / 256000.0 * S288_RATIO,
                velocity_rad_s=spd / 2.56 * _TWO_PI / S288_RATIO,
                rotor_equiv_rad=pos / 32768.0 * _TWO_PI / S288_RATIO,
                output_abs_rad=out_raw / 8192.0 * _TWO_PI,
                raw_rotor_position=pos,
                raw_output_position=out_raw,
            )
        )
    return seq, sflags, imu_hdr, feedbacks
