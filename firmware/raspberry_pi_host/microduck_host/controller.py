# =============================================================================
# @file    controller.py
# @brief   基于 CH32V203 底板的 >=50 Hz ONNX 闭环强化学习控制器（monitor/stand/walk）
# @author  white
# @date    2026-12-28
# @version v1.1.0
# =============================================================================
"""基于 MicroDuck V1 底板的确定性 >=50 Hz ONNX 闭环强化学习控制器。"""

from __future__ import annotations

import logging
import math
import signal
import time
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np

from .baseboard_client import BaseboardClient, SyncState
from .config import HostConfig, load_calibration
from .imu_estimator import BaseboardImuEstimator, ImuState
from .policy_runner import PolicyBank, PolicyRunner
from .protocol import S288_MODE_FOC, S288_MODE_STOP, ServoCommand, ServoFeedback

LOG = logging.getLogger("microduck.controller")

# 需要使用腿部高刚度 (leg_kp) 的 10 个下肢关节集合
LEG_JOINTS = frozenset(
    {
        "left_hip_yaw",
        "left_hip_roll",
        "left_hip_pitch",
        "left_knee",
        "left_ankle",
        "right_hip_yaw",
        "right_hip_roll",
        "right_hip_pitch",
        "right_knee",
        "right_ankle",
    }
)


@dataclass
class LoopStats:
    """一次控制会话结束后的通信延迟、推理耗时与达标频率统计摘要。"""

    ticks: int = 0
    elapsed_s: float = 0.0
    comm_errors: int = 0
    rtt_ms_min: float = 0.0
    rtt_ms_avg: float = 0.0
    rtt_ms_p95: float = 0.0
    rtt_ms_max: float = 0.0
    infer_ms_avg: float = 0.0
    infer_ms_max: float = 0.0
    achieved_hz: float = 0.0
    online_ids: Tuple[int, ...] = ()
    missing_ids: Tuple[int, ...] = ()


class MicroDuckRLController:
    """通过 CH32V203 底板统一读写舵机与板载 IMU 的 50+ Hz ONNX 闭环控制器。"""

    def __init__(
        self,
        cfg: HostConfig,
        *,
        model_name: str | None = None,
        kp_override: float | None = None,
        leg_kp_override: float | None = None,
        kd_override: float | None = None,
    ) -> None:
        """加载 ONNX 模型、14 轴标定、策略步进器与 Mahony IMU 姿态解算器。

        参数:
            cfg: 由 load_host_config() 读取的 HostConfig。
            model_name: 指定策略键名，None 时使用 cfg.control.default_model。
            kp_override: 覆盖上身关节刚度 Kp (N·m/rad)。
            leg_kp_override: 覆盖腿部关节刚度 leg_kp (N·m/rad)。
            kd_override: 覆盖全部关节阻尼 Kd (N·m·s/rad)。
        """
        self.cfg = cfg
        self.model_name = model_name or cfg.control.default_model
        self.kp = cfg.control.kp_output_nm_per_rad if kp_override is None else float(kp_override)
        self.leg_kp = cfg.control.leg_kp_output_nm_per_rad if leg_kp_override is None else float(leg_kp_override)
        self.kd = cfg.control.kd_output_nm_s_per_rad if kd_override is None else float(kd_override)

        self.bank = PolicyBank(cfg.paths.deployment_dir, models_to_load=[self.model_name])
        self.cal_ordered, self.cal_by_id = load_calibration(cfg.paths.calibration_file, self.bank.joint_names)
        self.policy_motor_ids: List[int] = [m.motor_id for m in self.cal_ordered]

        cal_min = np.array([m.min_rad for m in self.cal_ordered], dtype=np.float64)
        cal_max = np.array([m.max_rad for m in self.cal_ordered], dtype=np.float64)
        self.runner = PolicyRunner(
            self.bank,
            self.model_name,
            cal_min=cal_min,
            cal_max=cal_max,
            use_v8_stability=cfg.control.use_v8_stability,
            max_step_rad=cfg.control.max_step_rad,
        )
        self.imu_est = BaseboardImuEstimator(
            body_from_sensor=cfg.imu.body_from_sensor,
            gyro_bias_rad_s=cfg.imu.gyro_bias_rad_s,
            fusion_gain=cfg.imu.fusion_gain,
        )
        self._stop_requested = False

    def request_stop(self) -> None:
        """设置柔和退出标志（由 SIGINT/SIGTERM 信号回调或外部代码调用）。"""
        self._stop_requested = True

    def _decode_joints(
        self,
        state: SyncState,
        fallback_q: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, List[int], List[int]]:
        """将本周期底板回传的舵机反馈按策略顺序解码为模型关节角与角速度。

        参数:
            state: 当前周期 SyncState。
            fallback_q: monitor 模式下遇到掉线电机时的位置回退值。
        返回:
            四元组 (q[14], dq[14], online_ids, missing_ids)。
        """
        by_id = state.by_id()
        q = np.empty(len(self.cal_ordered), dtype=np.float64)
        dq = np.zeros(len(self.cal_ordered), dtype=np.float64)
        online: List[int] = []
        missing: List[int] = []
        for idx, mc in enumerate(self.cal_ordered):
            fb = by_id.get(mc.motor_id)
            if fb is not None and fb.valid:
                q[idx] = mc.model_angle(fb.output_abs_rad)
                dq[idx] = mc.model_velocity(fb.velocity_rad_s)
                online.append(mc.motor_id)
            else:
                q[idx] = fallback_q[idx]
                dq[idx] = 0.0
                missing.append(mc.motor_id)
        return q, dq, online, missing

    def _check_safety(self, state: SyncState, imu: ImuState, armed: bool) -> None:
        """校核机身倾角、舵机在线态、硬件故障/警告、电压、壳温与反馈力矩上限。"""
        safe = self.cfg.safety
        if armed:
            tilt_deg = math.degrees(math.acos(min(1.0, max(-1.0, -float(imu.gravity_body[2])))))
            if tilt_deg > safe.max_tilt_deg:
                raise RuntimeError(f"Safety stop: body tilt {tilt_deg:.1f} deg > {safe.max_tilt_deg:.1f} deg")

        for fb in state.feedbacks:
            if not fb.valid:
                if armed:
                    raise RuntimeError(f"Safety stop: motor ID {fb.motor_id} lost telemetry while armed")
                continue
            if fb.has_error:
                raise RuntimeError(f"Safety stop: motor ID {fb.motor_id} reported hardware error")
            if armed and fb.has_warning:
                raise RuntimeError(f"Safety stop: motor ID {fb.motor_id} warning code={fb.warning_code}")
            if not (safe.min_voltage_v <= fb.voltage_v <= safe.max_voltage_v):
                raise RuntimeError(f"Safety stop: motor ID {fb.motor_id} voltage {fb.voltage_v:.1f}V out of range")
            if fb.case_temp_c > safe.max_case_temp_c:
                raise RuntimeError(f"Safety stop: motor ID {fb.motor_id} case temp {fb.case_temp_c}C > {safe.max_case_temp_c}C")
            if armed and abs(fb.torque_nm) > safe.max_feedback_torque_nm:
                raise RuntimeError(
                    f"Safety stop: motor ID {fb.motor_id} torque {fb.torque_nm:.3f}Nm > {safe.max_feedback_torque_nm:.3f}Nm"
                )

    def _build_servo_commands(
        self,
        armed: bool,
        target_q: np.ndarray,
        last_feedback: Dict[int, ServoFeedback],
        gain_scale: float,
    ) -> List[ServoCommand]:
        """根据策略目标角与缓升比例构造下发给 14 颗 S288 的位置/PD 指令列表。

        参数:
            armed: False 时仅下发零力矩 STOP 查询；True 时下发 FOC 闭环指令。
            target_q: 14 维期望模型关节角 (rad)。
            last_feedback: 上周期按 ID 索引的舵机反馈字典。
            gain_scale: 启动缓升比例 [0, 1]。
        返回:
            按策略顺序排列的 ServoCommand 列表。
        """
        cmds: List[ServoCommand] = []
        for idx, mc in enumerate(self.cal_ordered):
            if not armed:
                cmds.append(ServoCommand(motor_id=mc.motor_id, mode=S288_MODE_STOP))
                continue
            fb = last_feedback.get(mc.motor_id)
            if fb is None or not fb.valid:
                raise RuntimeError(f"Cannot command motor ID {mc.motor_id} without fresh feedback")
            rotor_pos = mc.rotor_command_target(float(target_q[idx]), fb.output_abs_rad, fb.rotor_equiv_rad)
            kp = (self.leg_kp if mc.joint in LEG_JOINTS else self.kp) * gain_scale
            kd = self.kd * gain_scale
            cmds.append(
                ServoCommand(
                    motor_id=mc.motor_id,
                    mode=S288_MODE_FOC,
                    torque_nm=0.0,
                    velocity_rad_s=0.0,
                    position_rad=rotor_pos,
                    kp_nm_per_rad=kp,
                    kd_nm_s_per_rad=kd,
                )
            )
        return cmds

    def run(
        self,
        *,
        mode: str = "monitor",
        arm: bool = False,
        allow_unverified_imu: bool = False,
        rate_hz: float | None = None,
        duration_s: float | None = None,
        command: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        log_interval_s: float = 1.0,
    ) -> LoopStats:
        """启动 50+ Hz 闭环控制循环，退出时无论正常或异常均执行安全上锁。

        参数:
            mode: 'monitor'（只读零力矩实机推理验证）、'stand'（缓升保持 HOME）、'walk'（ONNX 行走）。
            arm: 显式解锁使能（monitor 模式禁止传 True，stand/walk 模式必须为 True）。
            allow_unverified_imu: 是否跳过 imu.orientation_verified 门禁检查。
            rate_hz: 控制频率覆盖值 (Hz)，默认取配置值 50.0。
            duration_s: 运行时长上限 (s)，None 表示持续运行直至 Ctrl+C。
            command: walk 模式的速度指令 (vx, vy, wz)。
            log_interval_s: 终端遥测日志打印间隔 (s)。
        返回:
            本次运行的 LoopStats 性能统计。
        """
        if mode not in ("monitor", "stand", "walk"):
            raise ValueError(f"Unsupported mode '{mode}'; choose monitor, stand, or walk")
        if mode == "monitor" and arm:
            raise ValueError("Monitor mode is strictly read-only; do not pass --arm")
        if mode in ("stand", "walk") and not arm:
            raise ValueError(f"Mode '{mode}' requires explicit --arm flag for motor torque output")

        target_hz = float(rate_hz or self.cfg.control.rate_hz)
        if target_hz < 50.0:
            LOG.warning("Requested rate %.1f Hz is below 50 Hz RL requirement", target_hz)
        period_s = 1.0 / target_hz

        self._stop_requested = False
        prev_sigint = signal.getsignal(signal.SIGINT)
        prev_sigterm = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGINT, lambda *_: self.request_stop())
        signal.signal(signal.SIGTERM, lambda *_: self.request_stop())

        stats = LoopStats()
        rtts: List[float] = []
        infers: List[float] = []

        try:
            with BaseboardClient(
                self.cfg.serial.port, self.cfg.serial.baudrate, self.cfg.serial.timeout_s
            ) as client:
                ping = client.ping()
                LOG.info(
                    "Baseboard connected: fw=v%d.%d clk=%.1fMHz IMU=0x%02X (ready=%s, hse=%s)",
                    ping.fw_major,
                    ping.fw_minor,
                    ping.clock_hz / 1e6,
                    ping.imu_whoami,
                    ping.imu_ready,
                    ping.hse_ok,
                )
                if not ping.imu_ready:
                    raise RuntimeError("Baseboard ICM-42670-P IMU is not ready")
                if not ping.hse_ok:
                    raise RuntimeError("Baseboard 144 MHz HSE clock is not locked")

                # 先确保上锁态并全扫 14 颗策略舵机与初始 IMU 状态
                client.set_armed(False)
                init_state = client.poll_servos(self.policy_motor_ids)
                q0, _dq0, online, missing = self._decode_joints(init_state, self.runner.home)
                stats.online_ids = tuple(sorted(online))
                stats.missing_ids = tuple(sorted(missing))

                self.imu_est.reset()
                imu0 = self.imu_est.update(init_state.imu, fallback_dt_s=period_s)
                LOG.info(
                    "Initial scan: online=%d/14 %s | missing=%s | gravity=%s | T_imu=%.1fC",
                    len(online),
                    list(stats.online_ids),
                    list(stats.missing_ids),
                    np.round(imu0.gravity_body, 3).tolist(),
                    imu0.temp_c,
                )

                if arm:
                    if missing:
                        raise RuntimeError(
                            f"Refusing to arm: missing policy servo IDs {list(stats.missing_ids)}"
                        )
                    if not self.cfg.imu.orientation_verified and not allow_unverified_imu:
                        raise RuntimeError(
                            "Refusing to arm: IMU body_from_sensor not yet verified. "
                            "Run './run_duck.sh calibrate-imu --seconds 5' first (or pass --allow-unverified-imu)."
                        )
                    self._check_safety(init_state, imu0, armed=True)

                # monitor 模式仅轮询在线舵机以防缺失舵机拖慢周期；上力模式保证 14 颗全在线
                active_ids = self.policy_motor_ids if arm else (online if online else self.policy_motor_ids)
                self.runner.reset(q0)

                if arm:
                    sflags = client.set_armed(True)
                    LOG.warning("BASEBOARD ARMED (status=0x%02X) | mode=%s | model=%s", sflags, mode, self.model_name)

                last_fb_map = init_state.by_id()
                next_cmds = [ServoCommand(motor_id=mid, mode=S288_MODE_STOP) for mid in active_ids]

                t_loop_start = time.monotonic()
                t_last_log = t_loop_start
                next_tick = t_loop_start
                consec_err = 0

                try:
                    while not self._stop_requested:
                        now = time.monotonic()
                        elapsed = now - t_loop_start
                        if duration_s is not None and elapsed >= duration_s:
                            break

                        try:
                            state = client.sync_exchange(
                                next_cmds,
                                timeout_protect=bool(arm and self.cfg.safety.enable_servo_timeout_flag),
                            )
                            consec_err = 0
                        except (TimeoutError, IOError, ValueError) as exc:
                            stats.comm_errors += 1
                            consec_err += 1
                            LOG.error(
                                "SYNC_EXCHANGE error (%d/%d): %s",
                                consec_err,
                                self.cfg.safety.max_consecutive_comm_errors,
                                exc,
                            )
                            if consec_err >= self.cfg.safety.max_consecutive_comm_errors:
                                raise RuntimeError("Aborting due to consecutive baseboard communication errors") from exc
                            continue

                        rtts.append(state.rtt_ms)
                        last_fb_map = state.by_id()
                        imu = self.imu_est.update(state.imu, fallback_dt_s=period_s)
                        q, dq, _, _ = self._decode_joints(state, self.runner.previous)

                        if arm:
                            self._check_safety(state, imu, armed=True)

                        t_inf0 = time.monotonic()
                        ramp = min(1.0, elapsed / max(self.cfg.control.ramp_in_s, 0.05))
                        if mode == "stand":
                            target_q = (1.0 - ramp) * q0 + ramp * self.runner.home
                            raw_q = self.runner.home
                        else:
                            cmd_vec = command if mode == "walk" else (0.0, 0.0, 0.0)
                            target_q, raw_q = self.runner.step(
                                imu.gravity_body,
                                imu.gyro_body,
                                q,
                                dq,
                                command=cmd_vec,
                                dt=period_s,
                                rise=ramp,
                            )
                        infers.append((time.monotonic() - t_inf0) * 1000.0)

                        if arm:
                            next_cmds = self._build_servo_commands(True, target_q, last_fb_map, gain_scale=ramp)
                        else:
                            next_cmds = [ServoCommand(motor_id=mid, mode=S288_MODE_STOP) for mid in active_ids]

                        stats.ticks += 1

                        if now - t_last_log >= log_interval_s:
                            t_last_log = now
                            cur_hz = stats.ticks / max(now - t_loop_start, 1e-6)
                            LOG.info(
                                "t=%5.1fs | %5.1f Hz | rtt=%4.2fms | infer=%4.2fms | "
                                "g=%s | pitch=%+5.1fdeg roll=%+5.1fdeg | q_err_max=%.3frad | target[0:4]=%s",
                                elapsed,
                                cur_hz,
                                state.rtt_ms,
                                infers[-1],
                                np.round(imu.gravity_body, 3).tolist(),
                                math.degrees(imu.pitch_rad),
                                math.degrees(imu.roll_rad),
                                float(np.max(np.abs(target_q - q))),
                                np.round(raw_q[:4], 3).tolist(),
                            )

                        next_tick += period_s
                        sleep_s = next_tick - time.monotonic()
                        if sleep_s > 0.0:
                            time.sleep(sleep_s)
                        elif sleep_s < -period_s:
                            next_tick = time.monotonic()
                finally:
                    client.safe_stop(active_ids)

                stats.elapsed_s = max(time.monotonic() - t_loop_start, 1e-6)
                if rtts:
                    s_rtts = sorted(rtts)
                    stats.rtt_ms_min = s_rtts[0]
                    stats.rtt_ms_avg = sum(s_rtts) / len(s_rtts)
                    stats.rtt_ms_p95 = s_rtts[max(0, int(len(s_rtts) * 0.95) - 1)]
                    stats.rtt_ms_max = s_rtts[-1]
                if infers:
                    stats.infer_ms_avg = sum(infers) / len(infers)
                    stats.infer_ms_max = max(infers)
                stats.achieved_hz = stats.ticks / stats.elapsed_s
                return stats
        finally:
            signal.signal(signal.SIGINT, prev_sigint)
            signal.signal(signal.SIGTERM, prev_sigterm)
