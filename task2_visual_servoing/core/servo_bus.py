"""SO-101 舵机位置控制，负责 LeRobot 角度与 tick 换算、写入护栏和抓取负载核验。"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Iterator
from itertools import product
from pathlib import Path
import sys
import time

import numpy as np

from .kinematics import Bounds, JOINTS, MOTORS, SO101Kinematics
from .wsl_serial import restore_wsl_port


class MotionCanceled(RuntimeError):
    """观测或操作员守卫请求取消当前运动或闭爪。"""


class PlungeSafetyStop(MotionCanceled):
    """测得下探几何越界，不允许按普通视觉丢帧回到跟踪。"""


_FF_DIRECTION_DEADBAND_DEG = .25
SMOOTH_TRACKING_LIMIT_DEG = 8.0
SMOOTH_FEEDBACK_LIMIT_DEG = SMOOTH_TRACKING_LIMIT_DEG
SMOOTH_RELATIVE_LIMIT_DEG = 9.0
PRELOAD_GOAL_TOL_DEG = 3.5
PLUNGE_PAUSE_Z_MM = 3.5  # 下探途中相对上一参考点的双向暂停线
PLUNGE_Z_TOL_MM = 3.0  # 终点微调与闭爪前验收
# 仅精细下探：小残差下连续三次微补均未改变五轴读数，才允许提前进入停稳确认。
PLUNGE_NO_RESPONSE_TRIMS = 3
PLUNGE_TRIM_XY_MM = 1.5
PLUNGE_TRIM_Z_MM = 2.25
PLUNGE_TRIM_JOINT_DEG = 0.50
PLUNGE_RELEASE_STEP_DEG = (0.16, 0.10)  # F2 卸载、F3 反向跟随时各自的名义步长
STREAM_FEEDBACK_LIMIT_DEG = 4.5
PLUNGE_PRELOAD_TOL_DEG = STREAM_FEEDBACK_LIMIT_DEG + 0.5
PLUNGE_PRELOAD_HEADROOM_DEG = 0.85
PLUNGE_SAT_HYSTERESIS_DEG = 0.25
PLUNGE_SAT_RELEASE_LAG_DEG = 0.15
ARM_STEP_CEILING_DEG = 0.85
_GRAVITY_FF_REF_NM = (0.445, 0.352)
# 致命错误或取消后的软急停：先降低五轴舵机加速度再冻结，避免载重臂被硬刹车而抖动。
EMERGENCY_BRAKE_ACCELERATION = 12
# 跨步预紧续接：上一次稳定指令与实测相差不得超过该值才复用，否则按实测重新起步。
PRELOAD_ACTUAL_TOL_DEG = 1.5
# 舵机健康遥测的单帧毛刺保护：越限后立即同电机复读一次，两次均越限才视为真实故障。
MAX_SERVO_TEMP_C = 55
MAX_ARM_LOAD = 550


def minimum_jerk_samples(start: np.ndarray, target: np.ndarray, limits: np.ndarray, *,
                         via: tuple[np.ndarray, ...] = (),
                         extra_arm_delta: np.ndarray | None = None) -> Iterator[np.ndarray]:
    """为分段直线路径按 Minimum-Jerk 时间律生成设定点，遵守各轴单步上限。

    起点、终点、可选途经点和步长统一使用前五轴 deg、夹爪开度百分比。
    extra_arm_delta 可传入叠加在同 S 曲线进度上的前五轴前馈增量，防止峰值步长被截断。
    可在开度后追加同步插值的指令角及其步长，使物理参考与前馈指令共用同一进度。
    """
    path = np.vstack((start, *via, target))
    spans = np.diff(path, axis=0)
    # 独立调用插值器也须遵守五轴步长上限，夹爪开度仍按百分比单独限步。
    limits = np.asarray(limits, dtype=float).copy()
    limits[:5] = np.minimum(limits[:5], ARM_STEP_CEILING_DEG)
    # 按每段在各轴限速下所需的时间分配进度，短段无需等待最长段的时长。
    lengths = np.max(abs(spans) / limits, axis=1)
    ends = np.cumsum(lengths)
    effective_total = float(ends[-1])
    if extra_arm_delta is not None:
        ff = np.asarray(extra_arm_delta, dtype=float)
        if effective_total <= 1e-12:
            effective_total = max(effective_total, float(np.max(abs(ff) / limits[:5])))
        else:
            for span, length in zip(spans, lengths, strict=True):
                if length <= 1e-12:
                    continue
                combined = span[:5] * (ends[-1] / length) + ff
                effective_total = max(effective_total, float(np.max(abs(combined) / limits[:5])))
    steps = max(1, int(np.ceil(1.875 * effective_total)))
    for index in range(1, steps + 1):
        if index == steps:
            yield path[-1].copy()
            return
        u = index / steps
        if ends[-1] <= 1e-12:
            yield path[-1].copy()
            continue
        progress = u ** 3 * (10 + u * (-15 + 6 * u)) * ends[-1]
        segment = int(np.searchsorted(ends, progress, side="right"))
        remaining = (ends[segment] - progress) / lengths[segment]
        yield path[segment + 1] - remaining * spans[segment]


def load_magnitude(raw_load: int) -> int:
    """把 LeRobot 有符号读数或 STS3215 原始符号位编码转为负载幅值。"""
    if raw_load < 0:
        return -raw_load
    return raw_load & 0x3FF


class _PlungeFeedback:
    """M2.1 张爪下探。物理路径从实测起步，上次指令只用于预紧和连续限步。"""

    def __init__(self, kin: SO101Kinematics, xy_mm: np.ndarray, limit_mm: float,
                 start: np.ndarray, sent: np.ndarray, correction_limit: float | np.ndarray,
                 *, pos_limit: float | np.ndarray | None = None, follow_xy_path: bool = False):
        self.kin = kin
        self.follow_xy_path = follow_xy_path
        self.xy = np.asarray(xy_mm, dtype=float)
        if (self.xy.shape != (2,) or not np.isfinite(self.xy).all()
                or not np.isfinite(limit_mm) or limit_mm <= 0):
            raise ValueError("Expected finite plunge XY and positive alignment limit")
        self.limit_mm = limit_mm
        neg = np.broadcast_to(np.asarray(correction_limit, dtype=float), (5,)).copy()
        pos = neg.copy() if pos_limit is None else np.broadcast_to(np.asarray(pos_limit, dtype=float), (5,)).copy()
        if not (np.isfinite(neg).all() and np.isfinite(pos).all() and np.all(neg >= 0.) and np.all(pos >= 0.)):
            raise ValueError("Plunge preload limits must be finite and non-negative")
        self.neg_limit = neg
        self.pos_limit = pos
        self.limit_deg = float(np.max(np.maximum(neg, pos)))
        self.bias = np.clip(sent - start, -self.neg_limit, self.pos_limit)
        self.pause_since = None
        self.saturated = False

    def check_xy(self, tcp: np.ndarray) -> float:
        error = float(np.linalg.norm(self.xy - tcp[:2]))
        if not error <= self.limit_mm:
            raise PlungeSafetyStop(f"Plunge TCP XY error {error:.3f} mm (limit {self.limit_mm:g})")
        return error

    def update(self, previous: np.ndarray, actual: np.ndarray, now: float) -> tuple[bool, np.ndarray, float, float]:
        """返回暂停标记、五轴补偿（deg）、横偏和相对上一参考点的有符号高度差（mm）。"""
        _, tcp, _, jacobian, tilt_rad, _ = self.kin.task_geometry(actual)
        error = self.check_xy(tcp)
        lag = previous - actual
        ref = self.kin.forward_tcp(previous)[:3, 3]
        lag_z = tcp[2] - ref[2]
        # 让位段按路径逐步对中，不能把有意的横移当成瞬时跟随误差而停在起点。
        # check_xy 始终按最终锁定位置检查绝对横偏。
        delta_xy = (ref[:2] if self.follow_xy_path else self.xy) - tcp[:2]
        tracking_error = float(np.linalg.norm(delta_xy)) if self.follow_xy_path else error
        jac = jacobian * (1000. * np.pi / 180.)

        # 肩轴上抬预紧已触顶（或本拍即将触顶）且仍落后时，去掉肩轴列，
        # 由剩余四轴在任务空间同时纠正 XY 与高度，避免与原始关节角滞后判据死锁；
        # 退出饱和加迟滞带宽，避免 1–2 tick 编码器抖动反复切换模式和跳变补偿。
        enter_sat = bool(
            lag[1] < 0. and (self.bias[1] <= -self.neg_limit[1] + 1e-9
                             or lag[1] + self.bias[1] <= -self.neg_limit[1] + 1e-9)
        )
        stay_sat = bool(
            self.saturated
            and lag[1] < -PLUNGE_SAT_RELEASE_LAG_DEG
            and (self.bias[1] <= -self.neg_limit[1] + PLUNGE_SAT_HYSTERESIS_DEG
                 or lag[1] + self.bias[1] <= -self.neg_limit[1] + PLUNGE_SAT_HYSTERESIS_DEG)
        )
        saturated = enter_sat or stay_sat
        shoulder_corr = 0.
        if not saturated:
            delta = np.r_[delta_xy, -lag_z if lag_z < 0. else 0.]
            correction = jac.T @ np.linalg.solve(jac @ jac.T + .5**2 * np.eye(3), delta)
            if lag[1] < 0. and lag[1] + self.bias[1] + .5 * correction[1] <= -self.neg_limit[1] + 1e-9:
                saturated = True
                shoulder_corr = float(correction[1])
        self.saturated = saturated
        if saturated:
            jac_sat = jac.copy()
            jac_sat[:, 1] = 0.
            delta = np.r_[delta_xy, -lag_z]
            correction = jac_sat.T @ np.linalg.solve(jac_sat @ jac_sat.T + .5**2 * np.eye(3), delta)
            prev_tilt_rad = self.kin.tilt_and_jacobian(previous)[0]
            tilt_err_deg = abs(float(np.rad2deg(tilt_rad - prev_tilt_rad)))
            # 肩轴饱和由肘腕代偿高度时，用俯角容差替代 J2-J4 原始关节滞后，J1/J5 仍严守 2°。
            joint_pause = (abs(lag[0]) >= 2. or abs(lag[4]) >= 2.
                           or tilt_err_deg >= self.kin.tilt_tol_deg)
        else:
            joint_pause = float(np.max(abs(lag))) >= 2.

        # 实测偏高和偏低都要停在上个路径点纠偏，不能让手臂在提前下沉时继续下探。
        pause = tracking_error >= .6 * self.limit_mm or abs(lag_z) >= PLUNGE_PAUSE_Z_MM or joint_pause
        if not pause:
            self.pause_since = None
        elif self.pause_since is None:
            self.pause_since = now
        elif now - self.pause_since >= 1.:
            raise RuntimeError("Plunge feedback failed to recover within 1 s")

        if saturated:
            # 代偿轴按相对实测位置的物理预紧限幅，防止肘轴既要代偿高度又要扛重力时提前削顶；
            # 肩轴保持在向上饱和侧避免来回抖动，若肘轴也同向饱和则停止其余轴单边积分。
            low = -lag - self.neg_limit
            high = -lag + self.pos_limit
            low[1], high[1] = -self.neg_limit[1], self.pos_limit[1]
            elbow_sat = ((self.bias[2] <= low[2] + 1e-9 and correction[2] < 0.)
                         or (self.bias[2] >= high[2] - 1e-9 and correction[2] > 0.))
            if elbow_sat:
                increment = np.zeros(5, dtype=float)
                correction = np.zeros(5, dtype=float)
            else:
                increment = np.clip(.08 * correction, -.1, .1)
            increment[1] = np.clip(.08 * lag[1] + .15 * shoulder_corr, -.1, 0.)
            self.bias = np.clip(self.bias + increment, low, high)
            compensation = np.clip(self.bias + .5 * correction, low, high)
            compensation[1] = np.clip(min(compensation[1], -lag[1] - self.neg_limit[1]),
                                      -self.neg_limit[1], self.pos_limit[1])
        else:
            # 提前下沉（lag_z < 0）时并入雅可比上抬修正，更快突破肩轴静摩擦并防高度掉深。
            increment = np.clip(.08 * lag + (.15 * correction if lag_z < 0. else 0.), -.1, .1)
            # 停在参考点上方时，仅加快卸掉妨碍下行的肩/肘上抬预紧。反向轴仍按原路径跟随。
            if lag_z >= PLUNGE_PAUSE_Z_MM and tracking_error < .6 * self.limit_mm and not joint_pause:
                for axis in (1, 2):
                    if lag[axis] > 0. and jac[2, axis] < 0.:
                        # 仅加速到目标与实测相等，越过实测后的正向纠偏仍走原积分。
                        remaining = -(lag[axis] + self.bias[axis] + .5 * correction[axis])
                        # 肩肘都落后于下行参考时，4° 上抬预紧按 0.1°/拍卸载
                        # 会耗尽整段暂停时间。肩轴可在实测上方按细分步长卸载。
                        if axis == 1 and lag[2] >= 0.:
                            release = min(PLUNGE_RELEASE_STEP_DEG[0], .2 * lag[axis], remaining)
                        else:
                            release = min(.1, .15 * lag[axis], remaining)
                        increment[axis] = max(increment[axis], release)
            self.bias = np.clip(self.bias + increment, -self.neg_limit, self.pos_limit)
            compensation = np.clip(self.bias + .5 * correction, -self.neg_limit, self.pos_limit)
        return bool(pause), compensation, error, float(lag_z)


class SO101ServoBus:
    """执行状态机的关节指令，核对校准、实际反馈、量化路径及舵机健康状态。"""

    def __init__(self, cfg: dict, kin: SO101Kinematics, *,
                 motion_logger: Callable[[dict], None] | None = None, sync_health: bool = False):
        self.cfg = cfg
        self.kin = kin
        self._motion_logger = motion_logger
        self._sync_health = sync_health
        self._port_lock = None
        self._pose_listener: Callable[[float, np.ndarray], None] | None = None
        self.robot = None
        self._last_sent_q: np.ndarray | None = None
        self._last_sent_gripper: float | None = None
        # (最后发送的五轴指令, 稳定时五轴实测)，仅供相邻运动续接重力预紧；任何冻结或流式写入都会清空。
        self._last_settled_goal: tuple[np.ndarray, np.ndarray] | None = None
        self._last_settled_tol_deg: float = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds: tuple[np.ndarray, np.ndarray] | None = None
        self._configured_acceleration: int | None = None
        self._brake_applied = False
        self._freeze_confirmed = False

    @property
    def freeze_confirmed(self) -> bool:
        """本连接最近一次目标写入已完成故障冻结并通过回读。"""
        return self._freeze_confirmed

    def _write_goals(self, ticks: dict[str, int]) -> None:
        # 即使写入抛出通信错误，舵机也可能收到了新目标。须在调用总线前失效。
        self._freeze_confirmed = False
        self.bus.sync_write("Goal_Position", ticks, normalize=False)

    def _log_motion(self, event: str, **fields) -> None:
        if self._motion_logger is None:
            return
        try:
            record = {key: value.round(2).tolist() if isinstance(value, np.ndarray) else value
                      for key, value in fields.items()}
            self._motion_logger({"event": event, **record})
        except Exception:
            # 日志故障不得打断运动或冻结。
            self._motion_logger = None

    @property
    def bus(self):
        if self.robot is None:
            raise RuntimeError("Servo bus is disconnected")
        return self.robot.bus

    def connect(self) -> None:
        """连接配置指定的从臂串口并校验 EEPROM，失败时断开并保留力矩。"""
        if self.robot is not None:
            raise RuntimeError("Servo bus is already connected")
        port = str(self.cfg["port"])
        restored = restore_wsl_port(port)
        try:
            self._connect_once()
        except ConnectionError:
            # USB/IP 可能在握手时复位，udev 稍后才删除节点。仅在确认节点消失时恢复一次。
            if restored:
                raise
            time.sleep(.2)
            if not restore_wsl_port(port):
                raise
            self._connect_once()

    def _connect_once(self) -> None:
        """每次按当前真实设备重新加锁、握手和核对六轴校准，失败先释放连接。"""
        self._last_sent_q = None
        self._last_sent_gripper = None
        self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        self._brake_applied = False
        self._freeze_confirmed = False
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

        try:
            if sys.platform == "linux":
                # WSL 多进程即使都只读也会抢走对方的串口回包。按真实端口跨工作树互斥。
                import fcntl

                port = Path(self.cfg["port"]).resolve()
                directory = Path.home() / ".cache" / "kaola-winter"
                directory.mkdir(parents=True, exist_ok=True)
                self._port_lock = (directory / f"{port.name}.lock").open("a")
                try:
                    fcntl.flock(self._port_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise RuntimeError(f"Task 2 serial port busy: {port}") from error
            self.robot = SO101Follower(SO101FollowerConfig(
                port=self.cfg["port"], id=self.cfg["robot_id"], use_degrees=True,
                disable_torque_on_disconnect=False,
            ))
            if not self.robot.calibration:
                raise RuntimeError(f"LeRobot calibration missing at {self.robot.calibration_fpath}")
            # 直接连接底层总线，避免高层连接入口触发交互校准或改写配置。
            self.bus.connect()
            self.read_joint_bounds()
        except BaseException:
            self.disconnect()
            raise

    def disconnect(self, disable_torque: bool = False) -> None:
        """释放串口连接，保持当前舵机力矩设置。"""
        self._pose_listener = None
        if disable_torque:
            raise ValueError("M2.1 disconnect requires retained torque")
        try:
            if self.robot is not None and self.bus.is_connected:
                self.bus.disconnect(disable_torque=False)
        finally:
            self.robot = None
            if self._port_lock is not None:
                self._port_lock.close()
                self._port_lock = None
            self._last_sent_q = None
            self._last_sent_gripper = None
            self._last_settled_goal = None
            self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
            self._brake_applied = False
            self._freeze_confirmed = False

    def read_joint_bounds(self) -> Bounds:
        """核对六舵机的 EEPROM 与本地校准，返回前五轴有效角度下、上限（deg）。

        ID、零位偏置和 tick 行程须一致。角度行程与 URDF、项目限位及 F5 线缆范围取交集。
        """
        saved = self.bus.calibration
        live = self.bus.read_calibration()
        if set(saved) != set(MOTORS) or set(live) != set(MOTORS):
            raise ValueError("Complete EEPROM and local calibration required for six motors")
        limits = []
        for motor in MOTORS:
            actual, local = live[motor], saved[motor]
            spec = self.bus.motors[motor]
            max_tick = self.bus.model_resolution_table[spec.model] - 1
            if (actual.id != spec.id or actual.id != local.id
                    or actual.homing_offset != local.homing_offset
                    or (actual.range_min, actual.range_max) != (local.range_min, local.range_max)
                    or not 0 <= actual.range_min < actual.range_max <= max_tick):
                raise ValueError(f"{motor} EEPROM calibration does not match the local robot")
            if motor in JOINTS:
                if spec.norm_mode.value != "degrees":
                    raise ValueError(f"{motor} is not in LeRobot degrees mode")
                # LeRobot 的 degrees 模式以行程中点为零，故硬件界限为半行程对应的角度。
                half_range = (actual.range_max - actual.range_min) * 0.5 * 360.0 / max_tick
                limits.append((-half_range, half_range))
        return self.kin.joint_bounds(tuple(np.asarray(limits).T))

    def _check_ticks(self, ticks: dict[str, int]) -> None:
        """核对原始位置 tick 是否落在对应舵机的校准行程。"""
        for name, value in ticks.items():
            spec = self.bus.calibration[name]
            if not spec.range_min <= value <= spec.range_max:
                raise ValueError(f"{name} raw position is outside the calibrated tick range")

    def _decode(self, ticks: dict[str, int]) -> np.ndarray:
        """按电机顺序解码 tick，手臂输出 deg，夹爪输出开度百分比。"""
        ids = {name: self.bus.motors[name].id for name in MOTORS}
        result = self.bus._normalize({ids[name]: value for name, value in ticks.items()})
        return np.asarray([result[ids[name]] for name in MOTORS if name in ticks], dtype=float)

    def open_gripper_percent(self) -> float:
        """把标定张爪位置 open_tick 转为总线接口使用的开度百分比。"""
        ticks = {"gripper": int(self.cfg["gripper_ticks"]["open_tick"])}
        self._check_ticks(ticks)
        return float(self._decode(ticks)[0])

    def set_pose_listener(self, listener: Callable[[float, np.ndarray], None] | None) -> None:
        """订阅每次同步读回的五轴角度（deg）和读数中点时刻（单调时钟 s）。"""
        self._pose_listener = listener

    def motor_snapshot(self) -> tuple[np.ndarray, dict[str, int]]:
        """同步读取并验证六轴位置，返回解码反馈和原始 tick 字典。"""
        before = time.monotonic()
        ticks = self.bus.sync_read("Present_Position", normalize=False)
        after = time.monotonic()
        self._check_ticks(ticks)
        if set(ticks) != set(MOTORS):
            raise RuntimeError("Incomplete six-motor position readback")
        decoded = self._decode(ticks)
        listener = self._pose_listener
        if listener is not None:
            try:
                listener(0.5 * (before + after), decoded[:5].copy())
            except Exception:
                # 视觉订阅失败由取流端按位姿过期处理，不能打断运动或异常冻结。
                pass
        return decoded, ticks

    def check_servo_health(self) -> None:
        """检查状态码、温度（°C）和臂轴负载幅值，超限即报错。

        主循环每隔 0.75 s 触发巡检。前五轴的过载阈值独立于夹爪持物阈值。
        """
        # 主入口按寄存器同步读齐六轴。缺反馈或通信失败直接上抛，异常仍逐轴复读。
        groups = {}
        if self._sync_health:
            for register in ("Status", "Present_Temperature", "Present_Load"):
                group = self.bus.sync_read(register, normalize=False)
                if set(group) != set(MOTORS):
                    raise RuntimeError(f"Incomplete six-motor {register} readback")
                groups[register] = group

        def first(register, motor):
            return groups[register][motor] if groups else self.bus.read(register, motor, normalize=False)

        for motor in MOTORS:
            status = first("Status", motor)
            if status != 0:
                # STS3215 半双工串口偶发单字节错位，立即复读一次；仅连续两次异常才算真实故障。
                status = self.bus.read("Status", motor, normalize=False)
            temp = first("Present_Temperature", motor)
            if temp >= MAX_SERVO_TEMP_C:
                temp = self.bus.read("Present_Temperature", motor, normalize=False)
            if status != 0 or temp >= MAX_SERVO_TEMP_C:
                raise RuntimeError(f"{motor} reports status {status}, temperature {temp}°C")
            load = load_magnitude(first("Present_Load", motor))
            if motor in JOINTS and load >= MAX_ARM_LOAD:
                load = load_magnitude(self.bus.read("Present_Load", motor, normalize=False))
                if load >= MAX_ARM_LOAD:
                    raise RuntimeError(f"{motor} load {load} exceeds the arm limit")

    def _gripper_preload_valid(self, ticks: dict[str, int], *, raise_on_comm_error: bool = False) -> bool:
        """同时确认力矩、持物窗口、负载和闭合方向的目标。"""
        try:
            powered = self.bus.read("Torque_Enable", "gripper", normalize=False)
            present = ticks["gripper"]
            goal = int(self.bus.read("Goal_Position", "gripper", normalize=False))
            load = load_magnitude(int(self.bus.read("Present_Load", "gripper", normalize=False)))
            self._check_ticks({"gripper": goal})
        except OSError:
            if raise_on_comm_error:
                raise
            return False
        except (ValueError, RuntimeError, KeyError, TypeError):
            return False
        cfg = self.cfg["gripper_ticks"]
        low, high = cfg["holding_tick_range"]
        return (powered == 1 and low <= present <= high and load >= cfg["min_holding_load"]
                and cfg["close_goal_tick"]-12 <= goal <= present)

    @staticmethod
    def _check_goal_readback(expected: dict[str, int], readback: dict[str, int], context: str) -> None:
        for motor, target in expected.items():
            value = readback.get(motor)
            if value is None or int(value) != target:
                raise RuntimeError(
                    f"{context} Goal_Position readback mismatch on {motor}: expected {target}, got {value}")

    def resume_open_pose(self, start: np.ndarray, bounds: Bounds, *,
                         step_guard: Callable[[np.ndarray, np.ndarray], None]) -> tuple[np.ndarray, Callable[[], None]]:
        """低位空爪仅续接已上力矩且静稳的位置指令。返回原五轴目标（deg）与首写前复核回调。"""
        self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        self.check_servo_health()
        if any(self.bus.read("Torque_Enable", m, normalize=False) != 1
               or self.bus.read("Operating_Mode", m, normalize=False) != 0 for m in MOTORS):
            raise RuntimeError("Low startup requires six powered position-mode servos. Raise the empty arm first.")
        if any(not 10 <= self.bus.read("Acceleration", m, normalize=False) <= self.cfg["motion"]["acceleration"]
               for m in JOINTS):
            raise RuntimeError("Unexpected servo acceleration for low startup")
        grip = self.cfg["gripper_ticks"]
        if self.bus.read("Torque_Limit", "gripper", normalize=False) != grip["close_torque_limit"]:
            raise RuntimeError("Unexpected gripper torque limit for low startup")
        goals = self.bus.sync_read("Goal_Position", normalize=False)
        if set(goals) != set(MOTORS) or abs(goals["gripper"] - grip["open_tick"]) > 10:
            raise RuntimeError("Low startup requires a complete open-gripper goal")
        self._check_ticks(goals)
        prior = self._decode(goals)[:5]
        self.kin.check_step_safety(start, prior, bounds=bounds, max_step_deg=self.cfg["motion"]["fine_step_deg"])
        step_guard(start, prior)

        def verify() -> np.ndarray:
            pose, ticks = self.motor_snapshot()
            self._check_goal_readback(goals, self.bus.sync_read("Goal_Position", normalize=False), "Low startup")
            if (np.max(abs(pose[:5] - start)) > .1 or abs(ticks["gripper"] - grip["open_tick"]) > 10
                    or abs(ticks["gripper"] - goals["gripper"]) > 3):
                raise RuntimeError("Unstable low startup pose or gripper")
            self.kin.check_step_safety(pose[:5], prior, bounds=bounds, max_step_deg=self.cfg["motion"]["fine_step_deg"])
            step_guard(pose[:5], prior)
            return pose[:5]

        # 在首写前再核对一次，覆盖规划、预检与量化耗时。
        def before_write() -> None:
            verify()

        for _ in range(5):
            time.sleep(.04)
            pose = verify()
        self._last_settled_goal = (prior.copy(), pose.copy())
        return prior, before_write

    def configure_servo_mode(self, acceleration: int = 25, *, preserve_gripper_goal: bool = False,
                             check_cartesian_safety: bool = True) -> None:
        """在当前位置安全、健康和力矩状态核验通过后设置位置模式。

        acceleration 为舵机寄存器值。先写当前位置 tick 作目标，再启用未上力矩的轴。
        当 check_cartesian_safety=False（仅用于无限制初始化复位）时，跳过工作区与桌面净空
        笛卡尔校验，但仍强制保留舵机健康、校准 tick 范围、混态力矩检查、防漂移与回读校验。
        """
        if not 10 <= acceleration <= 100:
            raise ValueError("Servo acceleration must be in [10, 100]")
        current, ticks = self.motor_snapshot()
        if check_cartesian_safety:
            self.kin.check_step_safety(current[:5], current[:5])
        self.check_servo_health()
        powered = {m: bool(self.bus.read("Torque_Enable", m, normalize=False)) for m in MOTORS}
        if any(powered[m] for m in JOINTS) and not all(powered[m] for m in JOINTS):
            raise RuntimeError("Mixed arm torque state. Support the arm and check the motors.")
        mode = {m: self.bus.read("Operating_Mode", m, normalize=False) for m in MOTORS}
        if any(powered[m] and mode[m] != 0 for m in MOTORS):
            raise RuntimeError("Cannot set position mode while a motor is powered in another mode")
        if preserve_gripper_goal and not self._gripper_preload_valid(ticks):
            raise RuntimeError("Gripper goal and feedback do not confirm a closing preload")
        motors = JOINTS if preserve_gripper_goal else MOTORS
        for motor in motors:
            if not powered[motor]:
                # 未上力矩的轴同步写入 Task 1 验证过的 STS3215 延迟、PID 与夹爪保护参数，已上力矩轴绝不卸力改 EPROM。
                self.bus.write("Return_Delay_Time", motor, 0)
                if getattr(self.bus, "protocol_version", None) == 0:
                    self.bus.write("Maximum_Acceleration", motor, acceleration)
                if mode[motor] != 0:
                    self.bus.write("Operating_Mode", motor, 0)
                self.bus.write("P_Coefficient", motor, 16)
                self.bus.write("I_Coefficient", motor, 0)
                self.bus.write("D_Coefficient", motor, 32)
                if motor == "gripper":
                    for register, value in (
                        ("Max_Torque_Limit", 500),
                        ("Protection_Current", 250),
                        ("Overload_Torque", 25),
                    ):
                        self.bus.write(register, motor, value)
            elif mode[motor] != 0:
                self.bus.write("Operating_Mode", motor, 0)
            self.bus.write("Acceleration", motor, acceleration)
        self._configured_acceleration = int(acceleration)
        self._brake_applied = False
        self.bus.write("Torque_Limit", "gripper", self.cfg["gripper_ticks"]["close_torque_limit"])
        latest, latest_ticks = self.motor_snapshot()
        if check_cartesian_safety:
            self.kin.check_step_safety(latest[:5], latest[:5])
        max_drift = self.cfg["motion"]["fast_step_deg"]
        max_gripper_drift = self.cfg["motion"]["gripper_step"]
        if (float(np.max(abs(latest[:5] - current[:5]))) > max_drift
                or (not preserve_gripper_goal and abs(latest[-1] - current[-1]) > max_gripper_drift)
                or (preserve_gripper_goal and not self._gripper_preload_valid(latest_ticks))):
            raise RuntimeError("Arm or gripper position drifted excessively during servo initialization")
        # 以读回位置作为第一条指令，避免刚上力矩便追向遗留目标。
        expected = {m: latest_ticks[m] for m in motors}
        self._write_goals(expected)
        goal_readback = self.bus.sync_read("Goal_Position", normalize=False)
        self._check_goal_readback(expected, goal_readback, "Startup")
        drift_error = "Arm or gripper drifted after startup Goal_Position write before torque enable"
        try:
            confirm_pose, confirm_ticks = self.motor_snapshot()
            if check_cartesian_safety:
                self.kin.check_step_safety(confirm_pose[:5], confirm_pose[:5])
        except ValueError as err:
            raise RuntimeError(drift_error) from err
        if (float(np.max(abs(confirm_pose[:5] - latest[:5]))) > max_drift
                or float(np.max(abs(confirm_pose[:5] - current[:5]))) > max_drift
                or (not preserve_gripper_goal and (
                    abs(confirm_pose[-1] - latest[-1]) > max_gripper_drift
                    or abs(confirm_pose[-1] - current[-1]) > max_gripper_drift))
                or (preserve_gripper_goal and not self._gripper_preload_valid(confirm_ticks))):
            raise RuntimeError(drift_error)

        enabled_axes = [m for m in MOTORS if powered[m]]
        failed_motor: str | None = None
        try:
            for motor in motors:
                if not powered[motor]:
                    # 上力矩前逐轴复核当前位置，避免前序轴使能期间待使能轴发生漂移。
                    live_tick = int(self.bus.read("Present_Position", motor, normalize=False))
                    self._check_ticks({motor: live_tick})
                    live_val = float(self._decode({motor: live_tick})[0])
                    ref_val = float(self._decode({motor: expected[motor]})[0])
                    limit = max_drift if motor in JOINTS else max_gripper_drift
                    if abs(live_val - ref_val) > limit:
                        raise RuntimeError(f"{motor} drifted by {abs(live_val - ref_val):.2f} before torque enable")
                    failed_motor = motor
                    self.bus.write("Torque_Enable", motor, 1)
                    failed_motor = None
                    enabled_axes.append(motor)
        except BaseException as err:
            uncertain: list[str] = []
            if failed_motor is not None:
                try:
                    if bool(self.bus.read("Torque_Enable", failed_motor, normalize=False)):
                        enabled_axes.append(failed_motor)
                except BaseException:
                    uncertain.append(failed_motor)
            if not enabled_axes and not uncertain:
                raise
            hold_note = ""
            try:
                # 仅访问确认有力矩的轴，保留持物夹爪的闭合预载。
                hold_ticks = {m: int(self.bus.read("Present_Position", m, normalize=False))
                              for m in dict.fromkeys(enabled_axes)
                              if not (preserve_gripper_goal and m == "gripper")}
                if hold_ticks:
                    self._check_ticks(hold_ticks)
                    self._write_goals(hold_ticks)
                    hold_readback = {m: self.bus.read("Goal_Position", m, normalize=False) for m in hold_ticks}
                    self._check_goal_readback(hold_ticks, hold_readback, "Partial torque-enable hold")
                if preserve_gripper_goal:
                    gripper_tick = int(self.bus.read("Present_Position", "gripper", normalize=False))
                    if not self._gripper_preload_valid({"gripper": gripper_tick}, raise_on_comm_error=True):
                        raise RuntimeError("Gripper preload could not be verified")
            except BaseException as hold_error:
                hold_note = f" Hold verification failed: {hold_error!r}."
            uncertain_note = f" Potentially energized axis (status unknown): {uncertain}." if uncertain else ""
            failure = RuntimeError(
                f"Partial servo torque-enable failure on {motor}; "
                f"retained powered axes: {sorted(set(enabled_axes))}.{uncertain_note}{hold_note} "
                f"Support the arm manually before power-off.")
            if hold_note:
                failure.add_note(hold_note.strip())
            raise failure from err

    def _quantized_goal(self, q_deg: np.ndarray, gripper: float | None, actual_q: np.ndarray,
                        bounds: Bounds, reference_q: np.ndarray, max_step: float,
                        max_feedback_step: float, *,
                        step_guard: Callable[[np.ndarray, np.ndarray], None] | None = None,
                        gripper_limits: tuple[float, float] | None = None,
                        goal_bounds: Bounds | None = None,
                        nearest_only: bool = False,
                        ) -> tuple[np.ndarray, dict]:
        """在相邻 tick 候选中选出最接近期望的安全组合，返回解码角度和写入 tick。"""
        goal = np.asarray(q_deg, dtype=float)
        self.kin.check_step_safety(reference_q, goal, bounds=bounds, max_step_deg=max_step)
        idx = int(np.argmax(abs(goal - actual_q)))
        if abs(goal[idx] - actual_q[idx]) > max_feedback_step + 1e-8:
            raise ValueError(f"Goal differs from feedback by more than {max_feedback_step:g}° on "
                             f"{JOINTS[idx]} (actual={actual_q[idx]:.2f}°, goal={goal[idx]:.2f}°)")
        ids = {name: self.bus.motors[name].id for name in MOTORS}
        values = dict(zip(JOINTS, goal, strict=True))
        if gripper is not None:
            if not 0 <= gripper <= 100:
                raise ValueError("Gripper opening must be in [0, 100]")
            values["gripper"] = gripper
        encoded = self.bus._unnormalize({ids[name]: float(value) for name, value in values.items()})
        ticks = {name: encoded[ids[name]] for name in values}
        if gripper is not None:
            spec = self.bus.calibration["gripper"]
            base = ticks["gripper"]
            adjacent = [tick for tick in (base, base + 1) if spec.range_min <= tick <= spec.range_max]
            if gripper_limits is not None:
                low, high = gripper_limits
                adjacent = [tick for tick in adjacent if low-1e-8 <= self._decode({"gripper": tick})[0] <= high+1e-8]
            if not adjacent:
                raise ValueError("No calibrated gripper tick inside the opening step")
            ticks["gripper"] = min(adjacent, key=lambda tick: abs(self._decode({"gripper": tick})[0] - gripper))
        encoded_actual = self.bus._unnormalize(
            {ids[name]: float(angle) for name, angle in zip(JOINTS, actual_q, strict=True)})
        encoded_previous = self.bus._unnormalize(
            {ids[name]: float(angle) for name, angle in zip(JOINTS, reference_q, strict=True)})
        # LeRobot 会截断浮点结果。亚 tick 步长下，即使反馈滞后也要能保持上一指令。
        goal_low, goal_high = bounds if goal_bounds is None else goal_bounds
        choices = []
        for index, name in enumerate(JOINTS):
            tick = ticks[name]
            spec = self.bus.calibration[name]

            def nearest_tick(base: int, angle: float) -> int:
                adjacent = (max(spec.range_min, min(spec.range_max, t)) for t in (base, base + 1))
                return min(adjacent, key=lambda t: abs(self._decode({name: t})[0] - angle))

            actual_tick = nearest_tick(encoded_actual[ids[name]], actual_q[index])
            prev_tick = nearest_tick(encoded_previous[ids[name]], reference_q[index])
            options = []
            for candidate in dict.fromkeys((tick, tick + 1, prev_tick, actual_tick)):
                if spec.range_min <= candidate <= spec.range_max:
                    angle = self._decode({name: candidate})[0]
                    if (goal_low[index] <= angle <= goal_high[index]
                            and abs(angle - reference_q[index]) <= max_step + 1e-8
                            and abs(angle - actual_q[index]) <= max_feedback_step + 1e-8):
                        options.append((candidate, angle, (angle - goal[index]) ** 2))
            if nearest_only and options:
                options = [min(options, key=lambda option: option[2])]
            choices.append(options)
        empty_details = []
        for index, name in enumerate(JOINTS):
            if choices[index]:
                continue
            ref_a = float(reference_q[index])
            act_a = float(actual_q[index])
            goal_a = float(goal[index])
            empty_details.append(
                f"{name}(actual={act_a:.2f}, ref={ref_a:.2f}, goal={goal_a:.2f}, "
                f"bounds=[{goal_low[index]:.2f},{goal_high[index]:.2f}], "
                f"max_step={max_step:.2f}, fb_limit={max_feedback_step:.2f})")
        if empty_details:
            raise ValueError("No adjacent tick goal satisfies pose and step limits: "
                             + "; ".join(empty_details))
        first_guard_error: str | None = None
        for combination in sorted(product(*choices), key=lambda row: sum(v[2] for v in row)):
            decoded = np.array([v[1] for v in combination])
            try:
                self.kin.check_step_safety(actual_q, decoded, bounds=bounds, max_step_deg=max_feedback_step)
                if step_guard is not None:
                    step_guard(actual_q, decoded)
            except ValueError as err:
                if first_guard_error is None:
                    first_guard_error = (f"{err} (actual={np.round(actual_q, 2).tolist()}, "
                                         f"decoded={np.round(decoded, 2).tolist()})")
                continue
            ticks.update({name: v[0] for name, v in zip(JOINTS, combination, strict=True)})
            self._check_ticks(ticks)
            return decoded, ticks
        detail = f": {first_guard_error}" if first_guard_error else ""
        raise ValueError(f"No adjacent tick goal satisfies pose and step limits{detail}")

    def _quantized_joint_goal_unrestricted(
        self,
        q_deg: np.ndarray,
        actual_q: np.ndarray,
        reference_q: np.ndarray,
        low: np.ndarray,
        high: np.ndarray,
        *,
        max_step: float,
        max_feedback_step: float,
    ) -> tuple[np.ndarray, dict[str, int]]:
        """无笛卡尔工作区/桌高拦截的五轴量化选 tick，仅保留关节包围盒、步长与校准行程约束。"""
        goal = np.asarray(q_deg, dtype=float)
        if goal.shape != (5,) or not np.isfinite(goal).all():
            raise ValueError("Expected five finite joint angles")
        if np.any(goal < low - 1e-6) or np.any(goal > high + 1e-6):
            raise ValueError("Init goal exceeds allowed joint recovery envelope")
        if float(np.max(abs(goal - reference_q))) > max_step + 1e-8:
            raise ValueError(f"Init joint step exceeds {max_step:.3f}°")
        idx = int(np.argmax(abs(goal - actual_q)))
        if abs(goal[idx] - actual_q[idx]) > max_feedback_step + 1e-8:
            raise ValueError(
                f"Init goal differs from feedback by more than {max_feedback_step:g}° on "
                f"{JOINTS[idx]} (actual={actual_q[idx]:.2f}°, goal={goal[idx]:.2f}°)"
            )
        ids = {name: self.bus.motors[name].id for name in JOINTS}
        encoded = self.bus._unnormalize({ids[name]: float(val) for name, val in zip(JOINTS, goal, strict=True)})
        encoded_actual = self.bus._unnormalize(
            {ids[name]: float(val) for name, val in zip(JOINTS, actual_q, strict=True)})
        encoded_prev = self.bus._unnormalize(
            {ids[name]: float(val) for name, val in zip(JOINTS, reference_q, strict=True)})
        decoded = np.empty(5, dtype=float)
        ticks: dict[str, int] = {}
        for index, name in enumerate(JOINTS):
            spec = self.bus.calibration[name]

            def nearest_tick(base: int, angle: float) -> int:
                adjacent = (max(spec.range_min, min(spec.range_max, t)) for t in (base, base + 1))
                return min(adjacent, key=lambda t: abs(self._decode({name: t})[0] - angle))

            base_t = encoded[ids[name]]
            actual_t = nearest_tick(encoded_actual[ids[name]], actual_q[index])
            prev_t = nearest_tick(encoded_prev[ids[name]], reference_q[index])
            best: tuple[float, int, float] | None = None
            for cand in dict.fromkeys((base_t, base_t + 1, prev_t, actual_t)):
                if spec.range_min <= cand <= spec.range_max:
                    ang = float(self._decode({name: cand})[0])
                    if (low[index] - 1e-6 <= ang <= high[index] + 1e-6
                            and abs(ang - reference_q[index]) <= max_step + 1e-8
                            and abs(ang - actual_q[index]) <= max_feedback_step + 1e-8):
                        err = (ang - goal[index]) ** 2
                        if best is None or err < best[0]:
                            best = (err, cand, ang)
            if best is None:
                raise ValueError(f"No calibrated tick satisfies init step limit on {name}")
            ticks[name] = best[1]
            decoded[index] = best[2]
        self._check_ticks(ticks)
        return decoded, ticks

    def open_gripper_smoothly(
        self,
        bounds: Bounds,
        *,
        check_cancel: Callable[[], bool] | None = None,
        label: str = "Init open gripper",
    ) -> dict[str, int | bool]:
        """原地平滑张开夹爪至配置 open_tick，不改写前五轴目标，不做空爪/工作区拦截。"""
        open_tick = int(self.cfg["gripper_ticks"]["open_tick"])
        self._check_ticks({"gripper": open_tick})
        try:
            if check_cancel is not None and check_cancel():
                raise MotionCanceled("Guard canceled gripper open")
            self._restore_acceleration()
            _, ticks = self.motor_snapshot()
            start_tick = int(ticks["gripper"])
            cal = self.bus.calibration["gripper"]
            step = int((cal.range_max - cal.range_min) * self.cfg["motion"]["gripper_step"] / 100.0)
            step = min(16, max(1, step))
            self.bus.write("Torque_Limit", "gripper", int(self.cfg["gripper_ticks"]["close_torque_limit"]))
            moved = abs(start_tick - open_tick) > 10
            self._log_motion("init_gripper_start", label=label, start_tick=start_tick,
                             target_tick=open_tick, moved=moved)
            command = start_tick
            tick = start_tick
            settle_frames = 0
            deadline = time.monotonic() + 3.5
            while time.monotonic() < deadline:
                stamp = time.monotonic()
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled gripper open")
                if command != open_tick:
                    command += int(np.clip(open_tick - command, -step, step))
                    self._check_ticks({"gripper": command})
                    self._write_goals({"gripper": command})
                elif start_tick != open_tick and settle_frames == 0:
                    self._write_goals({"gripper": open_tick})
                _, live_ticks = self.motor_snapshot()
                tick = int(live_ticks["gripper"])
                if command == open_tick and abs(tick - open_tick) <= 15:
                    settle_frames += 1
                    if settle_frames >= 2:
                        self._log_motion("init_gripper_done", label=label, start_tick=start_tick,
                                         end_tick=tick, target_tick=open_tick, moved=moved)
                        return {
                            "moved": moved,
                            "start_tick": start_tick,
                            "end_tick": tick,
                            "target_tick": open_tick,
                        }
                else:
                    settle_frames = 0
                time.sleep(max(0.0, 0.025 - (time.monotonic() - stamp)))
            raise RuntimeError(
                f"{label} failed to reach open_tick={open_tick} within timeout (actual={tick})"
            )
        except BaseException as error:
            self._freeze_after_error(bounds, error, preserve_gripper_goal=False)
            raise

    def move_joints_unrestricted(
        self,
        q_target_deg: np.ndarray,
        bounds: Bounds,
        *,
        check_cancel: Callable[[], bool] | None = None,
        label: str = "Init move",
        max_step_deg: float | None = None,
    ) -> dict[str, object]:
        """解除桌面净空与工作区拦截的慢速平滑五轴复位，仅保留关节限位、步长限速与堵转跟踪保护。"""
        target_q = np.asarray(q_target_deg, dtype=float)
        if target_q.shape != (5,) or not np.isfinite(target_q).all():
            raise ValueError("Expected five finite target joint angles")
        if np.any(target_q < bounds[0] - 1e-8) or np.any(target_q > bounds[1] + 1e-8):
            raise ValueError("Init target joint angle exceeds effective bounds")
        self._last_sent_q = self._last_sent_gripper = self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        motion = self.cfg["motion"]
        quantization = max(360.0 / (self.bus.model_resolution_table[self.bus.motors[m].model] - 1)
                           for m in JOINTS)
        step_cap = float(motion["fine_step_deg"])
        if max_step_deg is not None:
            if not np.isfinite(max_step_deg) or max_step_deg <= quantization:
                raise ValueError("max_step_deg must be finite and larger than one encoder tick")
            step_cap = min(step_cap, float(max_step_deg))
        dt = 1.0 / float(motion["control_hz"])
        tol = float(motion["fine_settle_deg"])
        correction_limit = float(motion["gravity_feedforward_limit_deg"])
        try:
            if check_cancel is not None and check_cancel():
                raise MotionCanceled("Guard canceled unrestricted init move")
            self._restore_acceleration()
            start, _ = self.motor_snapshot()
            start_q = start[:5].copy()
            if float(np.max(abs(start_q - target_q))) <= tol:
                self._log_motion("init_move_done", label=label, actual=start, target=target_q, moved=False)
                return {"moved": False, "actual_deg": start_q.tolist()}
            # 允许起点略超软限位时单调收敛回 bounds 内的目标，绝不向更外侧扩展。
            lo = np.minimum(bounds[0], start_q)
            hi = np.maximum(bounds[1], start_q)
            samples = list(minimum_jerk_samples(start_q, target_q, np.full(5, step_cap - quantization)))
            self._log_motion("smooth_start", label=label, actual=start, origin=start,
                             target=np.r_[target_q, start[-1]], ff=np.zeros(5), steps=len(samples))
            sent = start_q.copy()
            for step_idx, sample in enumerate(samples, 1):
                tick_start = time.monotonic()
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled unrestricted init move")
                actual, _ = self.motor_snapshot()
                diff = actual[:5] - sent
                worst = int(np.argmax(abs(diff)))
                if abs(diff[worst]) > SMOOTH_TRACKING_LIMIT_DEG:
                    raise RuntimeError(
                        f"{label} feedback diverged on {JOINTS[worst]} "
                        f"(error={diff[worst]:+.2f}°, limit={SMOOTH_TRACKING_LIMIT_DEG:g}°)"
                    )
                goal = np.clip(sample, lo, hi)
                decoded, ticks = self._quantized_joint_goal_unrestricted(
                    goal, actual[:5], sent, lo, hi,
                    max_step=step_cap, max_feedback_step=SMOOTH_FEEDBACK_LIMIT_DEG,
                )
                self._write_goals(ticks)
                sent = decoded
                self._log_motion("smooth_moving", label=label, step=step_idx,
                                 tick_ms=round((time.monotonic() - tick_start) * 1000.0, 2),
                                 actual=actual, intended=goal, sent=sent)
                time.sleep(max(0.0, dt - (time.monotonic() - tick_start)))

            # 到位稳定与温和重力静差微调。
            settle_frames = 0
            stable_frames = 0
            trim_steps = 0
            prev_actual: np.ndarray | None = None
            trim_cooldown_until = 0.0
            trim_low = np.maximum(bounds[0], target_q - correction_limit)
            trim_high = np.minimum(bounds[1], target_q + correction_limit)
            deadline = time.monotonic() + 3.5
            actual, _ = self.motor_snapshot()
            while time.monotonic() < deadline:
                tick_start = time.monotonic()
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled unrestricted init settling")
                actual, _ = self.motor_snapshot()
                diff = actual[:5] - sent
                worst = int(np.argmax(abs(diff)))
                if abs(diff[worst]) > SMOOTH_TRACKING_LIMIT_DEG:
                    raise RuntimeError(
                        f"{label} feedback diverged during settling on {JOINTS[worst]} "
                        f"(error={diff[worst]:+.2f}°, limit={SMOOTH_TRACKING_LIMIT_DEG:g}°)"
                    )
                self._log_motion("smooth_settling", label=label, actual=actual, sent=sent, trim_steps=trim_steps)
                err = target_q - actual[:5]
                max_err = float(np.max(abs(err)))
                stable = prev_actual is not None and float(np.max(abs(actual[:5] - prev_actual))) <= 0.20
                prev_actual = actual[:5].copy()
                if max_err <= tol:
                    settle_frames += 1
                    if settle_frames >= int(motion["precise_settle_frames"]):
                        self._last_settled_goal = (sent.copy(), actual[:5].copy())
                        self._log_motion("smooth_done", label=label, actual=actual, sent=sent, trim_steps=trim_steps)
                        return {"moved": True, "actual_deg": actual[:5].tolist()}
                else:
                    settle_frames = 0
                now = time.monotonic()
                if now < trim_cooldown_until or not stable:
                    stable_frames = 0
                else:
                    stable_frames += 1
                if stable_frames >= 3 and trim_steps < 8 and max_err > 0.30:
                    delta = np.where(abs(err) > 0.30, np.clip(0.55 * err, -0.35, 0.35), 0.0)
                    cand = np.clip(sent + delta, trim_low, trim_high)
                    if float(np.max(abs(cand - sent))) > 1e-4:
                        decoded, ticks = self._quantized_joint_goal_unrestricted(
                            cand, actual[:5], sent,
                            trim_low, trim_high,
                            max_step=step_cap, max_feedback_step=SMOOTH_FEEDBACK_LIMIT_DEG,
                        )
                        if not np.allclose(decoded, sent, atol=1e-4):
                            self._write_goals(ticks)
                            sent = decoded
                            trim_steps += 1
                            stable_frames = 0
                            trim_cooldown_until = now + 0.12
                time.sleep(max(0.0, dt - (time.monotonic() - tick_start)))
            actual, _ = self.motor_snapshot()
            max_err = float(np.max(abs(target_q - actual[:5])))
            if max_err <= tol:
                self._last_settled_goal = (sent.copy(), actual[:5].copy())
                self._log_motion("smooth_done", label=label, actual=actual, sent=sent, trim_steps=trim_steps)
                return {"moved": True, "actual_deg": actual[:5].tolist()}
            raise RuntimeError(f"{label} did not settle within {tol:g}° (max_err={max_err:.2f}°)")
        except BaseException as error:
            self._freeze_after_error(bounds, error, preserve_gripper_goal=False)
            raise

    def _gravity_goal(self, target: np.ndarray, z_dir: str | None, limit_deg: float, *,
                      start: np.ndarray | None = None) -> np.ndarray:
        """根据 F2/F3 各自的方向选取重力补偿（deg），其余轴沿用 z_dir。"""
        if z_dir is None:
            return target
        ff_table = self.cfg["gravity_feedforward_ticks"]
        if z_dir in ("hold", "retreat"):
            if "up" not in ff_table or "down" not in ff_table:
                return target
            q_model = np.asarray(target, dtype=float) * self.kin.sign + self.kin.offset
            tau = self.kin.gravity_torques_nm(q_model)
            scales = np.clip(np.asarray(tau[1:3]) / _GRAVITY_FF_REF_NM, 0., 1.)
            ticks = np.zeros(len(target), dtype=float)
            for idx, scale in enumerate(scales, 1):
                ticks[idx] = 0.5 * (float(ff_table["up"][idx]) + float(ff_table["down"][idx])) * scale
            if not np.any(ticks):
                return target
            return target - np.clip(ticks * 360 / 4095, -limit_deg, limit_deg)
        directional = start is not None and "up" in ff_table and "down" in ff_table
        if z_dir == "auto":
            if not directional:
                return target
            q_model = np.asarray(target, dtype=float) * self.kin.sign + self.kin.offset
            tau = self.kin.gravity_torques_nm(q_model)
            scales = np.clip(np.asarray(tau[1:3]) / _GRAVITY_FF_REF_NM, 0., 1.)
            ticks = np.zeros(len(target), dtype=float)
        else:
            ff = ff_table.get(z_dir)
            if ff is None:
                return target
            ticks = np.asarray(ff, dtype=float).copy()
            scales = (1., 1.)
        if directional:
            for idx, scale in enumerate(scales, 1):
                delta = float(target[idx] - start[idx])
                if delta < -_FF_DIRECTION_DEADBAND_DEG:
                    ticks[idx] = float(ff_table["up"][idx]) * scale
                elif delta > _FF_DIRECTION_DEADBAND_DEG:
                    ticks[idx] = float(ff_table["down"][idx]) * scale
        if not np.any(ticks):
            return target
        return target - np.clip(ticks * 360 / 4095, -limit_deg, limit_deg)

    def send_stream_goal(self, q_deg: np.ndarray, gripper_opening: float | None, bounds: Bounds,
                         actual_pose: np.ndarray | None = None, z_dir: str | None = None, *,
                         step_guard: Callable[[np.ndarray, np.ndarray], None] | None = None,
                         max_step_deg: float | None = None,
                         before_write_cancel: Callable[[], bool] | None = None,
                         preserve_gripper_goal: bool = False) -> np.ndarray:
        """将一帧伺服目标量化后同步写入，返回实际发出的五轴角度（deg）。

        可复用本周期反馈，前五轴为 deg，夹爪开度为百分比，None 时保持其目标。
        相邻指令按速度限步，实测反馈单独限制跟随偏差。写入前取消时按实测位置冻结。
        """
        settled = self._last_settled_goal
        self._restore_acceleration()
        requested_limit = self.kin.max_step_deg if max_step_deg is None else float(max_step_deg)
        limit = min(self.kin.max_step_deg, requested_limit)
        if not np.isfinite(requested_limit) or not np.isfinite(limit) or limit <= 0.:
            raise ValueError("Streaming step limit must be finite and positive")
        actual = self.motor_snapshot()[0] if actual_pose is None else np.asarray(actual_pose)
        grip_limits = None
        if gripper_opening is not None:
            if not np.isfinite(gripper_opening) or not 0 <= gripper_opening <= 100:
                raise ValueError("Gripper opening must be in [0, 100]")
            step = self.cfg["motion"]["gripper_step"]
            low, high = max(0., actual[-1]-step), min(100., actual[-1]+step)
            if self._last_sent_gripper is not None:
                low, high = max(low, self._last_sent_gripper-step), min(high, self._last_sent_gripper+step)
                if low > high:
                    raise ValueError("Measured and last-sent gripper streaming step limits do not overlap")
            grip_limits = (low, high)
            gripper_opening = float(np.clip(gripper_opening, low, high))
        measured = actual[:5]
        target = np.asarray(q_deg, dtype=float)
        feedback_limit = max(limit, STREAM_FEEDBACK_LIMIT_DEG)
        previous = self._last_sent_q
        if previous is None:
            # 流式首帧始终相对上次实际下发的目标限步，反馈漂移只影响安全区间。
            previous = measured if settled is None else settled[0]
        # 双参考交集同时约束指令跳变和舵机跟随偏差，尤其适用于目标突然反向时。
        low = np.maximum.reduce((bounds[0], measured - feedback_limit, previous - limit))
        high = np.minimum.reduce((bounds[1], measured + feedback_limit, previous + limit))
        if np.any(low > high):
            idx = int(np.argmax(low - high))
            diff = abs(measured[idx] - previous[idx])
            raise ValueError(f"Measured and last-sent streaming step limits do not overlap on {JOINTS[idx]} "
                             f"(|actual-prev|={diff:.2f}°, step_limit={limit:.2f}°, "
                             f"feedback_limit={feedback_limit:.2f}°)")
        self.kin.check_step_safety(measured, target, bounds=bounds, max_step_deg=feedback_limit)
        safe_target = np.clip(target, low, high)
        # 前馈只能在安全交集内生效，补偿后找不到合法 tick 时回退到原目标。
        ff_limit = (float(self.cfg["motion"]["gravity_feedforward_limit_deg"])
                    if z_dir in ("hold", "retreat") else 0.2)
        compensated = self._gravity_goal(target, z_dir, ff_limit)
        corrected = np.clip(compensated, low, high)
        hold_target = np.clip(measured, low, high)
        candidates = ((corrected, 0.5 * (corrected + safe_target), safe_target) if step_guard is None
                      else (corrected, safe_target, (safe_target + hold_target) * .5, hold_target))
        # 窄净空通道内可能没有贴近期望的 tick，依次尝试半步和实测保持位。
        # 回抬时肘轴的前馈可能使底心横移数毫米。先试不同承重比例的最近合法格点，
        # 避免全量补偿的邻点搜索直接选回实测角，丢掉本来可用的肩轴预紧。
        probes = []
        if z_dir == "retreat" and not np.array_equal(corrected, safe_target):
            for shoulder, elbow in ((1., 1.), (1., .5), (1., .25), (.5, .5), (1., 0.),
                                    (1., None), (.25, .25), (.5, 0.), (.25, 0.), (.125, 0.), (.0625, 0.)):
                probe = target.copy()
                probe[1] += (compensated[1] - target[1]) * shoulder
                if elbow is None:
                    probe[2] = measured[2]
                else:
                    probe[2] += (compensated[2] - target[2]) * elbow
                probes.append(np.clip(probe, low, high))
            candidates = candidates[1:]
        error = None
        previous_candidate = None
        for index, candidate in enumerate((*probes, *candidates)):
            if index != len(probes) and np.array_equal(candidate, previous_candidate):
                continue
            previous_candidate = candidate
            try:
                result, ticks = self._quantized_goal(candidate, gripper_opening, measured, bounds,
                                                     previous, limit, feedback_limit, step_guard=step_guard,
                                                     gripper_limits=grip_limits, nearest_only=index < len(probes))
                break
            except ValueError as failure:
                error = failure
        else:
            raise error
        if before_write_cancel is not None and before_write_cancel():
            error = MotionCanceled("Observation expired before stream Goal_Position write")
            self._freeze_after_error(bounds, error, preserve_gripper_goal=preserve_gripper_goal)
            raise error
        # 写入成功后才切换指令参考，发送失败的重试仍受上一条平滑指令约束。
        self._write_goals(ticks)
        self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        self._last_sent_q = result.copy()
        self._log_motion("stream", actual=measured, target=target, sent=result)
        if "gripper" in ticks:
            self._last_sent_gripper = float(self._decode({"gripper": ticks["gripper"]})[0])
        return result

    def move_smooth_to(self, q_target_deg: np.ndarray, gripper_opening: float | None, bounds: Bounds,
                       *, fine: bool = False, check_cancel: Callable[[], bool] | None = None,
                       before_write_cancel: Callable[[], bool] | None = None,
                       start_pose_valid: Callable[[np.ndarray], bool] | None = None,
                       feedback_guard: Callable[[np.ndarray], None] | None = None,
                       path_guard: Callable[[np.ndarray, np.ndarray], None] | None = None,
                       z_dir: str | None = None, via_deg: tuple[np.ndarray, ...] = (),
                       step_guard: Callable[[np.ndarray, np.ndarray], None] | None = None,
                       preserve_gripper_goal: bool = False,
                       on_gripper_write: Callable[[int], None] | None = None, label: str = "",
                       max_step_deg: float | None = None, plunge_xy_mm: np.ndarray | None = None,
                       plunge_follow_xy_path: bool = False,
                       shoulder_lift_start: Callable[[], None] | None = None,
                       lift_preload: bool = False,
                       upward_preload_headroom: bool = False,
                       blend_preload: bool = False,
                       carried_transit: bool = False,
                       check_settle_z_tol_mm: float | None = None,
                       sync_elbow_lag_deg: float | None = None) -> None:
        """按 Minimum-Jerk 时间律执行悬停、恢复、下探或抬升的分段轨迹。

        目标、途经点及关节限位用 deg，夹爪开度用百分比。fine 选精细步长和
        稳定门限，max_step_deg 仅可收紧步长。z_dir 可选方向相关重力静差前馈。
        M2.1 下探传入锁定的 base 系 plunge_xy_mm 启用反馈，静止让位时沿途经点跟踪 XY。
        到位后返回，取消或异常时尝试保力矩冻结。
        持物时 lift_preload 仅提前预紧首段计划向上运动的肩轴或肘轴。
        feedback_guard 只接收实测五轴角（度），用于逐拍核验回抬纠偏方向。
        path_guard 可单独核验整段名义路径，逐步下发、微调和停稳仍由 step_guard 核验。
        carried_transit 仅供 M2.2 起升与横移，按路段方向补偿，整窗到位即交给下一段或 PBVS。
        低位单肩起身只在 shoulder_lift_start 首写核验通过后接管目标，此前拒绝时不改写原预紧。
        """
        if carried_transit and (not fine or not preserve_gripper_goal or step_guard is None
                                or gripper_opening is not None or z_dir != "auto"
                                or (blend_preload and bool(via_deg))
                                or plunge_xy_mm is not None):
            raise ValueError("Carried transit requires fine, guarded auto motion with closed gripper")
        if lift_preload and (not preserve_gripper_goal or z_dir != "up" or step_guard is None
                             or gripper_opening is not None or plunge_xy_mm is not None or not via_deg):
            raise ValueError("Lift preload requires a closed, guarded lift path")
        context = f"Smooth move [{label}]" if label else "Smooth move"
        stream_prev, settled = self._last_sent_q, self._last_settled_goal
        settled_tol, settled_bounds = self._last_settled_tol_deg, self._last_settled_preload_bounds
        shoulder_only = shoulder_lift_start is not None
        if shoulder_only and (stream_prev is not None or gripper_opening is not None or via_deg
                              or z_dir is not None or plunge_xy_mm is not None):
            raise ValueError("Shoulder lift requires a stationary arm and a single shoulder-only target")
        self._last_sent_q = self._last_sent_gripper = self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        try:
            if not shoulder_only:
                self._restore_acceleration()
            start, initial_ticks = self.motor_snapshot()
            if start_pose_valid is not None and not start_pose_valid(start[:5]):
                raise MotionCanceled("Feedback changed after smooth motion planning")
            if feedback_guard is not None:
                feedback_guard(start[:5])
        except BaseException as error:
            if stream_prev is not None or start_pose_valid is not None or feedback_guard is not None:
                self._freeze_after_error(bounds, error, preserve_gripper_goal=preserve_gripper_goal)
                if stream_prev is not None and isinstance(error, (ValueError, OSError)):
                    raise RuntimeError(f"{context} failed to read initial pose after streaming: {error}") from error
            raise
        motion = self.cfg["motion"]
        max_step = motion["fine_step_deg"] if fine else motion["fast_step_deg"]
        # 轨迹名义步长预留一格编码器 tick，为相邻指令的量化误差留空间。
        quantization = max(360 / (self.bus.model_resolution_table[self.bus.motors[m].model] - 1)
                           for m in JOINTS)
        if max_step_deg is not None:
            if not np.isfinite(max_step_deg) or max_step_deg <= quantization:
                raise ValueError("max_step_deg must be finite and larger than one encoder tick")
            max_step = min(max_step, max_step_deg)
        physical_target_q = np.asarray(q_target_deg, dtype=float)
        target = np.r_[physical_target_q, start[-1] if gripper_opening is None else gripper_opening]
        count = len(via_deg) + 1
        via = tuple(np.r_[q, start[-1] + i / count * (target[-1] - start[-1])]
                    for i, q in enumerate(via_deg, 1))

        def check_path(origin: np.ndarray, dest: np.ndarray = target) -> None:
            # 运动前筛掉穿越桌面净空或工作区边界的分段，再按发送周期细分。
            path = (origin, *via, dest)
            for a, b in zip(path, path[1:]):
                self.kin.check_step_safety(a[:5], b[:5], bounds=bounds,
                                           max_step_deg=max(1.0, float(np.max(abs(b[:5] - a[:5])))))
                guard = path_guard if path_guard is not None else step_guard
                if guard is not None:
                    guard(a[:5], b[:5])

        origin = start
        preload = self._preload_origin(settled, start[:5], bounds, goal_tol_deg=settled_tol,
                                       preload_bounds=settled_bounds)
        in_place_gripper = (
            gripper_opening is not None
            and not via_deg
            and z_dir is None
            and abs(gripper_opening - start[-1]) > 0.5
            and (np.max(abs(physical_target_q - start[:5])) <= 0.25
                 or (settled is not None and np.max(abs(physical_target_q - settled[1])) <= 0.25))
        )
        hold_arm_bounds: Bounds | None = None
        if shoulder_only:
            fixed = np.arange(5) != 1
            if preload is None or not np.array_equal(physical_target_q[fixed], preload[fixed]):
                raise RuntimeError("Shoulder lift requires the verified non-shoulder goals")
            origin = np.r_[preload, start[-1]]
            check_path(origin)
            # 量化备选与到位微调都必须保留肩轴之外的原始 tick。
            hold_arm_bounds = (np.where(fixed, preload, bounds[0]), np.where(fixed, preload, bounds[1]))
        elif in_place_gripper:
            # 原地开合爪保持上一条稳定五轴预紧指令不变，只插值 F6，避免开爪瞬间释放重力预紧砸向叠放方块。
            if preload is not None:
                candidate_origin = np.r_[preload, start[-1]]
                candidate_target = np.r_[preload, target[-1]]
                try:
                    check_path(candidate_origin, candidate_target)
                except ValueError:
                    pass
                else:
                    origin = candidate_origin
                    target = candidate_target
                    hold_arm_bounds = (np.maximum(bounds[0], preload - 1e-6),
                                       np.minimum(bounds[1], preload + 1e-6))
            if hold_arm_bounds is None:
                target = np.r_[start[:5], target[-1]]
                check_path(start, target)
        elif preload is not None:
            # 从上一条已发出的指令续接，保留带载重力预紧，而不是退回下垂的实测位置。
            candidate = np.r_[preload, start[-1]]
            try:
                check_path(candidate)
            except ValueError:
                pass
            else:
                origin = candidate
        stream_bridge = stream_prev is not None and preload is None and not in_place_gripper
        if stream_bridge:
            # 流式跟随可能有数度滞后，不能把实测位置直接当作上一条 Goal_Position。
            try:
                lag = abs(start[:5] - stream_prev)
                in_bounds = (stream_prev >= bounds[0]) & (stream_prev <= bounds[1])
                idx = int(np.argmax(lag)) if in_bounds.all() else int(np.argmax(~in_bounds))
                detail = (f"{JOINTS[idx]} (actual={start[idx]:.2f}°, stream_prev={stream_prev[idx]:.2f}°, "
                          f"lag={lag[idx]:.2f}°, limit={STREAM_FEEDBACK_LIMIT_DEG:g}°)")
                if not in_bounds.all() or lag[idx] > STREAM_FEEDBACK_LIMIT_DEG:
                    raise RuntimeError(f"{context} unsafe previous streaming command on {detail}")
                candidate = np.r_[stream_prev, start[-1]]
                try:
                    check_path(candidate)
                except ValueError as error:
                    if lag[idx] > max_step:
                        raise RuntimeError(f"{context} no safe continuous bridge from previous streaming "
                                           f"command on {detail} within max_step={max_step:g}°") from error
                    try:
                        check_path(start)
                    except ValueError as fallback_error:
                        raise RuntimeError(f"{context} no safe measured fallback from previous streaming "
                                           f"command on {detail}") from fallback_error
                else:
                    origin = candidate
            except BaseException as error:
                self._freeze_after_error(bounds, error, preserve_gripper_goal=preserve_gripper_goal)
                raise
        elif origin is start and not in_place_gripper:
            check_path(start)
        limits = np.r_[np.full(5, max_step - quantization), motion["gripper_step"]]
        # 即使短距离回退到实测起点，首条量化指令也必须相对上条流式指令限步。
        sent = stream_prev.copy() if stream_bridge else origin[:5].copy()
        dt = 1.0 / motion["control_hz"]
        tolerance = motion["fine_settle_deg" if fine else "transit_settle_deg"]
        correction_limit = motion["gravity_feedforward_limit_deg"]
        target_q = physical_target_q if in_place_gripper else target[:5]
        # 横移中肩、肘可能各自反向。逐路点求前馈，沿同一时间律连续过渡，避免用首尾方向覆盖整段。
        transit_path = []
        if carried_transit and via:
            if origin is not start:
                check_path(start)
            transit_path.append(np.r_[start, sent])
            previous = start[:5]
            for point in (*via, target):
                q = point[:5]
                command = self._gravity_goal(q, z_dir, correction_limit, start=previous)
                try:
                    step_guard(command, q)
                except ValueError:
                    command = q
                transit_path.append(np.r_[point, command])
                previous = q
            nominal_ff = transit_path[-1][6:] - target_q
        elif z_dir == "keep":
            if not blend_preload or plunge_xy_mm is not None or in_place_gripper:
                raise ValueError("z_dir='keep' requires blend_preload=True on an open-loop arm move")
            nominal_ff = np.zeros_like(target_q)
        else:
            nominal_ff = (np.zeros_like(target_q) if in_place_gripper
                          else self._gravity_goal(target_q, z_dir, correction_limit, start=start[:5]) - target_q)
        if not transit_path and z_dir == "auto" and step_guard is not None and np.any(nominal_ff):
            # 单向回抬通道可能禁止对过补的终点反向微调，须在起步前排除这种前馈。
            try:
                step_guard(target_q + nominal_ff, target_q)
            except ValueError:
                nominal_ff = np.zeros_like(target_q)
        sample_target, ramp_ff = target, nominal_ff
        blend_init_ff: np.ndarray | None = None
        if blend_preload and plunge_xy_mm is None and not in_place_gripper and not lift_preload and not shoulder_only:
            # 物理轨迹从实测起步走精确 via 路点，把上一段已建立的重力预紧按 S 曲线平滑过渡到终点前馈，
            # 避免在第一段途经点内一次性倾泻数度肩/肘预紧引起下沉和横摆。
            init_preload = sent - start[:5]
            if origin is not start:
                check_path(start)
                origin = start
            blend_init_ff = init_preload.copy()
            if z_dir == "keep":
                # 恒定俯角垂直下探：按起止重力力矩比例延续已稳定预紧，避免无谓卸载再二次微调。
                q_start_m = start[:5] * self.kin.sign + self.kin.offset
                q_target_m = target_q * self.kin.sign + self.kin.offset
                tau_start = self.kin.gravity_torques_nm(q_start_m)
                tau_target = self.kin.gravity_torques_nm(q_target_m)
                end_ff = init_preload.copy()
                for axis in (1, 2):
                    if abs(tau_start[axis]) > 0.05 and tau_start[axis] * tau_target[axis] > 0:
                        ratio = float(np.clip(tau_target[axis] / tau_start[axis], 0.5, 1.25))
                        end_ff[axis] = init_preload[axis] * ratio
                neg_cap = np.full(5, correction_limit, dtype=float)
                if upward_preload_headroom:
                    neg_cap[1:3] = PLUNGE_PRELOAD_TOL_DEG
                pos_cap = np.full(5, correction_limit, dtype=float)
                nominal_ff = np.clip(end_ff, -neg_cap, pos_cap)
                ramp_ff = nominal_ff
            elif z_dir == "down":
                # 恒定俯角直插（Task 1 式开环）：阶段 A 已在高空停稳。
                # 只在某轴（尤其是远伸位 F2）计划向上或基本不动（dq <= 0.5°）时保留其已有上抬预紧，
                # 防止向上轴被强行切向 down；明确下行的轴（dq > 0.5°）直接平滑卸除反向预紧并切入 down 前馈。
                ff_table = self.cfg["gravity_feedforward_ticks"]
                if "up" in ff_table and "down" in ff_table:
                    end_ff = nominal_ff.copy()
                    for axis in (1, 2):
                        dq_axis = float(target_q[axis] - start[axis])
                        if dq_axis <= 0.5 and init_preload[axis] < end_ff[axis]:
                            up_ff = float(-np.clip(ff_table["up"][axis] * 360. / 4095., -correction_limit, correction_limit))
                            end_ff[axis] = min(init_preload[axis], up_ff) if dq_axis < -_FF_DIRECTION_DEADBAND_DEG else init_preload[axis]
                    neg_cap = np.full(5, correction_limit, dtype=float)
                    if upward_preload_headroom:
                        neg_cap[1:3] = PLUNGE_PRELOAD_TOL_DEG
                    pos_cap = np.full(5, correction_limit, dtype=float)
                    nominal_ff = np.clip(end_ff, -neg_cap, pos_cap)
                    ramp_ff = nominal_ff
        preload_axes = ""
        lift_clear_z = None
        if lift_preload:
            # 腕部响应快，先松开肩肘会压低块底。首段按实测起点和第一路点的
            # 差值选择抬升轴，其余轴从已发指令续接原有渐增补偿。
            axes = 1 + np.flatnonzero(via[0][1:3] - start[1:3] < -_FF_DIRECTION_DEADBAND_DEG)
            if axes.size:
                preload_axes = "_".join("shoulder" if i == 1 else "elbow" for i in axes)
                if preload is not None:
                    # 即使预紧指令本身不宜作为持物几何路径的起点，限步也须从已发 tick 算起。
                    sent = preload.copy()
                    lift_clear_z = self.kin.forward_tcp(via[0][:5], self.kin.tcp_offset_mm)[2, 3]
                up = self._gravity_goal(start[:5], "up", correction_limit)
                lead = origin.copy()
                lead[axes] = np.minimum(lead[axes], up[axes])
                # 首段用上行补偿，后续过渡到终点实际方向。已补偿的轴不再叠加
                # 渐增前馈，最终到位仍对照原物理目标。
                first = via[0].copy()
                first[axes] += up[axes] - start[axes]
                ramp_ff = nominal_ff.copy()
                ramp_ff[axes] = 0.
                offset = np.r_[nominal_ff - ramp_ff, 0.]
                via = (lead, first, *(q + offset for q in via[1:]))
                sample_target = target + offset
                check_path(origin, sample_target)
        lift_extra_up_deg = 0.0
        lift_stall_steps = 0
        margin = max_step - quantization / 2
        gripper_has_moved = False

        def pace() -> None:
            nonlocal next_tick
            next_tick += dt
            now = time.monotonic()
            sleep_s = next_tick - now
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = now

        write_attempted = False
        try:
            plunge = None
            plunge_tol_deg = PRELOAD_GOAL_TOL_DEG
            plunge_neg_tol = np.full(5, PRELOAD_GOAL_TOL_DEG, dtype=float)
            plunge_pos_tol = np.full(5, PRELOAD_GOAL_TOL_DEG, dtype=float)
            if plunge_xy_mm is not None:
                if in_place_gripper or z_dir is not None:
                    raise ValueError("Plunge feedback requires a bare arm path without gravity feedforward")
                if origin is not start:
                    check_path(start)
                    origin = start
                # 流式缓降在远伸位可能携带约 4.0° 的静态重力预紧，向上突破静摩擦还需额外余量。
                # 仅对承担臂重的肩/肘轴（J2/J3）的向上预紧方向（sent < start）放宽至 PLUNGE_PRELOAD_TOL_DEG，
                # 其余轴及全部下压方向（sent > start）严守 correction_limit。
                init_preload = sent - start[:5]
                plunge_neg_tol = np.full(5, correction_limit, dtype=float)
                plunge_pos_tol = np.full(5, correction_limit, dtype=float)
                first = via[0] if via else target
                if init_preload[1] < 0. and first[1] > start[1] and first[2] < start[2]:
                    limits[1:3] = np.minimum(limits[1:3], PLUNGE_RELEASE_STEP_DEG)
                # 强上抬预紧超出常规补偿范围时，肘部首段可能同向、随后才反向。
                # 此时单独细分肩轴，下压领先最多一个精细步长加一格编码器量化余量。
                # 近端常规预紧不套用这条限幅，否则肩轴可能无法克服静摩擦。
                if init_preload[1] < -correction_limit and any(p[1] > start[1] for p in (*via, target)):
                    limits[1] = min(limits[1], PLUNGE_RELEASE_STEP_DEG[0])
                    plunge_pos_tol[1] = min(correction_limit, min(motion["fine_step_deg"], max_step) + quantization)
                for axis in (1, 2):
                    if init_preload[axis] < 0.:
                        # 阶段 A 停稳后可能带着 F2 静态重力静差进入阶段 B；若阶段 B 仍需抬升 F2/F3
                        # （如远伸 15°/20° 垂直直插），为突破静摩擦留出 PLUNGE_PRELOAD_TOL_DEG 上抬余量。
                        planned_up = any(p[axis] < start[axis] - _FF_DIRECTION_DEADBAND_DEG for p in (*via, target))
                        floor_up = PLUNGE_PRELOAD_TOL_DEG if (upward_preload_headroom and planned_up) else correction_limit
                        plunge_neg_tol[axis] = min(
                            PLUNGE_PRELOAD_TOL_DEG,
                            max(floor_up,
                                -init_preload[axis] + PLUNGE_PRELOAD_HEADROOM_DEG + quantization / 2),
                        )
                plunge_tol_deg = float(np.max(np.maximum(plunge_neg_tol, plunge_pos_tol)))
                plunge = _PlungeFeedback(
                    self.kin, plunge_xy_mm, self.cfg["state_machine"]["max_descent_error_mm"],
                    start[:5], sent,
                    np.maximum(0., plunge_neg_tol - quantization / 2),
                    pos_limit=np.maximum(0., plunge_pos_tol - quantization / 2),
                    follow_xy_path=plunge_follow_xy_path,
                )
            if blend_init_ff is not None:
                ff_delta = ramp_ff - blend_init_ff
                ff_arg = ff_delta if np.any(ff_delta) else None
            else:
                ff_arg = ramp_ff if np.any(ramp_ff) else None
            if transit_path:
                samples = list(minimum_jerk_samples(
                    transit_path[0], transit_path[-1], np.r_[limits, limits[:5]],
                    via=tuple(transit_path[1:-1])))
            else:
                samples = list(minimum_jerk_samples(origin, sample_target, limits, via=via, extra_arm_delta=ff_arg))
            total_steps = len(samples)
            self._log_motion("smooth_start", label=label, actual=start, origin=origin, target=target,
                             ff=nominal_ff, steps=total_steps,
                             **({"transit_waypoints": count} if carried_transit else {}),
                             **({"lift_preload": preload_axes} if preload_axes else {}))
            next_tick = last_sample = time.monotonic()
            step_idx = 0
            reference = origin
            sync_elbow_enabled = (
                sync_elbow_lag_deg is not None
                and sync_elbow_lag_deg > 0
                and plunge is None
                and not transit_path
                and float(target_q[1] - start[1]) > _FF_DIRECTION_DEADBAND_DEG
                and float(target_q[2] - start[2]) < -_FF_DIRECTION_DEADBAND_DEG
            )
            sync_wait_started: float | None = None
            sync_elbow_ff: float | None = None
            while step_idx < total_steps:
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled smooth motion")
                actual, _ = self.motor_snapshot()
                if step_idx == 0 and start_pose_valid is not None and not start_pose_valid(actual[:5]):
                    raise MotionCanceled("Feedback changed before first smooth write")
                if feedback_guard is not None:
                    feedback_guard(actual[:5])
                now = time.monotonic()
                tick_ms = (now - last_sample) * 1000
                last_sample = now
                paused = False
                sync_paused = False
                if plunge is not None:
                    paused, compensation, xy_error, z_error = plunge.update(reference[:5], actual[:5], now)
                elif sync_elbow_enabled and step_idx > 0:
                    # F3 抗重力回缩滞后超过阈值时暂缓推进 F2 下压，并继续向目标前馈拉升 F3。
                    intended_prev = reference[:5]
                    f3_lag = float(actual[2] - intended_prev[2])
                    if f3_lag > float(sync_elbow_lag_deg) and float(intended_prev[1]) > float(actual[1]) - quantization:
                        if sync_wait_started is None:
                            sync_wait_started = now
                        if now - sync_wait_started < 1.0:
                            paused = sync_paused = True
                    else:
                        sync_wait_started = None
                if not paused:
                    reference = samples[step_idx]
                    step_idx += 1
                grip = None if gripper_opening is None else float(reference[-1])
                intended = reference[:5]
                # 反馈只能与上一条已发送指令比较，不能计入下一步的预期位移。
                diff = actual[:5] - sent
                idx = int(np.argmax(abs(diff)))
                if abs(diff[idx]) > SMOOTH_TRACKING_LIMIT_DEG:
                    raise RuntimeError(
                        f"{context} goal diverged from feedback by more than {SMOOTH_TRACKING_LIMIT_DEG:g}° "
                        f"on {JOINTS[idx]} (error={diff[idx]:+.2f}°, actual={actual[idx]:.2f}°, "
                        f"sent={sent[idx]:.2f}°, intended={intended[idx]:.2f}°, "
                        f"step {step_idx}/{total_steps}, tick_ms={tick_ms:.2f})")
                if transit_path:
                    compensation = reference[6:] - intended
                elif plunge is None:
                    u = step_idx / total_steps
                    ff_scale = u ** 3 * (10.0 + u * (-15.0 + 6.0 * u))
                    if blend_init_ff is not None:
                        # 前 35% 进度（高空安全区）更快卸除反向旧预紧，避免拖到中段引起 F3/F4 相位错配。
                        u_rel = min(1.0, u / 0.35) if z_dir == "down" else u
                        ff_rel = u_rel ** 3 * (10.0 + u_rel * (-15.0 + 6.0 * u_rel))
                        compensation = (1.0 - ff_rel) * blend_init_ff + ff_rel * ramp_ff
                        if carried_transit:
                            # 持物起升若起步缺少上行预紧（如独立 M2.2 启动或取消后恢复），
                            # 前置线性建立 F2/F3 抗重力前馈，避免 S 曲线前段无力下坠触发净空锁死。
                            compensation = compensation.copy()
                            for axis in (1, 2):
                                up_gap = float(blend_init_ff[axis] - ramp_ff[axis])
                                if up_gap > _FF_DIRECTION_DEADBAND_DEG:
                                    lead_steps = max(1, min(total_steps, int(np.ceil(up_gap / max(0.20, 0.65 * margin)))))
                                    u_up = min(1.0, step_idx / lead_steps)
                                    fast_ff = float((1.0 - u_up) * blend_init_ff[axis] + u_up * ramp_ff[axis])
                                    compensation[axis] = min(float(compensation[axis]), fast_ff)
                    else:
                        compensation = ff_scale * ramp_ff
                    if sync_elbow_enabled:
                        if sync_paused:
                            base_ff2 = float(compensation[2]) if sync_elbow_ff is None else sync_elbow_ff
                            target_ff2 = float(ramp_ff[2])
                            if target_ff2 < base_ff2:
                                sync_elbow_ff = max(target_ff2, base_ff2 - margin)
                            else:
                                sync_elbow_ff = base_ff2
                        if sync_elbow_ff is not None:
                            compensation = compensation.copy()
                            compensation[2] = min(float(compensation[2]), sync_elbow_ff)
                goal = intended + compensation
                if lift_clear_z is not None:
                    if self.kin.forward_tcp(actual[:5], self.kin.tcp_offset_mm)[2, 3] >= lift_clear_z:
                        lift_clear_z = None
                    else:
                        # 肩、肘尚未起动时，不提前松开预紧或让腕俯仰向下转。
                        # 三个俯仰轴同号，F4 只跟进 F2/F3 已实际抬起的角度。
                        rise = max(0., float(np.sum(start[1:3] - actual[1:3])))
                        goal[axes] = np.minimum(goal[axes], preload[axes])
                        if rise < 0.15 and np.max(actual[axes] - sent[axes]) >= correction_limit - 0.1:
                            lift_stall_steps += 1
                            if lift_stall_steps >= 4:
                                # 远伸位高静摩擦下，固定 3.08° 上抬预紧可能不足以突破 F2 死区，
                                # 允许按安全上限逐步追加少量额外上抬突破余量，防止僵持至末步失稳。
                                lift_extra_up_deg = min(1.5, lift_extra_up_deg + 0.15)
                                goal[axes] = np.minimum(goal[axes], actual[axes] - (correction_limit + lift_extra_up_deg))
                        else:
                            lift_stall_steps = 0
                        goal[3] = min(goal[3], preload[3] + rise)
                step_goal_bounds = hold_arm_bounds
                if plunge is not None:
                    # 连续步长与分方向物理预紧包络取交集，并传入量化器过滤每一个解码 tick。
                    pre_low = np.maximum(bounds[0], actual[:5] - plunge_neg_tol)
                    pre_high = np.minimum(bounds[1], actual[:5] + plunge_pos_tol)
                    inter_low = np.maximum(pre_low, sent - max_step)
                    inter_high = np.minimum(pre_high, sent + max_step)
                    if np.any(inter_low > inter_high + 1e-8):
                        bad = int(np.argmax(inter_low - inter_high))
                        raise RuntimeError(
                            f"{context} feedback diverged outside directional plunge preload envelope on "
                            f"{JOINTS[bad]} (actual={actual[bad]:.2f}°, sent={sent[bad]:.2f}°, "
                            f"neg_tol={plunge_neg_tol[bad]:.2f}°, pos_tol={plunge_pos_tol[bad]:.2f}°)")
                    tight_low = np.maximum(np.maximum(pre_low, actual[:5] - plunge.neg_limit), sent - margin)
                    tight_high = np.minimum(np.minimum(pre_high, actual[:5] + plunge.pos_limit), sent + margin)
                    use_tight = tight_low <= tight_high
                    eff_low = np.where(use_tight, tight_low, inter_low)
                    eff_high = np.where(use_tight, tight_high, inter_high)
                    corrected = np.clip(goal, eff_low, eff_high)
                    step_goal_bounds = (pre_low, pre_high)
                else:
                    corrected = np.clip(goal,
                                        np.maximum(bounds[0], sent - margin), np.minimum(bounds[1], sent + margin))
                candidates = (corrected, intended) if plunge is None and lift_clear_z is None else (corrected,)
                for candidate in candidates:
                    try:
                        sent, ticks = self._quantized_goal(
                            candidate, grip, actual[:5], bounds, sent, max_step,
                            SMOOTH_RELATIVE_LIMIT_DEG, step_guard=step_guard, goal_bounds=step_goal_bounds)
                        break
                    except ValueError as err:
                        if plunge is None and candidate is corrected and not np.array_equal(corrected, intended):
                            continue
                        if stream_bridge and step_idx == 1:
                            raise RuntimeError(
                                f"{context} no quantized bridge from previous streaming command on {JOINTS[idx]} "
                                f"(actual={actual[idx]:.2f}°, stream_prev={sent[idx]:.2f}°, "
                                f"max_step={max_step:g}°): {err}") from err
                        raise
                if (on_gripper_write is not None and not gripper_has_moved
                        and ticks.get("gripper") == initial_ticks["gripper"]):
                    # 首个量化步等于实测位置时，保持原闭爪预载直到真正开始开爪。
                    ticks.pop("gripper")
                if before_write_cancel is not None and before_write_cancel():
                    raise MotionCanceled("Observation expired before Goal_Position write")
                if shoulder_lift_start is not None and not write_attempted:
                    shoulder_lift_start()
                write_attempted = True
                self._write_goals(ticks)
                if on_gripper_write is not None and "gripper" in ticks:
                    gripper_has_moved = True
                    on_gripper_write(ticks["gripper"])
                self._log_motion("smooth_moving", label=label, step=step_idx, tick_ms=round(tick_ms, 2),
                                 actual=actual, intended=intended, sent=sent,
                                 **({"plunge_xy_error_mm": round(xy_error, 3), "plunge_z_error_mm": round(z_error, 3),
                                     "plunge_paused": paused}
                                    if plunge is not None else {}))
                pace()

            needed = motion["precise_settle_frames" if fine else "transit_settle_frames"]
            settle_window = deque(maxlen=needed)
            # 连续多帧满足腕臂关节和夹爪的到位容差后才回报完成。
            seen = 0
            prev_actual = None
            trim_steps = 0
            unchanged_since_trim = 0
            max_trim_steps = 12
            # 转运到位后由下一段或视觉伺服接管。窗内继续追 0.25° 会反复拉扯并耗尽停稳时间。
            trim_deadband = tolerance if carried_transit else (0.25 if fine else min(tolerance, 0.5))
            # 静摩擦滞后保护：每次微补后冷却 100 ms，再要求连续 2 帧稳定才补下一步，避免二次越补。
            trim_gain = 0.45
            trim_step_cap = min(margin, 0.40)
            trim_cooldown_s = 0.10
            trim_stable_frames = 2
            trim_cooldown_until = 0.0
            stable_frames = 0
            trim_done = in_place_gripper
            unstable_in_tol_frames = 0
            upward_neg_tol = np.full(5, correction_limit, dtype=float)
            upward_pos_tol = np.full(5, correction_limit, dtype=float)
            if upward_preload_headroom and plunge is None:
                upward_neg_tol[1:3] = PLUNGE_PRELOAD_TOL_DEG
            if plunge is not None:
                trim_bounds = (np.maximum(bounds[0], target_q - plunge_neg_tol),
                               np.minimum(bounds[1], target_q + plunge_pos_tol))
            elif upward_preload_headroom:
                trim_bounds = (np.maximum(bounds[0], target_q - upward_neg_tol),
                               np.minimum(bounds[1], target_q + upward_pos_tol))
            else:
                trim_bounds = (np.maximum(bounds[0], target_q - correction_limit),
                               np.minimum(bounds[1], target_q + correction_limit))
            if shoulder_only:
                trim_bounds = (np.maximum(trim_bounds[0], hold_arm_bounds[0]),
                               np.minimum(trim_bounds[1], hold_arm_bounds[1]))
            # 最坏情况 12 次微补 × 冷却间隔不会误报超时。
            settle_start = time.monotonic()
            deadline = settle_start + 2.5
            if plunge is not None or check_settle_z_tol_mm is not None:
                target_z = self.kin.forward_tcp(target_q)[2, 3]
            if plunge is not None:
                target_tilt_deg = float(np.rad2deg(self.kin.tilt_and_jacobian(target_q)[0]))
            while time.monotonic() < deadline:
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled smooth-motion settling")
                actual, _ = self.motor_snapshot()
                if plunge is not None:
                    _, tcp, _, jacobian, tilt_rad, _ = self.kin.task_geometry(actual[:5])
                    xy_err = plunge.check_xy(tcp)
                self.kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)
                if feedback_guard is not None:
                    feedback_guard(actual[:5])
                if step_guard is not None:
                    step_guard(actual[:5], actual[:5])
                diff = actual[:5] - sent
                idx = int(np.argmax(abs(diff)))
                if abs(diff[idx]) > SMOOTH_TRACKING_LIMIT_DEG:
                    raise RuntimeError(
                        f"{context} feedback diverged during settling on {JOINTS[idx]} "
                        f"(error={diff[idx]:+.2f}°, limit={SMOOTH_TRACKING_LIMIT_DEG:g}°, "
                        f"actual={actual[idx]:.2f}°, sent={sent[idx]:.2f}°, trim_steps={trim_steps}, "
                        f"elapsed={time.monotonic()-settle_start:.3f}s)")
                self._log_motion("smooth_settling", label=label, actual=actual, sent=sent, trim_steps=trim_steps)
                err = target_q - actual[:5]
                error = np.max(abs(err))
                plunge_saturated = False
                if plunge is not None:
                    plunge_saturated = bool(
                        err[1] < 0. and (plunge.saturated
                                         or sent[1] <= actual[1] - plunge.neg_limit[1] + quantization)
                    )
                if shoulder_only:
                    # 保留全部反馈的到位检查，只允许肩轴参与纠偏。
                    err[fixed] = 0.
                elif plunge_saturated:
                    # 肩轴上抬预紧已饱和时，到位微调在任务空间保 XY/Z 和 F5 偏航，不反向压低肘腕。
                    jac = jacobian * (1000. * np.pi / 180.)
                    jac[:, 1] = 0.
                    delta = np.r_[plunge.xy - tcp[:2], target_z - tcp[2]]
                    cart_err = jac.T @ np.linalg.solve(jac @ jac.T + .5**2 * np.eye(3), delta)
                    err = np.array([cart_err[0], 0., cart_err[2], cart_err[3], err[4]], dtype=float)
                trim_error = np.max(abs(err))
                opened = gripper_opening is None or abs(actual[-1] - gripper_opening) <= 2.0
                stable = prev_actual is not None and np.max(abs(actual[:5]-prev_actual)) <= .20
                # 冷却期内也要观察反馈。用实际写入次数计数，轮询次数和等待时长不能替代微调。
                if plunge is not None and not np.array_equal(prev_actual, actual[:5]):
                    unchanged_since_trim = trim_steps
                prev_actual = actual[:5].copy()
                in_cooldown = time.monotonic() < trim_cooldown_until
                if in_cooldown or not stable:
                    stable_frames = 0
                else:
                    stable_frames += 1
                trim_ready = not in_cooldown and stable_frames >= trim_stable_frames
                if in_place_gripper:
                    # 原地松爪后卸载回弹可向预紧目标移动，保留预紧不微调，仅确认手臂静稳且在预紧容差内。
                    in_place_tol = max(tolerance, PRELOAD_GOAL_TOL_DEG)
                    arrived = (error <= in_place_tol
                               and np.max(abs(actual[:5] - sent)) <= in_place_tol)
                elif plunge is not None:
                    preload_ok = (np.all(actual[:5] - sent <= plunge_neg_tol + 1e-8)
                                  and np.all(sent - actual[:5] <= plunge_pos_tol + 1e-8))
                    z_ok = abs(tcp[2] - target_z) < PLUNGE_Z_TOL_MM
                    if plunge_saturated:
                        tilt_err = abs(float(np.rad2deg(tilt_rad)) - target_tilt_deg)
                        arrived = (
                            xy_err < .6 * plunge.limit_mm
                            and z_ok
                            and tilt_err <= self.kin.tilt_tol_deg
                            and abs(target_q[0] - actual[0]) <= tolerance
                            and abs(target_q[4] - actual[4]) <= tolerance
                            and preload_ok
                        )
                    else:
                        arrived = error <= tolerance and preload_ok and z_ok
                else:
                    arrived = error <= tolerance
                    if arrived and check_settle_z_tol_mm is not None:
                        actual_z = float(self.kin.forward_tcp(actual[:5])[2, 3])
                        arrived = abs(actual_z - target_z) < check_settle_z_tol_mm

                trim_pending = not trim_done and trim_steps < max_trim_steps and trim_error > trim_deadband
                # 到位后仍有大残差时可能正在卸除肩轴预紧（19:29 第 9 次后才起动）。
                # 每帧重新判定，确认期间只要反馈变化或离开窗口，就恢复正常微调。
                trim_plateau = (
                    plunge is not None and fine and trim_pending and trim_ready and arrived and opened
                    and not plunge_saturated and error <= PLUNGE_TRIM_JOINT_DEG
                    and xy_err <= PLUNGE_TRIM_XY_MM and abs(tcp[2] - target_z) <= PLUNGE_TRIM_Z_MM
                    and trim_steps - unchanged_since_trim >= PLUNGE_NO_RESPONSE_TRIMS
                )
                if trim_plateau:
                    trim_pending = False
                if trim_ready and opened and trim_pending:
                    step_delta = np.where(abs(err) > trim_deadband,
                                          np.clip(trim_gain * err, -trim_step_cap, trim_step_cap), 0.0)
                    active_mask = step_delta != 0.0
                    base_low, base_high = bounds if plunge_saturated else trim_bounds
                    arm_low = np.where(active_mask, base_low, np.minimum(base_low, sent))
                    arm_high = np.where(active_mask, base_high, np.maximum(base_high, sent))
                    low = np.maximum(arm_low, sent - margin)
                    high = np.minimum(arm_high, sent + margin)
                    if plunge is not None:
                        pre_low = np.maximum(bounds[0], actual[:5] - plunge_neg_tol)
                        pre_high = np.minimum(bounds[1], actual[:5] + plunge_pos_tol)
                        arm_low = np.maximum(arm_low, pre_low)
                        arm_high = np.minimum(arm_high, pre_high)
                        low = np.maximum(arm_low, sent - margin)
                        high = np.minimum(arm_high, sent + margin)
                        low = np.maximum(low, np.where(active_mask, actual[:5] - plunge.neg_limit,
                                                       np.minimum(actual[:5] - plunge.neg_limit, sent)))
                        high = np.minimum(high, np.where(active_mask, actual[:5] + plunge.pos_limit,
                                                         np.maximum(actual[:5] + plunge.pos_limit, sent)))
                    corrected = np.where(active_mask, np.clip(sent + step_delta, low, high), sent)
                    if np.all(arm_low <= arm_high) and np.all(low <= high) and np.max(abs(corrected - sent)) >= quantization / 2:
                        try:
                            next_sent, ticks = self._quantized_goal(
                                corrected, None, actual[:5], bounds, sent, max_step,
                                SMOOTH_RELATIVE_LIMIT_DEG, step_guard=step_guard, goal_bounds=(arm_low, arm_high))
                        except ValueError:
                            # 微调没有安全的量化目标时，保留上一条指令。
                            pass
                        else:
                            if not np.array_equal(next_sent, sent):
                                if before_write_cancel is not None and before_write_cancel():
                                    raise MotionCanceled("Observation expired before Goal_Position write")
                                self._write_goals(ticks)
                                sent = next_sent
                                trim_steps += 1
                                settle_window.clear()
                                unstable_in_tol_frames = 0
                                stable_frames = 0
                                seen = 0
                                trim_cooldown_until = time.monotonic() + trim_cooldown_s
                                pace()
                                continue
                    trim_done = True
                    trim_pending = False
                if arrived and opened and trim_pending and not stable and not in_cooldown:
                    unstable_in_tol_frames += 1
                    if unstable_in_tol_frames >= 8:
                        trim_done = True
                        trim_pending = False
                if (plunge is not None and fine) or carried_transit:
                    # 末次微调冷却后再确认整窗停稳。下探最多一格，转运沿用微调稳定判据 0.20°。
                    if not arrived or not opened or trim_pending or in_cooldown:
                        settle_window.clear()
                    else:
                        settle_window.append(actual[:5].copy())
                    seen = len(settle_window)
                    span_limit = .20 if carried_transit else quantization
                    if seen >= needed and np.max(np.ptp(settle_window, axis=0)) > span_limit + 1e-8:
                        seen = 0
                else:
                    seen = seen + 1 if arrived and opened and not trim_pending else 0
                if seen >= needed:
                    self._last_settled_goal = (sent.copy(), actual[:5].copy())
                    if plunge is not None:
                        self._last_settled_tol_deg = plunge_tol_deg
                        self._last_settled_preload_bounds = (plunge_neg_tol.copy(), plunge_pos_tol.copy())
                    elif upward_preload_headroom:
                        self._last_settled_tol_deg = PLUNGE_PRELOAD_TOL_DEG
                        self._last_settled_preload_bounds = (upward_neg_tol.copy(), upward_pos_tol.copy())
                    else:
                        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
                        self._last_settled_preload_bounds = None
                    self._log_motion("smooth_done", label=label, actual=actual, sent=sent, trim_steps=trim_steps,
                                     **({"trim_plateau": bool(trim_plateau)} if plunge is not None else {}))
                    return
                pace()
            idx = int(np.argmax(abs(target_q - actual[:5])))
            grip_error = 0. if gripper_opening is None else gripper_opening - actual[-1]
            raise RuntimeError(
                f"{context} failed to settle on {JOINTS[idx]} (error={target_q[idx]-actual[idx]:+.2f}°, "
                f"actual={actual[idx]:.2f}°, target={target_q[idx]:.2f}°, sent={sent[idx]:.2f}°, "
                f"trim_steps={trim_steps}, gripper_error={grip_error:+.2f}%)")
        except BaseException as error:
            self._last_settled_goal = None
            self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
            self._last_settled_preload_bounds = None
            if not shoulder_only or write_attempted:
                self._freeze_after_error(bounds, error, preserve_gripper_goal=preserve_gripper_goal)
            raise

    @staticmethod
    def _within_preload_bounds(actual: np.ndarray, goal: np.ndarray, goal_tol_deg: float,
                               preload_bounds: tuple[np.ndarray, np.ndarray] | None) -> bool:
        if preload_bounds is None:
            return bool(np.max(abs(actual - goal)) <= goal_tol_deg + 1e-8)
        neg_tol, pos_tol = preload_bounds
        return bool(np.all(actual - goal <= neg_tol + 1e-8) and np.all(goal - actual <= pos_tol + 1e-8))

    def _preload_origin(self, settled: tuple[np.ndarray, np.ndarray] | None, start: np.ndarray,
                        bounds: Bounds, *, goal_tol_deg: float = PRELOAD_GOAL_TOL_DEG,
                        preload_bounds: tuple[np.ndarray, np.ndarray] | None = None) -> np.ndarray | None:
        """上一次稳定指令仍与当前实测一致时返回该五轴指令，否则返回 None。"""
        if settled is None:
            return None
        last_sent, last_actual = settled
        if (np.all(last_sent >= bounds[0]) and np.all(last_sent <= bounds[1])
                and np.max(abs(start - last_actual)) <= PRELOAD_ACTUAL_TOL_DEG
                and self._within_preload_bounds(start, last_sent, goal_tol_deg, preload_bounds)):
            return last_sent.copy()
        return None

    def _hold_settled_preload(self, q_hold_deg: np.ndarray, measured: np.ndarray, bounds: Bounds,
                              before_write_cancel: Callable[[], bool] | None) -> bool:
        """闭爪期间若上一条稳定指令仍有效，则保持原指令（含重力预紧）而不覆写为下垂的实测位置。

        成功返回 True 并保留 ``_last_settled_goal``，供随后的带载抬升从同一预紧续接；
        指令与实测、目标不一致或 Goal_Position 回读不符时返回 False，由调用方走常规保持写入。
        """
        settled = self._last_settled_goal
        tol_deg = self._last_settled_tol_deg
        preload_bounds = self._last_settled_preload_bounds
        hold = np.asarray(q_hold_deg, dtype=float)
        if settled is None:
            return False
        last_sent, last_actual = settled
        if (np.max(abs(hold - last_actual)) > PRELOAD_ACTUAL_TOL_DEG
                or not self._within_preload_bounds(hold, last_sent, tol_deg, preload_bounds)
                or self._preload_origin(settled, measured, bounds, goal_tol_deg=tol_deg,
                                        preload_bounds=preload_bounds) is None):
            return False
        try:
            self.kin.check_step_safety(measured, last_sent, bounds=bounds,
                                       max_step_deg=tol_deg + 1.0)
            goal = self.bus.sync_read("Goal_Position", normalize=False)
            goal_deg = np.array([self._decode({m: int(goal[m])})[0] for m in JOINTS])
        except (ValueError, KeyError, TypeError):
            return False
        if np.max(abs(goal_deg - last_sent)) > 0.2:
            return False
        if before_write_cancel is not None and before_write_cancel():
            raise MotionCanceled("Observation expired before gripper-closure hold")
        self._restore_acceleration()
        return True

    def hold_settled_or_current_pose(self, bounds: Bounds, *, preserve_gripper_goal: bool = False) -> bool:
        """静止保持时优先延续上一条已核验的五轴抗重力预紧目标，失败则回退到常规实测保持。

        必须确认前五轴均已开启力矩；任一臂轴失力矩时立即抛出 RuntimeError 禁止带载继续运行。
        返回 True 表示成功保留原五轴预紧且未覆写为下垂实测位；返回 False 表示已回退执行 hold_current_pose。
        """
        try:
            for motor in JOINTS:
                if int(self.bus.read("Torque_Enable", motor, normalize=False)) != 1:
                    raise RuntimeError(
                        f"Hold detected disabled torque on {motor}; refusing to preserve preload or continue"
                    )
        except OSError as comm_error:
            raise RuntimeError(f"Hold failed to verify arm Torque_Enable: {comm_error}") from comm_error
        settled = self._last_settled_goal
        tol_deg = self._last_settled_tol_deg
        preload_bounds = self._last_settled_preload_bounds
        if settled is not None:
            try:
                pose, ticks = self.motor_snapshot()
                measured = pose[:5]
                if (np.isfinite(pose).all()
                        and self._preload_origin(settled, measured, bounds, goal_tol_deg=tol_deg,
                                                 preload_bounds=preload_bounds) is not None):
                    last_sent, _ = settled
                    self.kin.check_step_safety(measured, last_sent, bounds=bounds, max_step_deg=tol_deg + 1.0)
                    goal = self.bus.sync_read("Goal_Position", normalize=False)
                    goal_deg = np.array([self._decode({m: int(goal[m])})[0] for m in JOINTS])
                    gripper_ok = True
                    if preserve_gripper_goal:
                        gripper_ok = (
                            self._gripper_preload_valid(ticks, raise_on_comm_error=True)
                            and "gripper" in goal
                            and (self.cfg["gripper_ticks"]["close_goal_tick"] - 12
                                 <= int(goal["gripper"]) <= ticks["gripper"])
                        )
                    if gripper_ok and np.max(abs(goal_deg - last_sent)) <= 0.2:
                        self._restore_acceleration()
                        self._last_sent_q = None
                        self._last_sent_gripper = None
                        return True
            except (ValueError, KeyError, TypeError, OSError):
                pass
        self.hold_current_pose(bounds, preserve_gripper_goal=preserve_gripper_goal)
        return False

    def _restore_acceleration(self) -> None:
        """软急停后的下一次正常运动前，把五轴加速度恢复为配置值。"""
        if not self._brake_applied:
            return
        acceleration = self._configured_acceleration
        if acceleration is None:
            acceleration = int(self.cfg["motion"]["acceleration"])
        for name in JOINTS:
            self.bus.write("Acceleration", name, acceleration)
        self._brake_applied = False

    def soft_brake(self) -> None:
        """尽力将五轴舵机加速度降至急停柔刹值，避免带载或高速中断时反抽抖动。"""
        if self.robot is None:
            return
        for name in JOINTS:
            try:
                self.bus.write("Acceleration", name, EMERGENCY_BRAKE_ACCELERATION)
                self._brake_applied = True
            except Exception:
                pass

    def _freeze_after_error(self, bounds: Bounds, error: BaseException, *,
                            preserve_gripper_goal: bool = False) -> None:
        self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        # 同一次异常可被下探、闭爪及最外层清理连续捕获。重复采样下垂后的
        # 位置再写回会把已冻结的目标继续往下移。只复用已回读确认的冻结。
        if self._freeze_confirmed:
            return
        # 致命错误或取消冻结：尽力先降低加速度柔刹，通信失败不得阻止后续冻结写入。
        self.soft_brake()
        try:
            self.hold_current_pose(bounds, preserve_gripper_goal=preserve_gripper_goal)
            self._freeze_confirmed = True
        except Exception as hold_error:
            raise RuntimeError(f"Six-motor freeze failed after {error}: {hold_error}") from hold_error
        finally:
            self._log_motion("freeze", reason=str(error), preserve_gripper_goal=preserve_gripper_goal,
                             confirmed=self._freeze_confirmed)

    def restore_gripper_torque_limit(self) -> None:
        """恢复夹爪力矩上限为配置 close_torque_limit。"""
        limit = int(self.cfg["gripper_ticks"]["close_torque_limit"])
        self.bus.write("Torque_Limit", "gripper", limit)

    def prepare_soft_place_gripper(
        self,
        bounds: Bounds,
        *,
        preload_offset_ticks: int = 8,
        torque_limit: int = 95,
        check_cancel: Callable[[], bool] | None = None,
        before_write_cancel: Callable[[], bool] | None = None,
    ) -> dict[str, int]:
        """两步 SOFT_PLACE 步骤 1：下探前卸载多余弹性预紧并降低夹爪力矩上限，防止碰压推偏绿块。"""
        cfg = self.cfg["gripper_ticks"]
        close_limit = int(cfg["close_torque_limit"])
        if not 20 <= int(torque_limit) <= close_limit:
            raise ValueError(f"Soft-place torque_limit {torque_limit} outside [20, {close_limit}]")
        if not 0 <= int(preload_offset_ticks) <= 30:
            raise ValueError(f"Soft-place preload_offset_ticks {preload_offset_ticks} outside [0, 30]")
        torque_written = False
        try:
            if check_cancel is not None and check_cancel():
                raise MotionCanceled("Guard canceled soft-place gripper preload unload")
            _, ticks = self.motor_snapshot()
            present = int(ticks["gripper"])
            low, high = cfg["holding_tick_range"]
            if not low <= present <= high:
                raise RuntimeError(f"Soft-place start gripper tick {present} outside holding_tick_range [{low}, {high}]")
            soft_goal = max(int(cfg["close_goal_tick"]), present - int(preload_offset_ticks))
            self._check_ticks({"gripper": soft_goal})
            if before_write_cancel is not None and before_write_cancel():
                raise MotionCanceled("Observation expired before soft-place preload unload write")
            self.bus.write("Torque_Limit", "gripper", int(torque_limit))
            torque_written = True
            if before_write_cancel is not None and before_write_cancel():
                raise MotionCanceled("Observation expired after soft-place torque write")
            self._write_goals({"gripper": soft_goal})
            readback = int(self.bus.read("Goal_Position", "gripper", normalize=False))
            self._check_goal_readback({"gripper": soft_goal}, {"gripper": readback}, "Soft-place preload unload")
            self._log_motion("soft_place_unload", present_tick=present, goal_tick=soft_goal,
                             torque_limit=int(torque_limit))
            return {"present_tick": present, "goal_tick": soft_goal, "torque_limit": int(torque_limit)}
        except BaseException as error:
            if torque_written:
                try:
                    self.restore_gripper_torque_limit()
                except Exception:
                    pass
            self._freeze_after_error(bounds, error, preserve_gripper_goal=False)
            raise

    def soft_guide_release_gripper(
        self,
        bounds: Bounds,
        *,
        guide_delta_ticks: int = 15,
        guide_dwell_s: float = 0.18,
        torque_limit: int = 95,
        check_cancel: Callable[[], bool] | None = None,
        before_write_cancel: Callable[[], bool] | None = None,
        on_gripper_write: Callable[[int], None] | None = None,
    ) -> dict[str, int]:
        """两步 SOFT_PLACE 步骤 2a：到位后增 tick 形成 ~1.5-2 mm 导向窄槽，驻留令蓝块竖直落座。"""
        cfg = self.cfg["gripper_ticks"]
        open_tick = int(cfg["open_tick"])
        close_limit = int(cfg["close_torque_limit"])
        if not 20 <= int(torque_limit) <= close_limit:
            raise ValueError(f"Soft-place torque_limit {torque_limit} outside [20, {close_limit}]")
        if not 1 <= int(guide_delta_ticks) <= 60:
            raise ValueError(f"Soft-place guide_delta_ticks {guide_delta_ticks} outside [1, 60]")
        try:
            if check_cancel is not None and check_cancel():
                raise MotionCanceled("Guard canceled soft-place guide release")
            _, ticks = self.motor_snapshot()
            start_tick = int(ticks["gripper"])
            guide_tick = min(open_tick, start_tick + int(guide_delta_ticks))
            self._check_ticks({"gripper": guide_tick})
            cal = self.bus.calibration["gripper"]
            step = int((cal.range_max - cal.range_min) * self.cfg["motion"]["gripper_step"] / 100.0)
            step = min(16, max(1, step))
            if before_write_cancel is not None and before_write_cancel():
                raise MotionCanceled("Observation expired before soft-place guide release write")
            self.bus.write("Torque_Limit", "gripper", int(torque_limit))
            command = start_tick
            while command != guide_tick:
                stamp = time.monotonic()
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled soft-place guide release")
                command += int(np.clip(guide_tick - command, -step, step))
                self._check_ticks({"gripper": command})
                if before_write_cancel is not None and before_write_cancel():
                    raise MotionCanceled("Observation expired before soft-place guide release write")
                self._write_goals({"gripper": command})
                if on_gripper_write is not None:
                    on_gripper_write(command)
                readback = int(self.bus.read("Goal_Position", "gripper", normalize=False))
                self._check_goal_readback({"gripper": command}, {"gripper": readback}, "Soft-place guide release")
                time.sleep(max(0.0, 0.025 - (time.monotonic() - stamp)))
            until = time.monotonic() + max(0.0, float(guide_dwell_s))
            while time.monotonic() < until:
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled soft-place guide dwell")
                time.sleep(0.02)
            _, live_ticks = self.motor_snapshot()
            end_tick = int(live_ticks["gripper"])
            if guide_tick > start_tick and end_tick < guide_tick - max(6, int(guide_delta_ticks) // 2):
                raise RuntimeError(
                    f"Soft-place guide opening stalled (start={start_tick}, target={guide_tick}, actual={end_tick})")
            self._log_motion("soft_place_guide", start_tick=start_tick, target_tick=guide_tick,
                             end_tick=end_tick, dwell_s=round(float(guide_dwell_s), 3))
            return {"start_tick": start_tick, "target_tick": guide_tick, "end_tick": end_tick}
        except BaseException as error:
            try:
                self.restore_gripper_torque_limit()
            except Exception:
                pass
            self._freeze_after_error(bounds, error, preserve_gripper_goal=False)
            raise

    def close_gripper_and_verify(self, q_hold_deg: np.ndarray, bounds: Bounds, *,
                                 check_cancel: Callable[[], bool] | None = None,
                                 before_write_cancel: Callable[[], bool] | None = None,
                                 verify_holding: bool = True) -> tuple[bool, int, int]:
        """保持前五轴在抓取姿态（deg），逐步闭爪并按所选模式确认完成。

        默认用位置、负载和停稳核验持物。关闭核验时，末条目标发出后定时等待，
        反馈仅用于记录和硬件范围检查。返回完成标志、末次位置（tick）和负载幅值。
        """
        cfg = self.cfg["gripper_ticks"]
        goal_tick = int(cfg["close_goal_tick"])
        low, high = cfg["holding_tick_range"]
        confirm = int(cfg.get("holding_confirm_frames", 4))
        try:
            if check_cancel is not None and check_cancel():
                raise MotionCanceled("Guard canceled gripper closure")
            pose, ticks = self.motor_snapshot()
            if not self._hold_settled_preload(q_hold_deg, pose[:5], bounds, before_write_cancel):
                self.send_stream_goal(q_hold_deg, None, bounds, actual_pose=pose,
                                      before_write_cancel=before_write_cancel)
            self._check_ticks({"gripper": goal_tick})
            calibration = self.bus.calibration["gripper"]
            step = int((calibration.range_max - calibration.range_min) * self.cfg["motion"]["gripper_step"] / 100)
            step = min(16, max(1, step))
            command = ticks["gripper"]
            # 限力并逐 tick 小步逼近闭合目标，降低单侧活动指突然推块的冲击。
            self.bus.write("Torque_Limit", "gripper", int(cfg["close_torque_limit"]))
            max_tick_delta = int(cfg.get("holding_max_tick_delta", 1))
            settle_s = float(cfg.get("holding_settle_s", 0.15))
            # 实录从开始闭爪到末条目标约 0.55 s。盲闭爪再等 0.40 s，
            # 对应近中区 P2 接触对照的 0.95 s 档。
            unverified_dwell_s = 0.40
            count = 0
            start = time.monotonic()
            deadline = start + 2.0
            tick, load = command, 0
            prev_tick: int | None = None
            goal_reached_s: float | None = None
            closing_started = False
            while time.monotonic() < deadline:
                stamp = time.monotonic()
                if check_cancel is not None and check_cancel():
                    raise MotionCanceled("Guard canceled gripper closure")
                if command != goal_tick:
                    command += int(np.clip(goal_tick - command, -step, step))
                    # 开始闭爪后允许目标被遮挡，继续按负载与位置核验。
                    if not closing_started and before_write_cancel is not None and before_write_cancel():
                        raise MotionCanceled("Observation expired before Goal_Position write")
                    self._write_goals({"gripper": command})
                    closing_started = True
                if command == goal_tick and goal_reached_s is None:
                    goal_reached_s = stamp if verify_holding else time.monotonic()
                tick = int(self.bus.read("Present_Position", "gripper", normalize=False))
                load = load_magnitude(self.bus.read("Present_Load", "gripper", normalize=False))
                self._check_ticks({"gripper": tick})
                tick_delta = None if prev_tick is None else abs(tick - prev_tick)
                prev_tick = tick
                # 仅在抵达闭合目标且指爪速度停稳（|Δtick| <= max_tick_delta）后累计持物帧，
                # 排除空抓闭合途中阻尼 PWM 引起的假阳性，并在目标到位后驻留 settle_s 确保压紧。
                settled = (command == goal_tick
                           and tick_delta is not None and tick_delta <= max_tick_delta)
                loaded = (verify_holding and settled
                          and low <= tick <= high and load >= cfg["min_holding_load"])
                count = count + 1 if loaded else 0
                now = stamp if verify_holding else time.monotonic()
                post_goal_s = None if goal_reached_s is None else now - goal_reached_s
                self._log_motion("grip_sample", command_tick=command, tick=tick, load=load,
                                 tick_delta=tick_delta, settled=settled,
                                 post_goal_s=None if post_goal_s is None else round(post_goal_s, 6),
                                 loaded_frames=count, elapsed_s=round(stamp - start, 6),
                                 holding_verification=verify_holding)
                if post_goal_s is not None:
                    if not verify_holding and post_goal_s >= unverified_dwell_s:
                        goal = int(self.bus.read("Goal_Position", "gripper", normalize=False))
                        self._check_goal_readback({"gripper": goal_tick}, {"gripper": goal}, "Gripper closure")
                        return True, tick, load
                    if verify_holding and tick < low:
                        return False, tick, load
                    if verify_holding and count >= confirm and post_goal_s >= settle_s:
                        return True, tick, load
                time.sleep(max(0.0, 0.025 - (time.monotonic() - stamp)))
            if not verify_holding:
                raise RuntimeError("Gripper closure command or dwell did not complete before timeout")
            return False, tick, load
        except BaseException as error:
            self._freeze_after_error(bounds, error)
            raise

    def hold_current_pose(self, bounds: Bounds, *, preserve_gripper_goal: bool = False) -> None:
        """同步写回六轴的实测 tick，将当前位置设为保持目标并回读核验。"""
        # 几何护栏触发时仍允许按原始反馈冻结，避免因当前姿态越界而无法停住。
        self._last_sent_q = None
        self._last_sent_gripper = None
        self._last_settled_goal = None
        self._last_settled_tol_deg = PRELOAD_GOAL_TOL_DEG
        self._last_settled_preload_bounds = None
        pose, ticks = self.motor_snapshot()
        if not np.isfinite(pose).all():
            raise ValueError("Cannot hold invalid motor feedback")
        preload_comm_error: OSError | None = None
        if preserve_gripper_goal:
            try:
                preserve = self._gripper_preload_valid(ticks, raise_on_comm_error=True)
            except OSError as comm_error:
                # 通信异常时禁止覆写原有夹爪闭合预载，先冻结前五轴再升级为不可恢复故障。
                preserve = True
                preload_comm_error = comm_error
        else:
            preserve = False
        motors = JOINTS if preserve else MOTORS
        expected = {name: ticks[name] for name in motors}
        try:
            self._write_goals(expected)
            goal_readback = self.bus.sync_read("Goal_Position", normalize=False)
        except OSError as comm_error:
            raise RuntimeError(f"Hold Goal_Position bus communication failed: {comm_error}") from comm_error
        self._check_goal_readback(expected, goal_readback, "Hold")
        if preload_comm_error is not None:
            raise RuntimeError(
                f"Gripper preload verification failed during hold (arm frozen, gripper goal preserved): "
                f"{preload_comm_error}") from preload_comm_error
        if preserve:
            if "gripper" in goal_readback:
                goal = int(goal_readback["gripper"])
                if not (self.cfg["gripper_ticks"]["close_goal_tick"] - 12 <= goal <= ticks["gripper"]):
                    raise RuntimeError("Hold Goal_Position readback invalidated the gripper preload")
            try:
                post_gripper_tick = int(self.bus.read("Present_Position", "gripper", normalize=False))
                self._check_ticks({"gripper": post_gripper_tick})
                if not self._gripper_preload_valid({"gripper": post_gripper_tick}, raise_on_comm_error=True):
                    raise RuntimeError("Hold preserved gripper preload lost torque, load or grip position")
            except (OSError, ValueError) as comm_error:
                raise RuntimeError(f"Hold post-write gripper preload check failed: {comm_error}") from comm_error
