"""关节空间平滑时间缩放与分段变速插值工具（零硬件/视觉依赖）。

数学特性：
- 仅改变标量路径参数 s(u) ∈ [0, 1]，中间位姿 q(u) = q0 + s(u) * (q1 - q0)
  100% 严格落在原关节空间直线段内，完整保留既有的 MuJoCo 碰撞与桌面净空校验。
- 默认采用五次多项式最小加加速度曲线（Minimum-Jerk）：
    s(u) = 10u³ - 15u⁴ + 6u⁵
  起止速度与加速度均为 0，消除起停抖动与搬运甩块；同时按峰值导数 1.875 反推步数，
  严格保证任意相邻帧的关节增量不超过单步安全上限。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

DEFAULT_PROFILE = "minimum_jerk"  # minimum_jerk | cosine | linear
DEFAULT_CONTROL_HZ = 40.0
DEFAULT_FAST_STEP_DEG = 1.0       # 40 Hz 下峰值 40°/s（均值 ~21.3°/s）
DEFAULT_FINE_STEP_DEG = 0.55      # 近桌精细段峰值 22°/s（均值 ~11.7°/s）
DEFAULT_GRIPPER_STEP = 2.0        # 40 Hz 下夹爪峰值 80%/s
DEFAULT_TRANSIT_SETTLE_FRAMES = 2
DEFAULT_PRECISE_SETTLE_FRAMES = 4

# 近桌下探、预抓取、放块以及带载/近框垂直抬升均使用精细慢速；其余空中搬运与回位走快速平滑段
FINE_WAYPOINTS = frozenset({"pick_pre", "pick_work", "pick_lift", "place_work", "place_up"})
# 纯空中中转路点（不拍照也不抓放），到达即平滑衔接下一段
TRANSIT_WAYPOINTS = frozenset({"pick_lift", "place_hover", "place_up"})

_PEAK_SLOPE = {
    "linear": 1.0,
    "cosine": math.pi / 2.0,
    "minimum_jerk": 1.875,
}


@dataclass(frozen=True)
class MotionSettings:
    """单段关节插值的完整安全参数。"""

    profile: str
    control_hz: float
    joint_step_deg: float
    gripper_step: float
    settle_frames: int
    acceleration: int

    @property
    def dt(self) -> float:
        return 1.0 / self.control_hz


def profile_scale(u: float, profile: str = DEFAULT_PROFILE) -> float:
    """将归一化时间 u ∈ [0, 1] 映射为平滑路径比例 s(u) ∈ [0, 1]。"""
    u = max(0.0, min(1.0, float(u)))
    if profile == "linear":
        return u
    if profile == "cosine":
        return 0.5 * (1.0 - math.cos(math.pi * u))
    if profile == "minimum_jerk":
        u2 = u * u
        u3 = u2 * u
        return u3 * (10.0 + u * (-15.0 + 6.0 * u))
    raise ValueError(f"未知插值曲线类型: {profile}（可选 linear | cosine | minimum_jerk）")


def resolve_acceleration(cfg: dict[str, Any] | None, *, default: int = 20) -> int:
    """读取配置中的舵机加速度寄存器值（安全范围 10–100）；未配置时保持旧默认值。"""
    motion_cfg = (cfg or {}).get("motion") or {}
    if "acceleration" not in motion_cfg or motion_cfg["acceleration"] is None:
        return int(default)
    accel = int(motion_cfg["acceleration"])
    if not 10 <= accel <= 100:
        raise ValueError(f"motion.acceleration={accel} 超出安全范围 [10, 100]")
    return accel


def resolve_motion_settings(
    cfg: dict[str, Any] | None,
    *,
    waypoint: str = "",
    default_acceleration: int = 20,
    max_step_deg: float = 2.5,
) -> MotionSettings:
    """按当前路点阶段与工位配置解析本段运动插值参数。"""
    motion_cfg = (cfg or {}).get("motion") or {}
    profile = str(motion_cfg.get("profile", DEFAULT_PROFILE)).strip().lower()
    if profile not in _PEAK_SLOPE:
        raise ValueError(f"motion.profile={profile} 无效（可选 linear | cosine | minimum_jerk）")

    control_hz = float(motion_cfg.get("control_hz", DEFAULT_CONTROL_HZ))
    if not 10.0 <= control_hz <= 60.0:
        raise ValueError(f"motion.control_hz={control_hz} 超出安全范围 [10, 60]")

    fast_step = float(motion_cfg.get("fast_step_deg", DEFAULT_FAST_STEP_DEG))
    fine_step = float(motion_cfg.get("fine_step_deg", DEFAULT_FINE_STEP_DEG))
    gripper_step = float(motion_cfg.get("gripper_step", DEFAULT_GRIPPER_STEP))
    if not (0.1 <= fine_step <= max_step_deg and 0.1 <= fast_step <= max_step_deg):
        raise ValueError(f"关节单步上限需在 [0.1, {max_step_deg}]° 之间")
    if not 0.5 <= gripper_step <= 6.0:
        raise ValueError(f"motion.gripper_step={gripper_step} 超出安全范围 [0.5, 6.0]")

    transit_settle = int(motion_cfg.get("transit_settle_frames", DEFAULT_TRANSIT_SETTLE_FRAMES))
    precise_settle = int(motion_cfg.get("precise_settle_frames", DEFAULT_PRECISE_SETTLE_FRAMES))
    if not (1 <= transit_settle <= 8 and 1 <= precise_settle <= 8):
        raise ValueError("停稳确认帧数需在 [1, 8] 之间")

    is_fine = waypoint in FINE_WAYPOINTS
    is_transit = waypoint in TRANSIT_WAYPOINTS
    return MotionSettings(
        profile=profile,
        control_hz=control_hz,
        joint_step_deg=fine_step if is_fine else fast_step,
        gripper_step=gripper_step,
        settle_frames=transit_settle if is_transit else precise_settle,
        acceleration=resolve_acceleration(cfg, default=default_acceleration),
    )


def plan_interpolation_fractions(
    start: np.ndarray,
    target: np.ndarray,
    *,
    joint_step_deg: float,
    gripper_step: float,
    profile: str = DEFAULT_PROFILE,
) -> np.ndarray:
    """生成插值比例序列 s_1, ..., s_N（末项恒为 1.0），并保证每步最大增量不超限。"""
    delta = np.abs(np.asarray(target, dtype=float) - np.asarray(start, dtype=float))
    limits = np.array([float(joint_step_deg)] * 5 + [float(gripper_step)], dtype=float)
    linear_steps = float(np.max(delta / limits)) if delta.size else 0.0
    if linear_steps <= 1e-9:
        return np.array([1.0], dtype=float)

    # 微小位姿修正（≤ 3 步）直接线性到位，避免 S 曲线对极短行程产生多余微小步
    active_profile = "linear" if linear_steps <= 3.0 else profile
    peak_slope = _PEAK_SLOPE[active_profile]
    count = max(1, math.ceil(linear_steps * peak_slope))
    u = np.arange(1, count + 1, dtype=float) / count
    if active_profile == "linear":
        fractions = u
    elif active_profile == "cosine":
        fractions = 0.5 * (1.0 - np.cos(math.pi * u))
    else:
        u2 = u * u
        fractions = (u2 * u) * (10.0 + u * (-15.0 + 6.0 * u))
    fractions[-1] = 1.0
    return fractions
