"""关节空间 Minimum-Jerk 分段变速插值算法与安全参数单元测试。"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
from kaola_arm.motion import (
    plan_interpolation_fractions,
    profile_scale,
    resolve_acceleration,
    resolve_motion_settings,
)

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("profile", ["linear", "cosine", "minimum_jerk"])
def test_profiles_respect_step_limit_and_monotonic_endpoints(profile: str) -> None:
    start = np.array([0.0, -50.0, 30.0, 80.0, -90.0, 45.0])
    target = np.array([35.0, 20.0, -10.0, 40.0, -60.0, 22.0])
    step_deg = 1.0
    grip_step = 2.0

    fracs = plan_interpolation_fractions(
        start,
        target,
        joint_step_deg=step_deg,
        gripper_step=grip_step,
        profile=profile,
    )
    assert len(fracs) >= 2
    assert fracs[-1] == pytest.approx(1.0)
    assert np.all(np.diff(np.r_[0.0, fracs]) >= -1e-12)

    traj = start[None, :] + fracs[:, None] * (target - start)[None, :]
    full = np.vstack([start[None, :], traj])
    diffs = np.abs(np.diff(full, axis=0))
    # 关键安全不变量：任意单步五轴增量严格不超过 step_deg，夹爪增量不超过 grip_step
    assert float(np.max(diffs[:, :5])) <= step_deg + 1e-6
    assert float(np.max(diffs[:, 5])) <= grip_step + 1e-6

    if profile == "minimum_jerk":
        # S 曲线起止步幅远小于中段峰值步幅（柔和加减速，无阶跃冲击）
        mid = len(diffs) // 2
        assert diffs[0, 1] < diffs[mid, 1] * 0.1
        assert diffs[-1, 1] < diffs[mid, 1] * 0.1


def test_minimum_jerk_is_substantially_faster_than_legacy_20hz_linear() -> None:
    start = np.array([0.0, -55.0, 30.0, 85.0, -90.0, 45.0])
    target = np.array([0.0, 25.0, -20.0, 45.0, -90.0, 45.0])  # 80° 大行程空中移动

    legacy_steps = int(np.ceil(80.0 / 0.6))
    legacy_time_s = legacy_steps * 0.05  # 原 20 Hz 线性插值名义耗时 6.7 s

    fast = resolve_motion_settings({}, waypoint="place_hover")
    fracs = plan_interpolation_fractions(
        start,
        target,
        joint_step_deg=fast.joint_step_deg,
        gripper_step=fast.gripper_step,
        profile=fast.profile,
    )
    new_time_s = len(fracs) * fast.dt
    assert new_time_s < legacy_time_s * 0.65


def test_waypoint_segmentation_and_config_validation() -> None:
    cfg = json.loads((ROOT / "config" / "local.json").read_text(encoding="utf-8"))

    fast = resolve_motion_settings(cfg, waypoint="place_hover")
    fine = resolve_motion_settings(cfg, waypoint="pick_work")
    lift = resolve_motion_settings(cfg, waypoint="pick_lift")
    place_up = resolve_motion_settings(cfg, waypoint="place_up")
    home = resolve_motion_settings(cfg, waypoint="")

    assert fast.joint_step_deg == pytest.approx(0.75)
    assert fast.settle_frames == 2
    assert fast.acceleration == 25

    assert fine.joint_step_deg == pytest.approx(0.55)
    assert fine.settle_frames == 4

    assert lift.joint_step_deg == pytest.approx(0.55)
    assert lift.settle_frames == 2

    assert place_up.joint_step_deg == pytest.approx(0.55)
    assert place_up.settle_frames == 2

    assert home.joint_step_deg == pytest.approx(0.75)
    assert home.settle_frames == 4

    # 未配置 motion 时保持默认加速度 20，确保旧单元测试完全兼容
    assert resolve_acceleration({}, default=20) == 20

    with pytest.raises(ValueError):
        resolve_motion_settings({"motion": {"control_hz": 120.0}})
    with pytest.raises(ValueError):
        resolve_motion_settings({"motion": {"fast_step_deg": 4.0}})
    with pytest.raises(ValueError):
        resolve_motion_settings({"motion": {"acceleration": 200}})
    with pytest.raises(ValueError):
        profile_scale(0.5, "invalid_curve")
