"""只在规定轨迹上评估四路下探观测。相同的 RGB-D、反馈、时间戳和生产守卫。"""

import argparse
from collections import Counter
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import State
from ..core.kinematics import SO101Kinematics
from ..sim.scene import Layout
from ..sim.sensors import Cameras
from .check_loaded_jaw import jaw_angles
from .check_plunge_visibility import plunge_samples
from .run_task2_pick_stack import _pick_machine
from .test_task2_pbvs_sim_offline import observation, rotation_z

METHODS = ("top", "contour", "adaptive", "bounded")


def challenges(enabled):
    """除静止对照外均须拒绝。移块是瞬间改摆的观测压力测试，不是接触力学。"""
    yield "static", np.zeros(3)
    if enabled:
        for name in ("removed", "color_lost", "depth_lost", "stale", "future"):
            yield name, np.zeros(3)
        for distance in (8., 12.):
            for deg in range(0, 360, 45):
                angle = np.deg2rad(deg)
                yield f"push_{distance:g}_{deg}", distance*np.array([np.cos(angle), np.sin(angle), 0.])
            yield f"raise_{distance:g}", np.array([0., 0., distance])


def add_noise(rgb, depth, rng):
    """合成 0.6 mm 深度噪声与深度不连续处的空洞，不使用目标掩膜。"""
    kernel = np.ones((3, 3), np.uint8)
    edges = cv2.morphologyEx(depth, cv2.MORPH_GRADIENT, kernel) > 8.
    valid = depth > 0
    depth[valid] += rng.normal(0., .6, valid.sum()).astype(np.float32)
    depth[edges & (rng.random(depth.shape) < .32)] = 0.
    cv2.GaussianBlur(rgb, (3, 3), .65, dst=rgb)


def frame(cam, layer, position, layout, fault, rng):
    cube = None if fault == "removed" else observation(position, layout.blue[2])
    rgb, depth, _ = cam.gem.render(None, cube, noise=False)
    target = depth != cam.gem.table
    if layout.riser_mm:
        top = np.r_[layout.blue[:2], cam.gem.table_z+layout.riser_mm]
        cam.gem._box(rgb, depth, top, rotation_z(layout.blue[2]),
                     np.array([50., 50., layout.riser_mm]), (120, 122, 120))
    arm = layer.composite(rgb, depth)
    if rng is not None:
        add_noise(rgb, depth, rng)
    if fault == "color_lost":
        rgb.fill(0)
    if fault == "depth_lost":
        depth.fill(0.)
    return rgb, depth, (target & ~arm & (cam.gem.roi != 0)), arm


def measure(view, q, stamp, rgb, depth, prior):
    """返回各路实测估计与评分需要的可见区域。无几何标签、命令或目标坐标输入。"""
    full = view.mask(q)
    top = view.top(rgb, depth, full, stamp)
    pose = view.fit(rgb, depth, full, stamp, prior)
    contour = view.external(pose, rgb, depth, full)
    gated = view.depth_mask(q, depth, prior)
    adjusted = pose if np.array_equal(gated, full) else view.fit(rgb, depth, gated, stamp, prior)
    adaptive = view.external(adjusted, rgb, depth, gated)
    bounded, used, source = view.bounded(q, rgb, depth, stamp, prior, contour)
    return dict(top=top, contour=contour, adaptive=adaptive, bounded=bounded), full, gated, used, source


def score(machine, now, q, est, anchor, truth):
    machine._descent_external = anchor.copy()
    ok = machine.final_grasp_observation_ok(now, q, None, est)
    if est is None:
        return dict(ok=ok, reason="missing")
    delta = est.center_xyz_base_mm - anchor
    error = est.center_xyz_base_mm - truth
    reason = None
    if not ok:
        if machine._external(now, est) is None:
            reason = "invalid"
        elif np.linalg.norm(delta) > machine.cfg["push_shift_mm"]:
            reason = "shift"
        else:
            reason = "tcp_corridor"
    return dict(ok=bool(ok), reason=reason, confidence=float(est.confidence),
                shift_mm=float(np.linalg.norm(delta)), error_mm=error.tolist())


def summarize(rows):
    summary = {}
    for name in METHODS:
        nominal = [r[name] for r in rows if r["fault"] == "static"]
        faults = [r for r in rows if r["fault"] != "static"]
        errors = [np.linalg.norm(r["error_mm"]) for r in nominal if r["ok"]]
        summary[name] = dict(static=len(nominal), accepted=len(errors),
                             blocked=dict(Counter(r["reason"] for r in nominal if not r["ok"])),
                             p95_error_mm=float(np.percentile(errors, 95)) if errors else None,
                             faults=len(faults), missed=[(r["index"], r["fault"]) for r in faults if r[name]["ok"]])
    return summary


def compare(fit, *, profile="848x530", riser_mm=0., yaw_deg=8., every=1,
            faults=False, noise=False, seed=7, lag_steps=0):
    if every < 1 or not 0 <= riser_mm <= 30 or not 0 <= yaw_deg < 90 or seed < 0 or lag_steps < 0:
        raise ValueError("Invalid sampling stride, riser, yaw or random seed")
    cfg = load_config()
    cfg["gemini305"]["profile"] = [*map(int, profile.split("x")), 30]
    kin = SO101Kinematics(cfg)
    layout = Layout(blue=(*Layout().blue[:2], yaw_deg), riser_mm=riser_mm)
    target = np.r_[layout.blue[:2], cfg["geometry"]["table_z_mm"] + kin.cube_edge_mm + riser_mm]
    hover, pregrasp, path = plunge_samples(cfg, kin, layout)
    cam = Cameras(cfg, kin, "solid", seed, yaw_deg)
    view = cam.vision
    angle = jaw_angles(fit, 2146)[1] if fit is not None else None
    machine = _pick_machine(cfg, kin, kin.bounds, False)
    machine.state = State.FINAL_GRASP
    machine._plunge_xy = kin.forward_tcp(pregrasp)[:2, 3]
    rgb, depth, _, _ = frame(cam, cam.arm_layer(hover, angle), target, layout, "static",
                             np.random.default_rng(seed) if noise else None)
    mask = view.mask(hover)
    top = view.top(rgb, depth, mask, 0.)
    contour = view.external(view.fit(rgb, depth, mask, 0.), rgb, depth, mask)
    if machine._external(0., top) is None or machine._external(0., contour) is None:
        raise ValueError("Cannot construct reliable hover measurements")
    prior = contour.center_xyz_base_mm
    anchors = dict(top=top.center_xyz_base_mm, contour=prior, adaptive=prior, bounded=prior)
    rows = []
    for step, (index, q) in enumerate(path):
        if step % every and step != len(path)-1:
            continue
        layer = cam.arm_layer(q, angle)
        # 只对反馈错位。几何按当前真实姿态渲染，守卫和 FK 只能读到滞后的编码器。
        feedback = path[step-lag_steps][1] if step >= lag_steps else pregrasp
        now = index / cfg["motion"]["control_hz"]
        for j, (name, delta) in enumerate(challenges(faults)):
            rng = np.random.default_rng([seed, index, j]) if noise else None
            rgb, depth, visible, arm = frame(cam, layer, target+delta, layout, name, rng)
            age = dict(stale=machine.cfg["external_max_age_s"]+.01, future=-.01).get(name, 0.)
            estimates, full, gated, used, source = measure(view, feedback, now-age, rgb, depth, prior)
            metrics = {key: score(machine, now, feedback, est, anchors[key], target+delta)
                       for key, est in estimates.items()}
            restored = (full != 0) & (gated == 0)
            rows.append(dict(index=index, fault=name, max_joint_offset_deg=float(np.max(abs(feedback-q))),
                             visible_px=int(visible.sum()),
                             after_fk_px=int((visible & (full == 0)).sum()),
                             recovered_px=int((visible & restored).sum()),
                             arm_recovered_px=int((arm & restored).sum()), bounded_source=source,
                             bounded_arm_recovered_px=int((arm & (full != 0) & (used == 0)).sum()),
                             **metrics))
    return dict(profile=profile, riser_mm=riser_mm, yaw_deg=yaw_deg, seed=seed, noise=noise,
                every=every, lag_steps=lag_steps, fitted_open_deg=angle,
                anchors_mm={k: v.tolist() for k, v in anchors.items()},
                summary=summarize(rows), rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fit", type=Path, help="JSON from fit_mujoco_jaw, otherwise nominal opening")
    parser.add_argument("--profile", choices=("848x530", "1280x800"), default="848x530")
    parser.add_argument("--riser-mm", type=float, default=0.)
    parser.add_argument("--yaw-deg", type=float, default=8.)
    parser.add_argument("--every", type=int, default=1, help="Plunge stride, always includes the last point")
    parser.add_argument("--faults", action="store_true")
    parser.add_argument("--noise", action="store_true")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--lag-steps", type=int, default=0, help="Use older feedback by this many path points")
    args = parser.parse_args()
    args.fit = json.loads(args.fit.read_text()) if args.fit else None
    cv2.setNumThreads(1)
    print(json.dumps(compare(**vars(args)), allow_nan=False))
