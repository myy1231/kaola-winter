"""只读回放 M2.1 缓降原图，复算腕部定位和第一次抓取决策。后续五轴反馈仍来自实录。"""

from __future__ import annotations

import argparse
from collections import Counter, deque
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import ActionType, State
from ..core.kinematics import SO101Kinematics
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..perception.wrist_tracker import WristBlueTracker, YoloBlueGate
from .run_task2_pick_stack import _pick_machine


def segments(path: Path):
    """按本轮进入缓降前的跟踪样本分段，保留中途终止的尾段。"""
    warmup, descent = deque(maxlen=12), []
    with path.open(encoding="utf-8") as records:
        for line in records:
            row = json.loads(line)
            event = row["event"]
            if descent and event in ("pick_sample", "pick_plunge"):
                yield tuple(warmup), descent, event == "pick_plunge"
                warmup.clear()
                descent = []
            if event == "pick_sample":
                warmup.append(row)
            elif event == "descent":
                descent.append(row)
        if descent:
            yield tuple(warmup), descent, False


def _recorded_external(row, top):
    """从同一控制周期还原桌面 RGB 观测。日志 XYZ 取了三位小数，Z 用原定高。"""
    if row.get("gemini_mm") is None:
        return None
    xyz = np.asarray(row["gemini_mm"], dtype=float)
    if (xyz.shape != (3,) or not np.isfinite(xyz).all() or abs(xyz[2] - top) > .001
            or any(row.get(k) is None for k in
                   ("gemini_s", "gemini_yaw_deg", "confidence", "gemini_shift_margin_mm"))):
        raise ValueError(f"Invalid paired Gemini RGB at sample {row['sample_id']}")
    return ExternalCubeEstimate(np.r_[xyz[:2], top], top, 0, None, row["confidence"], (0, 0, 0, 0),
                                row["gemini_s"], row["gemini_yaw_deg"], row["gemini_shift_margin_mm"])


def replay_segment(cfg, kin, gate, run, history, rows, recorded, *, dual_camera=False):
    if not history or history[-1].get("wrist_mm") is None:
        raise ValueError(f"{run}: missing hover anchor before sample {rows[0]['sample_id']}")
    anchor = history[-1]
    top = anchor["tracking_top_z_mm"] if dual_camera else anchor["wrist_mm"][2]
    machine = _pick_machine(cfg, kin, kin.bounds, False, table_z_mm=top-kin.cube_edge_mm, pick_only=True)
    if not machine.static_descent:
        raise ValueError("Wrist-only replay requires static descent")
    machine.state = State.IBVS_DESCENT
    machine._descent_anchor = np.asarray(anchor["wrist_mm"][:2])
    machine._descent_z = top + machine.cfg["hover_offset_mm"]
    if dual_camera:
        ext = machine._external(anchor["read_end_s"], _recorded_external(anchor, top))
        if ext is None:
            raise ValueError(f"{run}: missing valid Gemini hover anchor")
        machine._descent_external = ext.center_xyz_base_mm.copy()
    tracker = WristBlueTracker(cfg, kin, yolo_gate=gate)

    def observe(row, external):
        raw = row.get("raw_bmp") or row.get("raw_png")
        if not raw or any(row.get(key) is None for key in ("receive_s", "q_image_deg", "dq_image_rad_s")):
            raise ValueError(f"{run}: no paired exposure at sample {row['sample_id']}")
        # 只读取本轮目录，即使日志里的绝对路径来自另一台机器。
        path = run / "wrist" / Path(raw).name
        bgr = cv2.imread(str(path))
        if bgr is None:
            raise ValueError(f"Cannot read {path}")
        return tracker.observe(bgr, row["receive_s"], np.asarray(row["q_image_deg"]),
                               np.asarray(row["dq_image_rad_s"]), top, external=external)

    for row in history:
        if ((row.get("raw_bmp") or row.get("raw_png")) and row.get("receive_s") is not None
                and row.get("q_image_deg") is not None and row.get("dq_image_rad_s") is not None):
            ext = machine._external(row["read_end_s"], _recorded_external(row, top)) if dual_camera else None
            warm = observe(row, ext)
            if dual_camera and row is anchor and warm is not None:
                machine._descent_anchor = warm.center_base_mm[:2].copy()
    previous, first = anchor, None
    gates, actions, errors = Counter(), Counter(), []
    for row in rows:
        external = _recorded_external(row, top) if dual_camera else None
        obs = observe(row, machine._external(row["read_end_s"], external) if dual_camera else None)
        gates["missing" if obs is None else obs.gate_source] += 1
        if obs is not None and row.get("wrist_mm") is not None:
            errors.append(float(np.linalg.norm(obs.center_base_mm[:2]-row["wrist_mm"][:2])))
        if first is not None:
            continue  # 仍统计后续原图，不把实录关节当成新指令的响应。
        q = np.asarray(row["joint_deg"])
        dt = row["joint_s"] - previous["joint_s"]
        if dt <= 0:
            raise ValueError(f"{run}: joint clock reversed at sample {row['sample_id']}")
        qdot = np.deg2rad(q-previous["joint_deg"]) / max(.001, dt)
        previous = row
        action = machine.step(row["read_end_s"], q, qdot, obs, external)
        actions[action.kind.name] += 1
        if action.kind not in (ActionType.STREAM_JOINTS, ActionType.HOLD):
            first = dict(sample_id=row["sample_id"], action=action.kind.name,
                         reason=action.reason, tilt_deg=machine.last_grasp_tilt_deg)
            if dual_camera:
                first["dual_camera_xy_diff_mm"] = machine.last_dual_camera_xy_diff_mm
                first["pan_correction_deg"] = kin.pan_correction_deg(np.asarray(row["q_image_deg"]))
    return dict(run=run.name, anchor_id=anchor["sample_id"], recorded_plunge=recorded,
                frames=len(rows), gates=dict(gates), max_xy_difference_mm=max(errors, default=None),
                actions=dict(actions), first=first)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="含 motion.jsonl 和 wrist 原图的运行目录")
    parser.add_argument("--cpu", action="store_true", help="强制用 CPU 重新运行 YOLO-Seg")
    parser.add_argument("--dual-camera", action="store_true", help="按实录 Gemini 同周期观测与悬停锚点复核双机门限")
    args = parser.parse_args(argv)
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    gate_cfg = cfg["wrist_tracker"]["yolo_gate"].copy()
    if args.cpu:
        gate_cfg.update(device="cpu", cuda_graph=False)
    cv2.setNumThreads(1)
    gate = YoloBlueGate(gate_cfg)
    results, missing = [], []
    try:
        for run in args.runs:
            start = len(results)
            for history, rows, recorded in segments(run / "motion.jsonl"):
                results.append(replay_segment(cfg, kin, gate, run, history, rows, recorded,
                                              dual_camera=args.dual_camera))
            if len(results) == start:
                missing.append(run.name)
    finally:
        gate.close()
    complete = [r for r in results if r["recorded_plunge"]]
    planned = sum((r["first"] or {}).get("action") == "EXECUTE_GRASP" for r in complete)
    report = dict(device=gate.device, frames=sum(r["frames"] for r in results),
                  recorded=len(complete), planned=planned, segments=results)
    if args.dual_camera:
        # 也要统计实录曾被门卫中止、没有 pick_plunge 的段落。
        checked = [r["first"] for r in results if (r["first"] or {}).get("dual_camera_xy_diff_mm") is not None]
        report.update(no_descent=missing, dual_checked=len(checked),
                      dual_planned=sum(a["action"] == "EXECUTE_GRASP" for a in checked))
    print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    if args.dual_camera:
        return 0 if results and not missing and report["dual_planned"] == len(results) else 1
    return 0 if complete and planned == len(complete) else 1


if __name__ == "__main__":
    raise SystemExit(main())
