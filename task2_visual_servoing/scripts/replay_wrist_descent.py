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


def replay_segment(cfg, kin, gate, run, history, rows, recorded):
    if not history or history[-1].get("wrist_mm") is None:
        raise ValueError(f"{run}: missing hover anchor before sample {rows[0]['sample_id']}")
    anchor = history[-1]
    top = anchor["wrist_mm"][2]
    machine = _pick_machine(cfg, kin, kin.bounds, False, table_z_mm=top-kin.cube_edge_mm, pick_only=True)
    if not machine.static_descent:
        raise ValueError("Wrist-only replay requires static descent")
    machine.state = State.IBVS_DESCENT
    machine._descent_anchor = np.asarray(anchor["wrist_mm"][:2])
    machine._descent_z = top + machine.cfg["hover_offset_mm"]
    tracker = WristBlueTracker(cfg, kin, yolo_gate=gate)

    def observe(row):
        raw = row.get("raw_bmp") or row.get("raw_png")
        if not raw or any(row.get(key) is None for key in ("receive_s", "q_image_deg", "dq_image_rad_s")):
            raise ValueError(f"{run}: no paired exposure at sample {row['sample_id']}")
        # 只读取本轮目录，即使日志里的绝对路径来自另一台机器。
        path = run / "wrist" / Path(raw).name
        bgr = cv2.imread(str(path))
        if bgr is None:
            raise ValueError(f"Cannot read {path}")
        return tracker.observe(bgr, row["receive_s"], np.asarray(row["q_image_deg"]),
                               np.asarray(row["dq_image_rad_s"]), top)

    for row in history:
        if ((row.get("raw_bmp") or row.get("raw_png")) and row.get("receive_s") is not None
                and row.get("q_image_deg") is not None and row.get("dq_image_rad_s") is not None):
            observe(row)
    previous, first = anchor, None
    gates, actions, errors = Counter(), Counter(), []
    for row in rows:
        obs = observe(row)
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
        action = machine.step(row["read_end_s"], q, qdot, obs, None)
        actions[action.kind.name] += 1
        if action.kind not in (ActionType.STREAM_JOINTS, ActionType.HOLD):
            first = dict(sample_id=row["sample_id"], action=action.kind.name,
                         reason=action.reason, tilt_deg=machine.last_grasp_tilt_deg)
    return dict(run=run.name, anchor_id=anchor["sample_id"], recorded_plunge=recorded,
                frames=len(rows), gates=dict(gates), max_xy_difference_mm=max(errors, default=None),
                actions=dict(actions), first=first)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="含 motion.jsonl 和 wrist 原图的运行目录")
    parser.add_argument("--cpu", action="store_true", help="强制用 CPU 重新运行 YOLO-Seg")
    args = parser.parse_args(argv)
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    gate_cfg = cfg["wrist_tracker"]["yolo_gate"].copy()
    if args.cpu:
        gate_cfg.update(device="cpu", cuda_graph=False)
    cv2.setNumThreads(1)
    gate = YoloBlueGate(gate_cfg)
    results = []
    try:
        for run in args.runs:
            for history, rows, recorded in segments(run / "motion.jsonl"):
                results.append(replay_segment(cfg, kin, gate, run, history, rows, recorded))
    finally:
        gate.close()
    complete = [r for r in results if r["recorded_plunge"]]
    planned = sum((r["first"] or {}).get("action") == "EXECUTE_GRASP" for r in complete)
    print(json.dumps(dict(device=gate.device, frames=sum(r["frames"] for r in results),
                          recorded=len(complete), planned=planned, segments=results),
                     ensure_ascii=False, allow_nan=False, indent=2))
    return 0 if complete and planned == len(complete) else 1


if __name__ == "__main__":
    raise SystemExit(main())
