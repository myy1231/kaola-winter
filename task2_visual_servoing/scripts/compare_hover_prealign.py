"""从同一实录的初始悬停决策出发，对照两条路径直到闭爪前。只读、无设备。"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from ..config.loader import load_config
from ..control.ibvs_controller import StackedIBVSController
from ..core.kinematics import SO101Kinematics, wrap_angle_90
from . import replay_static_pick as replay


def read_hover(path: Path):
    """配对一次成功的初始移动与其后首个腕部定位，取消重试不跨段拼接。"""
    sample = anchor = done = None
    if path.is_dir():
        path = path / "motion.jsonl"
    with path.open(encoding="utf-8") as records:
        for line in records:
            row = json.loads(line)
            if row["event"] == "pick_sample":
                sample = row
                if (done is not None and row["state"] == "IBVS_TRACK"
                        and row.get("wrist_yaw_deg") is not None and row.get("wrist_mm") is not None):
                    return anchor, done, sample
            elif row["event"] == "pick_decision" and row["action"] == "SMOOTH_MOVE":
                anchor = sample if row["reason"] == "Initial hover" else None
                done = None
            elif row["event"] == "smooth_done" and anchor is not None:
                done = row if row["label"] == "M2.1 Initial hover" else None
    raise ValueError("No completed initial hover with wrist yaw")


def compare(job):
    from ..sim.response import EncoderPlant, Response

    path, model, profile = job
    result = {"log": str(path), "profile": profile}
    try:
        anchor, done, wrist = read_hover(path)
        if anchor.get("gemini_yaw_deg") is None or anchor.get("gemini_mm") is None:
            raise ValueError("Missing initial Gemini pose")
        q = np.asarray(anchor["joint_deg"], float)
        ext = np.asarray(anchor["gemini_mm"], float)
        yaw = float(anchor["gemini_yaw_deg"])
        blue = np.asarray(wrist["wrist_mm"], float)
        if q.shape != (5,) or ext.shape != (3,) or blue.shape != (3,):
            raise ValueError("Invalid joint or position dimensions")
        blue[2] = ext[2]
        measured_yaw = float(wrist["wrist_yaw_deg"])
        if not np.isfinite(np.r_[q, ext, yaw, blue, measured_yaw]).all():
            raise ValueError("Nonfinite observation")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return dict(result, skipped=str(exc))
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    controller = StackedIBVSController(cfg, kin)
    start = replay.Start(str(path), anchor["sample_id"], q, q.copy(), blue, ext, measured_yaw, False)
    result.update(sample_id=start.sample_id, gemini_yaw_deg=yaw,
                  observed_yaw_gap_deg=abs(wrap_angle_90(yaw-measured_yaw)),
                  observed_xy_gap_mm=float(np.linalg.norm(ext[:2]-blue[:2])),
                  observed_move_s=done["t"]-anchor["t"])

    def pose(joints):
        tcp = kin.forward_tcp(joints)[:3, 3]
        roll = controller.roll_error_for_yaw(joints, measured_yaw)
        return dict(xy_mm=float(np.linalg.norm(tcp[:2]-blue[:2])), yaw_deg=abs(roll),
                    z_above_top_mm=float(tcp[2]-blue[2]))

    result["recorded_handoff"] = pose(np.asarray(wrist["joint_deg"]))
    for enabled in (False, True):
        plant = EncoderPlant(kin, q, Response.parse(model))
        metrics = result["prealign" if enabled else "baseline"] = {}
        sample = None

        def trace(t, event):
            nonlocal sample
            if event["event"] in ("pick_sample", "descent"):
                sample = event
            if event["event"] == "pick_plunge":
                metrics["target_xy_mm"] = event["target_xy_mm"]
            if event["event"] == "smooth_done" and event["label"] == "M2.1 plunge":
                metrics["plunge_s"] = t - metrics["start_s"]
            if event["event"] == "pick_grip":
                joints = np.asarray(event["pre_close_deg"])
                gaps = kin.open_jaw_gaps(joints, kin.jaw_target(joints, blue, measured_yaw))
                xy = kin.forward_tcp(joints)[:2, 3]
                metrics["preclose"] = dict(**pose(joints), t_s=metrics["plunge_s"],
                                            gap_mm=gaps.minimum_mm,
                                            target_error_mm=float(np.linalg.norm(xy-metrics["target_xy_mm"])))
                raise _GripReached
            if event["event"] != "pick_decision":
                return
            if event["reason"] == "Initial hover":
                metrics.update(mode=event["hover_prealign"], start_s=t)
            if event["action"] == "EXECUTE_GRASP":
                stage = "pregrasp"
            elif event["state"] == "IBVS_DESCENT":
                stage = "descent"
            elif sample["state"] == "IBVS_TRACK":
                stage = "handoff"
            else:
                return
            if stage not in metrics:
                metrics[stage] = dict(t_s=t-metrics["start_s"], **pose(plant.at(t)))

        try:
            replay.run_control(cfg, kin, start, plant, profile, False, acquire_yaw_deg=yaw,
                               hover_prealign=enabled, trace=trace)
        except _GripReached:
            pass
        except (ValueError, RuntimeError) as exc:
            metrics["failure"] = str(exc)
    return result


class _GripReached(Exception):
    """取模拟闭爪事件中的闭合前读位，忽略桩值负载及持物。"""


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+")
    parser.add_argument("--sim-root", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--sweep", action="store_true", help="六组相机频率、延时与像素扰动")
    args = parser.parse_args(argv)
    response = args.sim_root / "task2_visual_servoing/sim/data/encoder_response_20261220.json"
    model = json.loads(response.read_text(encoding="utf-8"))["model"]
    profiles = replay.PROFILES if args.sweep else replay.PROFILES[:1]
    jobs = [(path, model, profile) for path in args.logs for profile in profiles]
    with ProcessPoolExecutor(max_workers=args.jobs, initializer=replay.attach_sim, initargs=(args.sim_root,)) as pool:
        rows = list(pool.map(compare, jobs))
    print(json.dumps(rows, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
