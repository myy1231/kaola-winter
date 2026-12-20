"""Render synthetic RGB-D at recorded descent poses. No camera frames are reconstructed."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.scene import Layout
from ..sim.sensors import Cameras
from .check_loaded_jaw import jaw_angles
from .compare_plunge_guards import challenges, frame, measure
from .replay_preclose import estimate_result
from .replay_sync_low_view import paired_samples
from .run_task2_pick_stack import _pick_machine


def render(report, reference, descent, fit):
    cfg = load_config()
    ref = report["reference"]
    if ref["name"] != reference.name or report["profile"] != cfg["gemini305"]["profile"]:
        raise ValueError("Reference run or profile mismatch")
    samples, _ = paired_samples(reference, report["profile"])
    q0 = np.array(samples[0]["joint_deg"])
    kin = SO101Kinematics(cfg)
    target = np.r_[ref["anchors_mm"]["contour"][:2], cfg["geometry"]["table_z_mm"] + kin.cube_edge_mm]
    layout = Layout(blue=(*target[:2], ref["yaw_deg"]), source=None)
    camera = Cameras(cfg, kin, "solid", 7, layout.blue[2])
    angle = jaw_angles(fit, 2146)[1]
    machine = _pick_machine(cfg, kin, kin.bounds, False)
    view = camera.vision
    bgr, depth, _, _ = frame(camera, camera.arm_layer(q0, angle), target, layout, "static", None)
    mask = view.mask(q0)
    top = view.top(bgr, depth, mask, 0.)
    contour = view.external(view.fit(bgr, depth, mask, 0.), bgr, depth, mask)
    if machine._external(0., top) is None or machine._external(0., contour) is None:
        raise ValueError("Unreliable synthetic reference")
    prior = contour.center_xyz_base_mm
    rows = []
    with (descent / "motion.jsonl").open() as stream:
        for line in stream:
            sample = json.loads(line)
            if sample["event"] != "descent":
                continue
            q = np.array(sample["joint_deg"])
            layer = camera.arm_layer(q, angle)
            # Challenge every historical dropout. Logged measurements never reach the estimators.
            for name, delta in challenges(sample["gemini_mm"] is None):
                bgr, depth, visible, _ = frame(camera, layer, target+delta, layout, name, None)
                stamp = {"stale": -machine.cfg["external_max_age_s"]-.01, "future": .01}.get(name, 0.)
                estimates, mask, _, _, source = measure(view, q, stamp, bgr, depth, prior)
                estimates["unseeded"] = view.external(view.fit(bgr, depth, mask, stamp), bgr, depth, mask)
                row = dict(id=sample["sample_id"], fault=name, tcp_z=sample["tcp_mm"][2],
                           visible=int(visible.sum()), kept=int((visible & (mask == 0)).sum()), source=source)
                for key, est in estimates.items():
                    anchor = top.center_xyz_base_mm if key == "top" else prior
                    row[key] = estimate_result(machine, est, anchor, 0.)
                rows.append(row)
    if not rows:
        raise ValueError("No descent poses")
    return dict(synthetic=True, run=descent.name, blue=layout.blue, angle_deg=angle, rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path, help="JSON from replay_sync_low_view")
    parser.add_argument("reference", type=Path)
    parser.add_argument("descent", type=Path)
    parser.add_argument("fit", type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    print(json.dumps(render(json.loads(args.report.read_text()), args.reference, args.descent,
                            json.loads(args.fit.read_text())), indent=2, allow_nan=False))
