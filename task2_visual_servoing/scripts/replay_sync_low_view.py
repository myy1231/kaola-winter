"""Replay paired M2.1 Gemini observations with the saved FK mask and corrected depth."""

import argparse
from collections import Counter
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.sensors import Cameras
from .replay_preclose import estimate_result
from .run_task2_pick_stack import _pick_machine


def paired_samples(folder, profile):
    """Count each saved frame once. Keep the first decision time for repeated frames."""
    samples = []
    seen = set()
    missing = []
    repeats = []
    recording = None
    with (folder / "motion.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            if row["event"] == "pick_recording":
                recording = row
            if row["event"] != "pick_sample":
                continue
            if not row.get("gemini_npz"):
                missing.append(row["sample_id"])
                continue
            stamp = row["gemini_frame_s"]
            name = Path(row["gemini_npz"]).name
            if (name != f"{round(stamp * 1e9)}.npz"
                    or (row["gemini_mm"] is not None and row["gemini_s"] != stamp)):
                raise ValueError(f"Frame mismatch at {folder}:{row['sample_id']}")
            if name in seen:
                repeats.append(row["sample_id"])
                continue
            seen.add(name)
            samples.append(row)
    if not samples or recording is None or recording["profile"] != profile:
        raise ValueError(f"No matching Gemini recording in {folder}")
    return samples, dict(unpaired_ids=missing, repeated_ids=repeats, unique=len(samples))


def load_frame(folder, sample, shape):
    path = folder / "gemini" / Path(sample["gemini_npz"]).name
    with np.load(path, allow_pickle=False) as archive:
        bgr, z, mask = (archive[key] for key in ("bgr", "depth_mm", "robot_mask"))
        if (float(archive["timestamp_s"]) != sample["gemini_frame_s"]
                or bgr.shape != (*shape, 3) or z.shape != shape or mask.shape != shape
                or bgr.dtype != np.uint8 or z.dtype != np.float32 or mask.dtype != np.uint8):
            raise ValueError(f"Invalid paired RGB-D frame: {path}")
    return bgr, z, mask


def stats(values):
    if not values:
        return None
    return dict(zip(("min", "median", "p95", "max"), np.percentile(values, [0, 50, 95, 100]).tolist()))


def summarize(rows):
    result = dict(frames=len(rows), tcp_z_mm=stats([r["tcp_z_mm"] for r in rows]),
                  age_ms=stats([r["age_ms"] for r in rows]),
                  log_matches=sum(r["log_match"] for r in rows),
                  mask_fraction=stats([r["mask_fraction"] for r in rows]))
    for key in ("top", "contour", "unseeded", "retry2"):
        estimates = [r[key] for r in rows]
        result[key] = dict(status=dict(Counter(e["status"] for e in estimates)),
                           shift_mm=stats([e["shift_mm"] for e in estimates if "shift_mm" in e]),
                           wrist_xy_mm=stats([e["wrist_xy_mm"] for e in estimates if "wrist_xy_mm" in e]))
    return result


def replay(reference, runs):
    """The reference is a disjoint static run at the same layout, never an evaluation frame."""
    if len({p.resolve() for p in [reference, *runs]}) != len(runs) + 1:
        raise ValueError("Reference and evaluation directories must be distinct")
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    view = Cameras(cfg, kin, "light", 7, 0.).vision
    machine = _pick_machine(cfg, kin, kin.bounds, False)
    profile = cfg["gemini305"]["profile"]
    report = dict(profile=profile, push_limit_mm=view.push_limit, runs={})
    anchors = {}
    region = None
    for folder in [reference, *runs]:
        if folder.name in report["runs"]:
            raise ValueError("Duplicate run name")
        samples, counts = paired_samples(folder, profile)
        rows = []
        for sample in samples:
            bgr, z, mask = load_frame(folder, sample, view.roi.shape)
            stamp, now = sample["gemini_frame_s"], sample["read_end_s"]
            top = view.top(bgr, z, mask, stamp)
            pose = view.fit(bgr, z, mask, stamp, anchors.get("contour"))
            contour = view.external(pose, bgr, z, mask)
            # Same saved mask for every fit. No joint interpolation or local unmasking.
            direct = contour
            retry = contour
            if folder != reference:
                direct = view.external(view.fit(bgr, z, mask, stamp), bgr, z, mask)
                if contour is None:
                    retry_pose = view.fit(bgr, z, mask, stamp, anchors["contour"], erode_px=2)
                    retry = view.external(retry_pose, bgr, z, mask)
            logged = sample["gemini_mm"]
            match = (top is None and logged is None) or (
                top is not None and logged is not None and
                np.allclose(top.center_xyz_base_mm, logged, rtol=0, atol=.000501))
            row = dict(sample_id=sample["sample_id"], state=sample["state"], timestamp_s=stamp,
                       age_ms=(now-stamp)*1000, tcp_z_mm=sample["tcp_mm"][2], log_match=bool(match),
                       yaw_deg=None if pose is None else float(pose.yaw_deg))
            estimates = dict(top=top, contour=contour)
            if folder != reference:
                estimates.update(unseeded=direct, retry2=retry)
            for key, est in estimates.items():
                if folder == reference:
                    if machine._external(now, est) is None:
                        raise ValueError(f"Unreliable {key} reference at {stamp}")
                    row[key] = est.center_xyz_base_mm.tolist()
                    continue
                anchor = anchors["top" if key == "top" else "contour"]
                value = estimate_result(machine, est, anchor, now)
                if est is not None and sample["wrist_mm"] is not None:
                    delta = est.center_xyz_base_mm[:2] - sample["wrist_mm"][:2]
                    value["wrist_xy_mm"] = float(np.linalg.norm(delta))
                row[key] = value
            if region is not None:
                row["mask_fraction"] = float(np.mean(mask[region] != 0))
            rows.append(row)
        if folder == reference:
            anchors = {k: np.median([r[k] for r in rows], axis=0) for k in ("top", "contour")}
            yaw = np.deg2rad([r["yaw_deg"] for r in rows])
            angle = float(np.rad2deg(np.angle(np.mean(np.exp(4j*yaw))))/4)
            region = view.silhouette(anchors["contour"], angle)
            if not region.any():
                raise ValueError("Reference is outside the workspace")
            report["reference"] = dict(name=folder.name, **counts, yaw_deg=angle,
                                       anchors_mm={k: v.tolist() for k, v in anchors.items()},
                                       log_matches=sum(r["log_match"] for r in rows), rows=rows)
        else:
            report["runs"][folder.name] = dict(**counts, summary=summarize(rows), rows=rows)
    all_rows = [r for run in report["runs"].values() for r in run["rows"]]
    report["summary"] = summarize(all_rows)
    report["matched"] = summarize([r for r in all_rows if all(
        "xyz_mm" in r[k] for k in ("top", "contour", "unseeded", "retry2"))])
    report["by_tcp_z_mm"] = {f"{lo}-{hi}": summarize([r for r in all_rows if lo <= r["tcp_z_mm"] < hi])
                             for lo, hi in ((0, 85), (85, 90), (90, 95), (95, 100), (100, 150))}
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="Separate static anchor run, same cube placement")
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    print(json.dumps(replay(args.reference, args.runs), indent=2, allow_nan=False))
