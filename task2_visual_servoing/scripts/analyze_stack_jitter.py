"""Replay stationary RGB-D captures and challenge temporal filtering offline."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..perception.cube_model_rgbd import verify_stacked_cubes_rgbd
from ..sim.stack_jitter import depth_control, jitter, median_depth, read_frames, reference, trace_window


def analyse(root, cfg):
    frames, camera = read_frames(root / "manual/static.npz", cfg)
    size = cfg["m22_stack"]["state_machine"]["verify_frames"]
    if len(frames) < 2*size or len(frames) % size:
        raise ValueError("Need a reference window and complete comparison windows")
    refs = {}
    for key in ("centered", "uncovered"):
        batch, calibration = read_frames(root / key / "static.npz", cfg)
        if any(not np.array_equal(x, y) for x, y in zip(camera, calibration)):
            raise ValueError("Camera or ROI changed between recordings")
        refs[key] = reference(batch, calibration, cfg)
    # Post-removal pose is diagnostic only. Never feed it into the original verification.
    locked = refs["centered"]
    color = np.median([rgb for rgb, _, _ in frames[:size]], axis=0).astype(np.uint8)
    depth = median_depth(frames[:size])
    windows = []
    common = {}
    matched = []
    for start in range(0, len(frames), size):
        batch = frames[start:start+size]
        modes = {"raw": batch, "median_depth": depth_control(batch)}
        if start:
            modes["fixed_color"] = [(color, z, t) for _, z, t in batch]
            modes["fixed_depth"] = [(rgb, depth, t) for rgb, _, t in batch]
        rows = {key: trace_window(samples, camera, cfg, locked) for key, samples in modes.items()}
        if start:
            for i in range(size):
                if all(row["pairs"][i] is not None for row in rows.values()):
                    matched.append(start+i)
                    for key, row in rows.items():
                        common.setdefault(key, []).append(row["pairs"][i])
        windows.append(dict(start=start, monotonic_s=[t for _, _, t in batch], modes=rows))
    return dict(references={k: [*p.center_xyz_base_mm, p.yaw_deg] for k, p in refs.items()},
                common_pairs=len(matched), matched_indices=matched, comparison_frames=len(frames)-size,
                matched_jitter={k: jitter(v) for k, v in common.items()}, windows=windows)


def challenge(cfg):
    from .test_task2_pbvs_sim_offline import GeminiRenderer, observation

    camera = GeminiRenderer(cfg)
    args = camera.K, camera.dist, camera.T_base_ext, camera.roi
    n = cfg["m22_stack"]["state_machine"]["verify_frames"]
    edge = cfg["m22_stack"]["cube_edge_mm"]
    top = np.array([308., -16., cfg["geometry"]["table_z_mm"]+edge])
    green = observation(top, 3.)
    blue_top = top + [0., 0., edge]
    nominal = observation(blue_top, 3.)
    # A displacement along the camera ray changes depth much more than apparent XY.
    ray = blue_top - camera.origin
    cases = {"aligned": (np.zeros(3), 0.), "x6": ([6., 0., 0.], 0.),
             "y6": ([0., 6., 0.], 0.), "yaw5": (np.zeros(3), 5.),
             "lift10": ([0., 0., 10.], 0.), "ray10": (ray*(10./ray[2]), 0.)}
    results = {}
    for key, (shift, angle) in cases.items():
        moved = observation(blue_top+shift, 3.+angle)
        for start in ([0] if key == "aligned" else [0, n-1]):
            frames = [camera.render(green, moved if i >= start else nominal, stamp=i/30., noise=False)
                      for i in range(n)]
            results[f"{key}_from_{start}"] = dict(
                shift_mm=list(shift), yaw_deg=angle,
                **{name: asdict(verify_stacked_cubes_rgbd(batch, *args, cfg, locked_green=green))
                   for name, batch in (("raw", frames), ("median_depth", depth_control(frames)))})
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--captures", type=Path, help="Directory containing centered, manual and uncovered")
    source.add_argument("--challenge", action="store_true", help="Synthetic sustained and last-frame offsets")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    cfg = load_config()
    result = challenge(cfg) if args.challenge else analyse(args.captures, cfg)
    args.output.write_text(json.dumps(result, allow_nan=False, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
