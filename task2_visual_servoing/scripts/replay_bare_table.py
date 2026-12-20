"""离线重放启动自检 NPZ 或历史 gemini/ 同步帧目录。不打开相机或串口。"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np

from ..config.loader import load_config
from ..perception.gemini305_rgbd import BareTableSamples, check_bare_table_plane, sample_bare_table


def _evaluate(samples: BareTableSamples, normal, offset, span) -> dict:
    try:
        result = check_bare_table_plane(samples.points_cam_mm, normal, offset, z_span_mm=span,
                                        point_quality=samples.quality())
    except ValueError as error:
        return {"passed": False, "error": str(error)}
    return asdict(result) | {"normal": result.normal.tolist()}


def _archive(path: Path) -> dict:
    # 启动时保存的是已校正深度和当时的参考面。不得再做视差校正或套用当前配置。
    with np.load(path, allow_pickle=False) as f:
        samples = BareTableSamples(f["points_cam_mm"], f["depth_mm"], f["texture_std"])
        n = len(samples.points_cam_mm)
        if (samples.points_cam_mm.shape != (n, 3) or samples.depth_mm.ndim != 2 or
                not 1 <= len(samples.depth_mm) <= 30 or samples.depth_mm.shape[1] != n or
                samples.texture_std.shape != (n,)):
            raise ValueError("Invalid startup sample dimensions")
        report = _evaluate(samples, f["ref_normal"], float(f["ref_offset_mm"]), tuple(f["z_span_mm"]))
        return dict(profile=f["profile"].tolist(), frames=len(samples.depth_mm),
                    c_inv_mm=float(f["c_inv_mm"]), bare_table_check=report)


def _recording(path: Path, gem: dict, stride: int) -> dict:
    """按实际存帧顺序取窗，原始控制周期采样不等同于相机逐帧输出。"""
    cal = gem["calibration"]
    ref = cal["bare_table_plane_rgb_cam"]
    size = gem["startup_plane_frames"]
    window = deque(maxlen=size)
    files = sorted(path.glob("*.npz"), key=lambda p: int(p.stem))
    if len(files) < size:
        raise ValueError(f"Need at least {size} timestamped Gemini frames")
    previous = -np.inf
    rows = []
    for i, file in enumerate(files):
        with np.load(file, allow_pickle=False) as f:
            stamp, depth, bgr = float(f["timestamp_s"]), f["depth_mm"], f["bgr"]
        if not np.isfinite(stamp) or stamp <= previous or round(stamp * 1e9) != int(file.stem):
            raise ValueError(f"Inconsistent Gemini timestamp in {file}")
        if not i:
            h, w = depth.shape
            profile = f"{w}x{h}"
            model = gem["offline_camera_models"][profile]
            K, dist = np.asarray(model["K"]), np.asarray(model["dist"])
            span = tuple(cal["depth_calibration"][profile]["z_span_mm"])
        if (depth.shape != (h, w) or depth.dtype != np.float32 or bgr.shape != (h, w, 3)
                or bgr.dtype != np.uint8 or not np.isfinite(depth).all() or np.any(depth < 0)):
            raise ValueError(f"Invalid aligned BGR or corrected depth_mm in {file}")
        previous = stamp
        window.append((depth, bgr))
        start = i + 1 - size
        if start < 0 or start % stride:
            continue
        samples = sample_bare_table([item[0] for item in window], window[0][1], K, dist, cal)
        row = _evaluate(samples, ref["normal"], ref["offset_mm"], span)
        rows.append(dict(first_frame=start, last_frame=i, **row))
    return dict(profile=profile, frames=len(files), window_frames=size, stride=stride, windows=len(rows),
                passed_windows=sum(row["passed"] for row in rows), window_checks=rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="startup_plane.npz or gemini/ directory")
    parser.add_argument("--stride", type=int, help="Step for recorded frames, default is non-overlapping")
    args = parser.parse_args(argv)
    if args.stride is not None and args.stride < 1:
        parser.error("--stride must be positive")
    failed = False
    for path in args.paths:
        try:
            if path.is_dir():
                gem = load_config()["gemini305"]
                report = _recording(path, gem, args.stride or gem["startup_plane_frames"])
                failed |= report["passed_windows"] != report["windows"]
            else:
                report = _archive(path)
                failed |= not report["bare_table_check"]["passed"]
            print(json.dumps({"source": str(path), **report}, ensure_ascii=False, allow_nan=False))
        except (OSError, ValueError, KeyError, TypeError) as error:
            print(f"{path}: {error}", file=sys.stderr)
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
