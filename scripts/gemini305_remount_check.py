"""Replay static Gemini 305 height and dual-camera tests after a remount.

Run with the session directory as argument. Writes the report to stdout.
Only archived RGB/depth and the same mount's calibration records are used.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


FLAT = ("center_flat", "near_flat", "far_flat", "left_flat", "right_flat")


def read(path):
    return json.loads(path.read_text())


def capture(folder, name):
    meta = read(folder / f"{name}_meta.json")
    intr = meta["camera_param"]["rgb_intrinsic"]
    dist = meta["camera_param"]["rgb_distortion"]
    model = (np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]]),
             np.array([dist[k] for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")]))
    with np.load(folder / f"{name}_depth_frames.npz", allow_pickle=False) as archive:
        raw = archive["depth_uint16"]
    stamps = meta["timestamps"]
    if (raw.dtype != np.uint16 or raw.shape != (30, intr["height"], intr["width"])
            or len(stamps) != len(raw) or len({t["depth_device_us"] for t in stamps}) != len(raw)
            or meta["align_filter_config"]["TargetDistortion"] != 1 or meta["depth_scale_mm"] <= 0):
        raise ValueError(f"{name}: invalid capture or incompatible RGB coordinates")
    return raw, meta["depth_scale_mm"], model


def rays(pixels, model):
    xy = cv2.undistortPoints(np.float64(pixels).reshape(-1, 1, 2), *model).reshape(-1, 2)
    return np.column_stack((xy, np.ones(len(xy))))


def surface(raw, scale, model, corners, inset=3):
    mask = np.zeros(raw.shape[1:], np.uint8)
    cv2.fillConvexPoly(mask, np.int32(np.rint(corners)), 1)
    width = 2 * inset + 1
    inside = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (width, width))) != 0
    if inside.sum() < 20:
        raise ValueError("Insufficient surface area inside polygon")
    depth = raw[:, inside].astype(np.float64) * scale
    depth[(depth < 150) | (depth > 1000)] = np.nan
    if np.isfinite(depth).sum() < 20:
        raise ValueError("Insufficient measured depths in surface ROI")
    return rays(np.column_stack(np.nonzero(inside)[::-1]), model), depth


def flat_height(depth, view, normal, offset):
    if np.any(np.isfinite(depth).sum(axis=1) < 20):
        raise ValueError("A flat-test frame has insufficient top depth")
    heights = depth * (view @ normal) + offset
    return {"height_mm": float(np.median(np.nanmedian(heights, axis=1))),
            "p90_height_mm": float(np.median(np.nanpercentile(heights, 90, axis=1))),
            "min_valid_fraction": float(np.isfinite(depth).mean(axis=1).min())}


def tilt_windows(depth, view, model, quad, table_normal, table_offset):
    # The square supplies only orientation. Metric distance comes from RGB-D.
    square = np.float64([[-.5, .5, 0], [.5, .5, 0], [.5, -.5, 0], [-.5, -.5, 0]])
    ok, rotations, _, _ = cv2.solvePnPGeneric(square, np.float64(quad), *model,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise ValueError("Cannot recover top orientation")
    normals = [cv2.Rodrigues(r)[0][:, 2] for r in rotations]
    vertex_rays = rays(quad, model)
    result = []
    for window in np.split(depth, 6):
        if np.isfinite(window).sum() < 20:
            raise ValueError("Tilt window has insufficient measured depths")
        # Scan once per disjoint group. Choose the RGB orientation most consistent
        # with measured depths, then intersect each vertex ray with that plane.
        candidates = []
        for normal in normals:
            distances = window * (view @ normal)
            distance = np.nanmedian(distances)
            residual = np.nanmedian(np.abs(distances - distance))
            candidates.append((residual, normal, distance))
        _, normal, distance = min(candidates, key=lambda c: c[0])
        corners = vertex_rays * (distance / (vertex_rays @ normal))[:, None]
        elevations = corners @ table_normal + table_offset
        block = np.ma.median(np.ma.masked_invalid(window), axis=0).filled(np.nan)
        good = np.isfinite(block)
        xyz = view[good] * block[good, None]
        centroid = xyz.mean(axis=0)
        _, axes = np.linalg.eigh(np.cov(xyz.T))
        depth_normal = axes[:, 0]
        depth_corners = vertex_rays * ((depth_normal @ centroid) / (vertex_rays @ depth_normal))[:, None]
        depth_elevations = depth_corners @ table_normal + table_offset
        result.append({"depth_only_A_minus_B_mm": float(depth_elevations[:2].mean() - depth_elevations[2:].mean()),
                       "tilt_deg": float(np.rad2deg(np.arccos(np.clip(abs(normal @ table_normal), 0, 1)))),
                       "A_minus_B_mm": float(elevations[:2].mean() - elevations[2:].mean()),
                       "highest_corner_mm": float(elevations.max())})
    return result


def board_bias(folder, name):
    raw, scale, model = capture(folder, name)
    target = np.array(read(folder / f"{name}_result.json")["ext"]["T_camera_board"])
    # Sample the board surface bounded by its detected 8 x 5 inner corners.
    interior = np.float64([[0, 0, 0], [175, 0, 0], [175, 100, 0], [0, 100, 0]])
    uv, _ = cv2.projectPoints(interior, cv2.Rodrigues(target[:3, :3])[0], target[:3, 3], *model)
    view, depth = surface(raw, scale, model, uv.reshape(4, 2), inset=0)
    normal = target[:3, 2]
    expected = (normal @ target[:3, 3]) / (view @ normal)
    return float(np.nanmedian(depth - expected)), [float(expected.min()), float(expected.max())]


def crosscheck(folder, original, biases, ranges):
    transform = np.array(original["T_base_ext"])
    up = transform[2, :3]
    calibrated_range = [min(r[0] for r in ranges), max(r[1] for r in ranges)]
    bias = float(np.median(biases))
    results = {}
    for case in original["blue_cube_crosscheck_attempts"]:
        name = case["case"]
        raw, scale, model = capture(folder, name)
        quad = case["gemini_top_vertices_px"]
        view, depth = surface(raw, scale, model, quad)
        center_z = float(np.nanmedian(depth) - bias)
        if not calibrated_range[0] <= center_z <= calibrated_range[1]:
            raise ValueError(f"{name}: cube center depth outside board calibration range")
        # Intersect the two diagonals in undistorted coordinates.
        vertices = rays(quad, model)
        center = np.cross(np.cross(vertices[0], vertices[2]), np.cross(vertices[1], vertices[3]))
        center /= center[2]
        plane_distance = np.nanmedian((depth - bias) * (view @ up))
        top = center * (plane_distance / (center @ up))
        xyz = transform[:3, :3] @ top + transform[:3, 3] - [0, 0, 20]
        delta = xyz - case["wrist_center_base_mm"]
        results[name] = {"frames_with_measured_depth": int(np.isfinite(depth).any(axis=1).sum()),
                         "median_corrected_roi_optical_z_mm": center_z, "gemini_center_base_mm": xyz.tolist(),
                         "residual_xyz_mm": delta.tolist(), "residual_3d_mm": float(np.linalg.norm(delta)),
                         "pass": bool(np.linalg.norm(delta) <= 10)}
    return {"board_optical_z_bias_mm": bias, "board_expected_range_mm": calibrated_range,
            "per_case": results, "pair_pass": len(results) >= 2 and all(v["pass"] for v in results.values())}


def five_point_score(rows):
    errors = [abs(row["height_mm"] - 40) for row in rows]
    median = float(np.median(errors))
    worst = max(errors)
    coverage = min(row["min_valid_fraction"] for row in rows)
    return {"median_abs_err_mm": median, "max_abs_err_mm": worst, "min_valid_coverage_ratio": coverage,
            "pass": len(rows) == 5 and median <= 3 and worst <= 5 and coverage >= .75}


def live_series(directory, normal, offset):
    results = {}
    for name, corners in read(directory / "top_polygons.json").items():
        raw, scale, model = capture(directory, name)
        view, depth = surface(raw, scale, model, corners)
        results[name] = flat_height(depth, view, normal, offset)
        results[name]["center_px"] = np.mean(corners, axis=0).tolist()
    return results


def evaluate(session):
    folder = session / "04_depth_accuracy"
    plane = read(folder / "tabletop_plane.json")
    normal, offset = np.array(plane["plane_normal_rgb_camera"]), plane["plane_offset_mm"]
    cases = read(folder / "object_metrics.json")["cases"]
    observations = read(session / "remount_observations.json")
    flat, windows = {}, {}
    for name in (*FLAT, "tilted_on_rim", "tilted_on_rim_reverse"):
        raw, scale, model = capture(folder / "samples", name)
        quad = cases[name]["rgb_top_polygon_xy"]
        view, depth = surface(raw, scale, model, quad)
        if name in FLAT:
            flat[name] = flat_height(depth, view, normal, offset)
        windows[name] = tilt_windows(depth, view, model, quad, normal, offset)
    original_score = five_point_score(flat.values())
    # A/B are the first/last two archived top vertices. Check every five-frame
    # window against the full flat control envelope for slope and corner rise.
    flat_control = [w for name in FLAT for w in windows[name]]
    max_flat_angle = max(w["tilt_deg"] for w in flat_control)
    max_flat_slope = max(abs(w["A_minus_B_mm"]) for w in flat_control)
    high_sides = observations["confirmed_high_edge"]
    if set(high_sides) != {"tilted_on_rim", "tilted_on_rim_reverse"}:
        raise ValueError("Missing tilt labels for this session")
    tilt_pass = True
    for name, high in high_sides.items():
        sign = {"A": 1, "B": -1}[high]
        for window in windows[name]:
            depth_agrees = sign * window["depth_only_A_minus_B_mm"] > 0
            lifted = sign * window["A_minus_B_mm"] > max_flat_slope
            tilt_pass &= depth_agrees and lifted and window["tilt_deg"] > max_flat_angle
    folder = session / "05_extrinsics_check"
    extrinsics = read(folder / "extrinsics_result.json")
    boards = extrinsics["board_samples"]
    if len(set(boards)) < 3:
        raise ValueError("Three independent board placements required")
    calibration = [board_bias(folder, board) for board in boards]
    offsets, ranges = zip(*calibration)
    cross = crosscheck(folder, extrinsics, offsets, ranges)
    cross["board_offsets_mm"] = dict(zip(boards, offsets))
    cross["held_out_board_residual_medians_mm"] = {
        board: float(value - np.median(np.delete(offsets, i))) for i, (board, value) in enumerate(zip(boards, offsets))}
    far_dir = observations["formal_far_series"]
    series = {item: live_series(session / item, normal, offset)
              for item in [*observations["position_controls"], far_dir]}
    controls = [flat[name] for name in FLAT if name != "far_flat"]
    scores = {}
    for name in observations["formal_repeats"]:
        meta = read(session / far_dir / f"{name}_meta.json")
        if (meta["profile"], meta["preset"]) != ("848x530@30", "Default"):
            raise ValueError("Formal repeat must use the original stream and preset")
        scores[name] = five_point_score([*controls, series[far_dir][name]])
    desk_pass = plane["valid_pixel_ratio_min_frame"] >= .8 and plane["plane_rmse_mm"] < 3
    passed = len(scores) >= 2 and all(item["pass"] for item in scores.values())
    corner_pass = observations["corner_visual_status"] == "operator_confirmed"
    return {"flat_depth": flat, "original_five_flat_score": original_score,
            "live_series": series, "five_point_scores_by_far_repeat": scores,
            "P0_3_tabletop_and_cube_accuracy": bool(desk_pass and passed and tilt_pass),
            "P1_5_extrinsics_crosscheck": bool(corner_pass and cross["pair_pass"] and extrinsics["consistency_gate"]),
            "five_frame_windows": windows, "flat_control_max_tilt_deg": max_flat_angle,
            "flat_control_max_abs_edge_difference_mm": max_flat_slope, "tilt_direction_and_lift_pass": bool(tilt_pass),
            "dual_camera": cross, "corner_visual_status": observations["corner_visual_status"]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.session), ensure_ascii=False, indent=2, allow_nan=False))
