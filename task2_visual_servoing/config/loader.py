"""加载 Task 2 独立配置，校验运动学、腕部相机和 Gemini 封板数据的共同口径。"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any

CONFIG_DIR = Path(__file__).resolve().parent
PLUNGE_MODES = ("legacy", "pre_tilt_open_loop", "pre_tilt_guarded")
PRE_TILT_POLICIES = ("min", "nearest")
PRE_TILT_Z_DIRS = ("auto", "hold", "none")
OPEN_LOOP_Z_DIRS = ("down", "hold", "auto", "keep", "none")
_SPEED_LIMITS = {"control_hz": 60., "track_speed_deg_s": 60., "descent_speed_deg_s": 40.,
                 "max_accel_deg_s2": 400., "descent_speed_mm_s": 40.}


def _validate_motion(motion: dict) -> None:
    _number(motion["control_hz"], "motion.control_hz", 1e-9, 60.)
    _number(motion["fast_step_deg"], "motion.fast_step_deg", 1e-9, 2.)
    _number(motion["fine_step_deg"], "motion.fine_step_deg", 1e-9, motion["fast_step_deg"])
    _number(motion["fast_step_deg"]*motion["control_hz"], "motion fast speed (deg/s)", 1e-9, 80.)
    _number(motion["gripper_step"], "motion.gripper_step", 1e-9, 5.)
    _number(motion["acceleration"], "motion.acceleration", 10., 100.)
    _number(motion["gravity_feedforward_limit_deg"], "motion.gravity_feedforward_limit_deg", 1e-9, 3.5)


def _number(value: Any, name: str, low: float = 0, high: float = math.inf) -> None:
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"Invalid {name}: {value!r}")


def validate_local_pan_correction(geometry: dict) -> None:
    """局部等效肩回转修正。限制幅值和最小带宽，避免在相邻姿态间突变。"""
    if "local_pan_correction" not in geometry:
        return
    cfg = geometry["local_pan_correction"]
    required = {"center_deg", "sigma_deg", "peak_deg"}
    if not isinstance(cfg, dict) or set(cfg) - {"tool_x_xy_mm"} != required:
        raise ValueError("Invalid geometry.local_pan_correction")
    _number(cfg.get("tool_x_xy_mm", 0.), "local_pan_correction.tool_x_xy_mm", -2., 2.)
    _number(cfg["peak_deg"], "local_pan_correction.peak_deg", -0.65, 0.65)
    for key, lower, upper in (("center_deg", -180., 180.), ("sigma_deg", 10., 45.)):
        if not isinstance(cfg[key], list) or len(cfg[key]) != 5:
            raise ValueError(f"Invalid local_pan_correction.{key}")
        for value in cfg[key]:
            _number(value, f"local_pan_correction.{key}", lower, upper)


def _validate_gripper(gripper: dict) -> None:
    if not isinstance(gripper, dict):
        raise ValueError("Invalid gripper_ticks")
    holding = gripper.get("holding_tick_range")
    if not isinstance(holding, list) or len(holding) != 2:
        raise ValueError("Invalid gripper_ticks.holding_tick_range")
    close, opened = gripper.get("close_goal_tick"), gripper.get("open_tick")
    low, high = holding
    for name, tick in (("close_goal_tick", close), ("open_tick", opened),
                       ("holding_tick_range[0]", low), ("holding_tick_range[1]", high)):
        if type(tick) is not int or not 0 <= tick <= 4095:
            raise ValueError(f"Invalid gripper_ticks.{name}: {tick!r}")
    if not close < low < high or opened < high + 20:
        raise ValueError("Invalid gripper_ticks ordering or 20-tick opening clearance")
    # Older configurations use the servo's sealed four-frame confirmation.
    for name, value, maximum in (
        ("close_torque_limit", gripper.get("close_torque_limit"), 1000),
        ("min_holding_load", gripper.get("min_holding_load"), 4095),
        ("holding_confirm_frames", gripper.get("holding_confirm_frames", 4), math.inf),
    ):
        if type(value) is not int or not 1 <= value <= maximum:
            raise ValueError(f"Invalid gripper_ticks.{name}: {value!r}")
    max_delta = gripper.setdefault("holding_max_tick_delta", 1)
    if type(max_delta) is not int or not 0 <= max_delta <= 10:
        raise ValueError(f"Invalid gripper_ticks.holding_max_tick_delta: {max_delta!r}")
    settle_s = gripper.setdefault("holding_settle_s", 0.15)
    _number(settle_s, "gripper_ticks.holding_settle_s", 0.0, 0.8)
    if type(gripper.get("verify_m21_holding", True)) is not bool:
        raise ValueError("Invalid gripper_ticks.verify_m21_holding")


def _validate_hsv(ranges: list, name: str) -> None:
    if not isinstance(ranges, list) or not ranges:
        raise ValueError(f"{name} requires HSV ranges")
    for pair in ranges:
        if (not isinstance(pair, list) or len(pair) != 2
                or any(not isinstance(row, list) or len(row) != 3 for row in pair)):
            raise ValueError(f"Invalid {name} range")
        for low, high, maximum in zip(*pair, (179, 255, 255), strict=True):
            if type(low) is not int or type(high) is not int or not 0 <= low <= high <= maximum:
                raise ValueError(f"Invalid {name} channel range")


def _validate_wrist_yolo_gate(tracker: dict, default_tracker: dict) -> None:
    gate = tracker.get("yolo_gate")
    if gate is None:
        gate = dict(default_tracker["yolo_gate"])
        tracker["yolo_gate"] = gate
    if not isinstance(gate, dict):
        raise ValueError("Invalid wrist_tracker.yolo_gate")
    for key, value in default_tracker["yolo_gate"].items():
        gate.setdefault(key, value)
    if type(gate["enabled"]) is not bool:
        raise ValueError("Invalid wrist_tracker.yolo_gate.enabled")
    if type(gate["cuda_graph"]) is not bool:
        raise ValueError("Invalid wrist_tracker.yolo_gate.cuda_graph")
    if type(gate["half"]) is not bool:
        raise ValueError("Invalid wrist_tracker.yolo_gate.half")
    if not isinstance(gate["class_name"], str) or not gate["class_name"].strip():
        raise ValueError("Invalid wrist_tracker.yolo_gate.class_name")
    if not isinstance(gate["device"], str) or not gate["device"].strip():
        raise ValueError("Invalid wrist_tracker.yolo_gate.device")
    if not isinstance(gate["weights"], str) or not gate["weights"].strip():
        raise ValueError("Invalid wrist_tracker.yolo_gate.weights")
    if type(gate["imgsz"]) is not int or not 128 <= gate["imgsz"] <= 2048:
        raise ValueError("Invalid wrist_tracker.yolo_gate.imgsz")
    _number(gate["conf"], "wrist_tracker.yolo_gate.conf", 1e-6, 1.0)
    if type(gate["dilate_px"]) is not int or not 0 <= gate["dilate_px"] <= 40:
        raise ValueError("Invalid wrist_tracker.yolo_gate.dilate_px")
    if type(gate["max_missed_frames"]) is not int or not 0 <= gate["max_missed_frames"] <= 10:
        raise ValueError("Invalid wrist_tracker.yolo_gate.max_missed_frames")
    _number(gate["fallback_radius_px"], "wrist_tracker.yolo_gate.fallback_radius_px", 10.0, 640.0)
    weights_path = Path(gate["weights"]).expanduser()
    gate["weights"] = str(weights_path.resolve() if weights_path.is_absolute()
                          else (CONFIG_DIR / weights_path).resolve())


def _validate_fixed_jaw_check(tracker: dict, default_tracker: dict) -> None:
    check = tracker.get("fixed_jaw_check")
    default_check = default_tracker.get("fixed_jaw_check")
    if check is None:
        if default_check is None:
            return
        check = json.loads(json.dumps(default_check))
        tracker["fixed_jaw_check"] = check
    if not isinstance(check, dict):
        raise ValueError("Invalid wrist_tracker.fixed_jaw_check")
    allowed = {
        "enabled", "ref_image_size", "reference_top_v_px", "reference_left_rows",
        "reference_left_u", "seed_uv", "min_row_width_px", "search_dilate_px",
        "max_shift_px", "hsv", "min_scanlines", "startup_frames",
    }
    unknown = set(check) - allowed
    if unknown:
        raise ValueError(f"Unknown wrist_tracker.fixed_jaw_check keys: {sorted(unknown)}")
    if isinstance(default_check, dict):
        for key, value in default_check.items():
            check.setdefault(key, json.loads(json.dumps(value)))
    if type(check.get("enabled")) is not bool:
        raise ValueError("Invalid wrist_tracker.fixed_jaw_check.enabled")
    ref_size = check.get("ref_image_size")
    if (not isinstance(ref_size, list) or len(ref_size) != 2
            or any(type(v) is not int or v <= 0 for v in ref_size)):
        raise ValueError("Invalid wrist_tracker.fixed_jaw_check.ref_image_size")
    ref_w, ref_h = float(ref_size[0]), float(ref_size[1])
    _number(check.get("reference_top_v_px"), "wrist_tracker.fixed_jaw_check.reference_top_v_px", 1.0, ref_h - 1.0)
    rows = check.get("reference_left_rows")
    left_u = check.get("reference_left_u")
    if (not isinstance(rows, list) or not isinstance(left_u, list)
            or len(rows) < 2 or len(rows) != len(left_u)):
        raise ValueError("Invalid wrist_tracker.fixed_jaw_check.reference_left_rows/reference_left_u")
    for idx, (row_v, u_val) in enumerate(zip(rows, left_u, strict=True)):
        _number(row_v, f"wrist_tracker.fixed_jaw_check.reference_left_rows[{idx}]", 1.0, ref_h - 1.0)
        _number(u_val, f"wrist_tracker.fixed_jaw_check.reference_left_u[{idx}]", 1.0, ref_w - 1.0)
    if any(b <= a for a, b in zip(rows, rows[1:])):
        raise ValueError("wrist_tracker.fixed_jaw_check.reference_left_rows must be strictly increasing")
    seed_uv = check.get("seed_uv")
    if not isinstance(seed_uv, list) or len(seed_uv) != 2:
        raise ValueError("Invalid wrist_tracker.fixed_jaw_check.seed_uv")
    _number(seed_uv[0], "wrist_tracker.fixed_jaw_check.seed_uv[0]", 0.0, ref_w - 1.0)
    _number(seed_uv[1], "wrist_tracker.fixed_jaw_check.seed_uv[1]", 0.0, ref_h - 1.0)
    for name, lo, hi in (
        ("min_row_width_px", 4, 120),
        ("search_dilate_px", 8, 80),
        ("min_scanlines", 2, len(rows)),
        ("startup_frames", 1, 15),
    ):
        val = check.get(name)
        if type(val) is not int or not lo <= val <= hi:
            raise ValueError(f"Invalid wrist_tracker.fixed_jaw_check.{name}: {val!r}")
    _number(check.get("max_shift_px"), "wrist_tracker.fixed_jaw_check.max_shift_px", 1e-6, 30.0)
    _validate_hsv(check.get("hsv"), "wrist_tracker.fixed_jaw_check.hsv")
    polys = tracker.get("exclude_polygons")
    if polys is not None:
        if not isinstance(polys, list):
            raise ValueError("Invalid wrist_tracker.exclude_polygons")
        for poly_idx, poly in enumerate(polys):
            if not isinstance(poly, list) or len(poly) < 3:
                raise ValueError(f"Invalid wrist_tracker.exclude_polygons[{poly_idx}]")
            for pt_idx, pt in enumerate(poly):
                if not isinstance(pt, list) or len(pt) != 2:
                    raise ValueError(f"Invalid wrist_tracker.exclude_polygons[{poly_idx}][{pt_idx}]")
                _number(pt[0], f"wrist_tracker.exclude_polygons[{poly_idx}][{pt_idx}][0]", -1e5, 1e5)
                _number(pt[1], f"wrist_tracker.exclude_polygons[{poly_idx}][{pt_idx}][1]", -1e5, 1e5)
    if check["enabled"]:
        if not isinstance(polys, list) or not polys:
            raise ValueError(
                "wrist_tracker.fixed_jaw_check.enabled requires non-empty wrist_tracker.exclude_polygons[0]"
            )
        excl_size = tracker.get("exclude_image_size", check["ref_image_size"])
        if (not isinstance(excl_size, list) or len(excl_size) != 2
                or any(type(v) is not int or v <= 0 for v in excl_size)):
            raise ValueError("Invalid wrist_tracker.exclude_image_size")
        ew, eh = float(excl_size[0]), float(excl_size[1])
        # Sutherland-Hodgman 裁剪至图像边界 [0, ew]×[0, eh] 并按鞋带公式检查非退化面积，拒绝共线或图外多边形。
        clipped: list[tuple[float, float]] = [(float(p[0]), float(p[1])) for p in polys[0]]
        for inside, intersect in (
            (lambda p: p[0] >= 0.0, lambda a, b: (0.0, a[1] + (b[1] - a[1]) * (0.0 - a[0]) / (b[0] - a[0]))),
            (lambda p: p[0] <= ew, lambda a, b: (ew, a[1] + (b[1] - a[1]) * (ew - a[0]) / (b[0] - a[0]))),
            (lambda p: p[1] >= 0.0, lambda a, b: (a[0] + (b[0] - a[0]) * (0.0 - a[1]) / (b[1] - a[1]), 0.0)),
            (lambda p: p[1] <= eh, lambda a, b: (a[0] + (b[0] - a[0]) * (eh - a[1]) / (b[1] - a[1]), eh)),
        ):
            out: list[tuple[float, float]] = []
            if clipped:
                prev = clipped[-1]
                for curr in clipped:
                    if inside(curr):
                        if not inside(prev):
                            out.append(intersect(prev, curr))
                        out.append(curr)
                    elif inside(prev):
                        out.append(intersect(prev, curr))
                    prev = curr
            clipped = out
        area = 0.5 * abs(sum(
            clipped[i][0] * clipped[(i + 1) % len(clipped)][1]
            - clipped[(i + 1) % len(clipped)][0] * clipped[i][1]
            for i in range(len(clipped))
        )) if len(clipped) >= 3 else 0.0
        if area < 400.0:
            raise ValueError(
                f"wrist_tracker.exclude_polygons[0] has unusable in-image area ({area:.1f} px^2 < 400) "
                "for fixed_jaw_check"
            )


def _validate_descent_speed_review(state_machine: dict, default_sm: dict) -> None:
    review = state_machine.get("descent_speed_review")
    if review is None:
        review = dict(default_sm["descent_speed_review"])
        state_machine["descent_speed_review"] = review
    if not isinstance(review, dict):
        raise ValueError("Invalid state_machine.descent_speed_review")
    for key, value in default_sm["descent_speed_review"].items():
        review.setdefault(key, value)
    if type(review["enabled"]) is not bool:
        raise ValueError("Invalid state_machine.descent_speed_review.enabled")
    if type(review["window_frames"]) is not int or not 3 <= review["window_frames"] <= 7:
        raise ValueError("Invalid state_machine.descent_speed_review.window_frames")
    _number(review["confirm_timeout_s"], "state_machine.descent_speed_review.confirm_timeout_s",
            1e-9, state_machine["lost_s"])
    _number(review["resume_speed_mm_s"], "state_machine.descent_speed_review.resume_speed_mm_s",
            1e-9, state_machine["push_speed_mm_s"])
    _number(review["confirm_instant_mm_s"], "state_machine.descent_speed_review.confirm_instant_mm_s",
            0.0, state_machine["push_speed_mm_s"])
    _number(review["max_sample_span_s"], "state_machine.descent_speed_review.max_sample_span_s",
            0.1, 1.0)


def _validate_post_lift_verify(state_machine: dict, default_sm: dict) -> None:
    verify = state_machine.get("post_lift_verify")
    if verify is None:
        verify = dict(default_sm["post_lift_verify"])
        state_machine["post_lift_verify"] = verify
    if not isinstance(verify, dict):
        raise ValueError("Invalid state_machine.post_lift_verify")
    for key, value in default_sm["post_lift_verify"].items():
        verify.setdefault(key, value)
    if type(verify["enabled"]) is not bool:
        raise ValueError("Invalid state_machine.post_lift_verify.enabled")
    if type(verify["frames"]) is not int or not 1 <= verify["frames"] <= 10:
        raise ValueError("Invalid state_machine.post_lift_verify.frames")
    if type(verify["min_valid_frames"]) is not int or not 1 <= verify["min_valid_frames"] <= verify["frames"]:
        raise ValueError("Invalid state_machine.post_lift_verify.min_valid_frames")
    _number(verify["timeout_s"], "state_machine.post_lift_verify.timeout_s", 0.1, 5.0)
    _number(verify["min_lift_height_mm"], "state_machine.post_lift_verify.min_lift_height_mm", 5.0, 80.0)
    _number(verify["max_offset_mm"], "state_machine.post_lift_verify.max_offset_mm", 2.0, 35.0)
    _number(verify["max_tilt_diff_deg"], "state_machine.post_lift_verify.max_tilt_diff_deg", 2.0, 45.0)
    _number(verify["max_yaw_diff_deg"], "state_machine.post_lift_verify.max_yaw_diff_deg", 2.0, 45.0)
    _number(verify["min_confidence"], "state_machine.post_lift_verify.min_confidence", 0.05, 1.0)


def _validate_stack(cfg: dict, table_z_mm: float, close_torque_limit: int = 220) -> None:
    """校验双闭环数值、候选角顺序和净空门限。"""
    fields = {
        "stack": ("cube_edge_mm pick_grasp_tilt_deg pick_grasp_tilt_fallbacks_deg green_expected_height_mm "
                  "green_height_tol_mm green_lock_frames hover_clearance_mm transit_clearance_mm "
                  "pre_release_clearance_mm contact_clearance_mm retreat_clearance_mm hover_tilt_candidates_deg "
                  "place_tilt_candidates_deg place_tilt_warn_deg"),
        "pbvs": ("control_hz k_xy k_z k_tilt k_yaw xy_deadband_mm yaw_deadband_deg damping weights "
                 "track_speed_deg_s descent_speed_deg_s max_accel_deg_s2 output_tau_s workspace_margin_mm "
                 "workspace_guard_mm roll_brake_deg max_visual_offset_mm max_visual_yaw_offset_deg "
                 "grasp_offset_tau_s"),
        "state_machine": ("settle_xy_mm settle_yaw_deg settle_z_mm settle_s final_settle_s descent_speed_mm_s "
                          "descent_max_xy_mm descent_max_yaw_deg "
                          "hand_intrusion_enabled hand_min_height_above_green_mm hand_max_height_base_mm "
                          "hand_min_area_px hand_trigger_frames hand_clear_s external_max_age_s "
                          "min_green_confidence min_blue_confidence release_settle_s timeout_s verify_frames "
                          "verify_max_xy_mm verify_max_yaw_deg verify_height_tol_mm"),
    }
    count_limits = {"hand_min_area_px": 2000, "hand_trigger_frames": 10}
    for name, keys in fields.items():
        section = cfg if name == "stack" else cfg.get(name)
        if not isinstance(section, dict):
            raise ValueError(f"Missing or invalid M2.2 {name}")
        for key in keys.split():
            if key not in section:
                raise ValueError(f"Missing m22_stack.{key}")
            value = section[key]
            if key == "weights" or key.endswith(("candidates_deg", "fallbacks_deg")):
                if not isinstance(value, list) or not value or (key == "weights" and len(value) != 5):
                    raise ValueError(f"Invalid m22_stack.{key}")
                for item in value:
                    _number(item, key, 1e-9 if key == "weights" else 0,
                            math.inf if key == "weights" else 25)
                if key != "weights" and value != sorted(set(value)):
                    raise ValueError(f"{key} must be strictly increasing")
            elif key.endswith("_frames") or key == "hand_min_area_px":
                minimum = 5 if key == "green_lock_frames" else 1
                if type(value) is not int or not minimum <= value <= count_limits.get(key, math.inf):
                    raise ValueError(f"Invalid m22_stack.{key}")
            elif key == "hand_intrusion_enabled":
                if type(value) is not bool:
                    raise ValueError(f"Invalid m22_stack.{key}")
            else:
                is_tilt = "tilt" in key and key.endswith("_deg")
                _number(value, key, 0 if is_tilt else 1e-9,
                        25 if is_tilt else 1 if "confidence" in key else _SPEED_LIMITS.get(key, math.inf))

    sm = cfg["state_machine"]
    expected_green_top = table_z_mm + cfg["green_expected_height_mm"]
    min_hand_height = sm["hand_min_height_above_green_mm"]
    _number(min_hand_height, "hand_min_height_above_green_mm", 1e-9, 100.)
    _number(sm["hand_max_height_base_mm"], "hand_max_height_base_mm",
            expected_green_top + min_hand_height + 40.)

    if not (0 < cfg["contact_clearance_mm"] < cfg["pre_release_clearance_mm"]
            < cfg["hover_clearance_mm"] < cfg["transit_clearance_mm"]):
        raise ValueError("M2.2 clearances must increase from contact to transit")
    if (cfg["retreat_clearance_mm"] < cfg["hover_clearance_mm"]
            or cfg["pick_grasp_tilt_fallbacks_deg"][0] <= cfg["pick_grasp_tilt_deg"]
            or cfg["pbvs"]["workspace_guard_mm"] >= cfg["pbvs"]["workspace_margin_mm"]):
        raise ValueError("Invalid M2.2 retreat, grasp fallback or workspace guard")
    pbvs = cfg["pbvs"]
    _number(pbvs.setdefault("yaw_lock_clearance_mm", 18.0), "m22_stack.pbvs.yaw_lock_clearance_mm",
            0.0, cfg["hover_clearance_mm"])
    _number(pbvs.setdefault("max_surface_residual_mm", 2.2), "m22_stack.pbvs.max_surface_residual_mm",
            0.5, 10.0)
    _number(sm.setdefault("hover_align_xy_mm", max(sm["settle_xy_mm"], 2.5)),
            "m22_stack.state_machine.hover_align_xy_mm", sm["settle_xy_mm"], sm["descent_max_xy_mm"])
    _number(sm.setdefault("hover_align_yaw_deg", max(sm["settle_yaw_deg"], 2.5)),
            "m22_stack.state_machine.hover_align_yaw_deg", sm["settle_yaw_deg"], sm["descent_max_yaw_deg"])
    _number(sm.setdefault("funnel_pause_xy_mm", max(sm["settle_xy_mm"], 3.0)),
            "m22_stack.state_machine.funnel_pause_xy_mm", sm["settle_xy_mm"], sm["descent_max_xy_mm"])
    _number(sm.setdefault("funnel_pause_yaw_deg", max(sm["settle_yaw_deg"], 3.0)),
            "m22_stack.state_machine.funnel_pause_yaw_deg", sm["settle_yaw_deg"], sm["descent_max_yaw_deg"])
    _number(sm.setdefault("descent_lost_grace_s", 0.25),
            "m22_stack.state_machine.descent_lost_grace_s", 0.0, 1.0)
    soft = cfg.setdefault("soft_place", {})
    if not isinstance(soft, dict):
        raise ValueError("Invalid m22_stack.soft_place")
    allowed_soft = {
        "enabled", "preload_offset_ticks", "torque_limit", "guide_delta_ticks",
        "guide_dwell_s", "retreat_fixed_jaw_offset_mm", "retreat_offset_lift_mm",
    }
    unknown_soft = set(soft) - allowed_soft
    if unknown_soft:
        raise ValueError(f"Unknown m22_stack.soft_place keys: {sorted(unknown_soft)}")
    if type(soft.setdefault("enabled", True)) is not bool:
        raise ValueError("Invalid m22_stack.soft_place.enabled")
    for key, low, high, default in (
        ("preload_offset_ticks", 0, 30, 8),
        ("torque_limit", 20, close_torque_limit, min(95, close_torque_limit)),
        ("guide_delta_ticks", 4, 40, 15),
    ):
        val = soft.setdefault(key, default)
        if type(val) is not int or not low <= val <= high:
            raise ValueError(f"Invalid m22_stack.soft_place.{key}: {val!r}")
    _number(soft.setdefault("guide_dwell_s", 0.18), "m22_stack.soft_place.guide_dwell_s", 0.0, 1.0)
    _number(soft.setdefault("retreat_fixed_jaw_offset_mm", 4.0),
            "m22_stack.soft_place.retreat_fixed_jaw_offset_mm", 0.0, 8.0)
    # 兼容旧配置，仅非柔顺模式使用同步上升量。
    _number(soft.get("retreat_offset_lift_mm", 6.0),
            "m22_stack.soft_place.retreat_offset_lift_mm", 2.0, 20.0)


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    """读取默认或自定义 JSON，返回含绝对资源路径和已展开标定数据的字典。

    URDF、两相机标定和净空包络的相对路径均以本模块的 config 目录为基准。
    """
    config_path = CONFIG_DIR / "task2.json" if path is None else Path(path).expanduser()
    cfg = json.loads(config_path.read_text(encoding="utf-8"))
    defaults = cfg if path is None else json.loads((CONFIG_DIR / "task2.json").read_text(encoding="utf-8"))
    geometry, gemini = cfg["geometry"], cfg["gemini305"]
    _validate_motion(cfg["motion"])
    _validate_gripper(cfg.get("gripper_ticks"))
    _validate_wrist_yolo_gate(cfg["wrist_tracker"], defaults["wrist_tracker"])
    _validate_fixed_jaw_check(cfg["wrist_tracker"], defaults["wrist_tracker"])
    for key in ("velocity_tau_s", "max_dt_s"):
        _number(cfg["wrist_tracker"][key], f"wrist_tracker.{key}", 1e-9)
    if type(cfg["wrist_tracker"].setdefault("fit_3d_cube", True)) is not bool:
        raise ValueError("wrist_tracker.fit_3d_cube must be a boolean")
    _number(cfg["state_machine"]["lost_s"], "state_machine.lost_s", 1e-9)
    dual_diff = cfg["state_machine"].setdefault(
        "max_dual_camera_xy_diff_mm", defaults["state_machine"].get("max_dual_camera_xy_diff_mm", 5.0))
    _number(dual_diff, "state_machine.max_dual_camera_xy_diff_mm", 1e-9, 50.0)
    if type(cfg["state_machine"].setdefault("blue_on_table", False)) is not bool:
        raise ValueError("state_machine.blue_on_table must be a boolean")
    if type(cfg["state_machine"].setdefault("static_after_hover", False)) is not bool:
        raise ValueError("state_machine.static_after_hover must be a boolean")
    if type(cfg["state_machine"].setdefault("check_plunge_shift", True)) is not bool:
        raise ValueError("state_machine.check_plunge_shift must be a boolean")
    sm = cfg["state_machine"]
    default_sm = defaults["state_machine"]
    if "static_pregrasp_min_tilt_deg" in sm:
        _number(sm["static_pregrasp_min_tilt_deg"], "state_machine.static_pregrasp_min_tilt_deg",
                0., sm["tilt_deg"])
    env_mode = os.environ.get("TASK2_PLUNGE_MODE")
    if env_mode:
        sm["plunge_mode"] = env_mode.strip()
    env_clear = os.environ.get("TASK2_PRE_TILT_CLEARANCE_MM")
    if env_clear:
        sm["pre_tilt_clearance_mm"] = float(env_clear)
    env_policy = os.environ.get("TASK2_PRE_TILT_POLICY")
    if env_policy:
        sm["pre_tilt_tilt_policy"] = env_policy.strip()
    env_pre_zdir = os.environ.get("TASK2_PRE_TILT_Z_DIR")
    if env_pre_zdir:
        sm["pre_tilt_z_dir"] = env_pre_zdir.strip()
    env_ol_zdir = os.environ.get("TASK2_PLUNGE_OPEN_LOOP_Z_DIR")
    if env_ol_zdir:
        sm["plunge_open_loop_z_dir"] = env_ol_zdir.strip()
    env_recheck = os.environ.get("TASK2_PRE_TILT_WRIST_RECHECK")
    if env_recheck:
        sm["pre_tilt_wrist_recheck"] = env_recheck.strip().lower() in ("1", "true", "yes", "on")
    env_fgap = os.environ.get("TASK2_PREFERRED_FIXED_GAP_MM")
    if env_fgap:
        sm["preferred_fixed_gap_mm"] = float(env_fgap)
    env_pstep = os.environ.get("TASK2_PLUNGE_MAX_STEP_DEG")
    if env_pstep:
        sm["plunge_max_step_deg"] = float(env_pstep)
    plunge_mode = sm.setdefault("plunge_mode", default_sm.get("plunge_mode", "pre_tilt_guarded"))
    if plunge_mode not in PLUNGE_MODES:
        raise ValueError(f"Invalid state_machine.plunge_mode: {plunge_mode!r}")
    pre_clear = sm.setdefault("pre_tilt_clearance_mm", float(default_sm.get("pre_tilt_clearance_mm", sm["pregrasp_clearance_mm"])))
    _number(pre_clear, "state_machine.pre_tilt_clearance_mm", float(sm["pregrasp_clearance_mm"]), 50.0)
    tilt_policy = sm.setdefault("pre_tilt_tilt_policy", default_sm.get("pre_tilt_tilt_policy", "min"))
    if tilt_policy not in PRE_TILT_POLICIES:
        raise ValueError(f"Invalid state_machine.pre_tilt_tilt_policy: {tilt_policy!r}")
    pre_zdir = sm.setdefault("pre_tilt_z_dir", default_sm.get("pre_tilt_z_dir", "auto"))
    if pre_zdir not in PRE_TILT_Z_DIRS:
        raise ValueError(f"Invalid state_machine.pre_tilt_z_dir: {pre_zdir!r}")
    ol_zdir = sm.setdefault("plunge_open_loop_z_dir", default_sm.get("plunge_open_loop_z_dir", "down"))
    if ol_zdir not in OPEN_LOOP_Z_DIRS:
        raise ValueError(f"Invalid state_machine.plunge_open_loop_z_dir: {ol_zdir!r}")
    if type(sm.setdefault("pre_tilt_wrist_recheck", default_sm.get("pre_tilt_wrist_recheck", False))) is not bool:
        raise ValueError("state_machine.pre_tilt_wrist_recheck must be a boolean")
    pref_gap = sm.setdefault("preferred_fixed_gap_mm", float(default_sm.get("preferred_fixed_gap_mm", 5.5)))
    _number(pref_gap, "state_machine.preferred_fixed_gap_mm", 2.0, 8.0)
    pstep = sm.setdefault("plunge_max_step_deg", None)
    if pstep is not None:
        _number(pstep, "state_machine.plunge_max_step_deg", 0.12, float(cfg["motion"]["fine_step_deg"]))
    tol = cfg["state_machine"].setdefault("blue_height_tol_mm", defaults["state_machine"]["blue_height_tol_mm"])
    _number(tol, "state_machine.blue_height_tol_mm", 1e-9, cfg["state_machine"]["push_shift_mm"])
    _validate_descent_speed_review(cfg["state_machine"], defaults["state_machine"])
    _validate_post_lift_verify(cfg["state_machine"], defaults["state_machine"])
    recovery = cfg["wrist_tracker"].setdefault("rgbd_recovery", defaults["wrist_tracker"]["rgbd_recovery"])
    if not isinstance(recovery, dict):
        raise ValueError("Invalid wrist_tracker.rgbd_recovery")
    for key, low, high in (("max_skew_s", .01, .25), ("max_center_delta_mm", 1., 20.),
                           ("max_height_delta_mm", 1., 12.), ("min_visible_fraction", .5, 1.),
                           ("min_visible_iou", .8, 1.)):
        _number(recovery.get(key), f"wrist_tracker.rgbd_recovery.{key}", low, high)
    for key in ("green_hsv", "green_min_saturation", "cube_edge_mm", "offline_camera_models",
                "max_cube_top_z_mm", "max_cube_footprint_mm", "robot_mask_dilate_px", "robot_pose_max_age_s"):
        gemini.setdefault(key, defaults["gemini305"][key])
    gemini.setdefault("startup_plane_frames", defaults["gemini305"]["startup_plane_frames"])
    if type(gemini["startup_plane_frames"]) is not int or not 1 <= gemini["startup_plane_frames"] <= 30:
        raise ValueError("Gemini startup_plane_frames requires an integer in [1, 30]")
    cfg.setdefault("m22_stack", defaults["m22_stack"])
    tilt = cfg["state_machine"].get("grasp_tilt_deg")
    if tilt is not None:
        _number(tilt, "grasp_tilt_deg", 0, 25)
    for key in ("blue_hsv", "green_hsv"):
        _validate_hsv(gemini[key], key)
    if any(max(blue[0][0], green[0][0]) <= min(blue[1][0], green[1][0])
           for blue in gemini["blue_hsv"] for green in gemini["green_hsv"]):
        raise ValueError("Gemini blue_hsv and green_hsv hue intervals overlap")
    for group in (cfg["motion"], cfg["ibvs"], cfg["state_machine"]):
        for name, maximum in _SPEED_LIMITS.items():
            if name in group:
                _number(group[name], name, 1e-9, maximum)
    if type(gemini["green_min_saturation"]) is not int:
        raise ValueError("green_min_saturation requires an integer")
    _number(gemini["green_min_saturation"], "green_min_saturation", 0, 255)
    _number(gemini["cube_edge_mm"], "cube_edge_mm", 1)
    _number(gemini["max_cube_top_z_mm"], "max_cube_top_z_mm", geometry["table_z_mm"] + 20., 180.)
    _number(gemini["max_cube_footprint_mm"], "max_cube_footprint_mm", gemini["cube_edge_mm"] * 1.4, 160.)
    if type(gemini["robot_mask_dilate_px"]) is not int:
        raise ValueError("robot_mask_dilate_px requires an integer")
    _number(gemini["robot_mask_dilate_px"], "robot_mask_dilate_px", 0, 25)
    _number(gemini["robot_pose_max_age_s"], "robot_pose_max_age_s", 0.05, 5.)
    if "gravity_compliance_deg_per_nm" in geometry:
        compliance = geometry["gravity_compliance_deg_per_nm"]
        if not isinstance(compliance, list) or len(compliance) != 5:
            raise ValueError("Invalid geometry.gravity_compliance_deg_per_nm")
        for idx, value in enumerate(compliance):
            _number(value, f"geometry.gravity_compliance_deg_per_nm[{idx}]", -15.0, 15.0)
    validate_local_pan_correction(geometry)
    if "joint_axis_tilt_deg" in geometry:
        tilts = geometry["joint_axis_tilt_deg"]
        if (not isinstance(tilts, list) or len(tilts) != 5
                or any(not isinstance(row, list) or len(row) != 2 for row in tilts)):
            raise ValueError("Invalid geometry.joint_axis_tilt_deg")
        for j_idx, row in enumerate(tilts):
            for a_idx, value in enumerate(row):
                _number(value, f"geometry.joint_axis_tilt_deg[{j_idx}][{a_idx}]", -10.0, 10.0)
    if "base_mount_transform" in geometry:
        mount = geometry["base_mount_transform"]
        if (not isinstance(mount, list) or len(mount) != 4
                or any(not isinstance(row, list) or len(row) != 4 for row in mount)):
            raise ValueError("Invalid geometry.base_mount_transform")
        for r_idx, row in enumerate(mount):
            for c_idx, value in enumerate(row):
                _number(value, f"geometry.base_mount_transform[{r_idx}][{c_idx}]", -1e4, 1e4)
    _validate_stack(cfg["m22_stack"], geometry["table_z_mm"], int(cfg["gripper_ticks"]["close_torque_limit"]))
    if (gemini["cube_edge_mm"] != cfg["m22_stack"]["cube_edge_mm"]
            or not 0 < cfg["state_machine"]["grasp_depth_mm"] < gemini["cube_edge_mm"]):
        raise ValueError("Gemini and stacking cube geometry disagree")
    for section, key in (
        (geometry, "urdf_file"),
        (geometry, "camera_file"),
        (geometry, "clearance_envelope_file"),
        (gemini, "calibration_file"),
    ):
        section[key] = str((CONFIG_DIR / section[key]).resolve())
    geometry["camera"] = json.loads(Path(geometry["camera_file"]).read_text(encoding="utf-8"))
    gemini["calibration"] = json.loads(Path(gemini["calibration_file"]).read_text(encoding="utf-8"))
    # 像素标定只适用于对应分辨率，两路 3D 观测也须共享 base 桌高与工作区（mm）。
    if cfg["image_size"] != geometry["camera"]["image_size"]:
        raise ValueError("Wrist stream size must match wrist camera calibration")
    calibration = gemini["calibration"]
    if (calibration["workspace_xy_mm"] != geometry["workspace_xy_mm"]
            or calibration["table_z_mm"] != geometry["table_z_mm"]):
        raise ValueError("Gemini and robot workspace/table calibration disagree")
    # 只允许已有封板深度校正的档位，并检查起始脏帧与曝光预热门槛。
    if gemini["profile"] not in ([848, 530, 30], [1280, 800, 30]):
        raise ValueError("Gemini requires a calibrated 848x530 or 1280x800 profile at 30 Hz")
    if gemini["valid_depth_ratio"] < 0.75 or not 1.0 <= gemini["ae_warmup_s"] <= 2.0:
        raise ValueError("Gemini startup requires >=75% valid depth and 1–2 s AE/AWB warmup")
    roll_low, roll_high = cfg["wrist_roll_safe_deg"]
    if not -150.0 <= roll_low < roll_high <= -25.0:
        raise ValueError("Wrist-roll limits exceed the sealed cable-safe range")
    return cfg
