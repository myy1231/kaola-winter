"""P1-2 闭爪 TCP 与张爪入爪偏置标定工具离线回归测试。禁止接入相机和串口。"""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from scripts import p1_capture_tcp as capture
from scripts import p1_fit_tcp as solver
from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import MOTORS, SO101Kinematics
from task2_visual_servoing.perception.cube_model_rgbd import CubePoseEstimate

ROOT = Path(__file__).resolve().parents[1]


def _make_synthetic_roll_sweep_session(
    session_dir: Path,
    cfg: dict,
    kin: SO101Kinematics,
    planned: dict,
    tcp_true_mm: np.ndarray,
    *,
    frames_per_pose: int = 8,
    noise_mm: float = 0.0,
    seed: int = 123,
    slip_after_pose_idx: int | None = None,
    slip_vector_tool_mm: np.ndarray | None = None,
    drift_per_pose_tool_mm: np.ndarray | None = None,
    inject_bad_frames: bool = False,
) -> Path:
    """在临时目录生成合成 roll-sweep 会话（支持无噪、带噪、滑移、单调漂移及坏帧注入）。"""
    rng = np.random.default_rng(seed)
    session_dir.mkdir(parents=True, exist_ok=True)
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])
    cal = cfg["gemini305"]["calibration"]
    rgb_model = cfg["gemini305"]["offline_camera_models"]["1280x800"]

    pose_summaries = []
    for pos_i, record in enumerate(planned["poses"]):
        idx = int(record["idx"])
        q = np.asarray(record["q_deg"], dtype=float)
        T_tool = kin.forward_tool(q)
        R_tool, t_tool = T_tool[:3, :3], T_tool[:3, 3]
        R_cube = R_tool @ np.diag([1.0, -1.0, -1.0])
        u_up = R_cube[:, 2]
        yaw_deg = float(np.rad2deg(np.arctan2(R_cube[1, 0], R_cube[0, 0])) % 90.0)

        p_tcp_eff = np.asarray(tcp_true_mm, dtype=float).copy()
        if slip_after_pose_idx is not None and slip_vector_tool_mm is not None and idx > slip_after_pose_idx:
            p_tcp_eff = p_tcp_eff + np.asarray(slip_vector_tool_mm, dtype=float)
        if drift_per_pose_tool_mm is not None:
            p_tcp_eff = p_tcp_eff + pos_i * np.asarray(drift_per_pose_tool_mm, dtype=float)

        # 精确遵循 Task 2 口径：top_base = (t_tool + R_tool @ p_tcp_eff) + grasp_depth * u_up。
        p_grasp_base_true = t_tool + R_tool @ p_tcp_eff
        p_top_base_true = p_grasp_base_true + grasp_depth * u_up

        q_frames = []
        live_ests = []
        for f_i in range(frames_per_pose):
            q_frames.append(q.tolist())
            if inject_bad_frames and pos_i == 0 and f_i == 0:
                # 注入一帧低置信度帧（应被 min_confidence=0.35 剔除）。
                live_ests.append({
                    "center_xyz_base_mm": (p_top_base_true + np.array([15.0, -12.0, 9.0])).tolist(),
                    "yaw_deg": yaw_deg,
                    "iou": 0.40,
                    "edge_rmse_px": 4.2,
                    "confidence": 0.20,
                    "rotation_base_cube": R_cube.tolist(),
                })
                continue
            if inject_bad_frames and pos_i == 1 and f_i == 0:
                # 注入一帧高离群点（应被姿态内 MAD 滤波器剔除）。
                live_ests.append({
                    "center_xyz_base_mm": (p_top_base_true + np.array([12.0, 0.0, 0.0])).tolist(),
                    "yaw_deg": yaw_deg,
                    "iou": 0.80,
                    "edge_rmse_px": 1.1,
                    "confidence": 0.85,
                    "rotation_base_cube": R_cube.tolist(),
                })
                continue
            delta = rng.normal(0.0, noise_mm, size=3) if noise_mm > 0 else np.zeros(3)
            live_ests.append({
                "center_xyz_base_mm": (p_top_base_true + delta).tolist(),
                "yaw_deg": yaw_deg,
                "iou": 0.88,
                "edge_rmse_px": 0.9,
                "confidence": 0.86,
                "rotation_base_cube": R_cube.tolist(),
            })

        stem = f"pose_{idx:02d}"
        pose_doc = {
            "pose_idx": idx,
            "pose_name": record["name"],
            "file": f"{stem}.json",
            "q_target_deg": q.tolist(),
            "q_actual_deg": q.tolist(),
            "q_frames_deg": q_frames,
            "gripper_tick_mean": 1816.0,
            "gripper_load_mean": 95.0,
            "holding_valid": True,
            "detected_frames": frames_per_pose,
            "total_frames": frames_per_pose,
            "live_cube_estimates": live_ests,
        }
        (session_dir / f"{stem}.json").write_text(json.dumps(pose_doc, indent=2), encoding="utf-8")
        pose_summaries.append({"pose_idx": idx, "pose_name": record["name"], "file": f"{stem}.json"})

    manifest = {
        "mode": "roll-sweep",
        "profile": [1280, 800, 10],
        "frames_per_pose": frames_per_pose,
        "cube_edge_mm": edge,
        "grasp_depth_mm": grasp_depth,
        "T_base_ext": cal["T_base_ext"],
        "K": rgb_model["K"],
        "dist": rgb_model["dist"],
        "tcp_offset_mm_config": cfg["geometry"]["tcp_offset_mm"],
        "open_tcp_offset_delta_mm_config": cfg["gripper_ticks"]["open_tcp_offset_delta_mm"],
        "poses": pose_summaries,
        "status": "complete",
    }
    (session_dir / "capture_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return session_dir


def _make_synthetic_open_gap_session(
    session_dir: Path,
    cfg: dict,
    kin: SO101Kinematics,
    *,
    push_tool_list: list[np.ndarray],
    pre_shift_tool_list: list[np.ndarray | None],
    config_open_delta_mm: list[float] | None = None,
) -> Path:
    """在临时目录生成合成 open-gap 会话。"""
    session_dir.mkdir(parents=True, exist_ok=True)
    cal = cfg["gemini305"]["calibration"]
    rgb_model = cfg["gemini305"]["offline_camera_models"]["1280x800"]
    table_z = float(cfg["geometry"]["table_z_mm"])
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    p_before_base = np.array([260.0, 0.0, table_z + edge], dtype=float)
    seq = capture.plan_grasp_sequence(cfg, kin, p_before_base, 0.0)
    q_grasp = seq["q_grasp_deg"]
    T_tool = kin.forward_tool(q_grasp)
    R_tool = T_tool[:3, :3]

    cycles = []
    for i, (push_tool, pre_tool) in enumerate(zip(push_tool_list, pre_shift_tool_list, strict=True), 1):
        p_after_base = p_before_base + R_tool @ np.asarray(push_tool, dtype=float)
        p_pre_doc = None
        if pre_tool is not None:
            p_pre_base = p_before_base + R_tool @ np.asarray(pre_tool, dtype=float)
            p_pre_doc = {"center_xyz_base_mm": p_pre_base.tolist(), "yaw_deg": 0.0, "confidence": 0.85}
        doc = {
            "cycle_idx": i,
            "file": f"cycle_{i:02d}.json",
            "grasp_tilt_deg": float(seq["tilt_deg"]),
            "q_pre_close_deg": q_grasp.tolist(),
            "q_post_close_deg": q_grasp.tolist(),
            "T_base_tool_grasp": T_tool.tolist(),
            "post_close_gripper": {"held": True, "tick": 1816, "load": 90},
            "p_before": {"center_xyz_base_mm": p_before_base.tolist(), "yaw_deg": 0.0, "confidence": 0.92},
            "p_pre_close": p_pre_doc,
            "p_post_close": {"center_xyz_base_mm": p_after_base.tolist(), "yaw_deg": 0.0, "confidence": 0.80},
            "p_after": {"center_xyz_base_mm": p_after_base.tolist(), "yaw_deg": 0.0, "confidence": 0.92},
        }
        (session_dir / f"cycle_{i:02d}.json").write_text(json.dumps(doc, indent=2), encoding="utf-8")
        cycles.append({"cycle_idx": i, "file": f"cycle_{i:02d}.json"})

    manifest = {
        "mode": "open-gap",
        "profile": [1280, 800, 10],
        "repeats": len(cycles),
        "T_base_ext": cal["T_base_ext"],
        "K": rgb_model["K"],
        "dist": rgb_model["dist"],
        "open_tcp_offset_delta_mm_config": (
            cfg["gripper_ticks"]["open_tcp_offset_delta_mm"]
            if config_open_delta_mm is None else config_open_delta_mm
        ),
        "cycles": cycles,
        "status": "complete",
    }
    (session_dir / "capture_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return session_dir


class P1TcpCalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.planned = capture.plan_roll_sweep_poses(cls.cfg, cls.kin)

    def test_roll_sweep_pose_planner_safety_and_roi(self) -> None:
        poses = self.planned["poses"]
        self.assertEqual(len(poses), 8)
        table_z = float(self.cfg["geometry"]["table_z_mm"])
        bottom_offset = capture._carried_bottom_offset_mm(self.cfg)
        home = np.asarray(self.cfg["home_deg"], dtype=float)

        rolls = [p["wrist_roll_deg"] for p in poses[:6]]
        np.testing.assert_allclose(rolls, [-145.0, -125.0, -105.0, -85.0, -65.0, -45.0], atol=1.5)
        self.assertGreaterEqual(self.planned["observability"]["roll_span_deg"], 95.0)
        self.assertGreaterEqual(self.planned["observability"]["tilt_span_deg"], 20.0)
        self.assertLess(self.planned["observability"]["joint_tcp_world_bias_condition_number"], 30.0)

        prev = home
        for p in poses:
            q = np.asarray(p["q_deg"], dtype=float)
            self.assertGreaterEqual(p["envelope_clearance_mm"], 45.0)
            self.assertGreaterEqual(p["cube_bottom_clearance_mm"], 45.0)
            self.assertTrue(p["in_roi"])
            self.assertGreaterEqual(p["margin_px"], 40.0)
            self.assertTrue(self.kin.point_in_workspace(self.kin.forward_tcp(q, self.kin.tcp_offset_mm)[:2, 3]))
            self.assertTrue(self.kin.point_in_workspace(self.kin.forward_tcp(q, self.kin.open_tcp_mm)[:2, 3]))
            path = (prev, *[np.asarray(v, dtype=float) for v in p["via_deg"]], q)
            for a, b in zip(path, path[1:]):
                self.kin.check_carried_cube_clearance(
                    a, b, bottom_offset, table_z + 45.0, bounds=self.kin.bounds,
                    max_step_deg=max(1.0, float(np.max(np.abs(b - a)))),
                )
            prev = q

        home_path = (prev, *[np.asarray(v, dtype=float) for v in self.planned["home_via_deg"]], home)
        for a, b in zip(home_path, home_path[1:]):
            self.kin.check_carried_cube_clearance(
                a, b, bottom_offset, table_z + 45.0, bounds=self.kin.bounds,
                max_step_deg=max(1.0, float(np.max(np.abs(b - a)))),
            )

    def test_quantized_transit_speed_and_health_debounce(self) -> None:
        cfg = load_config()
        capture.limit_capture_speed(cfg)
        kin = SO101Kinematics(cfg)
        arm = capture.SO101ServoBus(cfg, kin)
        step = 360.0 / 4095.0
        q_start = np.asarray(self.planned["poses"][7]["q_deg"], dtype=float)
        q_end = np.asarray(cfg["home_deg"], dtype=float)
        ticks = {name: round(angle / step + 2050) for name, angle in zip(MOTORS[:5], q_start, strict=True)}
        ticks["gripper"] = 1816
        history = [[ticks[name] for name in MOTORS[:5]]]
        gripper_writes: list[float] = []

        def write(register, goals, **kwargs):
            self.assertEqual(register, "Goal_Position")
            if "gripper" in goals:
                gripper_writes.append(goals["gripper"])
            if kwargs.get("normalize", False):
                for name, val in goals.items():
                    if name != "gripper":
                        ticks[name] = round(val / step + 2050)
            else:
                ticks.update(goals)
            history.append([ticks[name] for name in MOTORS[:5]])

        bus = SimpleNamespace(
            motors={name: SimpleNamespace(id=i, model="sts3215") for i, name in enumerate(MOTORS)},
            calibration={name: SimpleNamespace(range_min=200, range_max=3900) for name in MOTORS},
            model_resolution_table={"sts3215": 4096},
            _normalize=lambda d: {i: (t - 2050) * step if i < 5 else (t - 200) / 37.0 for i, t in d.items()},
            _unnormalize=lambda d: {i: int(a / step + 2050) if i < 5 else int(a * 37.0 + 200) for i, a in d.items()},
            sync_read=lambda *a, **kw: ticks.copy(),
            sync_write=write,
            read=lambda *a, **kw: 0,
        )
        arm.robot = SimpleNamespace(bus=bus)
        with patch.object(capture.time, "sleep"):
            capture.move_joints(arm, kin, kin.bounds, q_end, None)

        np.testing.assert_allclose(arm.motor_snapshot()[0][:5], q_end, atol=0.5)
        self.assertEqual(gripper_writes, [])  # 持物运动期间绝不覆写夹爪预载目标。
        peak_ticks = float(np.max(np.abs(np.diff(history, axis=0))))
        peak_speed = float(np.deg2rad(peak_ticks * step) * cfg["motion"]["control_hz"])
        self.assertGreater(peak_speed, 0.0)
        self.assertLessEqual(peak_speed, 0.45)

        # 验证 30 ms 温度毛刺防抖：单次尖峰放行，连续两次报错。
        calls = {"n": 0}

        def flaky_health():
            calls["n"] += 1
            if calls["n"] == 1:
                raise RuntimeError("wrist_flex reports status 0, temperature 77°C")

        with patch.object(arm, "check_servo_health", side_effect=flaky_health), patch.object(capture.time, "sleep"):
            capture.check_health(arm)
        self.assertEqual(calls["n"], 2)

        with (
            patch.object(
                arm, "check_servo_health",
                side_effect=RuntimeError("wrist_flex reports status 0, temperature 77°C"),
            ),
            patch.object(capture.time, "sleep"),
        ):
            with self.assertRaises(RuntimeError):
                capture.check_health(arm)

    def test_synthetic_roll_sweep_noiseless_and_noisy_recovery(self) -> None:
        tcp_nom = np.asarray(self.cfg["geometry"]["tcp_offset_mm"], dtype=float)
        injected_error = np.array([+3.0, +4.5, -2.0], dtype=float)
        tcp_true = tcp_nom + injected_error
        center_true = tcp_true + np.array([0.0, 0.0, 2.0], dtype=float)  # 40 mm 方块, grasp_depth=18 mm

        # 1. 无噪声精确恢复（含坏帧与离群帧过滤验证）。
        with tempfile.TemporaryDirectory() as tmp:
            sdir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "roll_noiseless",
                self.cfg,
                self.kin,
                self.planned,
                tcp_true,
                noise_mm=0.0,
                inject_bad_frames=True,
            )
            res = solver.run_fit_pipeline(sdir, self.cfg)
            rs = res["roll_sweep"]
            np.testing.assert_allclose(rs["fitted_tcp_offset_mm"], tcp_true, atol=1e-6)
            np.testing.assert_allclose(rs["fitted_cube_center_tool_mm"], center_true, atol=1e-6)
            np.testing.assert_allclose(rs["delta_tcp_offset_mm"], injected_error, atol=1e-6)
            self.assertLess(rs["loocv_3d_rmse_mm"], 1e-6)
            self.assertFalse(rs["slip_check"]["slip_detected"])
            fit_dir = Path(res["out_dir"])
            self.assertTrue((fit_dir / "tcp_calibration_result.json").exists())
            self.assertTrue((fit_dir / "tcp_calibration_report.md").exists())
            grid = cv2.imread(str(fit_dir / "tcp_reprojection_grid.png"))
            self.assertIsNotNone(grid)
            self.assertEqual(grid.shape, (800, 2560, 3))

        # 2. 带噪声恢复（每帧 σ=0.5 mm 高斯噪声 × 8 帧/姿 → 拟合精度 < 0.3 mm）。
        with tempfile.TemporaryDirectory() as tmp:
            sdir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "roll_noisy",
                self.cfg,
                self.kin,
                self.planned,
                tcp_true,
                noise_mm=0.5,
                seed=2026,
                inject_bad_frames=True,
            )
            res = solver.run_fit_pipeline(sdir, self.cfg)
            rs = res["roll_sweep"]
            fit_err_mm = float(np.linalg.norm(np.asarray(rs["fitted_tcp_offset_mm"]) - tcp_true))
            self.assertLess(fit_err_mm, 0.3)
            self.assertLess(rs["loocv_3d_rmse_mm"], 1.0)
            self.assertFalse(rs["slip_check"]["slip_detected"])

    def test_raw_frame_pipeline_invokes_detect_held_blue_cube(self) -> None:
        """确认存在原始 PNG + NPZ 帧时，p1_fit_tcp 对每姿态每帧调用 detect_held_blue_cube_rgbd。"""
        tcp_nom = np.asarray(self.cfg["geometry"]["tcp_offset_mm"], dtype=float)
        tcp_true = tcp_nom + np.array([+3.0, +4.5, -2.0], dtype=float)
        grasp_depth = float(self.cfg["state_machine"]["grasp_depth_mm"])

        with tempfile.TemporaryDirectory() as tmp:
            sdir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "roll_raw",
                self.cfg,
                self.kin,
                self.planned,
                tcp_true,
                frames_per_pose=3,
                noise_mm=0.0,
            )
            # 为每个姿态补充 3 帧空 PNG 与 NPZ，触发原始帧解码与 detect_held_blue_cube_rgbd 路径。
            dummy_rgb = np.zeros((800, 1280, 3), dtype=np.uint8)
            dummy_depth = np.full((800, 1280), 350.0, dtype=np.float32)
            for idx in range(1, 9):
                stem = f"pose_{idx:02d}"
                fdir = sdir / f"{stem}_frames"
                fdir.mkdir(exist_ok=True)
                rels = []
                for f_i in range(3):
                    rel = f"{stem}_frames/frame_{f_i:02d}_rgb.png"
                    cv2.imwrite(str(sdir / rel), dummy_rgb)
                    rels.append(rel)
                cv2.imwrite(str(sdir / f"{stem}_rgb.png"), dummy_rgb)
                np.savez(
                    sdir / f"{stem}_depth.npz",
                    depth_mm=dummy_depth,
                    depth_frames_mm=np.stack([dummy_depth] * 3, axis=0),
                )
                p_path = sdir / f"{stem}.json"
                doc = json.loads(p_path.read_text(encoding="utf-8"))
                doc.update(
                    rgb_file=f"{stem}_rgb.png",
                    depth_file=f"{stem}_depth.npz",
                    frame_rgb_files=rels,
                    live_cube_estimates=[],
                )
                p_path.write_text(json.dumps(doc, indent=2), encoding="utf-8")

            call_count = {"n": 0}

            def fake_detect(rgb, depth, K, dist, T_ext, roi, kin_arg, q_deg, blue_hsv, **kwargs):
                call_count["n"] += 1
                T_tool = kin_arg.forward_tool(q_deg)
                R_cube = T_tool[:3, :3] @ np.diag([1.0, -1.0, -1.0])
                top_base = T_tool[:3, 3] + T_tool[:3, :3] @ tcp_true + grasp_depth * R_cube[:, 2]
                return CubePoseEstimate(
                    center_xyz_base_mm=top_base,
                    yaw_deg=0.0,
                    iou=0.90,
                    edge_rmse_px=0.8,
                    confidence=0.88,
                    rotation_base_cube=R_cube,
                )

            with patch.object(solver, "detect_held_blue_cube_rgbd", side_effect=fake_detect):
                res = solver.run_fit_pipeline(sdir, self.cfg, refine_prior_pass=True)

            # 8 姿 × 3 帧 × 2 轮（首轮 ||Δtcp|| > 2 mm 触发第二轮精修）= 48 次调用。
            self.assertEqual(call_count["n"], 48)
            np.testing.assert_allclose(res["roll_sweep"]["fitted_tcp_offset_mm"], tcp_true, atol=1e-6)

    def test_mid_sweep_slip_and_monotonic_drift_detection(self) -> None:
        tcp_true = np.asarray(self.cfg["geometry"]["tcp_offset_mm"], dtype=float)

        # 1. 扫掠中途第 5 姿发生 6 mm 突滑。
        with tempfile.TemporaryDirectory() as tmp:
            sdir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "roll_slip",
                self.cfg,
                self.kin,
                self.planned,
                tcp_true,
                noise_mm=0.1,
                slip_after_pose_idx=4,
                slip_vector_tool_mm=np.array([0.0, 0.0, 6.0]),
            )
            res = solver.run_fit_pipeline(sdir, self.cfg)
            slip = res["roll_sweep"]["slip_check"]
            self.assertTrue(slip["slip_detected"])
            self.assertGreater(slip["max_step_jump_mm"], 5.0)
            self.assertGreater(slip["split_half_shift_mm"], 5.0)
            report = (Path(res["out_dir"]) / "tcp_calibration_report.md").read_text(encoding="utf-8")
            self.assertIn("ALERT", report)
            self.assertIn("WARNING", report)

        # 2. 渐进单调滑移（每姿沿 tool +Z 漂移 0.45 mm，单步仅 0.45 mm < 3 mm，但总漂移 3.15 mm）。
        with tempfile.TemporaryDirectory() as tmp:
            sdir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "roll_drift",
                self.cfg,
                self.kin,
                self.planned,
                tcp_true,
                noise_mm=0.05,
                drift_per_pose_tool_mm=np.array([0.0, 0.0, 0.45]),
            )
            res = solver.run_fit_pipeline(sdir, self.cfg)
            slip = res["roll_sweep"]["slip_check"]
            self.assertTrue(slip["slip_detected"])
            self.assertGreater(slip["axis_spearman_rho"]["z"], 0.9)
            self.assertTrue(any("monotonic" in r for r in slip["reasons"]))

    def test_open_gap_shift_and_recommendation_math(self) -> None:
        # 场景 1：正常无碰入爪（delta_exp = -8.0, push_x = +8.0 mm → rec = -(4.0 + 3.5) = -7.5 mm）。
        rec1 = solver.compute_open_gap_recommendation(
            [np.array([7.9, 0.2, -0.1]), np.array([8.0, 0.3, 0.0]), np.array([8.1, 0.1, 0.1])],
            [np.array([-0.1, 0.1, 0.0]), np.array([0.0, 0.2, 0.0]), np.array([-0.2, -0.1, 0.0])],
            np.array([-8.0, 0.0, 0.0]),
            fixed_finger_margin_mm=3.5,
        )
        self.assertFalse(rec1["fixed_finger_touched_on_entry"])
        np.testing.assert_allclose(rec1["close_push_tool_mm"], [8.0, 0.2, 0.0], atol=1e-6)
        self.assertAlmostEqual(rec1["implied_tcp_x_correction_mm"], 0.0, places=6)
        np.testing.assert_allclose(rec1["recommended_open_tcp_offset_delta_mm"], [-7.5, 0.0, 0.0], atol=1e-6)
        np.testing.assert_allclose(rec1["minimal_margin_open_tcp_offset_delta_mm"], [-3.5, 0.0, 0.0], atol=1e-6)

        # 场景 2：固定指下探前顶偏蓝块（pre_dx = -2.2 mm, push_x = +5.0 mm → -(2.5 + 3.5 + 2.2) = -8.2 mm）。
        rec2 = solver.compute_open_gap_recommendation(
            [np.array([5.0, 0.0, 0.0]), np.array([5.0, 0.0, 0.0])],
            [np.array([-2.2, 0.0, 0.0]), np.array([-2.2, 0.0, 0.0])],
            np.array([-5.0, 0.0, 0.0]),
            fixed_finger_margin_mm=3.5,
        )
        self.assertTrue(rec2["fixed_finger_touched_on_entry"])
        np.testing.assert_allclose(rec2["recommended_open_tcp_offset_delta_mm"], [-8.2, 0.0, 0.0], atol=1e-6)
        self.assertTrue(rec2["warnings"])

        # 场景 3：联合 roll-sweep + open-gap 会话端到端求解与 X 修正交叉核对。
        tcp_nom = np.asarray(self.cfg["geometry"]["tcp_offset_mm"], dtype=float)
        tcp_true = tcp_nom + np.array([+2.0, -1.0, +0.5], dtype=float)
        with tempfile.TemporaryDirectory() as tmp:
            rs_dir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "rs", self.cfg, self.kin, self.planned, tcp_true, noise_mm=0.0,
            )
            # 若 tcp_true_x 比旧值大 +2.0 mm，且 delta_exp_x = -8.0 mm，则真实推块量为 +10.0 mm。
            og_dir = _make_synthetic_open_gap_session(
                Path(tmp) / "og",
                self.cfg,
                self.kin,
                push_tool_list=[np.array([10.0, 0.2, 0.0])] * 3,
                pre_shift_tool_list=[np.array([0.0, 0.1, 0.0])] * 3,
                config_open_delta_mm=[-8.0, 0.0, 0.0],
            )
            res = solver.run_fit_pipeline(rs_dir, self.cfg, open_gap_dir=og_dir)
            self.assertAlmostEqual(res["cross_check_tcp_x_mm"], 0.0, places=5)
            np.testing.assert_allclose(
                res["open_gap"]["recommended_open_tcp_offset_delta_mm"], [-8.5, 0.0, 0.0], atol=1e-5
            )
            self.assertIsNotNone(res["recommended_config_patch"]["gripper_ticks.open_tcp_offset_delta_mm"])

    def test_cli_dry_run_and_fit_cli(self) -> None:
        env = dict(os.environ)
        env["PYTHONPATH"] = f"{ROOT / 'src'}:{ROOT}"

        with tempfile.TemporaryDirectory() as tmp:
            out_rs = Path(tmp) / "dry_roll_sweep"
            proc_rs = subprocess.run(
                [sys.executable, str(ROOT / "scripts/p1_capture_tcp.py"),
                 "--mode", "roll-sweep", "--dry-run", "--out-dir", str(out_rs)],
                cwd=ROOT, env=env, capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc_rs.returncode, 0, proc_rs.stderr)
            self.assertIn("roll_m145", proc_rs.stdout)
            self.assertIn("far_high_tilt", proc_rs.stdout)
            self.assertTrue((out_rs / "planned_plan.json").exists())

            out_og = Path(tmp) / "dry_open_gap"
            proc_og = subprocess.run(
                [sys.executable, str(ROOT / "scripts/p1_capture_tcp.py"),
                 "--mode", "open-gap", "--repeats", "3", "--dry-run", "--out-dir", str(out_og)],
                cwd=ROOT, env=env, capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc_og.returncode, 0, proc_og.stderr)
            self.assertIn("Mode: open-gap", proc_og.stdout)
            self.assertTrue((out_og / "planned_plan.json").exists())

            # CLI 运行 p1_fit_tcp.py 验证完整落盘。
            tcp_true = np.asarray(self.cfg["geometry"]["tcp_offset_mm"], dtype=float) + np.array([+3.0, +4.5, -2.0])
            sdir = _make_synthetic_roll_sweep_session(
                Path(tmp) / "cli_rs", self.cfg, self.kin, self.planned, tcp_true, noise_mm=0.0,
            )
            og_dir = _make_synthetic_open_gap_session(
                Path(tmp) / "cli_og", self.cfg, self.kin,
                push_tool_list=[np.array([8.0, 0.0, 0.0])] * 3,
                pre_shift_tool_list=[np.array([0.0, 0.0, 0.0])] * 3,
            )
            proc_fit = subprocess.run(
                [sys.executable, str(ROOT / "scripts/p1_fit_tcp.py"),
                 str(sdir), "--open-gap-dir", str(og_dir)],
                cwd=ROOT, env=env, capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc_fit.returncode, 0, proc_fit.stderr)
            self.assertIn("LOOCV 3D RMSE", proc_fit.stdout)
            fit_dir = sdir / "fit_result"
            for name in ("tcp_calibration_result.json", "tcp_calibration_report.md", "tcp_reprojection_grid.png"):
                self.assertTrue((fit_dir / name).exists(), f"Missing {name}")


if __name__ == "__main__":
    unittest.main()
