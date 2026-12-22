"""Task 2 多姿态腕部手眼（T_tool_cam）联合标定与三重硬验收离线单元测试。"""

from __future__ import annotations

import json
from pathlib import Path
import shutil
import tempfile
import unittest

from unittest import mock

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from task2_visual_servoing.config.loader import CONFIG_DIR, load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.scripts import calibrate_wrist_handeye as calib_mod
from task2_visual_servoing.scripts.calibrate_wrist_handeye import (
    BoardSpec,
    DEFAULT_BOARD_THICKNESS_MM,
    DEFAULT_BOARD_XY_MM,
    DEFAULT_CHECKERBOARD_CORNERS,
    DEFAULT_CHECKERBOARD_SQUARE_MM,
    GATE1_MAX_LOO_RMSE_PX,
    GATE1_MAX_RMSE_PX,
    GATE2_PCB_X_TOL_MM,
    GATE3_MAX_XY_ERR_MM,
    _order_poses_safely,
    _project_points,
    apply_calibration_to_wrist_config,
    detect_board_corners,
    evaluate_gate2_zero_fk,
    main as calib_main,
    make_nominal_board_pose,
    plan_calibration_poses,
    solve_handeye_from_samples,
    verify_calibration,
)


def _render_synthetic_checkerboard(corners: tuple[int, int] = (8, 5), square_px: int = 44, margin_px: int = 70) -> np.ndarray:
    cols, rows = corners
    nx, ny = cols + 1, rows + 1
    img = np.full((ny * square_px + 2 * margin_px, nx * square_px + 2 * margin_px), 235, dtype=np.uint8)
    for r in range(ny):
        for c in range(nx):
            if (r + c) % 2 == 0:
                y0 = margin_px + r * square_px
                x0 = margin_px + c * square_px
                img[y0:y0 + square_px, x0:x0 + square_px] = 25
    return img


def _synthesize_samples(
    kin: SO101Kinematics,
    poses: list[dict],
    spec: BoardSpec,
    T_tool_cam_true: np.ndarray,
    T_world_board_true: np.ndarray,
    *,
    noise_px: float = 0.0,
    seed: int = 20261221,
) -> list[dict]:
    rng = np.random.default_rng(seed)
    obj_local = spec.object_points_mm()
    pts_world = obj_local @ T_world_board_true[:3, :3].T + T_world_board_true[:3, 3]
    corner_ids = np.arange(len(obj_local), dtype=int)
    samples = []
    for p in poses:
        q = np.asarray(p["q_deg"], dtype=float)[:5]
        T_cam = kin.forward_tool(q) @ T_tool_cam_true
        uv, z_cam = _project_points(pts_world, T_cam, kin.K, kin.dist)
        assert np.all(z_cam > 40.0), f"Pose {p['pose_id']} has corners behind camera"
        if noise_px > 0.0:
            uv = uv + rng.normal(0.0, noise_px, size=uv.shape)
        samples.append({
            "pose_id": p["pose_id"],
            "joints_deg": q.tolist(),
            "corner_ids": corner_ids.tolist(),
            "corners_uv": uv.tolist(),
        })
    return samples


class WristHandEyeCalibTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.spec = BoardSpec(
            board_type="checkerboard",
            corners=DEFAULT_CHECKERBOARD_CORNERS,
            square_mm=DEFAULT_CHECKERBOARD_SQUARE_MM,
            thickness_mm=DEFAULT_BOARD_THICKNESS_MM,
        )
        cls.T_board_nom = make_nominal_board_pose(
            DEFAULT_BOARD_XY_MM,
            float(cls.cfg["geometry"]["table_z_mm"]),
            cls.spec.thickness_mm,
        )
        # 预规划 12 姿供合成求解测试复用（覆盖 3 个 F5 × 2 个高度层）
        cls.poses_12, cls.transitions_12 = plan_calibration_poses(
            cls.cfg, cls.kin, cls.spec, cls.T_board_nom, num_poses=12,
        )
        # 构造模拟真实修正后的 6DoF 手眼外参（基于 cam-auditor B2 方向并叠加旋转扰动）
        cls.T_true_6dof = cls.kin.T_tool_cam.copy()
        cls.T_true_6dof[:3, 3] += np.array([4.0, 2.23, -1.2], dtype=float)
        cls.T_true_6dof[:3, :3] = (
            Rotation.from_rotvec(np.deg2rad([0.85, -0.65, 1.15])).as_matrix() @ cls.kin.T_tool_cam[:3, :3]
        )

    def test_low338_board_only_no_bus_and_refusals(self):
        spec = BoardSpec(square_mm=10., thickness_mm=.1)
        board = make_nominal_board_pose(calib_mod.LOW338_XY, -2.4, .1, -24.)
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(calib_mod, "SO101ServoBus") as bus, \
                mock.patch.object(calib_mod, "_detect_board_with_gemini_live", return_value={
                    "T_world_board": board.tolist(), "pnp_rmse_px": .1}) as anchor:
            cmd = ["capture", "--low338", "--out-dir", tmp]
            self.assertEqual(calib_main(cmd + ["--board-only"]), 0)
            anchor.assert_called_once()
            with self.assertRaises(ValueError):
                calib_main(cmd + ["--no-gemini"])
            with self.assertRaises(ValueError):
                calib_main(cmd + ["--square-mm", "24.86"])
            bus.assert_not_called()
        shifted = board.copy()
        shifted[1, 3] += 20
        with self.assertRaises(ValueError):
            calib_mod.plan_low338(self.cfg, self.kin, spec, shifted)
        with self.assertRaises(ValueError):
            calib_mod.plan_low338(self.cfg, self.kin, spec, board,
                                  bounds=(self.kin.bounds[0], np.array([90., 22., 85., 90., -25.])))

    def test_low338_capture_solve_no_apply(self):
        spec = BoardSpec(square_mm=10., thickness_mm=.1)
        board = make_nominal_board_pose(calib_mod.LOW338_XY, -2.4, .1, -24.)
        poses, transitions = calib_mod.plan_low338(self.cfg, self.kin, spec, board)
        self.assertEqual(len(transitions), 16)
        self.assertGreater(min(p["min_envelope_z_mm"] for p in poses), 43.6)
        self.assertGreater(min(p["outer_margin_px"] for p in poses), 30.)
        for idx in (3, 5, 7):
            np.testing.assert_allclose(poses[idx]["q_deg"], calib_mod.LOW338_Q)
        samples = _synthesize_samples(self.kin, poses, spec, self.kin.T_tool_cam, board)
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(calib_mod, "SO101ServoBus") as bus, \
                mock.patch.object(calib_mod, "WristCameraStream") as camera, \
                mock.patch.object(calib_mod, "_detect_board_with_gemini_live", return_value={
                    "T_world_board": board.tolist(), "pnp_rmse_px": .1}), \
                mock.patch.object(calib_mod.time, "sleep"), mock.patch.object(
                    calib_mod, "detect_board_corners", side_effect=[
                        (np.arange(40), np.array(r["corners_uv"]), 100.) for r in samples]):
            arm = bus.return_value
            arm.read_joint_bounds.return_value = self.kin.bounds
            state = np.asarray(self.cfg["home_deg"], float)
            arm.motor_snapshot.side_effect = lambda: (state.copy(), {"gripper": 2150})
            def move(q, gripper, bounds, **kwargs):
                self.assertIsNone(gripper)
                kwargs["step_guard"](state, q)
                state[:] = q
            arm.move_smooth_to.side_effect = move
            camera.return_value.read_latest.return_value = mock.Mock(
                bgr=np.zeros((720, 1280, 3), np.uint8), timestamp_s=1.)
            self.assertEqual(calib_main(["capture", "--low338", "--out-dir", tmp]), 0)
            self.assertEqual(arm.move_smooth_to.call_count, 16)
            self.assertEqual(calib_main(["solve", tmp]), 0)
            sol = json.loads((Path(tmp) / "solution.json").read_text())
            self.assertTrue(sol["diagnostic_only"])
            self.assertEqual(sol["low338"]["loo_target_groups"], 12)
            self.assertLess(sol["loo_rmse_px"], 1e-4)
            with self.assertRaisesRegex(ValueError, "Diagnostic"):
                calib_main(["apply", tmp, "--target", str(Path(tmp) / "never.json"), "--force"])

    def test_board_detection_checkerboard_180_symmetry_and_charuco(self) -> None:
        """验证 8×5 棋盘格 180° 翻转方向一致性及 ChArUco 7×5 检测。"""
        img = _render_synthetic_checkerboard((8, 5))
        det0 = detect_board_corners(img, self.spec)
        det180 = detect_board_corners(cv2.rotate(img, cv2.ROTATE_180), self.spec)
        self.assertIsNotNone(det0)
        self.assertIsNotNone(det180)
        ids0, uv0, m0 = det0
        ids1, uv1, _ = det180
        self.assertEqual(len(ids0), 40)
        self.assertEqual(len(ids1), 40)
        self.assertGreater(m0, 50.0)
        # 旋转 180° 后同一个物理角点 0 应映射到对称像素位置 (W-1-u0, H-1-v0)
        h, w = img.shape
        expected_p0 = np.array([w - 1.0 - uv0[0, 0], h - 1.0 - uv0[0, 1]])
        self.assertLess(float(np.linalg.norm(uv1[0] - expected_p0)), 1.5)

        # ChArUco 可选模式
        charuco_spec = BoardSpec(board_type="charuco", corners=(7, 5), square_mm=18.7, thickness_mm=2.65)
        board = charuco_spec.charuco_board()
        c_img = board.generateImage((900, 650), marginSize=40)
        det_c = detect_board_corners(c_img, charuco_spec)
        self.assertIsNotNone(det_c)
        c_ids, c_uv, c_margin = det_c
        self.assertGreaterEqual(len(c_ids), 20)
        self.assertEqual(len(c_ids), len(c_uv))
        self.assertGreater(c_margin, 20.0)

    def test_capture_dry_run_plan_safety_and_visibility(self) -> None:
        """验证 capture --dry-run 规划出 12–15 姿，覆盖多高度 × 3 F5、8×5 角点留边距 >=30px、避开夹指且全部安全。"""
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "dry_plan"
            rc = calib_main(["capture", "--dry-run", "--num-poses", "15", "--out-dir", str(out_dir)])
            self.assertEqual(rc, 0)
            plan = json.loads((out_dir / "dry_run_plan.json").read_text(encoding="utf-8"))
            poses = plan["poses"]
            transitions = plan["transitions"]
            summary = plan["summary"]

            self.assertEqual(len(poses), 15)
            self.assertTrue(summary["all_transitions_safe"])
            # 覆盖全部 3 个 F5 滚转角且高度跨度足够大（至少覆盖两个高度层）
            f5_set = {round(p["f5_deg"]) for p in poses}
            self.assertEqual(f5_set, {-130, -90, -50})
            self.assertGreaterEqual(summary["z_cam_span_mm"], 55.0)
            self.assertLessEqual(summary["z_cam_min_mm"], 200.0)
            self.assertGreaterEqual(summary["z_cam_max_mm"], 245.0)
            self.assertGreaterEqual(summary["min_corner_margin_px"], 30.0)

            # 独立复核每姿安全护栏与避开 exclude_polygons
            w, h = self.cfg["image_size"]
            excl = np.zeros((h, w), dtype=np.uint8)
            for poly in self.cfg["wrist_tracker"]["exclude_polygons"]:
                cv2.fillPoly(excl, [np.asarray(poly, dtype=np.int32)], 255)
            pts_w = self.spec.object_points_mm() @ self.T_board_nom[:3, :3].T + self.T_board_nom[:3, 3]
            for p in poses:
                q = np.asarray(p["q_deg"], dtype=float)
                self.kin.check_step_safety(q, q, bounds=self.kin.bounds, max_step_deg=1.0, require_workspace=True)
                # F4 必须相对上限留足 >= 4° 余量（<= 86°）
                self.assertLessEqual(float(q[3]), min(float(self.kin.bounds[1][3]) - 4.0, 86.0) + 1e-6)
                uv, zc = _project_points(pts_w, self.kin.forward_camera(q), self.kin.K, self.kin.dist)
                self.assertTrue(np.all(zc > 50.0))
                margin = min(uv[:, 0].min(), uv[:, 1].min(), w - 1 - uv[:, 0].max(), h - 1 - uv[:, 1].max())
                self.assertGreaterEqual(float(margin), 30.0)
                ix = np.clip(np.rint(uv[:, 0]).astype(int), 0, w - 1)
                iy = np.clip(np.rint(uv[:, 1]).astype(int), 0, h - 1)
                self.assertEqual(int(np.count_nonzero(excl[iy, ix])), 0)
            self.assertEqual(len(transitions), len(poses) + 1)

    def test_order_poses_safely_sets_via_home_when_direct_transition_unsafe(self) -> None:
        """回归单测：当两姿态直连不安全但经 home_deg 中转安全时，via_home 必须为 True。"""
        home = np.asarray(self.cfg["home_deg"], dtype=float)
        q1 = self.poses_12[0]["q_deg"].copy()
        q2 = self.poses_12[1]["q_deg"].copy()
        poses = [
            {"pose_id": "pose_01", "q_deg": q1},
            {"pose_id": "pose_02", "q_deg": q2},
        ]

        def fake_safe(_kin, qa, qb, _bounds):
            # 模拟 q1 <-> q2 直连不安全，但 home <-> q1 与 home <-> q2 均安全
            if (np.allclose(qa, q1) and np.allclose(qb, q2)) or (np.allclose(qa, q2) and np.allclose(qb, q1)):
                return False
            return True

        with mock.patch.object(calib_mod, "_transition_is_safe", side_effect=fake_safe):
            ordered, transitions = _order_poses_safely(self.kin, home, poses, self.kin.bounds)
        self.assertEqual(len(ordered), 2)
        self.assertFalse(ordered[0]["via_home"])
        self.assertTrue(ordered[1]["via_home"])
        self.assertFalse(transitions[0]["via_home"])
        self.assertTrue(transitions[1]["via_home"])
        self.assertFalse(transitions[2]["via_home"])

    def test_gemini_live_anchor_defaults_to_skip_plane_check(self) -> None:
        """回归单测：capture 默认跳过裸桌自检（避免铺设棋盘格触发误报），显式 --check-bare-table 才开启。"""
        parser = calib_mod.build_parser()
        args_default = parser.parse_args(["capture", "--dry-run"])
        self.assertFalse(args_default.check_bare_table)
        args_checked = parser.parse_args(["capture", "--dry-run", "--check-bare-table"])
        self.assertTrue(args_checked.check_bare_table)

    def test_solve_noiseless_and_noisy_recovery_with_loocv_and_gemini_anchor(self) -> None:
        """合成 12 姿（2 高度 × 3 F5）验证无噪 (<0.05mm/0.05°) 与 0.3px 噪声 (<0.5mm/0.2°) 6DoF 恢复、LOO-CV 及 Gemini 锚定对照。"""
        # 同时轻微扰动真实棋盘位姿，检验自由联合求解也能同步恢复 T_world_board
        T_board_true = self.T_board_nom.copy()
        T_board_true[:3, 3] += np.array([6.5, -8.2, 0.8], dtype=float)
        T_board_true[:3, :3] = Rotation.from_euler("zyx", [4.2, -0.5, 0.4], degrees=True).as_matrix() @ T_board_true[:3, :3]

        # 1) 无噪精确恢复
        samples_clean = _synthesize_samples(
            self.kin, self.poses_12, self.spec, self.T_true_6dof, T_board_true, noise_px=0.0,
        )
        sol_clean = solve_handeye_from_samples(
            self.kin, samples_clean, self.spec, gemini_T_world_board=T_board_true, run_loo=True,
        )
        T_est_clean = np.asarray(sol_clean["tool_from_camera"], dtype=float)
        dt_clean = float(np.linalg.norm(T_est_clean[:3, 3] - self.T_true_6dof[:3, 3]))
        dr_clean = float(np.rad2deg(Rotation.from_matrix(self.T_true_6dof[:3, :3].T @ T_est_clean[:3, :3]).magnitude()))
        self.assertLess(dt_clean, 0.05)
        self.assertLess(dr_clean, 0.05)
        self.assertLess(sol_clean["rmse_px"], 1e-4)
        self.assertLess(sol_clean["loo_rmse_px"], 1e-3)
        self.assertIsNotNone(sol_clean["gemini_anchored"])
        self.assertLess(sol_clean["gemini_anchored"]["delta_vs_free_mm_deg"]["dt_norm_mm"], 0.05)

        # 2) 含 0.3 px 高斯角点噪声 + 轻微偏置 Gemini 锚定对照
        samples_noisy = _synthesize_samples(
            self.kin, self.poses_12, self.spec, self.T_true_6dof, T_board_true, noise_px=0.3, seed=77,
        )
        T_board_gem_biased = T_board_true.copy()
        T_board_gem_biased[:3, 3] += np.array([1.2, -0.8, 0.5], dtype=float)
        sol_noisy = solve_handeye_from_samples(
            self.kin, samples_noisy, self.spec, gemini_T_world_board=T_board_gem_biased, run_loo=True,
        )
        T_est_noisy = np.asarray(sol_noisy["tool_from_camera"], dtype=float)
        dt_noisy = float(np.linalg.norm(T_est_noisy[:3, 3] - self.T_true_6dof[:3, 3]))
        dr_noisy = float(np.rad2deg(Rotation.from_matrix(self.T_true_6dof[:3, :3].T @ T_est_noisy[:3, :3]).magnitude()))
        self.assertLess(dt_noisy, 0.5)
        self.assertLess(dr_noisy, 0.2)
        self.assertLess(sol_noisy["rmse_px"], GATE1_MAX_RMSE_PX)
        self.assertLess(sol_noisy["loo_rmse_px"], GATE1_MAX_LOO_RMSE_PX)
        self.assertEqual(len(sol_noisy["loo_per_pose_rmse_px"]), len(self.poses_12))
        # 验证自由解与带偏 Gemini 锚定解之间的差异能被明确量化出来
        ga = sol_noisy["gemini_anchored"]
        self.assertIsNotNone(ga)
        self.assertGreater(ga["board_delta_free_vs_gemini_mm_deg"]["dt_norm_mm"], 1.0)
        self.assertGreater(ga["rmse_px"], sol_noisy["rmse_px"])

    def test_cli_solve_roundtrip_on_synthetic_session(self) -> None:
        """验证 `solve` 子命令能够从磁盘 session 目录读取 joints.json 并写出完整 solution.json。"""
        samples = _synthesize_samples(
            self.kin, self.poses_12, self.spec, self.T_true_6dof, self.T_board_nom, noise_px=0.2, seed=99,
        )
        with tempfile.TemporaryDirectory() as tmp:
            sdir = Path(tmp) / "session_test"
            sdir.mkdir()
            (sdir / "meta.json").write_text(json.dumps({
                "board": self.spec.to_dict(),
                "gemini_anchor": {"T_world_board": self.T_board_nom.tolist()},
            }), encoding="utf-8")
            for s in samples:
                pdir = sdir / s["pose_id"]
                pdir.mkdir()
                (pdir / "joints.json").write_text(json.dumps(s), encoding="utf-8")
            rc = calib_main(["solve", str(sdir)])
            self.assertEqual(rc, 0)
            sol = json.loads((sdir / "solution.json").read_text(encoding="utf-8"))
            self.assertEqual(sol["num_poses"], 12)
            self.assertLess(sol["rmse_px"], 1.0)
            self.assertLess(sol["loo_rmse_px"], 1.2)
            self.assertAlmostEqual(sol["pcb_center_x_mm"], -10.4, delta=1.2)

    def test_verify_negative_current_config_and_positive_b2_and_gate_failures(self) -> None:
        """负例自检当前未重标 wrist_camera.json（必检出 4.0 mm 偏差），并验证三重门限放行与逐项拦截。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)

            # 1) 负例自检：当前未重标 wrist_camera.json（CLI 返回非 0，Gate 2 & Gate 3 准确抓出 ~4 mm 偏差）
            neg_rep_path = tmp_dir / "neg_report.json"
            neg_img_path = tmp_dir / "neg_gate2.png"
            rc_neg = calib_main([
                "verify",
                "--wrist-camera", str(CONFIG_DIR / "wrist_camera.json"),
                "--out", str(neg_rep_path),
                "--overlay-out", str(neg_img_path),
            ])
            self.assertNotEqual(rc_neg, 0)
            self.assertTrue(neg_img_path.is_file())
            neg_rep = json.loads(neg_rep_path.read_text(encoding="utf-8"))
            self.assertFalse(neg_rep["passed"])
            # Gate 2：当前 PCB X = -14.43 mm（相对 CAD -10.40 偏 -4.03 mm），固定指超出 exclude_polygons[0] ~25 px
            g2_neg = neg_rep["gate2_zero_fk_geometry"]
            self.assertFalse(g2_neg["passed"])
            self.assertLess(g2_neg["pcb_x_err_mm"], -3.5)
            self.assertGreater(g2_neg["fixed_jaw_p95_outside_px"], 20.0)
            # Gate 3：三份跨 F5 历史实录误差全部在 4.0–5.5 mm 区间，均被严格拦截
            g3_neg = neg_rep["gate3_historical_cross_f5"]
            self.assertFalse(g3_neg["passed"])
            self.assertGreaterEqual(len(g3_neg["runs"]), 3)
            self.assertGreater(g3_neg["f5_span_deg"], 60.0)
            for run in g3_neg["runs"]:
                self.assertFalse(run["passed"])
                self.assertGreater(run["median_xy_err_mm"], 3.5)

            # 2) 正例放行：修正后的 B2 外参 + 合格棋盘格解 -> 三重门限全部 PASS（CLI 返回 0）
            T_b2 = self.kin.T_tool_cam.copy()
            T_b2[:3, 3] += np.array([4.002, 2.231, 0.0], dtype=float)
            good_sol_path = tmp_dir / "good_solution.json"
            good_sol_path.write_text(json.dumps({
                "tool_from_camera": T_b2.tolist(),
                "rmse_px": 0.72,
                "max_err_px": 1.65,
                "loo_rmse_px": 0.88,
                "num_poses": 15,
            }), encoding="utf-8")
            pos_rep_path = tmp_dir / "pos_report.json"
            pos_img_path = tmp_dir / "pos_gate2.png"
            # 模拟独立图像输入；无实拍时禁止以遮挡区代替。合成图仅测图像测量与控制流。
            photo = tmp_dir / "jaw.png"
            im = np.zeros((720, 1280, 3), np.uint8)
            cv2.fillPoly(im, [np.int32(self.cfg["wrist_tracker"]["exclude_polygons"][0])], (255, 80, 0))
            self.assertTrue(cv2.imwrite(str(photo), im))
            self.assertFalse(evaluate_gate2_zero_fk(self.cfg, self.kin, T_b2)["passed"])
            rc_pos = calib_main([

                "verify",
                "--solution", str(good_sol_path), "--wrist-image", str(photo),
                "--out", str(pos_rep_path),
                "--overlay-out", str(pos_img_path),
            ])
            self.assertEqual(rc_pos, 0)
            pos_rep = json.loads(pos_rep_path.read_text(encoding="utf-8"))
            self.assertTrue(pos_rep["passed"])
            self.assertTrue(pos_rep["gate1_chessboard"]["passed"])
            self.assertTrue(pos_rep["gate2_zero_fk_geometry"]["passed"])
            self.assertTrue(pos_rep["gate3_historical_cross_f5"]["passed"])
            self.assertLessEqual(abs(pos_rep["gate2_zero_fk_geometry"]["pcb_x_err_mm"]), GATE2_PCB_X_TOL_MM)
            self.assertLess(pos_rep["gate3_historical_cross_f5"]["max_run_median_err_mm"], GATE3_MAX_XY_ERR_MM)

            # 3) 单项门限失败拦截：仅 Gate 1 超限（RMSE=2.3 px）必须整体 REJECT
            bad_g1_rep = verify_calibration(
                self.cfg, self.kin, T_b2,
                sample_wrist_image=photo, solution={"rmse_px": 2.3, "loo_rmse_px": 2.6, "num_poses": 12},
            )
            self.assertFalse(bad_g1_rep["passed"])
            self.assertFalse(bad_g1_rep["gate1_chessboard"]["passed"])
            self.assertTrue(bad_g1_rep["gate2_zero_fk_geometry"]["passed"])
            self.assertTrue(bad_g1_rep["gate3_historical_cross_f5"]["passed"])

            # 只移动实拍参照，遮挡区和 PCB 不变。会话不能用单张好图覆盖坏帧。
            bad = tmp_dir / "shifted.png"
            self.assertTrue(cv2.imwrite(str(bad), np.roll(im, 10, axis=0)))
            measured = evaluate_gate2_zero_fk(self.cfg, self.kin, T_b2, jaw_images=[photo, bad])
            self.assertFalse(measured["passed"])
            self.assertEqual(measured["photos_passed"], 1)
            self.assertFalse(evaluate_gate2_zero_fk(
                self.cfg, self.kin, T_b2, jaw_images=[photo] * 4 + [tmp_dir / "missing.png"])["passed"])
            self.assertFalse(evaluate_gate2_zero_fk(
                self.cfg, self.kin, T_b2, jaw_images=[bad], sample_wrist_image=photo)["passed"])

            # 4) 仅 Gate 2 失败拦截（PCB X 偏 +2.0 mm）
            T_bad_g2 = T_b2.copy()
            T_bad_g2[0, 3] += 2.0
            g2_bad = evaluate_gate2_zero_fk(self.cfg, self.kin, T_bad_g2)
            self.assertFalse(g2_bad["passed"])

    def test_apply_rejects_failed_report_and_atomic_write_with_backup(self) -> None:
        """验证 apply 拒绝未通过报告、阻止改写 Task 1 基线、通过时备份并原子写回 TemporaryDirectory。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            target = tmp_dir / "wrist_camera.json"
            shutil.copy2(CONFIG_DIR / "wrist_camera.json", target)
            original_text = target.read_text(encoding="utf-8")

            T_new = self.kin.T_tool_cam.copy()
            T_new[:3, 3] += np.array([4.0, 2.2, 0.0], dtype=float)
            sol_path = tmp_dir / "solution.json"
            sol_path.write_text(json.dumps({"tool_from_camera": T_new.tolist()}), encoding="utf-8")

            # 未通过验收报告 -> 必须拒绝写回且保持目标文件不变
            fail_rep = tmp_dir / "verify_fail.json"
            fail_rep.write_text(json.dumps({"passed": False}), encoding="utf-8")
            with self.assertRaises(ValueError):
                apply_calibration_to_wrist_config(sol_path, fail_rep, target, force=False)
            self.assertEqual(target.read_text(encoding="utf-8"), original_text)

            # 严禁改写 Task 1 config/wrist-camera.json
            pass_rep = tmp_dir / "verify_pass.json"
            pass_rep.write_text(json.dumps({"passed": True}), encoding="utf-8")
            task1_cam = Path(__file__).resolve().parents[2] / "config" / "wrist-camera.json"
            with self.assertRaises(ValueError):
                apply_calibration_to_wrist_config(sol_path, pass_rep, task1_cam, force=True)

            with self.assertRaises(ValueError):
                apply_calibration_to_wrist_config(sol_path, pass_rep, target)
            pass_rep.write_text(json.dumps({
                "passed": True, "candidate_tool_from_camera": T_new.tolist(),
                "gate2_zero_fk_geometry": {"reference": "wrist_photo_v1", "passed": True},
            }), encoding="utf-8")

            # 验收通过 -> 通过 CLI 执行原子写回并生成备份文件
            rc = calib_main([
                "apply", str(sol_path),
                "--verify-report", str(pass_rep),
                "--target", str(target),
            ])
            self.assertEqual(rc, 0)
            backups = list(tmp_dir.glob("wrist_camera.bak-*.json"))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_text(encoding="utf-8"), original_text)

            updated = json.loads(target.read_text(encoding="utf-8"))
            np.testing.assert_allclose(updated["tool_from_camera"], T_new, atol=1e-12)
            # 内参 K / dist / image_size 必须完整保留
            orig = json.loads(original_text)
            self.assertEqual(updated["K"], orig["K"])
            self.assertEqual(updated["dist"], orig["dist"])
            self.assertEqual(updated["image_size"], orig["image_size"])


if __name__ == "__main__":
    unittest.main()
