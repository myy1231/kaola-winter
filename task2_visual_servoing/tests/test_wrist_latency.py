"""腕部相机与编码器时间延迟标定模块与 CLI 的离线单元测试。"""

from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.perception.wrist_latency import (
    PATTERN_SIZE,
    SQUARE_MM,
    analyze_trial,
    board_object_points,
    detect_chessboard_corners,
    estimate_static_board_pose,
    evaluate_static_stability,
    interpolate_pose,
    project_board_corners,
    solve_projected_velocity_xcorr,
    solve_reprojection_latency,
    solve_velocity_xcorr,
    summarize_trials,
)
from task2_visual_servoing.scripts.calibrate_wrist_latency import (
    MAX_SAFE_SPEED_DEG_S,
    build_excitation_trajectory,
    main as calib_main,
    validate_trajectory_visibility,
)


def _virtual_board_pose(kin: SO101Kinematics, q_center: np.ndarray, obj_points: np.ndarray, board_z: float) -> np.ndarray:
    cam0 = kin.forward_camera(q_center)
    ray = cam0[:3, :3] @ np.array([0.0, 0.0, 1.0])
    scale = (board_z - cam0[2, 3]) / ray[2]
    center_xy = cam0[:2, 3] + scale * ray[:2]
    T = np.eye(4)
    T[:3, 3] = np.r_[center_xy - obj_points.mean(axis=0)[:2], board_z]
    return T


def _synthesize_trial(
    kin: SO101Kinematics,
    q_center: np.ndarray,
    obj_points: np.ndarray,
    T_base_board: np.ndarray,
    true_latency_s: float,
    *,
    mode: str = "combo",
    seed: int = 123,
    jitter_s: float = 0.0,
    pixel_noise_px: float = 0.0,
    quantize_ticks: bool = False,
    dropout_ratio: float = 0.0,
):
    t_rel, q_traj, tags, _ = build_excitation_trajectory(
        q_center, kin, kin.bounds, mode=mode, control_hz=30.0,
        amp_f1_deg=9.0, amp_pitch_deg=3.5, max_speed_deg_s=22.0, static_pad_s=0.6,
    )
    rng = np.random.default_rng(seed)
    # 编码器采样区间在首尾各多延展 0.4 s（保持静止），覆盖正负延迟查询边界。
    t_head = np.arange(-0.40, 0.0, 1.0 / 60.0)
    t_mid = np.linspace(t_rel[0], t_rel[-1], len(t_rel) * 2)
    t_tail = np.arange(t_rel[-1] + 1.0 / 60.0, t_rel[-1] + 0.40, 1.0 / 60.0)
    t_proprio = np.concatenate((t_head, t_mid, t_tail))
    q_proprio = np.column_stack([np.interp(t_proprio, t_rel, q_traj[:, j]) for j in range(5)])
    if quantize_ticks:
        tick_deg = 360.0 / 4095.0
        q_proprio_meas = np.round(q_proprio / tick_deg) * tick_deg
    else:
        q_proprio_meas = q_proprio.copy()

    t_vis = t_rel.copy()
    if jitter_s > 0.0:
        t_vis = t_vis + rng.normal(0.0, jitter_s, size=len(t_vis))
        for i in range(1, len(t_vis)):
            if t_vis[i] <= t_vis[i - 1] + 0.002:
                t_vis[i] = t_vis[i - 1] + 0.002

    corners = np.empty((len(t_vis), len(obj_points), 2), dtype=float)
    for idx, tv in enumerate(t_vis):
        # 正延迟语义：t_exposure = t_vis - true_latency_s。
        q_exp = np.array([np.interp(tv - true_latency_s, t_proprio, q_proprio[:, j]) for j in range(5)])
        uv, ok = project_board_corners(kin, q_exp, T_base_board, obj_points)
        assert ok
        if pixel_noise_px > 0.0:
            uv = uv + rng.normal(0.0, pixel_noise_px, size=uv.shape)
        corners[idx] = uv

    valid_mask = np.ones(len(t_vis), dtype=bool)
    if dropout_ratio > 0.0:
        # 仅在运动段随机丢帧，保留首尾静止锚定帧。
        motion_idx = np.flatnonzero(np.isin(tags, ["yaw", "pitch_z"]))
        drop_count = int(round(len(motion_idx) * dropout_ratio))
        drop = rng.choice(motion_idx, size=drop_count, replace=False)
        valid_mask[drop] = False
        corners[drop] = np.nan
    return t_proprio, q_proprio_meas, t_vis, corners, valid_mask, tags


def _render_synthetic_chessboard(pattern_size=(8, 5), square_px=48, margin_px=80) -> np.ndarray:
    cols, rows = pattern_size
    n_sq_x, n_sq_y = cols + 1, rows + 1
    w = n_sq_x * square_px + 2 * margin_px
    h = n_sq_y * square_px + 2 * margin_px
    img = np.full((h, w), 235, dtype=np.uint8)
    for r in range(n_sq_y):
        for c in range(n_sq_x):
            if (r + c) % 2 == 0:
                x0 = margin_px + c * square_px
                y0 = margin_px + r * square_px
                img[y0:y0 + square_px, x0:x0 + square_px] = 25
    return img


class WristLatencyCalibrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.obj_points = board_object_points(PATTERN_SIZE, SQUARE_MM)
        cls.q_center = cls.kin.topdown_ik(
            np.array([235.0, 0.0, 135.0]), 25.0, None, seed=np.asarray(cls.cfg["home_deg"]),
        )
        cls.T_board = _virtual_board_pose(
            cls.kin, cls.q_center, cls.obj_points, cls.cfg["geometry"]["table_z_mm"] + 2.65,
        )

    def test_synthetic_delays_sign_and_accuracy(self) -> None:
        """验证正负延迟符号一致（t_exp = t_vis - latency_s），三路方法误差均 < 2.0 ms。"""
        for true_ms in (-20.0, 0.0, 25.0, 68.0, 115.0):
            with self.subTest(true_ms=true_ms):
                tq, q, tv, corners, valid, tags = _synthesize_trial(
                    self.kin, self.q_center, self.obj_points, self.T_board, true_ms / 1000.0, seed=42,
                )
                vel = solve_velocity_xcorr(tq, q, tv, corners, valid_mask=valid)
                proj = solve_projected_velocity_xcorr(
                    self.kin, tq, q, tv, corners, self.T_board, self.obj_points, valid_mask=valid,
                )
                reproj = solve_reprojection_latency(
                    self.kin, tq, q, tv, corners, self.T_board, self.obj_points, valid_mask=valid,
                )
                self.assertGreater(vel["r"], 0.96)
                self.assertGreater(proj["r"], 0.99)
                self.assertAlmostEqual(vel["latency_ms"], true_ms, delta=2.0)
                self.assertAlmostEqual(proj["latency_ms"], true_ms, delta=1.5)
                self.assertAlmostEqual(reproj["latency_ms"], true_ms, delta=1.0)
                if true_ms >= 0:
                    self.assertEqual(vel["status"], "OK")
                else:
                    # 负延迟 < -5 ms 应给出 WARN 提醒。
                    self.assertEqual(vel["status"], "WARN")

    def test_robustness_with_jitter_quantization_noise_and_dropouts(self) -> None:
        """30 Hz 抖动 + 4096-tick 量化 + 0.5 px 噪声 + 10% 偶发断帧下仍精确恢复延迟。"""
        true_ms = 82.0
        tq, q, tv, corners, valid, tags = _synthesize_trial(
            self.kin, self.q_center, self.obj_points, self.T_board, true_ms / 1000.0,
            seed=99, jitter_s=0.003, pixel_noise_px=0.5, quantize_ticks=True, dropout_ratio=0.10,
        )
        res = analyze_trial(
            self.kin, tq, q, tv, corners, self.obj_points,
            current_latency_s=0.025, valid_mask=valid, segment_tags=tags, trial_name="noisy",
        )
        vel = res["methods"]["velocity_xcorr"]
        proj = res["methods"]["projected_velocity_xcorr"]
        reproj = res["methods"]["reprojection"]
        self.assertIn(vel["status"], ("OK", "WARN"))
        self.assertGreater(vel["r"], 0.90)
        self.assertAlmostEqual(vel["latency_ms"], true_ms, delta=3.5)
        self.assertAlmostEqual(proj["latency_ms"], true_ms, delta=2.5)
        self.assertAlmostEqual(reproj["latency_ms"], true_ms, delta=2.0)
        # combo 模式下应同时给出 yaw 与 pitch_z 分段交叉诊断。
        self.assertIn("yaw", res["segments"])
        self.assertIn("pitch_z", res["segments"])
        self.assertAlmostEqual(res["segments"]["yaw"]["projected_velocity_xcorr"]["latency_ms"], true_ms, delta=4.0)
        self.assertAlmostEqual(res["segments"]["pitch_z"]["projected_velocity_xcorr"]["latency_ms"], true_ms, delta=4.0)

    def test_static_stability_improvement_from_25ms_to_calibrated(self) -> None:
        """真实延迟 85 ms 时，25 ms 配置产生明显伪速度；补偿后静物定位误差与伪速度大幅下降。"""
        true_s = 0.085
        # 固定 c6b2c86 的关节激励起点，避免重新求 IK 改变取整相位而丢掉原超速样本。
        center = np.array([-8.11912002, -32.91144465, 19.77855239, 86.09927654, -90.46])
        tq, q, tv, corners, valid, tags = _synthesize_trial(
            self.kin, center, self.obj_points, self.T_board, true_s,
            seed=7, jitter_s=0.0015, pixel_noise_px=0.25, quantize_ticks=True,
        )
        motion_mask = valid & np.isin(tags, ["yaw", "pitch_z"])
        stab_wrong = evaluate_static_stability(
            self.kin, tq, q, tv, corners, self.T_board, self.obj_points, 0.025, valid_mask=motion_mask,
        )
        stab_good = evaluate_static_stability(
            self.kin, tq, q, tv, corners, self.T_board, self.obj_points, true_s, valid_mask=motion_mask,
        )
        self.assertGreater(stab_wrong["xy_std_mm"], 2.0)
        self.assertGreater(stab_wrong["speed_max_mm_s"], 25.0)
        self.assertGreater(stab_wrong["exceed_25_count"], 0)
        self.assertLess(stab_good["xy_std_mm"], stab_wrong["xy_std_mm"] * 0.25)
        # 4096-tick 量化在 30 Hz 下的物理底噪约为 6–8 mm/s，补偿后 P95 仍应显著低于未补偿组。
        self.assertLess(stab_good["speed_p95_mm_s"], stab_wrong["speed_p95_mm_s"] * 0.45)
        self.assertLess(stab_good["speed_p95_mm_s"], 9.0)
        self.assertEqual(stab_good["exceed_25_count"], 0)
        self.assertLess(stab_good["reproj_rmse_px"], stab_wrong["reproj_rmse_px"] * 0.25)

    def test_chessboard_detection_and_180_flip_alignment(self) -> None:
        """合成棋盘格稳定检出 8x5 角点，且能自动纠正 180° 首尾倒序翻转。"""
        img = _render_synthetic_chessboard(PATTERN_SIZE, square_px=46, margin_px=70)
        det = detect_chessboard_corners(img, PATTERN_SIZE)
        self.assertIsNotNone(det)
        corners, margin = det
        self.assertEqual(corners.shape, (40, 2))
        self.assertGreater(margin, 50.0)

        # 构造旋转 180° 的图像，提供原参考角点后，验证对齐逻辑把首尾翻转统一到最近顺序。
        flipped_ref = corners[::-1].copy()
        det_aligned = detect_chessboard_corners(img, PATTERN_SIZE, reference_corners=flipped_ref)
        self.assertIsNotNone(det_aligned)
        aligned_corners, _ = det_aligned
        self.assertLess(float(np.linalg.norm(aligned_corners - flipped_ref, axis=1).mean()), 0.5)

    def test_inconclusive_and_periodic_aliasing_warning(self) -> None:
        """低相关性/短重叠返回 INCONCLUSIVE；纯高频周期信号触发次峰告警。"""
        # 1. 重叠不足 -> INCONCLUSIVE
        t_short = np.linspace(0.0, 1.0, 30)
        q_short = np.zeros((30, 5))
        vis_short = np.zeros((30, 4))
        res_short = solve_velocity_xcorr(t_short, q_short, t_short, vis_short)
        self.assertEqual(res_short["status"], "INCONCLUSIVE")

        # 2. 不相关随机信号 -> INCONCLUSIVE
        rng = np.random.default_rng(11)
        t = np.linspace(0.0, 5.0, 180)
        q_rand = np.cumsum(rng.normal(0.0, 1.0, size=(len(t), 5)), axis=0)
        v_rand = np.cumsum(rng.normal(0.0, 1.0, size=(len(t), 4)), axis=0)
        res_rand = solve_velocity_xcorr(t, q_rand, t, v_rand, min_r=0.75)
        self.assertEqual(res_rand["status"], "INCONCLUSIVE")

        # 3. 周期 0.4 s 纯正弦波 -> 速度模长周期 0.2 s，在 >= 0.15 s 处存在等高次峰，应标记 WARN。
        t_per = np.linspace(0.0, 5.0, 300)
        q_per = np.column_stack([np.sin(2 * np.pi * 2.5 * t_per), np.zeros((len(t_per), 4))])
        v_per = np.column_stack([np.sin(2 * np.pi * 2.5 * (t_per - 0.05)), np.zeros((len(t_per), 1))])
        res_per = solve_velocity_xcorr(t_per, q_per, t_per, v_per, max_lag_s=0.35)
        self.assertEqual(res_per["status"], "WARN")
        self.assertLess(res_per["peak_margin"], 0.05)

    def test_summarize_trials_pass_warn_fail_gates(self) -> None:
        """多轮汇总正确计算跨轮波动与 PASS / WARN / FAIL 门禁。"""
        trials = []
        for idx, lag_ms in enumerate((72.0, 74.0, 71.0), start=1):
            tq, q, tv, corners, valid, tags = _synthesize_trial(
                self.kin, self.q_center, self.obj_points, self.T_board, lag_ms / 1000.0,
                seed=100 + idx, pixel_noise_px=0.2,
            )
            trials.append(analyze_trial(
                self.kin, tq, q, tv, corners, self.obj_points,
                current_latency_s=0.025, valid_mask=valid, segment_tags=tags, trial_name=f"trial_{idx:02d}",
            ))
        summary = summarize_trials(trials, current_latency_s=0.025, min_trials=3)
        self.assertEqual(summary["status"], "PASS")
        self.assertAlmostEqual(summary["recommended_latency_ms"], 72.0, delta=2.5)
        self.assertLess(summary["methods"]["velocity_xcorr"]["std_ms"], 3.0)
        self.assertLess(summary["cross_method_spread_ms"], 4.0)

        # 只有 2 轮 (< min_trials=3) 时应为 WARN。
        summary_warn = summarize_trials(trials[:2], current_latency_s=0.025, min_trials=3)
        self.assertEqual(summary_warn["status"], "WARN")

        # 模拟标定板滑动 > 3 mm -> FAIL。
        drifted = json.loads(json.dumps(trials[0], default=lambda x: x.tolist() if isinstance(x, np.ndarray) else x))
        drifted["static_board_pose"]["start_end_drift_mm"] = 4.5
        summary_fail = summarize_trials([drifted], current_latency_s=0.025, min_trials=1)
        self.assertEqual(summary_fail["status"], "FAIL")

    def test_trajectory_safety_limits_and_visibility(self) -> None:
        """所有运动模式轨迹严格满足速度上限、安全护栏与 40 角点视野边距。"""
        for mode in ("combo", "yaw", "pitch_z"):
            with self.subTest(mode=mode):
                t_rel, q_traj, tags, stats = build_excitation_trajectory(
                    self.q_center, self.kin, self.kin.bounds, mode=mode,
                    control_hz=30.0, amp_f1_deg=9.0, amp_pitch_deg=3.5, max_speed_deg_s=22.0,
                )
                self.assertEqual(len(t_rel), len(q_traj))
                self.assertEqual(len(tags), len(q_traj))
                self.assertLessEqual(stats["peak_speed_deg_s"], MAX_SAFE_SPEED_DEG_S)
                self.assertLess(stats["peak_speed_rad_s"], 0.50)
                vis = validate_trajectory_visibility(
                    self.kin, q_traj, self.T_board, self.obj_points, tuple(self.cfg["image_size"]), min_margin_px=20.0,
                )
                self.assertTrue(vis["passed"], msg=f"mode={mode} visibility={vis}")

    def test_cli_dry_run_and_replay_end_to_end(self) -> None:
        """验证 CLI `--dry-run` 与 `--replay` 端到端闭环落盘 summary.json / report.md / latency_diag.png。"""
        self.assertEqual(calib_main(["--dry-run"]), 0)

        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp) / "session_in"
            session.mkdir()
            for idx, lag_ms in enumerate((66.0, 68.0, 70.0), start=1):
                tq, q, tv, corners, valid, tags = _synthesize_trial(
                    self.kin, self.q_center, self.obj_points, self.T_board, lag_ms / 1000.0,
                    seed=200 + idx, pixel_noise_px=0.25,
                )
                np.savez_compressed(
                    session / f"trial_{idx:02d}.npz",
                    t_proprio=tq, q_proprio=q, t_vis=tv, corners_px=corners,
                    valid_mask=valid, segment_tags=np.asarray(tags),
                )
            (session / "meta.json").write_text(json.dumps({
                "pattern_size": list(PATTERN_SIZE),
                "square_mm": SQUARE_MM,
                "board_thickness_mm": 2.65,
                "motion_mode": "combo",
                "current_latency_s": 0.025,
            }), encoding="utf-8")

            out_dir = Path(tmp) / "replay_out"
            rc = calib_main(["--replay", str(session), "--out-dir", str(out_dir)])
            self.assertEqual(rc, 0)
            self.assertTrue((out_dir / "summary.json").is_file())
            self.assertTrue((out_dir / "report.md").is_file())
            self.assertTrue((out_dir / "latency_diag.png").is_file())
            summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))["summary"]
            self.assertEqual(summary["status"], "PASS")
            self.assertAlmostEqual(summary["recommended_latency_ms"], 68.0, delta=2.5)


if __name__ == "__main__":
    unittest.main()
