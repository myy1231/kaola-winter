"""单元测试：可选关节轴静态倾角建模、雅可比有限差分一致性及多源运动学精修工具。"""

from __future__ import annotations

import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from task2_visual_servoing.config.loader import CONFIG_DIR, load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics, _load_chain
from task2_visual_servoing.scripts.calibrate_kinematics_multisource import (
    _fk_tool_exact,
    _reject_invalid_target_path,
    apply_kinematics_to_task2_config,
    evaluate_cube_runs_e2e,
    select_stationary_cube_frames,
)


class JointAxisTiltKinematicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base_cfg = load_config()
        cls.base_kin = SO101Kinematics(cls.base_cfg)

    def _cfg_with_tilts(self, tilts) -> dict:
        cfg = copy.deepcopy(self.base_cfg)
        if tilts is None:
            cfg["geometry"].pop("joint_axis_tilt_deg", None)
        else:
            cfg["geometry"]["joint_axis_tilt_deg"] = tilts
        return cfg

    def test_zero_or_omitted_tilt_backward_compatible_and_cache_safe(self):
        urdf_path = Path(self.base_cfg["geometry"]["urdf_file"])
        cached_before = [entry[0].copy() for entry in _load_chain(urdf_path)]

        kin_omitted = SO101Kinematics(self._cfg_with_tilts(None))
        kin_zero = SO101Kinematics(self._cfg_with_tilts([[0.0, 0.0]] * 5))
        q = np.array([-22.0, 14.0, -31.0, 74.0, -88.0], dtype=float)
        np.testing.assert_allclose(kin_omitted.forward_tool(q), kin_zero.forward_tool(q), atol=1e-12)
        np.testing.assert_allclose(kin_omitted.gravity_torques_nm(q), kin_zero.gravity_torques_nm(q), atol=1e-12)

        tilts = [
            [0.0, 0.0],
            [0.0, 0.15],
            [0.32, -0.58],
            [0.64, 0.42],
            [0.0, -0.18],
        ]
        kin_tilted = SO101Kinematics(self._cfg_with_tilts(tilts))
        self.assertGreater(np.linalg.norm(kin_tilted.forward_tool(q)[:3, 3] - kin_zero.forward_tool(q)[:3, 3]), 0.5)

        # 验证 lru_cache 返回的原始 chain 未被任何实例修改。
        for before, (after, _, _) in zip(cached_before, _load_chain(urdf_path), strict=True):
            np.testing.assert_array_equal(before, after)

    def test_invalid_tilt_rejected_by_kinematics_and_loader(self):
        bad_cases = [
            [[0.0, 0.0]] * 4,
            [[0.0, 0.0, 0.0]] * 5,
            [[0.0, 0.0], [0.0, True], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]],
            [[0.0, 0.0], [0.0, float("nan")], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]],
            [[0.0, 0.0], [0.0, 12.5], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]],
        ]
        for bad in bad_cases:
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    SO101Kinematics(self._cfg_with_tilts(bad))

        raw_default = json.loads((Path(self.base_cfg["geometry"]["camera_file"]).parent / "task2.json").read_text("utf-8"))
        with TemporaryDirectory() as tmp:
            for bad in ([[0.0, 0.0]] * 4, [[0.0, 0.0], [0.0, True], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]],
                        [[0.0, 0.0], [0.0, 10.5], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]]):
                cfg_json = copy.deepcopy(raw_default)
                cfg_json["geometry"]["joint_axis_tilt_deg"] = bad
                p = Path(tmp) / "bad.json"
                p.write_text(json.dumps(cfg_json), encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_config(p)

    def test_local_pan_is_bounded_and_independent_of_live_measurements(self):
        # 主配置已移除窄高斯补丁，仍保留可选 local_pan_correction 兼容能力与雅可比一致性。
        self.assertNotIn("local_pan_correction", self.base_cfg["geometry"])
        pan = {
            "center_deg": [-40.0, -10.0, 25.0, 60.0, -80.0],
            "sigma_deg": [12.0, 30.0, 40.0, 30.0, 25.0],
            "peak_deg": -0.6,
            "tool_x_xy_mm": 1.85,
        }
        cfg = copy.deepcopy(self.base_cfg)
        cfg["geometry"]["local_pan_correction"] = pan
        kin_pan = SO101Kinematics(cfg)
        q = np.array(pan["center_deg"], dtype=float)
        off_center = q + np.array([pan["sigma_deg"][0], 0., 0., 0., 0.])
        poses = np.stack((q, off_center, q + 5. * np.array(pan["sigma_deg"])))
        delta = kin_pan.effective_model_deg(poses) - self.base_kin.effective_model_deg(poses)
        np.testing.assert_allclose(delta[:, 0], [-.6, -.6 * np.exp(-.5), 0.], atol=1e-12)
        np.testing.assert_array_equal(delta[:, 1:], 0.)
        self.assertEqual(self.base_kin.pan_correction_deg(q), 0.)
        self.assertEqual(self.base_cfg["state_machine"]["max_dual_camera_xy_diff_mm"], 5.0)

        # 无重力柔度时，姿态修正也必须进入雅可比。
        cfg["geometry"]["gravity_compliance_deg_per_nm"] = [0.] * 5
        kin = SO101Kinematics(cfg)
        step = np.eye(5)[0] * 1e-4
        diff = (kin.forward_tcp(off_center + step) - kin.forward_tcp(off_center - step))[:3, 3]
        np.testing.assert_allclose(kin.tcp_jacobian_base(off_center)[:, 0],
                                   diff / (2000. * np.deg2rad(1e-4)), atol=1e-8)

    def test_invalid_local_pan_rejected(self):
        base_pan = {
            "center_deg": [-40.0, -10.0, 25.0, 60.0, -80.0],
            "sigma_deg": [12.0, 30.0, 40.0, 30.0, 25.0],
            "peak_deg": -0.6,
        }
        for key, value in (("peak_deg", True), ("peak_deg", -.7), ("sigma_deg", [0.] * 5),
                           ("center_deg", [0.] * 4), ("center_deg", [np.nan] * 5)):
            cfg = copy.deepcopy(self.base_cfg)
            cfg["geometry"]["local_pan_correction"] = dict(base_pan)
            cfg["geometry"]["local_pan_correction"][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                SO101Kinematics(cfg)

    def test_tilted_jacobians_match_finite_differences(self):
        tilts = [
            [0.0, 0.0],
            [0.0, 0.0],
            [0.35, -0.60],
            [0.65, 0.45],
            [0.0, 0.0],
        ]
        kin = SO101Kinematics(self._cfg_with_tilts(tilts))
        h = 1e-5
        poses = [
            np.array([-44., -8.13, 27.96, 52.44, -79.87]),
            np.array([-10.0, -25.0, 28.0, 75.0, -90.0]),
            np.array([15.0, 12.0, -35.0, 82.0, -60.0]),
            np.array([-38.0, 30.0, -52.0, 86.0, -125.0]),
            np.array([25.0, -15.0, 10.0, 68.0, -45.0]),
        ]
        for q in poses:
            with self.subTest(q=q.tolist()):
                Tc, tcp, Jc, Jtcp, tilt, Jtilt = kin.task_geometry(q)
                yaw_err, Jyaw = kin.tool_yaw_error_and_jacobian(q, 12.0)
                fd_Jc = np.zeros((6, 5))
                fd_Jtcp = np.zeros((3, 5))
                fd_Jtilt = np.zeros((1, 5))
                fd_Jyaw = np.zeros(5)
                for j, step in enumerate(np.eye(5) * np.rad2deg(h)):
                    Tp, Tm = kin.forward_camera(q + step), kin.forward_camera(q - step)
                    fd_Jc[:3, j] = Tc[:3, :3].T @ (Tp[:3, 3] - Tm[:3, 3]) * 0.001 / (2.0 * h)
                    fd_Jc[3:, j] = Rotation.from_matrix(Tm[:3, :3].T @ Tp[:3, :3]).as_rotvec() / (2.0 * h)
                    fd_Jtcp[:, j] = (kin.forward_tcp(q + step)[:3, 3] - kin.forward_tcp(q - step)[:3, 3]) * 0.001 / (2.0 * h)
                    tp, _ = kin.tilt_and_jacobian(q + step)
                    tm, _ = kin.tilt_and_jacobian(q - step)
                    fd_Jtilt[0, j] = (tp - tm) / (2.0 * h)
                    yp, _ = kin.tool_yaw_error_and_jacobian(q + step, 12.0)
                    ym, _ = kin.tool_yaw_error_and_jacobian(q - step, 12.0)
                    fd_Jyaw[j] = np.deg2rad(yp - ym) / (2.0 * h)
                np.testing.assert_allclose(Jc, fd_Jc, atol=5e-5, rtol=1e-4)
                np.testing.assert_allclose(Jtcp, fd_Jtcp, atol=5e-5, rtol=1e-4)
                np.testing.assert_allclose(Jtilt, fd_Jtilt, atol=5e-5, rtol=1e-4)
                np.testing.assert_allclose(Jyaw, fd_Jyaw, atol=5e-5, rtol=1e-4)
                self.assertTrue(np.isfinite(tilt) and np.isfinite(yaw_err))


class MultisourceCalibrationGuardsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)

    def test_recorded_diagonal_and_aligned_cubes(self):
        # 12 月 22 日 20:56 后五次缓降，含 3 次被原模型拒绝的斜放。
        root = CONFIG_DIR.parents[1] / "outputs/task2-so101-runs"
        runs = [root / f"run-20261222-{suffix}" for suffix in (
            "205644-VmZyjU", "210120-CBS9Hw", "210214-t0tSJa", "210303-PVyneI", "210345-l05Rws",
        )]
        if not all((run / "motion.jsonl").is_file() for run in runs):
            self.skipTest("December 22 paired recordings unavailable")
        frames = select_stationary_cube_frames(runs, frames_per_run=3)
        report = evaluate_cube_runs_e2e(self.cfg, self.kin, frames)
        self.assertEqual(report["n_runs"], len(runs))
        for run in report["runs"]:
            with self.subTest(run=run["run"]):
                self.assertEqual(run["n_frames"], 3)
                self.assertFalse(run["any_partial_occlusion"])
                self.assertTrue(run["passed"], run)

    def test_fk_tool_exact_matches_kinematics(self):
        tilts = np.array([[0.0, 0.0], [0.0, 0.0], [0.25, -0.62], [0.72, 0.56], [0.0, 0.0]])
        cfg_t = copy.deepcopy(self.cfg)
        cfg_t["geometry"]["joint_axis_tilt_deg"] = tilts.tolist()
        kin_t = SO101Kinematics(cfg_t)
        base_chain = _load_chain(Path(self.cfg["geometry"]["urdf_file"]))
        q = np.array([-28.0, 18.0, -42.0, 81.0, -76.0])
        T_exact = _fk_tool_exact(
            base_chain, kin_t._local_axes, kin_t._masses, kin_t._coms_m, kin_t.sign,
            q, kin_t.offset, kin_t.k_flex, kin_t.T_world_base, tilts, kin_t.pan_correction_deg(q), kin_t.tool_x_shift_mm(q),
        )
        np.testing.assert_allclose(T_exact, kin_t.forward_tool(q), atol=1e-12)

    def test_reject_task1_and_locked_camera_paths(self):
        repo_root = CONFIG_DIR.parents[1]
        for bad in (
            repo_root / "config" / "local.json",
            repo_root / "src" / "run_pick_place.py",
            CONFIG_DIR / "wrist_camera.json",
            CONFIG_DIR / "gemini305_calibration.json",
        ):
            with self.subTest(bad=str(bad)):
                with self.assertRaises(ValueError):
                    _reject_invalid_target_path(bad)

    def test_apply_requires_matching_passed_gates_and_preserves_other_fields(self):
        raw_task2 = json.loads((CONFIG_DIR / "task2.json").read_text(encoding="utf-8"))
        geom = {
            "base_mount_transform": raw_task2["geometry"]["base_mount_transform"],
            "model_zero_deg": list(raw_task2["geometry"]["model_zero_deg"]),
            "gravity_compliance_deg_per_nm": list(raw_task2["geometry"]["gravity_compliance_deg_per_nm"]),
            "joint_axis_tilt_deg": [[0.0, 0.0], [0.0, 0.0], [0.25, -0.60], [0.70, 0.50], [0.0, 0.0]],
        }
        sol = {"geometry": geom}
        valid_verify = {
            "passed": True,
            "candidate_geometry": copy.deepcopy(geom),
            "local_pan_correction": raw_task2["geometry"].get("local_pan_correction"),
            "gate1_boards_and_p1": {"passed": True, "skipped": False},
            "gate2_e2e_cubes_and_handeye": {"passed": True, "skipped": False},
            "gate3_cv_holdouts": {"passed": True, "skipped": False},
            "gate4_grasp_clearance": {"passed": True, "skipped": False},
        }
        with TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            target = tmp_dir / "task2_copy.json"
            sol_p = tmp_dir / "solution.json"
            ver_p = tmp_dir / "verify_report.json"
            target.write_text(json.dumps(raw_task2), encoding="utf-8")
            sol_p.write_text(json.dumps(sol), encoding="utf-8")

            # 1) Gate 3 skipped -> 必须拒绝
            bad_skip = copy.deepcopy(valid_verify)
            bad_skip["gate3_cv_holdouts"]["skipped"] = True
            ver_p.write_text(json.dumps(bad_skip), encoding="utf-8")
            with self.assertRaises(ValueError):
                apply_kinematics_to_task2_config(sol_p, ver_p, target)

            # 2) candidate_geometry 篡改 -> 必须拒绝
            bad_cand = copy.deepcopy(valid_verify)
            bad_cand["candidate_geometry"]["joint_axis_tilt_deg"][2][0] = 0.99
            ver_p.write_text(json.dumps(bad_cand), encoding="utf-8")
            with self.assertRaises(ValueError):
                apply_kinematics_to_task2_config(sol_p, ver_p, target)

            old_report = copy.deepcopy(valid_verify)
            old_report["local_pan_correction"] = {
                "center_deg": [-40, -10, 25, 60, -80],
                "sigma_deg": [12, 30, 40, 30, 25],
                "peak_deg": -0.6,
            }
            ver_p.write_text(json.dumps(old_report), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "pan correction"):
                apply_kinematics_to_task2_config(sol_p, ver_p, target)

            # 3) 正常全过 -> 原子写回 + 备份，且仅改 4 个几何字段、不改安全门限
            ver_p.write_text(json.dumps(valid_verify), encoding="utf-8")
            res = apply_kinematics_to_task2_config(sol_p, ver_p, target)
            self.assertTrue(res["applied"])
            self.assertTrue(Path(res["backup_path"]).is_file())
            written = json.loads(target.read_text(encoding="utf-8"))
            self.assertEqual(written["geometry"]["joint_axis_tilt_deg"], geom["joint_axis_tilt_deg"])
            self.assertEqual(
                written["state_machine"]["max_dual_camera_xy_diff_mm"],
                raw_task2["state_machine"]["max_dual_camera_xy_diff_mm"],
            )
            self.assertEqual(written["geometry"]["tcp_offset_mm"], raw_task2["geometry"]["tcp_offset_mm"])


if __name__ == "__main__":
    unittest.main()
