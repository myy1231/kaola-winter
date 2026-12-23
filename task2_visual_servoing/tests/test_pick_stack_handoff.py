"""离线验证 M2.1 → M2.2 端到端衔接、日志/存图闭环与 task2-so101(-save) 启动入口。"""

from __future__ import annotations

from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import State as PickState
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import CubePoseEstimate, PostLiftVerifyReport, StackVerificationReport
from ..scripts import run_task2_pick_stack as runner
from ..scripts.test_task2_pbvs_sim_offline import held_cube

REPO_ROOT = Path(__file__).resolve().parents[2]


class PickStackHandoffTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.kin = SO101Kinematics(self.cfg)
        self.home = np.asarray(self.cfg["home_deg"], dtype=float)
        self.top = self.cfg["geometry"]["table_z_mm"] + self.cfg["m22_stack"]["cube_edge_mm"]
        self.green = CubePoseEstimate(
            np.array([239.0, -27.0, self.top]), 12.0, 0.95, 0.4, 0.96, measured_top_z_mm=self.top
        )
        self.lift_q = self.kin.topdown_ik(np.array([228.0, -35.0, self.top + 66.0]), 20.0, 8.0, seed=self.home)
        self.grasp_q = self.kin.topdown_ik(
            np.array([228.0, -35.0, self.top - self.cfg["state_machine"]["grasp_depth_mm"]]),
            0.0,
            8.0,
            seed=self.lift_q,
        )

    def _clock(self, start: float = 10.0):
        class Clock:
            def __init__(self):
                self.now = start

            def monotonic(self):
                return self.now

            def sleep(self, duration):
                self.now += duration

        return Clock()

    def test_full_run_live_chains_m21_handoff_post_lift_and_m22_with_logs_and_frames(self):
        cfg, kin = self.cfg, self.kin
        clock = self._clock()
        events: list[str] = []
        rgb = np.full((64, 80, 3), 90, np.uint8)
        depth = np.full((64, 80), 550.0, np.float32)
        mask = np.zeros((64, 80), np.uint8)
        hold_tick = int(np.mean(cfg["gripper_ticks"]["holding_tick_range"]))
        open_tick = int(cfg["gripper_ticks"]["open_tick"])
        state = {"q": self.home.copy(), "tick": open_tick, "load": 0}
        post_lift = PostLiftVerifyReport(
            passed=True,
            reason="ok",
            captured_frames=3,
            held_valid_frames=3,
            table_blue_frames=0,
            median_offset_mm=1.8,
            median_lift_height_mm=66.0,
            median_tilt_diff_deg=1.5,
            median_yaw_diff_deg=1.1,
            median_confidence=0.92,
        )
        stack_report = StackVerificationReport(True, 0.3, -0.2, 0.36, 0.25, 40.0, 10, 10, 10)

        class FakeGemini:
            K = np.eye(3)
            dist = np.zeros(5)
            T_base_ext = np.eye(4)
            roi = np.ones((64, 80), np.uint8)
            width, height, fps = 80, 64, 30
            plane_report = Mock(passed=True, offset_error_mm=-0.5)

            def __init__(self, *_a, **_kw):
                pass

            def start(self, **kwargs):
                events.append(f"gemini_start:pick_rgb={kwargs.get('pick_rgb', False)}")

            def enable_robot_exclusion(self, *_a, **_kw):
                events.append("gemini_excl_on")

            def disable_robot_exclusion(self):
                events.append("gemini_excl_off")

            def update_robot_pose(self, *_a, **_kw):
                pass

            def resume_rgbd(self, poll):
                poll()
                events.append("gemini_resume_rgbd")
                return clock.now

            def get_latest_frame(self, max_age_s=None):
                clock.sleep(0.02)
                return rgb, depth, clock.now

            def close(self):
                events.append("gemini_close")

        class FakeWrist:
            def __init__(self, *_a, **_kw):
                pass

            def start(self):
                events.append("wrist_start")

            def read_latest(self, *_a, **_kw):
                return Mock(bgr=rgb, timestamp_s=clock.now, seq=1, fps=30.0)

            def close(self):
                events.append("wrist_close")

        class FakeYolo:
            device = "cpu"
            imgsz = 640
            conf = 0.45
            graph_active = False

            def __init__(self, *_a, **_kw):
                pass

            def warmup(self, *_a, **_kw):
                events.append("yolo_warmup")

            def close(self):
                events.append("yolo_close")

        class FakeBus:
            def read(self, register, motor, *, normalize=False):
                if register == "Present_Position":
                    return state["tick"]
                if register == "Present_Load":
                    return state["load"]
                raise KeyError(register)

        class FakeArm:
            def __init__(self, c, k, motion_logger=None, sync_health=False):
                self.cfg = c
                self.kin = k
                self.bus = FakeBus()
                self.freeze_confirmed = False
                self.pose_listener = None

            def connect(self):
                events.append("arm_connect")

            def disconnect(self):
                events.append("arm_disconnect")

            def read_joint_bounds(self):
                return kin.bounds

            def set_pose_listener(self, cb):
                self.pose_listener = cb

            def check_servo_health(self):
                pass

            def motor_snapshot(self):
                return np.r_[state["q"], 45.0], {"gripper": state["tick"]}

            def open_gripper_percent(self):
                return 65.0

            def restore_gripper_torque_limit(self):
                pass

            def prepare_soft_place_gripper(self, _bounds, *, preload_offset_ticks=8, torque_limit=95,
                                           check_cancel=None, before_write_cancel=None):
                if check_cancel is not None:
                    self.assertFalse(check_cancel())
                if before_write_cancel is not None:
                    self.assertFalse(before_write_cancel())
                return {"present_tick": state["tick"], "goal_tick": state["tick"] - preload_offset_ticks,
                        "torque_limit": torque_limit}

            def soft_guide_release_gripper(self, _bounds, *, guide_delta_ticks=15, guide_dwell_s=0.18,
                                           torque_limit=95, check_cancel=None, before_write_cancel=None,
                                           on_gripper_write=None):
                if check_cancel is not None:
                    self.assertFalse(check_cancel())
                if before_write_cancel is not None:
                    self.assertFalse(before_write_cancel())
                start = state["tick"]
                target = min(open_tick, start + guide_delta_ticks)
                state["tick"] = target
                state["load"] = 0
                if on_gripper_write is not None:
                    on_gripper_write(target)
                clock.sleep(guide_dwell_s)
                return {"start_tick": start, "target_tick": target, "end_tick": target}

            def send_stream_goal(self, q_deg, *_a, **_kw):
                state["q"] = np.asarray(q_deg, float).copy()
                clock.sleep(0.03)

            def move_smooth_to(self, q_deg, gripper, *_a, check_cancel=None, before_write_cancel=None,
                               step_guard=None, via_deg=(), on_gripper_write=None, **_kw):
                waypoints = (*via_deg, np.asarray(q_deg, float))
                for wp in waypoints:
                    if check_cancel is not None:
                        self.assertFalse(check_cancel())
                    if before_write_cancel is not None:
                        self.assertFalse(before_write_cancel())
                    if step_guard is not None:
                        step_guard(state["q"], wp)
                    state["q"] = np.asarray(wp, float).copy()
                    if gripper is not None:
                        if on_gripper_write is not None:
                            on_gripper_write(open_tick)
                        state["tick"] = open_tick
                        state["load"] = 0
                    clock.sleep(0.02)

            def hold_current_pose(self, *_a, **_kw):
                pass

            def soft_brake(self):
                pass

            assertFalse = self.assertFalse

        def fake_init(_cfg, _kin, _arm, _bounds, *, on_before_motion=None, **_kw):
            if on_before_motion is not None:
                on_before_motion()
            state["q"] = self.home.copy()
            state["tick"] = open_tick
            state["load"] = 0
            events.append("init_obs1")
            return {"actual_deg": self.home.copy(), "gripper_tick": open_tick, "moved": False, "gripper_moved": False}

        def fake_run_pick(_cfg, _kin, _live, _gemini, _wrist, _yolo):
            events.append("m21_pick")
            state["q"] = self.lift_q.copy()
            state["tick"] = hold_tick
            state["load"] = 110
            return Mock(
                state=PickState.DONE,
                last_grasp_q_deg=self.grasp_q.copy(),
                last_grasp_yaw_deg=8.0,
                last_grasp_tilt_deg=0.0,
            )

        class FakeVision:
            released = False

            def __init__(self, _c, _k, gemini, machine):
                self.gem, self.machine = gemini, machine

            def finish_transit(self):
                pass  # 合成观测每次直接使用最新姿态，无帧缓存。

            def observe(self, stamp, q):
                blue = None if self.released else held_cube(kin, q, self.machine.controller, np.zeros(3), 0.0, 40.0, stamp)
                return runner._StackFrame(rgb, stamp, replace(self.green, timestamp_s=stamp), blue, "clear", q, mask, q, depth)

            def overlay(self, _frame):
                return rgb.copy()

            green = self.green

        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            log_path = run_dir / "motion.jsonl"
            report_path = run_dir / "report.json"
            overlay_path = run_dir / "overlay.png"
            args = runner._arguments([
                "--save-frames",
                "--motion-log", str(log_path),
                "--report-json", str(report_path),
                "--save-overlay", str(overlay_path),
            ])
            buf = io.StringIO()
            verify_mock = Mock(return_value=post_lift)
            cfg_with_verify_on = {
                **cfg,
                "state_machine": {
                    **cfg["state_machine"],
                    "post_lift_verify": {**cfg["state_machine"]["post_lift_verify"], "enabled": True},
                },
            }
            with (
                redirect_stdout(buf),
                patch.multiple(
                    runner,
                    time=clock,
                    Gemini305Stream=FakeGemini,
                    WristCameraStream=FakeWrist,
                    YoloBlueGate=FakeYolo,
                    SO101ServoBus=FakeArm,
                    initialize_observation_start=fake_init,
                    _run_pick=fake_run_pick,
                    _verify_post_lift_grasp=verify_mock,
                    _StackVision=FakeVision,
                    verify_stacked_cubes_rgbd=lambda *_a, **_kw: (events.append("stack_verify"), stack_report)[1],
                ),
            ):
                code = runner._run_live(cfg_with_verify_on, kin, args)
            self.assertEqual(code, 0)
            # 完整流程跳过 M2.1 抬升视觉复核：初始化 -> 裸桌/单RGB -> M2.1 -> 释放腕部与YOLO -> 切回RGB-D -> M2.2验收
            verify_mock.assert_not_called()
            self.assertLess(events.index("init_obs1"), events.index("gemini_start:pick_rgb=True"))
            self.assertLess(events.index("m21_pick"), events.index("yolo_close"))
            self.assertLess(events.index("wrist_close"), events.index("gemini_resume_rgbd"))
            self.assertLess(events.index("gemini_resume_rgbd"), events.index("stack_verify"))

            report = json.loads(report_path.read_text(encoding="utf-8"))
            self.assertTrue(report["passed"])
            self.assertEqual(report["captured_frames"], cfg["m22_stack"]["state_machine"]["verify_frames"])
            self.assertNotIn("m21_post_lift", report)
            self.assertTrue(overlay_path.exists())

            records = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
            names = [rec["event"] for rec in records]
            self.assertNotIn("pick_post_lift_verify", names)
            for expected in ("stack_rgbd_ready", "stack_start",
                             "stack_sample", "stack_verify_frame", "stack_verify"):
                self.assertIn(expected, names)
            start_rec = next(rec for rec in records if rec["event"] == "stack_start")
            self.assertTrue(start_rec["from_m21"])
            self.assertIsNone(start_rec["post_lift_passed"])
            self.assertEqual(start_rec["grasp_tilt_deg"], 0.0)
            done_samples = [rec for rec in records if rec["event"] == "stack_sample" and rec["state"] == "DONE"]
            self.assertTrue(done_samples)
            self.assertTrue(all(rec["holding"] is None for rec in done_samples))
            verify_frames = [rec for rec in records if rec["event"] == "stack_verify_frame"]
            self.assertEqual(len(verify_frames), cfg["m22_stack"]["state_machine"]["verify_frames"])
            for rec in verify_frames:
                self.assertFalse(rec["gemini_queue_full"])
                self.assertIsNotNone(rec["gemini_npz"])
                npz_path = Path(rec["gemini_npz"])
                self.assertTrue(npz_path.exists())
                with np.load(npz_path) as saved:
                    self.assertIn("depth_mm", saved.files)
                    self.assertAlmostEqual(float(saved["timestamp_s"]), rec["gemini_frame_s"], places=6)
            self.assertIn("M2.1 → M2.2 交接", buf.getvalue())

    def test_post_lift_verify_disabled_by_default_and_yaw_gate_removed(self):
        from ..perception import cube_model_rgbd as cube_mod

        self.assertFalse(self.cfg["state_machine"]["post_lift_verify"]["enabled"])
        rgb = np.zeros((64, 80, 3), np.uint8)
        depth = np.full((64, 80), 550.0, np.float32)
        roi = np.ones((64, 80), np.uint8)
        tcp = self.kin.forward_tcp(self.lift_q, self.kin.tcp_offset_mm)
        expected_yaw = float(np.rad2deg(np.arctan2(tcp[1, 0], tcp[0, 0])))
        expected_tilt_R = tcp[:3, :3] @ np.diag([1.0, -1.0, -1.0]) @ cube_mod.rotation_z(-expected_yaw)
        edge = float(self.cfg["gemini305"]["cube_edge_mm"])
        bottom_off = np.array([0.0, 0.0, edge - float(self.cfg["state_machine"]["grasp_depth_mm"])])
        expected_prior = tcp[:3, 3] + tcp[:3, :3] @ bottom_off + edge * expected_tilt_R[:, 2]
        # 构造相对工具偏航差 32°（远超原 15° 限制），验证抬升视觉复核不再按偏航拦截。
        held_yaw_shifted = CubePoseEstimate(
            expected_prior.copy(),
            expected_yaw + 32.0,
            0.92,
            0.5,
            0.95,
            rotation_base_cube=expected_tilt_R @ cube_mod.rotation_z(expected_yaw + 32.0),
            tilt_measured=True,
            timestamp_s=1.0,
        )
        frames = [(rgb, depth, 1.0 + 0.05 * i) for i in range(3)]
        with (
            patch.object(cube_mod, "project_fk_exclusion_mask", return_value=np.zeros((64, 80), np.uint8)),
            patch.object(cube_mod, "fit_cube_pose_rgbd", return_value=None),
            patch.object(cube_mod, "detect_held_blue_cube_rgbd", return_value=held_yaw_shifted),
        ):
            report = cube_mod.verify_post_lift_grasp_rgbd(
                frames, self.lift_q, np.eye(3), np.zeros(5), np.eye(4), roi, self.kin, self.cfg,
                expected_tilt_R=expected_tilt_R, bottom_offset_tool_mm=bottom_off, held_roi_mask=roi,
            )
        self.assertTrue(report.passed, report)
        self.assertAlmostEqual(report.median_yaw_diff_deg, 32.0, places=2)

    def test_pick_only_skips_post_lift_verify_when_disabled_and_runs_when_enabled(self):
        cfg, kin = self.cfg, self.kin
        clock = self._clock()
        failed_report = PostLiftVerifyReport(
            passed=False,
            reason="blue cube still detected on table in 3/3 frames",
            captured_frames=3,
            held_valid_frames=0,
            table_blue_frames=3,
            median_offset_mm=None,
            median_lift_height_mm=None,
            median_tilt_diff_deg=None,
            median_yaw_diff_deg=None,
            median_confidence=None,
        )
        hold_tick = int(np.mean(cfg["gripper_ticks"]["holding_tick_range"]))

        class FakeGemini:
            K, dist, T_base_ext, roi = np.eye(3), np.zeros(5), np.eye(4), np.ones((64, 80), np.uint8)
            width, height, fps = 80, 64, 30
            plane_report = Mock(passed=True, offset_error_mm=0.0)

            def __init__(self, *_a, **_kw):
                pass

            start = enable_robot_exclusion = disable_robot_exclusion = update_robot_pose = close = lambda self, *a, **k: None
            resume_rgbd = lambda self, poll: (poll(), clock.now)[1]

        class FakeWrist:
            def __init__(self, *_a, **_kw):
                pass

            start = close = lambda self, *a, **k: None
            read_latest = lambda self, *a, **k: Mock(bgr=np.zeros((64, 80, 3), np.uint8), timestamp_s=clock.now)

        class FakeYolo:
            device, imgsz, conf, graph_active = "cpu", 640, 0.45, False

            def __init__(self, *_a, **_kw):
                pass

            warmup = close = lambda self, *a, **k: None

        class FakeBus:
            def read(self, reg, _m, *, normalize=False):
                return hold_tick if reg == "Present_Position" else 100

        class FakeArm:
            def __init__(self, c, k, **_kw):
                self.cfg, self.kin, self.bus, self.freeze_confirmed = c, k, FakeBus(), False
                self.held = False

            connect = disconnect = set_pose_listener = check_servo_health = soft_brake = lambda self, *a, **k: None
            read_joint_bounds = lambda self: kin.bounds
            motor_snapshot = lambda self: (np.r_[cfg["home_deg"], 45.0], {"gripper": hold_tick})

            def hold_current_pose(self, *_a, **_kw):
                self.held = True

        # 1) 默认关闭时，--pick-only 直接退出，不调用 _verify_post_lift_grasp
        verify_disabled = Mock(return_value=failed_report)
        with (
            redirect_stdout(io.StringIO()),
            patch.multiple(
                runner,
                time=clock,
                Gemini305Stream=FakeGemini,
                WristCameraStream=FakeWrist,
                YoloBlueGate=FakeYolo,
                SO101ServoBus=FakeArm,
                initialize_observation_start=lambda *_a, on_before_motion=None, **_kw: (
                    on_before_motion() if on_before_motion else None,
                    {"actual_deg": self.home.copy(), "gripper_tick": 2150, "moved": False, "gripper_moved": False},
                )[1],
                _run_pick=lambda *_a, **_kw: Mock(state=PickState.DONE, last_grasp_q_deg=self.grasp_q.copy(), last_grasp_yaw_deg=8.0),
                _verify_post_lift_grasp=verify_disabled,
            ),
        ):
            self.assertEqual(runner._run_live(cfg, kin, runner._arguments(["--pick-only"])), 0)
        verify_disabled.assert_not_called()

        # 2) 显式启用时，--pick-only 复核失败仍保力矩冻结中止
        arm_holder: list[FakeArm] = []

        def make_arm(c, k, **kw):
            inst = FakeArm(c, k, **kw)
            arm_holder.append(inst)
            return inst

        cfg_on = {
            **cfg,
            "state_machine": {
                **cfg["state_machine"],
                "post_lift_verify": {**cfg["state_machine"]["post_lift_verify"], "enabled": True},
            },
        }
        with (
            redirect_stdout(io.StringIO()),
            patch.multiple(
                runner,
                time=clock,
                Gemini305Stream=FakeGemini,
                WristCameraStream=FakeWrist,
                YoloBlueGate=FakeYolo,
                SO101ServoBus=make_arm,
                initialize_observation_start=lambda *_a, on_before_motion=None, **_kw: (
                    on_before_motion() if on_before_motion else None,
                    {"actual_deg": self.home.copy(), "gripper_tick": 2150, "moved": False, "gripper_moved": False},
                )[1],
                _run_pick=lambda *_a, **_kw: Mock(state=PickState.DONE, last_grasp_q_deg=self.grasp_q.copy(), last_grasp_yaw_deg=8.0),
                _verify_post_lift_grasp=lambda *_a, **_kw: failed_report,
            ),
            self.assertRaisesRegex(RuntimeError, "post-lift visual verification failed"),
        ):
            runner._run_live(cfg_on, kin, runner._arguments(["--pick-only"]))
        self.assertTrue(arm_holder[0].held)

    def test_m22_only_allows_save_frames_but_rejects_wrist_frames(self):
        cfg, kin = self.cfg, self.kin
        clock = self._clock()
        rgb = np.full((64, 80, 3), 90, np.uint8)
        depth = np.full((64, 80), 550.0, np.float32)
        mask = np.zeros((64, 80), np.uint8)
        hold_tick = int(np.mean(cfg["gripper_ticks"]["holding_tick_range"]))
        open_tick = int(cfg["gripper_ticks"]["open_tick"])
        state = {"q": self.lift_q.copy(), "tick": hold_tick, "load": 110}
        stack_report = StackVerificationReport(True, 0.2, -0.1, 0.22, 0.15, 40.0, 10, 10, 10)

        class FakeGemini:
            K, dist, T_base_ext, roi = np.eye(3), np.zeros(5), np.eye(4), np.ones((64, 80), np.uint8)
            width, height, fps = 80, 64, 30
            plane_report = Mock(passed=True, offset_error_mm=0.0)

            def __init__(self, *_a, **_kw):
                pass

            start = close = lambda self, *a, **k: None

            def get_latest_frame(self, max_age_s=None):
                clock.sleep(0.02)
                return rgb, depth, clock.now

        class FakeBus:
            def read(self, reg, _m, *, normalize=False):
                return state["tick"] if reg == "Present_Position" else state["load"]

        class FakeArm:
            def __init__(self, c, k, **_kw):
                self.cfg, self.kin, self.bus, self.freeze_confirmed = c, k, FakeBus(), False

            connect = disconnect = configure_servo_mode = check_servo_health = soft_brake = hold_current_pose = lambda self, *a, **k: None
            read_joint_bounds = lambda self: kin.bounds
            open_gripper_percent = lambda self: 65.0
            restore_gripper_torque_limit = lambda self: None
            motor_snapshot = lambda self: (np.r_[state["q"], 45.0], {"gripper": state["tick"]})

            def prepare_soft_place_gripper(self, _bounds, *, preload_offset_ticks=8, torque_limit=95,
                                           check_cancel=None, before_write_cancel=None):
                if check_cancel is not None:
                    self.assertFalse(check_cancel())
                if before_write_cancel is not None:
                    self.assertFalse(before_write_cancel())
                return {"present_tick": state["tick"], "goal_tick": state["tick"] - preload_offset_ticks,
                        "torque_limit": torque_limit}

            def soft_guide_release_gripper(self, _bounds, *, guide_delta_ticks=15, guide_dwell_s=0.18,
                                           torque_limit=95, check_cancel=None, before_write_cancel=None,
                                           on_gripper_write=None):
                if check_cancel is not None:
                    self.assertFalse(check_cancel())
                if before_write_cancel is not None:
                    self.assertFalse(before_write_cancel())
                start = state["tick"]
                target = min(open_tick, start + guide_delta_ticks)
                state["tick"] = target
                state["load"] = 0
                if on_gripper_write is not None:
                    on_gripper_write(target)
                clock.sleep(guide_dwell_s)
                return {"start_tick": start, "target_tick": target, "end_tick": target}

            def send_stream_goal(self, q_deg, *_a, **_kw):
                state["q"] = np.asarray(q_deg, float).copy()
                clock.sleep(0.03)

            def move_smooth_to(self, q_deg, gripper, *_a, check_cancel=None, before_write_cancel=None,
                               step_guard=None, via_deg=(), on_gripper_write=None, **_kw):
                for wp in (*via_deg, np.asarray(q_deg, float)):
                    if check_cancel is not None:
                        self.assertFalse(check_cancel())
                    if before_write_cancel is not None:
                        self.assertFalse(before_write_cancel())
                    if step_guard is not None:
                        step_guard(state["q"], wp)
                    state["q"] = np.asarray(wp, float).copy()
                    if gripper is not None:
                        if on_gripper_write is not None:
                            on_gripper_write(open_tick)
                        state["tick"] = open_tick
                        state["load"] = 0
                    clock.sleep(0.02)

            assertFalse = self.assertFalse

        class FakeVision:
            released = False
            green = self.green

            def __init__(self, _c, _k, gemini, machine):
                self.gem, self.machine = gemini, machine

            def finish_transit(self):
                pass  # 合成观测每次直接使用最新姿态，无帧缓存。

            def observe(self, stamp, q):
                blue = None if self.released else held_cube(kin, q, self.machine.controller, np.zeros(3), 0.0, 40.0, stamp)
                return runner._StackFrame(rgb, stamp, replace(self.green, timestamp_s=stamp), blue, "clear", q, mask, q, depth)

        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            log = run_dir / "motion.jsonl"
            args = runner._arguments(["--m22-only", "--save-frames", "--motion-log", str(log)])
            self.assertTrue(args.m22_only and args.sync_frames)
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                runner._arguments(["--m22-only", "--wrist-frames", str(run_dir / "w"), "--motion-log", str(log)])
            with (
                redirect_stdout(io.StringIO()),
                patch.multiple(
                    runner,
                    time=clock,
                    Gemini305Stream=FakeGemini,
                    SO101ServoBus=FakeArm,
                    _StackVision=FakeVision,
                    verify_stacked_cubes_rgbd=lambda *_a, **_kw: stack_report,
                ),
            ):
                self.assertEqual(runner._run_live(cfg, kin, args), 0)
            self.assertFalse((run_dir / "wrist").exists())
            self.assertTrue((run_dir / "gemini").exists())
            records = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]
            verify_frames = [rec for rec in records if rec["event"] == "stack_verify_frame"]
            self.assertEqual(len(verify_frames), cfg["m22_stack"]["state_machine"]["verify_frames"])
            self.assertTrue(all(rec["gemini_npz"] and Path(rec["gemini_npz"]).exists() for rec in verify_frames))

    def test_shell_wrappers_support_full_and_pick_stack_subcommands(self):
        for cmd in (
            [str(REPO_ROOT / "scripts/task2-so101"), "full", "--dry-run"],
            [str(REPO_ROOT / "scripts/task2-so101"), "pick-stack", "--dry-run"],
            [str(REPO_ROOT / "scripts/task2-so101"), "--dry-run"],
            [str(REPO_ROOT / "scripts/task2-so101-save"), "--help"],
        ):
            with self.subTest(cmd=cmd):
                proc = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True, check=False)
                self.assertEqual(proc.returncode, 0, msg=proc.stderr or proc.stdout)
                if "--dry-run" in cmd:
                    self.assertIn("Offline preflight passed", proc.stdout)
                    self.assertIn("return home", proc.stdout)
                else:
                    self.assertIn("task2-so101-save full", proc.stdout)

    def test_stack_vision_separates_slim_robot_mask_and_widened_hand_guard_mask(self):
        from ..control.m22_state_machine import M22StateMachine
        from ..control.pbvs_controller import LookAtBothPBVSController

        cfg = {
            **self.cfg,
            "m22_stack": {
                **self.cfg["m22_stack"],
                "state_machine": {**self.cfg["m22_stack"]["state_machine"], "hand_intrusion_enabled": True},
            },
        }
        kin = self.kin
        self.assertFalse(self.cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"])
        cam = cfg["gemini305"]["offline_camera_models"]["848x530"]
        K, dist = np.asarray(cam["K"], float), np.asarray(cam["dist"], float)
        T = np.asarray(
            json.loads((REPO_ROOT / "task2_visual_servoing/config/gemini305_calibration.json").read_text())["T_base_ext"],
            float,
        )
        rgb = np.zeros((530, 848, 3), np.uint8)
        depth = np.full((530, 848), 550.0, np.float32)
        roi = np.ones((530, 848), np.uint8)
        gemini = Mock(K=K, dist=dist, T_base_ext=T, roi=roi)
        gemini.get_latest_frame.return_value = (rgb, depth, 10.0)
        default_machine = M22StateMachine(self.cfg, kin, LookAtBothPBVSController(self.cfg, kin))
        default_vision = runner._StackVision(self.cfg, kin, gemini, default_machine, clock=lambda: 10.01)
        self.assertFalse(default_machine.hand_guard)
        self.assertIsNone(default_vision.hand_roi)
        ctrl = LookAtBothPBVSController(cfg, kin)
        machine = M22StateMachine(cfg, kin, ctrl)
        vision = runner._StackVision(cfg, kin, gemini, machine, clock=lambda: 10.01)
        captured_guard: list[np.ndarray] = []

        def fake_hand(*args, **kwargs):
            captured_guard.append(args[7].copy())
            return Mock(status="clear")

        with (
            patch.object(runner, "detect_held_blue_cube_rgbd", return_value=None),
            patch.object(runner, "fit_cube_pose_rgbd", return_value=None),
            patch.object(runner, "detect_hand_intrusion_rgbd", side_effect=fake_hand),
        ):
            frame = vision.observe(10.0, np.array([-40.4, 1.8, -6.1, 85.9, -113.5]))
        self.assertIsNotNone(frame)
        self.assertEqual(len(captured_guard), 1)
        # 人手守卫遮罩必须严格包含且明显宽于蓝块分割用的瘦版 robot_mask。
        self.assertTrue(np.all(captured_guard[0][frame.robot_mask > 0] > 0))
        self.assertGreater(int((captured_guard[0] > 0).sum()), int((frame.robot_mask > 0).sum()) + 5000)

    def test_flat_cube_top_z_uses_eroded_pure_top_face_median(self):
        import cv2
        from ..perception.cube_model_rgbd import fit_cube_pose_rgbd
        from ..scripts.test_task2_pbvs_sim_offline import GeminiRenderer

        cfg = self.cfg
        cam = GeminiRenderer(cfg)
        true_top = 38.0
        target = CubePoseEstimate(np.array([246.0, -19.0, true_top]), 27.0, 1.0, 0.0, 1.0, timestamp_s=1.0)
        rgb, depth, _ = cam.render(target, noise=False)
        # 在可见绿块像素中，把低于顶面 2 mm 的立面深度全部偏移 12 mm；
        # 若仍依赖全掩膜 75% 分位，侧面积占比与偏差会拉偏测高，而纯顶面内缩中值应稳定贴近 38.0 mm。
        yy, xx = np.nonzero(depth > 0)
        rays = cv2.undistortPoints(
            np.stack((xx, yy), axis=-1).astype(np.float32).reshape(-1, 1, 2), cam.K, cam.dist
        ).reshape(-1, 2)
        cam_pts = np.column_stack((rays, np.ones(len(rays)))) * depth[yy, xx, None]
        base_z = (cam_pts @ cam.T_base_ext[2, :3]) + cam.T_base_ext[2, 3]
        side_idx = base_z < true_top - 2.0
        self.assertGreater(int(side_idx.sum()), 30)
        corrupted = depth.copy()
        corrupted[yy[side_idx], xx[side_idx]] += 12.0

        unlocked = fit_cube_pose_rgbd(
            rgb, corrupted, cam.K, cam.dist, cam.T_base_ext, cam.roi, cfg["gemini305"]["green_hsv"],
            workspace_xy_mm=np.asarray(cfg["geometry"]["workspace_xy_mm"], float),
            min_saturation=cfg["gemini305"]["green_min_saturation"],
            min_z_mm=cfg["geometry"]["table_z_mm"] + 8.0,
            erode_px=cfg["gemini305"]["erode_px"],
            cube_edge_mm=40.0,
        )
        self.assertIsNotNone(unlocked)
        self.assertAlmostEqual(unlocked.top_z_mm, true_top, delta=0.35)
        self.assertAlmostEqual(unlocked.measured_top_z_mm, true_top, delta=0.35)

        locked = fit_cube_pose_rgbd(
            rgb, corrupted, cam.K, cam.dist, cam.T_base_ext, cam.roi, cfg["gemini305"]["green_hsv"],
            workspace_xy_mm=np.asarray(cfg["geometry"]["workspace_xy_mm"], float),
            min_saturation=cfg["gemini305"]["green_min_saturation"],
            min_z_mm=cfg["geometry"]["table_z_mm"] + 8.0,
            erode_px=cfg["gemini305"]["erode_px"],
            cube_edge_mm=40.0,
            fixed_top_z_mm=true_top,
            top_z_tol_mm=cfg["m22_stack"]["green_height_tol_mm"],
            allow_occluded_top=True,
            ignore_mask=np.zeros(rgb.shape[:2], np.uint8),
        )
        self.assertIsNotNone(locked)
        self.assertAlmostEqual(locked.measured_top_z_mm, true_top, delta=0.35)

    def test_m22_height_check_tolerates_z_jitter_and_blocks_large_errors(self):
        from ..control.m22_state_machine import M22StateMachine
        from ..control.pbvs_controller import LookAtBothPBVSController

        ctrl = LookAtBothPBVSController(self.cfg, self.kin)
        machine = M22StateMachine(self.cfg, self.kin, ctrl)
        anchor = replace(self.green, timestamp_s=1.0)
        for dz in (-4.0, -2.5, 2.2, 4.0):
            obs = replace(anchor, measured_top_z_mm=anchor.top_z_mm + dz)
            self.assertFalse(machine._height_invalid(obs, anchor), msg=f"dz={dz}")
        for dz in (-5.0, 5.0):
            obs = replace(anchor, measured_top_z_mm=anchor.top_z_mm + dz)
            self.assertTrue(machine._height_invalid(obs, anchor), msg=f"dz={dz}")

    def test_retreat_hover_and_continuous_transit_with_guarded_feedforward(self):
        from ..control.m22_state_machine import ActionType, M22StateMachine, State, StateAction
        from ..control.pbvs_controller import LookAtBothPBVSController

        ctrl = LookAtBothPBVSController(self.cfg, self.kin)
        machine = M22StateMachine(self.cfg, self.kin, ctrl)
        green = CubePoseEstimate(
            np.array([246.2, -19.0, 37.94]), 26.7, 0.95, 0.5, 0.95,
            timestamp_s=52.0, measured_top_z_mm=37.94,
        )
        machine.locked_green = green
        machine._anchor = green
        machine.hover_tilt_deg = 15.0
        machine.place_tilt_deg = 0.0
        machine.state = State.RETREAT_HOVER

        # 复现实机 010912 在 RETREAT_HOVER 中 F2/F3 重力微下垂（Z 降 ~4.5 mm，XY 偏 ~3.4 mm），
        # 但仍高于 green_top + 0.5 mm 超过 20 mm。
        q_enter = np.array([-41.80, -1.63, -0.79, 85.41, -117.14])
        q_sagged = np.array([-41.80, -0.84, -0.26, 85.76, -117.14])
        blue_enter = held_cube(self.kin, q_enter, ctrl, np.zeros(3), 0.0, 40.0, 52.0)
        act1 = machine.step(52.0, q_enter, np.zeros(5), replace(green, timestamp_s=52.0),
                            blue_enter, True, "clear", frame_timestamp_s=52.0)
        self.assertEqual(act1.kind, ActionType.STREAM_JOINTS)
        low_enter = ctrl.lowest_bottom_z(q_enter, machine._retreat_carried)
        self.assertAlmostEqual(machine._retreat_floor, low_enter - 1.0, places=5)

        # 0.1 s 后发生重力微下垂：不应因旧 _retreat_floor 或旧 _retreat_xy 自锁，应能继续流式上抬。
        blue_sagged = held_cube(self.kin, q_sagged, ctrl, np.zeros(3), 0.0, 40.0, 52.1)
        act2 = machine.step(52.1, q_sagged, np.zeros(5), replace(green, timestamp_s=52.1),
                            blue_sagged, True, "clear", frame_timestamp_s=52.1)
        self.assertEqual(act2.kind, ActionType.STREAM_JOINTS, msg=act2.reason)
        low_sagged = ctrl.lowest_bottom_z(q_sagged, machine._retreat_carried)
        self.assertAlmostEqual(machine._retreat_floor, low_sagged - 1.0, places=5)

        # 反馈中断超过 0.5 s 不能视为已停稳，重新确认连续反馈后才切分段。
        for t in (52.7, 52.76, 52.82):
            act_climb = machine.step(t, q_sagged, np.zeros(5), replace(green, timestamp_s=t),
                                     replace(blue_sagged, timestamp_s=t), True, "clear", frame_timestamp_s=t)
            if t < 52.82:
                self.assertEqual(act_climb.kind, ActionType.HOLD)
        self.assertEqual(act_climb.kind, ActionType.SMOOTH_MOVE, msg=act_climb.reason)
        self.assertIsNotNone(act_climb.retreat_xy_mm)

        # 回抬和搬运均核验过补能否回正。只合并同底线横移，起升与净空切换处仍停车。
        fake_arm = Mock()
        fake_live = Mock(arm=fake_arm, bounds=self.kin.bounds, poll=lambda: None)
        fake_vision = Mock(released=False)
        for sample_action in (
            StateAction(ActionType.SMOOTH_MOVE, q_sagged, (), floor_z_mm=machine._retreat_floor,
                        carried=machine._retreat_carried, reason="Segmented climb",
                        path_floors_mm=(machine._retreat_floor,), retreat_xy_mm=act_climb.retreat_xy_mm),
            StateAction(ActionType.SMOOTH_MOVE, q_sagged, (q_enter, q_sagged, q_enter),
                        floor_z_mm=machine._retreat_floor,
                        carried=machine._retreat_carried, reason="Carried cube transit",
                        path_floors_mm=(50., 50., 50., 51.), retreat_xy_mm=None),
        ):
            machine._pending = sample_action
            runner._execute_stack_move(fake_live, machine, fake_vision, sample_action)
        calls = fake_arm.move_smooth_to.call_args_list
        self.assertEqual([c.kwargs["z_dir"] for c in calls], ["auto"] * 4)
        self.assertEqual([c.kwargs["carried_transit"] for c in calls], [False, True, True, True])
        self.assertEqual([len(c.kwargs["via_deg"]) for c in calls], [0, 0, 1, 0])
        np.testing.assert_array_equal(calls[2].kwargs["via_deg"][0], q_sagged)

        # _plan_transit 首段抬升与平移段都应保留重力下垂余量，且绝不低于物理底面 max(clearance_z_mm, top + 0.5)。
        q_transit = np.array([-41.802, -1.363, -1.582, 85.758, -124.879])
        transit_green = CubePoseEstimate(
            np.array([257.38, -20.48, 38.28]), 33.82, 0.95, 0.5, 0.95,
            timestamp_s=52.0, measured_top_z_mm=38.28,
        )
        transit_blue = ctrl.blue_pose(q_transit)
        transit_action = machine._plan_transit(q_transit, transit_green, transit_blue)
        self.assertIsNotNone(transit_action)
        start_low = ctrl.lowest_bottom_z(q_transit, transit_blue)
        physical_floor = max(self.kin.clearance_z_mm, transit_green.top_z_mm + 0.5)
        self.assertAlmostEqual(transit_action.path_floors_mm[0], max(physical_floor, start_low - 3.0), places=5)
        self.assertGreaterEqual(transit_action.path_floors_mm[0], physical_floor)
        expected_transit_floor = max(physical_floor, transit_green.top_z_mm + self.cfg["m22_stack"]["transit_clearance_mm"] - 5.0)
        expected_hover_floor = max(physical_floor, transit_green.top_z_mm + self.cfg["m22_stack"]["hover_clearance_mm"] - 2.0)
        for seg_floor in transit_action.path_floors_mm[1:-1]:
            self.assertAlmostEqual(seg_floor, expected_transit_floor, places=5)
        self.assertAlmostEqual(transit_action.path_floors_mm[-1], expected_hover_floor, places=5)
        # 复现实机 F2 下垂 2 ticks (+0.176°, -0.53 mm)：首段 step_guard 不应再误锁死。
        q_sagged_2ticks = q_transit + np.array([0.0, 0.176, 0.0, 0.0, 0.0])
        runner._carried_guard(self.kin, self.kin.bounds, transit_action, transit_action.path_floors_mm[0])(
            q_sagged_2ticks, q_sagged_2ticks
        )

        # 物理底面保护不可突破：若实际底面已低于 physical_floor = max(clearance_z_mm, green_top + 0.5)，
        # _retreat_floor 绝不向下退让。
        machine2 = M22StateMachine(self.cfg, self.kin, ctrl)
        high_green = replace(green, center_xyz_base_mm=np.array([246.2, -19.0, low_sagged + 5.0]),
                             measured_top_z_mm=low_sagged + 5.0)
        machine2.locked_green = high_green
        machine2._anchor = high_green
        machine2.hover_tilt_deg = 15.0
        machine2.state = State.RETREAT_HOVER
        act_blocked = machine2.step(53.0, q_sagged, np.zeros(5), replace(high_green, timestamp_s=53.0),
                                    replace(blue_sagged, timestamp_s=53.0), True, "clear", frame_timestamp_s=53.0)
        self.assertEqual(act_blocked.kind, ActionType.HOLD)
        self.assertGreaterEqual(machine2._retreat_floor, high_green.top_z_mm + 0.5 - 1e-9)


if __name__ == "__main__":
    unittest.main()
