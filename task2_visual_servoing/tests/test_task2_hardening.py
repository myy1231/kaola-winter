"""Regression tests for M2.1/M2.2 gravity hold, lift recovery, occlusion visibility, and cleanup."""

from __future__ import annotations

import argparse
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.control.m21_state_machine import ActionType as PickAction, State as PickState
from task2_visual_servoing.control.m21_state_machine import StateAction as PickStateAction
from task2_visual_servoing.control.m22_state_machine import ActionType, M22StateMachine, State
from task2_visual_servoing.control.pbvs_controller import StackedPBVSController
from task2_visual_servoing.core import servo_bus as servo_module
from task2_visual_servoing.core.kinematics import JOINTS, SO101Kinematics
from task2_visual_servoing.core.servo_bus import MotionCanceled
from task2_visual_servoing.perception.cube_model_rgbd import (
    CubePoseEstimate, StackVerificationReport, detect_held_blue_cube_rgbd, project_fk_exclusion_mask,
)
from task2_visual_servoing.scripts import run_task2_pick_stack as runner
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import (
    EncoderBus, GeminiRenderer, held_cube, observation,
)


class Task2HardeningTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.cam = GeminiRenderer(cls.cfg)
        cls.home = np.asarray(cls.cfg["home_deg"], dtype=float)
        cls.green = observation([239., -27., cls.cam.table_z + cls.cam.edge], 12.)
        cls.q = cls.kin.topdown_ik(np.array([228., -35., cls.green.top_z_mm + 66.]), 20., 8., seed=cls.home)

    @staticmethod
    def _clock(start: float = 1.0):
        clock = SimpleNamespace(now=start)
        clock.monotonic = lambda: clock.now
        clock.sleep = lambda dt: setattr(clock, "now", clock.now + max(dt, 0.))
        return clock

    def test_m22_stream_hold_preload_and_continuous_descent_reference_under_sag(self):
        """P1-1: z_dir='hold' suppresses transit->hover droop and keeps _cmd_ref_q into GUARDED_DESCENT."""
        ctrl = StackedPBVSController(self.cfg, self.kin)
        m22 = M22StateMachine(self.cfg, self.kin, ctrl)
        sag_ticks = (0, 25, 20, 0, 0)
        stiction_ticks = 10
        q_hover = m22._ik_bottom(
            np.r_[239., -27., self.green.top_z_mm + self.cfg["m22_stack"]["hover_clearance_mm"]],
            15., 12., self.q, ctrl.blue_pose(self.home), lowest_z=True)
        bus = EncoderBus(q_hover)

        def saggy_write(reg, vals, *, normalize):
            bus.writes.append((reg, vals.copy()))
            bus.goal.update(vals)
            if reg == "Goal_Position":
                for j, name in enumerate(JOINTS):
                    if name in vals:
                        eq = vals[name] + sag_ticks[j]
                        diff = eq - bus.position[name]
                        if abs(diff) > stiction_ticks:
                            bus.position[name] = int(round(eq - np.sign(diff) * stiction_ticks))

        bus.sync_write = saggy_write
        arm = bus.arm(self.cfg, self.kin)
        for j, name in enumerate(JOINTS):
            tick = int(round(q_hover[j] / bus.degrees_per_tick + 2050))
            bus.position[name] = tick
            bus.goal[name] = tick - sag_ticks[j]
        actual, _ = arm.motor_snapshot()
        settled_sent = np.array([arm._decode({m: bus.goal[m]})[0] for m in JOINTS])
        arm._last_settled_goal = (settled_sent.copy(), actual[:5].copy())

        m22.locked_green = self.green
        m22.hover_tilt_deg = 15.0
        m22.place_tilt_deg = 0.0
        m22.state = State.TRACK_HOVER
        dt = m22.nominal_dt
        z0 = ctrl.lowest_bottom_z(actual[:5], ctrl.blue_pose(actual[:5]))
        prev_q = actual[:5].copy()
        hover_min_dz = 0.0
        ref_kept_on_descent = False
        for step in range(200):
            t = step * dt
            actual, _ = arm.motor_snapshot()
            q = actual[:5]
            qdot = np.deg2rad(q - prev_q) / dt
            prev_q = q.copy()
            blue_est = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
            g_est = observation(self.green.center_xyz_base_mm, self.green.yaw_deg, t)
            prev_state = m22.state
            prev_ref = None if ctrl._cmd_ref_q is None else ctrl._cmd_ref_q.copy()
            action = m22.step(t, q, qdot, g_est, blue_est, True, "clear", frame_timestamp_s=t, blue_q_deg=q)
            if prev_state == State.TRACK_HOVER and m22.state == State.GUARDED_DESCENT:
                self.assertIsNotNone(prev_ref)
                self.assertIsNotNone(ctrl._cmd_ref_q)
                ref_kept_on_descent = True
            if action.kind == ActionType.STREAM_JOINTS:
                arm.send_stream_goal(action.q_deg, None, self.kin.bounds, actual_pose=actual,
                                     z_dir=None if action.retreat_xy_mm is not None else "hold",
                                     step_guard=runner._carried_guard(self.kin, self.kin.bounds, action),
                                     max_step_deg=action.command.max_step_deg, preserve_gripper_goal=True)
            elif action.kind == ActionType.EXECUTE_RELEASE:
                break
            z_now = ctrl.lowest_bottom_z(arm.motor_snapshot()[0][:5], ctrl.blue_pose(arm.motor_snapshot()[0][:5]))
            if m22.state == State.TRACK_HOVER:
                hover_min_dz = min(hover_min_dz, z_now - z0)
        self.assertTrue(ref_kept_on_descent)
        self.assertGreater(hover_min_dz, -2.0)
        self.assertEqual(m22.state, State.RELEASE_AND_RETREAT)

    def test_m22_retreat_stream_channel_value_error_holds_instead_of_crashing(self):
        """P1-1: RETREAT_HOVER uses z_dir=None and recovers from a quantized retreat-channel ValueError."""
        clock = self._clock()
        ctrl = StackedPBVSController(self.cfg, self.kin)
        m22 = M22StateMachine(self.cfg, self.kin, ctrl)
        m22.locked_green = self.green
        m22.hover_tilt_deg = 15.0
        m22.place_tilt_deg = 0.0
        m22.state = State.RETREAT_HOVER
        blue = ctrl.blue_pose(self.q)
        retreat_action = runner.StateAction(
            ActionType.STREAM_JOINTS, self.q.copy(), floor_z_mm=self.green.top_z_mm + 5.,
            carried=blue, command=SimpleNamespace(max_step_deg=0.6), retreat_xy_mm=blue.xyz_mm[:2].copy())
        done_action = runner.StateAction(ActionType.DONE)

        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        z_dirs = []
        calls = 0

        def stream_goal(*args, **kwargs):
            nonlocal calls
            calls += 1
            z_dirs.append(kwargs.get("z_dir"))
            if calls == 1:
                raise ValueError("No adjacent tick goal satisfies pose and step limits")
            return self.q.copy()

        step_returns = iter((retreat_action, retreat_action, done_action))
        m22.step = lambda *_a, **_kw: next(step_returns)
        m22.retreat_stream_written = Mock(wraps=m22.retreat_stream_written)
        frame = runner._StackFrame(None, clock.now, replace(self.green, timestamp_s=clock.now),
                                   held_cube(self.kin, self.q, ctrl, np.zeros(3), 0., 40., clock.now),
                                   "clear", self.q, None, self.q)
        vision = SimpleNamespace(observe=lambda *_a: replace(frame, stamp=clock.now,
                                                             green=replace(frame.green, timestamp_s=clock.now),
                                                             blue=replace(frame.blue, timestamp_s=clock.now)))
        gemini = SimpleNamespace(fps=30, K=self.cam.K, dist=self.cam.dist, T_base_ext=self.cam.T_base_ext,
                                 roi=self.cam.roi,
                                 get_latest_frame=lambda: (np.zeros((2, 2, 3), np.uint8),
                                                           np.zeros((2, 2), np.float32), clock.now))
        args = runner._arguments(["--m22-only"])
        live = runner._LiveArm(arm, self.kin.bounds, args)
        with (patch.object(runner, "time", clock),
              patch.object(runner, "M22StateMachine", return_value=m22),
              patch.object(runner, "_StackVision", return_value=vision),
              patch.object(arm, "send_stream_goal", side_effect=stream_goal),
              patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose) as hold,
              patch.object(runner, "verify_stacked_cubes_rgbd",
                           return_value=StackVerificationReport(True, 0., 0., 0., 0., 40., 10, 10, 10)),
              redirect_stdout(io.StringIO())):
            self.assertEqual(runner._run_stack(self.cfg, self.kin, live, gemini, None), 0)
        self.assertEqual(z_dirs, [None, None])
        m22.retreat_stream_written.assert_called_once()
        hold.assert_called_once_with(self.kin.bounds, preserve_gripper_goal=True)

    def test_wrist_speed_resume_message_requires_successful_stream_write_without_logging(self):
        for veto in (False, True):
            with self.subTest(veto=veto):
                clock = self._clock()
                arm, gemini, wrist, tracker = Mock(), Mock(), Mock(), Mock()
                arm.motor_snapshot.return_value = np.r_[self.q, 45.], {}
                if veto:
                    arm.send_stream_goal.side_effect = MotionCanceled("write veto")
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments([]),
                                       poll=lambda: False)
                gemini.get_latest_cube.return_value = SimpleNamespace(timestamp_s=clock.now)
                wrist.read_latest.return_value = SimpleNamespace(timestamp_s=clock.now, bgr=None)
                tracker.observe.return_value = SimpleNamespace(timestamp_s=clock.now)
                machine = Mock(state=PickState.IBVS_DESCENT, z_top_mm=self.green.top_z_mm)
                reasons = iter(("speed_spike_hold", "resumed", "ok", None))

                def step(*args):
                    reason = next(reasons)
                    machine.last_speed_review = runner.SpeedReviewResult(reason=reason)
                    if reason == "speed_spike_hold":
                        return PickStateAction(PickAction.HOLD, reason="Confirming wrist speed")
                    if reason is None:
                        return PickStateAction(PickAction.DONE)
                    return PickStateAction(PickAction.STREAM_JOINTS, self.q)

                machine.step.side_effect = step
                with (patch.object(runner, "time", clock), patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(runner, "WristBlueTracker", return_value=tracker),
                      redirect_stdout(io.StringIO()) as output):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                self.assertEqual(output.getvalue().count("Confirming wrist speed"), 1)
                self.assertEqual(output.getvalue().count("Wrist speed resumed"), 0 if veto else 1)
                self.assertEqual(arm.send_stream_goal.call_count, 2)

    def test_m21_assumes_empty_grasp_by_default_and_can_restore_holding_guard(self):
        for verify_holding in (False, True):
            with self.subTest(verify_holding=verify_holding):
                self._check_m21_holding_mode(verify_holding)

    def _check_m21_holding_mode(self, verify_holding):
        cfg = self.cfg
        if verify_holding:
            cfg = {**cfg, "gripper_ticks": {**cfg["gripper_ticks"], "verify_m21_holding": True}}
        clock = self._clock()
        bus = EncoderBus(self.q, gripper_tick=1860)
        bus.load = 0
        arm = bus.arm(cfg, self.kin)
        pose, _ = arm.motor_snapshot()
        action = PickStateAction(PickAction.EXECUTE_GRASP, pose[:5], lift_deg=pose[:5] + [0., -2., 0., 0., 0.])
        machine = Mock(state=PickState.FINAL_GRASP, z_top_mm=self.green.top_z_mm, require_external=True,
                       last_grasp_q_deg=None, last_grasp_yaw_deg=0.0)
        machine.step.side_effect = (action, PickStateAction(PickAction.DONE))
        machine.final_grasp_observation_ok.return_value = True
        wrist, gemini = Mock(), Mock()
        wrist.read_latest.side_effect = TimeoutError()
        gemini.get_latest_cube.side_effect = lambda: replace(self.green, timestamp_s=clock.now)
        records = []
        arm._motion_logger = records.append
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments(["--pick-only"]),
                               poll=lambda: False, holding_ok=Mock(return_value=False), motion_log=records.append)

        def move_side_effect(*_args, label="", check_cancel=None, **_kwargs):
            if label == "M2.1 lift" and check_cancel():
                raise MotionCanceled("Guard canceled smooth motion")

        close = (Mock(return_value=(True, 1816, 65)) if verify_holding
                 else arm.close_gripper_and_verify)
        with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(arm, "move_smooth_to", side_effect=move_side_effect) as move,
              patch.object(arm, "close_gripper_and_verify", wraps=close),
              redirect_stdout(io.StringIO())):
            self.assertIs(runner._run_pick(cfg, self.kin, live, gemini, wrist), machine)
        self.assertTrue(any(call.kwargs.get("label") == "M2.1 lift" for call in move.call_args_list))
        machine.complete_action.assert_called_once()
        args_c, kwargs_c = machine.complete_action.call_args
        if verify_holding:
            live.holding_ok.assert_called_once()
            self.assertIsNone(machine.last_grasp_q_deg)
            self.assertFalse(args_c[2])
            self.assertIn("Lift holding lost", args_c[3])
            self.assertFalse(kwargs_c["interrupted"])
        else:
            live.holding_ok.assert_not_called()
            self.assertTrue(args_c[2])
            grip = next(record for record in records if record["event"] == "pick_grip")
            self.assertEqual((grip["holding_mode"], grip["tick"], grip["load"]),
                             ("assumed", cfg["gripper_ticks"]["close_goal_tick"], 0))
            last_sample = [record for record in records if record["event"] == "grip_sample"][-1]
            self.assertGreaterEqual(last_sample["post_goal_s"], .40)

    def test_pre_grasp_health_refresh_runs_before_observation_deadline_lock(self):
        """P1-2: Nearly-due 0.75 s health check runs before cancel_plunge locks observation_deadline."""
        clock = self._clock(start=10.0)
        bus = EncoderBus(self.q, gripper_tick=self.cfg["gripper_ticks"]["open_tick"])
        arm = bus.arm(self.cfg, self.kin)
        pose, _ = arm.motor_snapshot()
        action = PickStateAction(PickAction.EXECUTE_GRASP, pose[:5])
        machine = Mock(state=PickState.FINAL_GRASP, z_top_mm=self.green.top_z_mm, require_external=True)
        machine.step.side_effect = (action, PickStateAction(PickAction.DONE))
        machine.final_grasp_observation_ok.return_value = True
        wrist, gemini = Mock(), Mock()
        wrist.read_latest.side_effect = TimeoutError()
        gemini.get_latest_cube.side_effect = lambda: SimpleNamespace(timestamp_s=clock.now)
        live = runner._LiveArm(arm, self.kin.bounds, runner._arguments(["--pick-only"]))
        # Simulate health poll being 0.65 s old: without pre-window refresh, it would fire right after cancel_plunge.
        live.last_health = 9.35
        events = []

        def slow_health():
            events.append(("health", round(clock.now, 3)))
            clock.sleep(0.11)

        def close_verify(*_args, check_cancel=None, before_write_cancel=None, **_kwargs):
            events.append(("close_start", round(clock.now, 3)))
            if check_cancel is not None:
                check_cancel()
            clock.sleep(0.05)
            self.assertFalse(before_write_cancel())
            return False, 1796, 10

        with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(arm, "check_servo_health", side_effect=slow_health),
              patch.object(arm, "move_smooth_to", side_effect=lambda *_a, **_kw: clock.sleep(0.08)),
              patch.object(arm, "close_gripper_and_verify", side_effect=close_verify),
              redirect_stdout(io.StringIO())):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
        # Health check must have refreshed BEFORE close_start and NOT fired again inside close_verify.
        close_idx = next(i for i, (ev, _) in enumerate(events) if ev == "close_start")
        self.assertTrue(any(ev == "health" for ev, _ in events[:close_idx]))
        self.assertFalse(any(ev == "health" for ev, _ in events[close_idx:]))

    def test_fk_fixed_jaw_mask_covers_cad_tip_and_vertical_far_descent_remains_visible(self):
        """P1-3: All real CAD fixed_jaw tip points outside cube are masked, and [265,50] 0° descent stays detected."""
        with np.load(self.cfg["geometry"]["clearance_envelope_file"], allow_pickle=False) as asset:
            fixed = asset["fixed_jaw_mm"].astype(float)
        cube_x_max = float(self.kin.tcp_offset_mm[0]) + self.kin.cube_edge_mm / 2.0
        rear, tip = self.kin._fk_tool_groups[:2]
        covered = np.vstack((rear, tip))
        unmasked_fixed = fixed[(fixed[:, 0] > cube_x_max + 1.0) & (fixed[:, 2] >= -19.5)]
        self.assertGreater(len(unmasked_fixed), 100)
        self.assertGreaterEqual(len(tip), len(unmasked_fixed))
        # 全 Z 范围的固定指外侧点均被纳入，消除 Z∈[-22.1, -9.6] 中段遮罩缺口。
        self.assertLess(float(tip[:, 2].min()), -22.0)
        self.assertGreater(float(tip[:, 2].max()), 0.0)
        self.assertGreater(float(tip[:, 0].min()), cube_x_max + 1.0)
        self.assertLess(float(covered[:, 0][covered[:, 2] >= -19.5].min()), 1.0)

        # At [265, 50] vertical 0° descent (clr=10 mm, 18 mm deep grasp), wrist bracket occludes ~70% of perimeter;
        # detect_held_blue_cube_rgbd must keep valid high-IoU fits above min_blue_confidence.
        cfg18 = {**self.cfg, "state_machine": {**self.cfg["state_machine"], "grasp_depth_mm": 18.0}}
        ctrl = StackedPBVSController(cfg18, self.kin)
        m22 = M22StateMachine(cfg18, self.kin, ctrl)
        top = self.cam.table_z + self.cam.edge
        green_far = observation([265., 50., top], 12.)
        q_vert = m22._ik_bottom(np.r_[265., 50., top + 10.], 0., 12., self.home,
                                ctrl.blue_pose(self.home), lowest_z=True)
        blue = held_cube(self.kin, q_vert, ctrl, np.array([.65, -.95, .45]), 1.15, self.cam.edge, 0.)
        rgb, depth, _ = self.cam.render(green_far, blue, kin=self.kin, q=q_vert, stamp=0., noise=True)
        robot = project_fk_exclusion_mask(rgb.shape, self.cam.K, self.cam.dist, self.cam.T_base_ext,
                                          self.kin, q_vert, dilate_px=3)
        est = detect_held_blue_cube_rgbd(
            rgb, depth, self.cam.K, self.cam.dist, self.cam.T_base_ext, self.cam.roi, self.kin, q_vert,
            self.cfg["gemini305"]["blue_hsv"], cube_edge_mm=40., grasp_depth_mm=18.,
            expected_tilt_R=ctrl.model_tilt_rotation(q_vert),
            bottom_offset_tool_mm=ctrl.nominal_bottom_offset_tool_mm,
            ignore_mask=robot, workspace_xy_mm=self.cfg["geometry"]["workspace_xy_mm"],
            erode_px=3, min_z_mm=self.cam.table_z + 3., estimate_tilt=False)
        self.assertIsNotNone(est)
        self.assertGreaterEqual(est.confidence, self.cfg["m22_stack"]["state_machine"]["min_blue_confidence"])
        self.assertLess(np.linalg.norm(est.center_xyz_base_mm[:2] - blue.center_xyz_base_mm[:2]), 1.5)

        # Poor fit with low visibility must still be rejected.
        weak = CubePoseEstimate(blue.center_xyz_base_mm, blue.yaw_deg, 0.65, 2.8, 0.30, 0., 0.25)
        with patch("task2_visual_servoing.perception.cube_model_rgbd.fit_cube_pose_rgbd", return_value=weak):
            self.assertIsNone(detect_held_blue_cube_rgbd(
                rgb, depth, self.cam.K, self.cam.dist, self.cam.T_base_ext, self.cam.roi, self.kin, q_vert,
                self.cfg["gemini305"]["blue_hsv"], ignore_mask=robot))

    def test_post_release_open_gripper_recovery_holds_fresh_pose_with_empty_guard(self):
        """P2-1: Interrupted post-release opening resumes from live post-release pose with extraction_guard."""
        cfg = load_config()
        cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"] = True
        cfg["m22_stack"]["soft_place"]["enabled"] = False
        ctrl = StackedPBVSController(cfg, self.kin)
        m22 = M22StateMachine(cfg, self.kin, ctrl)
        m22.locked_green = m22._anchor = self.green
        m22.hover_tilt_deg, m22.place_tilt_deg = 15., 0.
        q_pre = m22._ik_bottom(np.r_[239., -27., self.green.top_z_mm + 8.], 0., 12., self.home,
                               ctrl.blue_pose(self.home), lowest_z=True)
        action = m22._plan_release(q_pre, self.green, ctrl.blue_pose(q_pre))
        m22.state = State.RELEASE_AND_RETREAT
        m22._issue(action)
        clock = self._clock()
        m22._clear_since, m22._last_hand_stamp, m22._hand_status = .1, .99, "clear"
        bus = EncoderBus(np.clip(q_pre, self.kin.bounds[0] + .09, self.kin.bounds[1] - .09))
        arm = bus.arm(self.cfg, self.kin)
        open_calls = []
        interrupted_once = False
        rebounded_pose = None
        orig_move = arm.move_smooth_to

        def wrapped_move(q_target, gripper, bounds, **kwargs):
            nonlocal interrupted_once, rebounded_pose
            label = kwargs.get("label", "")
            if label == "M2.2 open_gripper":
                open_calls.append((np.asarray(q_target, dtype=float).copy(), kwargs.get("step_guard")))
                if not interrupted_once:
                    interrupted_once = True
                    # Simulate gripper crossing holding_tick_range[1], releasing cube, and arm rebounding upward ~0.8°.
                    bus.position["gripper"] = self.cfg["gripper_ticks"]["holding_tick_range"][1] + 40
                    bus.goal["gripper"] = bus.position["gripper"]
                    kwargs["on_gripper_write"](bus.position["gripper"])
                    bus.position["shoulder_lift"] -= 9
                    bus.goal["shoulder_lift"] = bus.position["shoulder_lift"]
                    rebounded_pose = arm.motor_snapshot()[0][:5].copy()
                    raise MotionCanceled("Hand interrupted after release started")
            return orig_move(q_target, gripper, bounds, **kwargs)

        def observe(stamp, pose):
            blue = None if vision.released else held_cube(self.kin, pose, ctrl, np.zeros(3), 0., 40., stamp)
            return runner._StackFrame(None, stamp, observation(self.green.center_xyz_base_mm, self.green.yaw_deg, stamp),
                                      blue, "clear", pose, None, pose)

        vision = SimpleNamespace(released=False, observe=observe)
        live = runner._LiveArm(arm, self.kin.bounds, argparse.Namespace(show=False))
        with (patch.object(arm, "move_smooth_to", side_effect=wrapped_move),
              patch.object(runner, "time", clock), patch.object(servo_module, "time", clock)):
            runner._execute_stack_move(live, m22, vision, action)

        self.assertEqual(m22.state, State.DONE)
        self.assertEqual(len(open_calls), 2)
        first_q, first_guard = open_calls[0]
        second_q, second_guard = open_calls[1]
        # Recovery must target the fresh rebounded pose rather than driving back down to pre-release first_q.
        self.assertGreater(np.max(np.abs(rebounded_pose - first_q)), 0.5)
        np.testing.assert_allclose(second_q, rebounded_pose, atol=1e-6)
        self.assertIsNot(second_guard, first_guard)

    def test_exception_chain_preserves_root_cause_when_cleanup_freeze_fails(self):
        """P2-2: Secondary cleanup freeze failure must preserve original __context__/__cause__ in main and motion log."""
        root = RuntimeError("shoulder_lift temperature 57°C exceeds limit")
        root.add_note("Inspect servo cooling.")
        try:
            try:
                raise root
            except RuntimeError:
                raise RuntimeError("Hold Goal_Position bus communication failed: port closed")
        except RuntimeError as chained:
            stderr = io.StringIO()
            with patch.object(runner, "_dry_run", side_effect=chained), redirect_stderr(stderr):
                code = runner.main(["--dry-run"])
            self.assertEqual(code, 1)
            output = stderr.getvalue()
            self.assertIn("Hold Goal_Position bus communication failed: port closed", output)
            self.assertIn("prior error: shoulder_lift temperature 57°C exceeds limit", output)
            self.assertIn("Inspect servo cooling.", output)

            with tempfile.TemporaryDirectory() as tmp:
                log_path = Path(tmp) / "motion.jsonl"
                try:
                    with runner._MotionLog(log_path):
                        raise chained
                except RuntimeError:
                    pass
                record = json.loads(log_path.read_text(encoding="utf-8").strip())
                self.assertEqual(record["event"], "error")
                self.assertIn("shoulder_lift temperature 57°C exceeds limit", record["message"])


if __name__ == "__main__":
    unittest.main()
