"""M2.1 末段 FK 自遮挡盲区下探守卫与防死循环中断上限回归。"""

from dataclasses import replace
import io
from contextlib import redirect_stdout
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.control.m21_state_machine import ActionType as PickAction, State as PickState, StateAction
from task2_visual_servoing.core import servo_bus
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.perception.gemini305_rgbd import ExternalCubeEstimate, build_workspace_roi_mask
from task2_visual_servoing.scripts import run_task2_pick_stack as runner
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus


class PlungeBlindGuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cam = cls.cfg["gemini305"]
        cal = cam["calibration"]
        model = cam["offline_camera_models"]["848x530"]
        cls.K = np.asarray(model["K"], dtype=float)
        cls.dist = np.asarray(model["dist"], dtype=float)
        cls.T_base_ext = np.asarray(cal["T_base_ext"], dtype=float)
        cls.roi = build_workspace_roi_mask((530, 848), cls.K, cls.dist, cls.T_base_ext,
                                           cal["workspace_xy_mm"], (cal["table_z_mm"], cam["roi_top_mm"]))
        cls.table_z = -1.221478
        cls.q_pregrasp = np.array([-34.6813187, 24.1318681, -19.8681319, 70.3736264, -111.8681319])
        cls.cube_xyz = np.array([316.315, 139.645, cls.table_z + 40.0])
        cls.yaw_deg = 4.09

    def _clock(self):
        state = SimpleNamespace(now=10.0)
        state.monotonic = lambda: state.now
        state.sleep = lambda dt: setattr(state, "now", state.now + max(0.0, float(dt)))
        return state

    def _setup_stack_plunge(self, clock, *, use_default=False):
        bus = EncoderBus(self.q_pregrasp, gripper_tick=self.cfg["gripper_ticks"]["open_tick"])
        arm = bus.arm(self.cfg, self.kin)
        machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, None, self.table_z)
        if not use_default:
            machine.check_plunge_shift = True
        machine.state = PickState.FINAL_GRASP
        tcp = self.kin.forward_tcp(self.q_pregrasp)[:3, 3]
        final_z = machine.z_top_mm - machine.cfg["grasp_depth_mm"]
        machine._descent_external = self.cube_xyz.copy()
        path = machine._plan_plunge(tcp, final_z, self.q_pregrasp, self.yaw_deg)
        self.assertEqual(machine.last_grasp_tilt_deg, 10.0)
        machine._plunge_xy = tcp[:2].copy()
        action = StateAction(PickAction.EXECUTE_GRASP, path[-1], machine._lift_path[-1],
                             fine=True, via_deg=path[:-1], lift_via_deg=machine._lift_path[:-1],
                             target_xy_mm=machine._plunge_xy.copy())
        machine.step = Mock(side_effect=(action, StateAction(PickAction.DONE)))
        machine.complete_action = Mock()
        gemini = SimpleNamespace(
            K=self.K, dist=self.dist, T_base_ext=self.T_base_ext, roi=self.roi, width=848,
            get_latest_cube=None, has_fresh_detection_frame=lambda _t: True,
        )
        wrist = Mock()
        wrist.read_latest.side_effect = TimeoutError()
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments([]),
                               poll=lambda: False, holding_ok=lambda *_a: True,
                               pick_table_z_mm=self.table_z, motion_log=None)
        return clock, bus, arm, machine, action, gemini, wrist, live

    def test_static_plunge_waits_for_delayed_frame_without_cube_or_cancels_before_motion(self):
        for delay in (.034, None):
            with self.subTest(delay=delay):
                clock = self._clock()
                _, bus, arm, machine, _, gemini, wrist, live = self._setup_stack_plunge(clock, use_default=True)
                rows = []
                live.motion_log = rows.append
                live.poll = Mock(return_value=False)
                gemini.get_latest_cube = lambda: None
                start = clock.now

                def detection():
                    if delay is None or clock.now - start < delay:
                        return None
                    return clock.now

                gemini.get_capture_timestamp_s = detection
                with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(arm, "move_smooth_to", wraps=arm.move_smooth_to) as move,
                      patch.object(arm, "close_gripper_and_verify", return_value=(False, 1792, 0)) as close,
                      redirect_stdout(io.StringIO())):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                wait, = [row for row in rows if row["event"] == "pick_plunge_frame_wait"]
                self.assertEqual(wait["ok"], delay is not None)
                self.assertAlmostEqual(wait["wait_s"], .18 if delay is None else .04)
                self.assertGreater(live.poll.call_count, 4)
                if delay is None:
                    move.assert_not_called()
                    close.assert_not_called()
                    self.assertFalse(bus.writes)
                    self.assertIn("frame timeout", machine.complete_action.call_args.args[3])
                    self.assertTrue(machine.complete_action.call_args.kwargs["interrupted"])
                else:
                    move.assert_called_once()
                    close.assert_called_once()

    def test_plunge_wait_rejects_future_or_nearly_expired_frames_and_polls_for_stop(self):
        clock = self._clock()
        gemini = Mock()
        gemini.get_capture_timestamp_s.side_effect = [clock.now + .1, clock.now - .165, clock.now]
        with patch.object(runner, "time", clock):
            self.assertTrue(runner._wait_for_plunge_frame(gemini, .25, lambda: None))
            self.assertEqual(gemini.get_capture_timestamp_s.call_count, 3)
            with self.assertRaises(KeyboardInterrupt):
                runner._wait_for_plunge_frame(gemini, .25, Mock(side_effect=KeyboardInterrupt))

    def test_frame_wait_does_not_extend_first_write_deadline(self):
        clock = self._clock()
        _, bus, arm, machine, _, gemini, wrist, live = self._setup_stack_plunge(clock, use_default=True)
        gemini.get_latest_cube = lambda: None
        gemini.get_capture_timestamp_s = lambda: clock.now - .16

        def delayed_write(*args, check_cancel, before_write_cancel, **kwargs):
            self.assertFalse(check_cancel())
            clock.sleep(.1)
            # 即使缓存又有新帧，也不能延长本次已核对观测的写入期限。
            self.assertTrue(before_write_cancel())
            raise servo_bus.MotionCanceled("write veto")

        with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(arm, "move_smooth_to", side_effect=delayed_write) as move,
              patch.object(arm, "close_gripper_and_verify") as close,
              redirect_stdout(io.StringIO())):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
        move.assert_called_once()
        close.assert_not_called()
        self.assertFalse(bus.writes)
        self.assertIn("deadline expired", machine.complete_action.call_args.args[3])

    def test_static_plunge_ignores_cube_but_keeps_frame_corridor_and_closure_checks(self):
        for fault in ("missing", "shifted", "stale", "disconnect", "xy", "z"):
            with self.subTest(fault=fault):
                clock = self._clock()
                _, bus, arm, machine, action, gemini, wrist, live = self._setup_stack_plunge(clock, use_default=True)
                self.assertFalse(machine.check_plunge_shift)
                shifted = ExternalCubeEstimate(self.cube_xyz + [12., 0., 0.], self.cube_xyz[2],
                                               2100, None, .85, (429, 336, 46, 58), yaw_deg=self.yaw_deg)
                gemini.get_latest_cube = lambda: None

                def detection():
                    image = SimpleNamespace(timestamp_s=clock.now - (.3 if fault == "stale" else 0.))
                    cube = replace(shifted, timestamp_s=clock.now) if fault == "shifted" else None
                    return cube, image

                gemini.get_latest_detection = detection
                gemini.has_fresh_detection_frame = lambda _t: False
                gemini.get_capture_timestamp_s = lambda: detection()[1].timestamp_s
                if fault == "disconnect":
                    # 起步和本拍检查都有帧，实际写入前才断流。
                    gemini.get_capture_timestamp_s = Mock(side_effect=[clock.now, clock.now, None])
                if fault in ("missing", "shifted"):
                    rows = []
                    live.motion_log = rows.append
                    live.gemini_frames = Mock()
                    if fault == "missing":
                        gemini.get_latest_detection = lambda: (None, None)

                def closure(*args, before_write_cancel, **kwargs):
                    self.assertFalse(before_write_cancel())
                    if fault in ("xy", "z"):
                        bus.position["shoulder_pan" if fault == "xy" else "shoulder_lift"] += 24
                        before_write_cancel()
                        self.fail("closure should have stopped on measured drift")
                    return False, 1792, 0

                with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(arm, "close_gripper_and_verify", side_effect=closure) as close,
                      redirect_stdout(io.StringIO())):
                    if fault in ("xy", "z"):
                        with self.assertRaisesRegex(servo_bus.PlungeSafetyStop, fault.upper()):
                            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                        machine.complete_action.assert_not_called()
                        continue
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                if fault in ("missing", "shifted"):
                    guards = [row for row in rows if row["event"] == "pick_plunge_guard"]
                    self.assertTrue(guards)
                    self.assertTrue(all(g["ok"] and g["gemini_capture_s"] is not None for g in guards))
                    if fault == "missing":
                        self.assertTrue(all(g["gemini_frame_s"] is None for g in guards))
                self.assertEqual(close.called, fault not in ("stale", "disconnect"))
                self.assertEqual(machine.complete_action.call_args.kwargs.get("interrupted", False),
                                 fault not in ("missing", "shifted"))

    def test_fixed_finger_clearance_stops_on_observed_pose_and_vetoes_bad_ticks(self):
        clock = self._clock()
        _, _, arm, machine, action, gemini, wrist, live = self._setup_stack_plunge(clock, use_default=True)
        gemini.get_latest_cube = lambda: None
        gemini.get_capture_timestamp_s = lambda: clock.now
        # 19:12 的预抓读位和第 27 步读位，只复核张爪几何，不向仿真臂写入。
        q = np.array([-35.82418, 24.04396, -17.49451, 69.23077, -49.53846])
        low = np.array([-35.82, 30.64, -18.20, 66.42, -48.48])
        jaw_nom = self.kin.jaw_target(q, np.array([322.354, 148.325, 38.892]), 70.505)
        # 精修运动学后原样本 low 姿态固定指净空由负转正；沿固定指法向偏置 +1.5 mm 复现指尖刺入方块侧面的拦截场景。
        top_shifted = np.array([322.354, 148.325, 38.892])
        top_shifted[:2] += 1.5 * jaw_nom.fixed_normal_xy
        jaw = self.kin.jaw_target(q, top_shifted, 70.505)
        machine.step.side_effect = [replace(action, jaw_target=jaw, jaw_offset_mm=3.06)]
        rows = []
        live.motion_log = rows.append

        def inspect_step(*args, step_guard, plunge_follow_xy_path, **kwargs):
            self.assertTrue(plunge_follow_xy_path)
            step_guard(q, q)
            with self.assertRaisesRegex(ValueError, "intersects cube"):
                step_guard(q, low)
            step_guard(low, q)

        with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(arm, "move_smooth_to", side_effect=inspect_step),
              patch.object(arm, "close_gripper_and_verify") as close,
              redirect_stdout(io.StringIO())):
            with self.assertRaisesRegex(servo_bus.PlungeSafetyStop, "finger clearance"):
                runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
        close.assert_not_called()
        machine.complete_action.assert_not_called()
        self.assertEqual(sum(e["event"] == "pick_plunge_stop" for e in rows), 1)

    def test_measured_plunge_excursion_stops_once_without_retreat_or_rewriting_sag(self):
        clock = self._clock()
        _, bus, arm, machine, _, gemini, wrist, live = self._setup_stack_plunge(clock, use_default=True)
        gemini.get_latest_cube = lambda: None
        gemini.get_capture_timestamp_s = lambda: clock.now
        rows = []
        live.motion_log = rows.append
        arm._motion_logger = rows.append
        write = bus.sync_write

        def slip_after_goal(register, values, **kwargs):
            write(register, values, **kwargs)
            if register == "Goal_Position" and not arm._brake_applied:
                bus.position["shoulder_pan"] += 15

        with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(bus, "sync_write", side_effect=slip_after_goal),
              patch.object(arm, "close_gripper_and_verify") as close,
              redirect_stdout(io.StringIO())):
            with self.assertRaisesRegex(servo_bus.PlungeSafetyStop, "XY"):
                runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
            self.assertTrue(arm.freeze_confirmed)
            # 模拟冻结后继续下沉。退出清理不能用新姿态覆盖已回读的冻结目标。
            bus.position["shoulder_lift"] += 8
            runner._LiveArm(arm, live.bounds, live.args).cleanup()
        close.assert_not_called()
        machine.complete_action.assert_not_called()
        self.assertEqual(machine.step.call_count, 1)
        self.assertEqual([r["confirmed"] for r in rows if r["event"] == "freeze"], [True])
        self.assertEqual(sum(r["event"] == "pick_plunge_stop" for r in rows), 1)
        self.assertEqual(sum(reg == "Goal_Position" for reg, _ in bus.writes), 2)
        self.assertNotEqual(bus.goal["shoulder_lift"], bus.position["shoulder_lift"])

    def test_lift_uses_verified_post_close_pose_but_never_rebases_outside_the_corridor(self):
        for axis, ticks in (("elbow_flex", 2), ("shoulder_pan", 24), ("shoulder_lift", 24)):
            with self.subTest(axis=axis):
                clock = self._clock()
                _, bus, arm, machine, action, gemini, wrist, live = self._setup_stack_plunge(clock, use_default=True)
                gemini.get_latest_cube = lambda: None
                gemini.get_capture_timestamp_s = lambda: clock.now
                log, moves = [], []
                live.motion_log = log.append

                def move(goal, opening, bounds, *, label, **kwargs):
                    moves.append(label)
                    if label == "M2.1 plunge":
                        # 模拟真实量化器：不写入超出 bounds 的越界 tick（如 90.0° 上取整为 90.022°）。
                        landed = np.clip(action.q_deg, live.bounds[0] + bus.degrees_per_tick,
                                         live.bounds[1] - bus.degrees_per_tick)
                        bus.position.update(EncoderBus(landed).position)
                    else:
                        self.assertTrue(kwargs["preserve_gripper_goal"])
                        q = arm.motor_snapshot()[0][:5]
                        np.testing.assert_array_equal(machine.last_grasp_q_deg, q)
                        kwargs["step_guard"](q, q)

                def close(*args, **kwargs):
                    bus.position[axis] += ticks
                    return True, 1818, 65

                with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(arm, "move_smooth_to", side_effect=move),
                      patch.object(arm, "close_gripper_and_verify", side_effect=close),
                      redirect_stdout(io.StringIO())):
                    if ticks == 2:
                        runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                        self.assertEqual(moves, ["M2.1 plunge", "M2.1 lift"])
                    else:
                        with self.assertRaisesRegex(RuntimeError, "drift after closure"):
                            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                        self.assertEqual(moves, ["M2.1 plunge"])
                        self.assertIsNone(machine.last_grasp_q_deg)
                        machine.complete_action.assert_not_called()
                grip, = [r for r in log if r["event"] == "pick_grip"]
                drift = np.subtract(grip["post_close_deg"], grip["pre_close_deg"])
                self.assertAlmostEqual(np.max(abs(drift)), ticks * bus.degrees_per_tick)

    def test_upright_stack_plunge_passes_fk_self_occlusion_when_stream_is_fresh(self):
        clock = self._clock()
        _, bus, arm, machine, action, gemini, wrist, live = self._setup_stack_plunge(clock)
        base_cube = ExternalCubeEstimate(self.cube_xyz, self.cube_xyz[2], 2100, None, 0.85,
                                         (429, 336, 46, 58), yaw_deg=self.yaw_deg, shift_margin_mm=1.45)

        def latest_cube():
            pose = arm.motor_snapshot()[0][:5]
            if machine.is_plunge_self_occluded(pose):
                return None
            return replace(base_cube, timestamp_s=clock.now)

        gemini.get_latest_cube = latest_cube
        with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(arm, "close_gripper_and_verify", return_value=(False, 1792, 0)) as close_call,
              redirect_stdout(io.StringIO())):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
        close_call.assert_called_once()
        machine.complete_action.assert_called_once_with(clock.now, action, False)

    def test_fresh_occluded_frames_do_not_extend_last_visible_deadline(self):
        for elapsed, allowed in ((3.425, True), (4., True), (4.001, False)):
            with self.subTest(elapsed=elapsed):
                clock = self._clock()
                _, _, arm, machine, _, gemini, wrist, live = self._setup_stack_plunge(clock)
                visible = ExternalCubeEstimate(self.cube_xyz, self.cube_xyz[2], 2100, None,
                                               0.85, (429, 336, 46, 58), timestamp_s=clock.now, yaw_deg=self.yaw_deg,
                                               shift_margin_mm=1.45)
                gemini.get_latest_cube = lambda: visible

                def plunge(*args, check_cancel, before_write_cancel, **kwargs):
                    self.assertFalse(check_cancel())
                    gemini.get_latest_cube = lambda: None
                    machine.is_plunge_self_occluded = lambda _q: True
                    clock.sleep(2.)
                    self.assertFalse(check_cancel())
                    self.assertFalse(before_write_cancel())
                    clock.sleep(elapsed - 2.)
                    self.assertEqual(check_cancel(), not allowed)
                    if not allowed:
                        raise servo_bus.MotionCanceled("expired")
                    self.assertFalse(before_write_cancel())

                with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(arm, "move_smooth_to", side_effect=plunge),
                      patch.object(arm, "close_gripper_and_verify", return_value=(False, 1792, 0)) as close,
                      redirect_stdout(io.StringIO())):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                self.assertEqual(close.called, allowed)

    def test_self_occlusion_still_cancels_on_initial_missing_dead_stream_or_shifted_cube(self):
        for fault_mode in ("missing_at_start", "dead_stream_in_blind_zone", "shifted_in_blind_zone"):
            with self.subTest(fault_mode=fault_mode):
                clock = self._clock()
                _, _, arm, machine, action, gemini, wrist, live = self._setup_stack_plunge(clock)
                base_cube = ExternalCubeEstimate(self.cube_xyz, self.cube_xyz[2], 2100, None, 0.85,
                                                 (429, 336, 46, 58), yaw_deg=self.yaw_deg, shift_margin_mm=1.45)

                def latest_cube():
                    if fault_mode == "missing_at_start":
                        return None
                    pose = arm.motor_snapshot()[0][:5]
                    if machine.is_plunge_self_occluded(pose):
                        if fault_mode == "shifted_in_blind_zone":
                            return replace(base_cube, center_xyz_base_mm=self.cube_xyz + [9.0, 0.0, 0.0],
                                           timestamp_s=clock.now)
                        return None
                    return replace(base_cube, timestamp_s=clock.now)

                gemini.get_latest_cube = latest_cube
                if fault_mode == "dead_stream_in_blind_zone":
                    gemini.has_fresh_detection_frame = lambda _t: False
                with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(arm, "close_gripper_and_verify") as close_call,
                      redirect_stdout(io.StringIO())):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                close_call.assert_not_called()
                machine.complete_action.assert_called_once()
                self.assertFalse(machine.complete_action.call_args.args[2])
                self.assertTrue(machine.complete_action.call_args.kwargs["interrupted"])

    def test_repeated_plunge_guard_cancellations_abort_instead_of_infinite_bobbing(self):
        machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, None, self.table_z)
        action = StateAction(PickAction.EXECUTE_GRASP, self.q_pregrasp)
        for attempt in range(1, machine.max_plunge_interrupts + 1):
            machine.state = PickState.FINAL_GRASP
            machine._issue(action)
            machine.complete_action(float(attempt), action, False, "Gemini target missing at plunge check",
                                    interrupted=True)
            if attempt < machine.max_plunge_interrupts:
                self.assertEqual(machine.state, PickState.IBVS_TRACK)
            else:
                self.assertEqual(machine.state, PickState.ABORTED)
                self.assertIn("interrupted 3 times", machine._abort_reason)

    def test_out_of_roi_target_is_never_classified_as_robot_self_occlusion(self):
        from functools import partial
        from task2_visual_servoing.perception.cube_model_rgbd import pick_target_self_occluded

        machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, None, self.table_z)
        machine.state = PickState.FINAL_GRASP
        machine.last_grasp_yaw_deg = self.yaw_deg
        machine.target_self_occluded = partial(
            pick_target_self_occluded, kin=self.kin, K=self.K, dist=self.dist,
            T=self.T_base_ext, roi=self.roi, edge_mm=40.0, dilate_px=4)
        # ROI 外的坐标虽不可见，但并非由机器人自身 FK 包络遮挡，绝不能放行盲区下探。
        machine._descent_external = np.array([600.0, 400.0, self.cube_xyz[2]])
        self.assertFalse(machine.is_plunge_self_occluded(self.q_pregrasp))


if __name__ == "__main__":
    unittest.main()
