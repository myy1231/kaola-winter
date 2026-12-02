"""用实际样例图和模拟关节反馈验证抓放流程，无串口依赖。"""

import json
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

from kaola_arm.wrist import camera_at
from kaola_arm.geometry import joint_bounds, load_camera
from kaola_arm.follower import execute, move, read_joint_bounds, send_pose, start_position_control
from kaola_arm.perception import camera_session, capture, capture_scene, detect
from kaola_arm.planning import MOTORS, Step, make_plan

ROOT = Path(__file__).resolve().parents[1]


class SimFollower:
    """用 30% 开度模拟夹爪碰到蓝块，移除物块可验证空夹分支。"""

    def __init__(self, object_present=True):
        self.state = np.array([0., 0., 0., 0., 0., 70.])
        self.object_present = object_present
        self.bus = Mock()
        self.bus.motors = {
            name: SimpleNamespace(id=i, model="sts3215", norm_mode=SimpleNamespace(value="degrees"))
            for i, name in enumerate(MOTORS, 1)
        }
        self.bus.model_resolution_table = {"sts3215": 4096}
        self.bus.calibration = {
            name: SimpleNamespace(id=motor.id, range_min=0, range_max=4095, homing_offset=300)
            for name, motor in self.bus.motors.items()
        }
        self.bus.read_calibration.return_value = dict(self.bus.calibration)
        self.bus._normalize.side_effect = self.decode_ticks
        self.bus._unnormalize.side_effect = self.encode_ticks
        self.bus.sync_read.side_effect = self.read_ticks
        self.bus.sync_write.side_effect = self.write_goals

    def read_ticks(self, register, **kwargs):
        observed = self.get_observation()
        ticks = self.encode_ticks({motor.id: observed[f"{name}.pos"] for name, motor in self.bus.motors.items()})
        return {name: ticks[motor.id] for name, motor in self.bus.motors.items()}

    def encode_ticks(self, positions):
        ticks = {}
        for motor_id, pos in positions.items():
            limits = self.bus.calibration[MOTORS[motor_id - 1]]
            if motor_id == 6:
                ticks[motor_id] = int(pos / 100 * (limits.range_max - limits.range_min) + limits.range_min)
            else:
                ticks[motor_id] = int(pos * 4095 / 360 + (limits.range_min + limits.range_max) / 2)
        return ticks

    def decode_ticks(self, ticks):
        positions = {}
        for motor_id, tick in ticks.items():
            limits = self.bus.calibration[MOTORS[motor_id - 1]]
            if motor_id == 6:
                positions[motor_id] = (tick - limits.range_min) / (limits.range_max - limits.range_min) * 100
            else:
                positions[motor_id] = (tick - (limits.range_min + limits.range_max) / 2) * 360 / 4095
        return positions

    def write_goals(self, register, goals, **kwargs):
        decoded = self.decode_ticks({self.bus.motors[name].id: tick for name, tick in goals.items()})
        self.state = np.array([decoded.get(i, pos) for i, pos in enumerate(self.state, 1)])
        if self.object_present:
            self.state[-1] = max(30, self.state[-1])

    def get_observation(self):
        return {f"{m}.pos": v for m, v in zip(MOTORS, self.state)}


class PickPlaceTest(unittest.TestCase):
    def setUp(self):
        path = ROOT / "tests/data/geometry_demo.json"
        self.cfg = json.loads(path.read_text())
        load_camera(self.cfg, path)
        self.cfg["geometry"]["camera"] = camera_at(self.cfg,self.cfg["home_deg"])
        self.frame = cv2.imread(str(ROOT / "samples/demo.png"))
        self.centers = detect(self.frame)

    def plan(self):
        return make_plan(self.cfg, self.centers, self.frame.shape[1::-1])

    def test_reject_bad_geometry_or_limits(self):
        for key, value in [("image_size", [320, 240]), ("joint_max_deg", [1]*5)]:
            with self.subTest(key=key), patch.dict(self.cfg, {key: value}), self.assertRaises(ValueError):
                self.plan()
    def test_camera_and_ambiguity(self):
        ambiguous = self.frame.copy()
        cv2.rectangle(ambiguous, (20, 20), (80, 85), (255, 0, 0), -1)
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            detect(ambiguous)
        cam = Mock()
        cam.read.side_effect = [(True, f) for f in [self.frame]*4 + [ambiguous] + [self.frame]*5]
        with patch("kaola_arm.perception.cv2.VideoCapture", return_value=cam):
            centers, size = capture(dict(self.cfg, camera="/dev/demo"))
        np.testing.assert_allclose(centers["blue"], self.centers["blue"])
        self.assertEqual(size, [640, 480])
        self.assertEqual(cam.read.call_count, 10)
        cam.release.assert_called_once()

    @patch("kaola_arm.follower.verify_live")
    @patch("kaola_arm.feedback.stable_measurement")
    @patch("kaola_arm.follower.time")
    def test_move_and_empty_grasp(self, clock, measurement, verify):
        clock.monotonic.side_effect = (i * 0.05 for i in range(10000))
        steps = self.plan()
        robot = SimFollower()
        def aligned(color):
            uv = np.array(self.centers[color])
            return uv, self.frame
        measurement.side_effect = [aligned("blue"), aligned("red"), aligned("blue")]
        execute(robot, steps, self.cfg, self.centers, None, observation_joints=self.cfg["home_deg"])
        verify.assert_called_once()
        np.testing.assert_allclose(robot.state, [0, 0, 0, 0, 0, 70], atol=0.1)
        self.assertEqual(robot.bus.disable_torque.call_count, 2)
        self.assertTrue(all("gripper" in call.args[1] for call in robot.bus.sync_write.call_args_list))
        empty = SimFollower(object_present=False)
        with self.assertRaisesRegex(RuntimeError, "闭爪"):
            execute(empty, steps, self.cfg, self.centers, None, observation_joints=self.cfg["home_deg"])
        np.testing.assert_allclose(empty.state[:5], steps[3].joints, atol=0.1)
        empty.bus.disable_torque.assert_called_once()  # 仅配置期间在有支撑的起点卸力。
        register, held = empty.bus.sync_write.call_args.args
        self.assertEqual(register, "Goal_Position")
        self.assertEqual(list(held), list(MOTORS[:5]))
        np.testing.assert_allclose(list(empty.decode_ticks(dict(enumerate(held.values(), 1))).values()),
                                   steps[3].joints, atol=0.1)

    def test_register_write_order_and_failure(self):
        robot = SimFollower()
        start_position_control(robot, self.cfg["home_deg"], self.cfg)
        calls = robot.bus.method_calls
        writes = [call.args[0] for call in calls if call[0] == "write"]
        self.assertEqual(writes[-6:], ["Goal_Position"]*6)
        self.assertEqual([call[0] for call in calls if call[0] in ("disable_torque", "configure_motors", "write")][0],
                         "disable_torque")
        self.assertEqual(calls[-1][0], "enable_torque")
        robot.bus.configure_motors.assert_called_once_with(maximum_acceleration=20, acceleration=20)
        robot.bus.reset_mock()
        robot.bus.write.side_effect = OSError("总线写失败")
        with self.assertRaises(OSError):
            start_position_control(robot, self.cfg["home_deg"], self.cfg)
        robot.bus.enable_torque.assert_not_called()

    def test_register_initialization_rejects_raw_gripper_position_outside_eeprom(self):
        robot = SimFollower()
        valid_ticks = robot.read_ticks("Present_Position")
        invalid_ticks = dict(valid_ticks, gripper=4096)
        robot.bus.sync_read.side_effect = [valid_ticks, invalid_ticks]
        with self.assertRaisesRegex(ValueError, "gripper.*EEPROM"):
            start_position_control(robot, self.cfg["home_deg"], self.cfg)
        self.assertFalse(any(call.args[0] == "Goal_Position" for call in robot.bus.write.call_args_list))
        robot.bus.enable_torque.assert_not_called()

    @patch("kaola_arm.follower.time.sleep")
    def test_previous_command_is_tracking_reference(self, sleep):
        robot = SimFollower()
        original = robot.get_observation
        target = Step("运动", np.array([12.,0,0,0,0]), 70.)
        def lag():
            obs = original()
            pos = obs["shoulder_pan.pos"]
            if pos < 12:
                obs["shoulder_pan.pos"] = max(0, pos-7.9)
            return obs
        robot.get_observation = lag
        move(robot, target, self.cfg, False)
        self.assertAlmostEqual(robot.state[0], 12, delta=0.1)

    def test_eeprom_travel_is_in_driver_degrees_and_enforced(self):
        robot = SimFollower()
        calibration = SimpleNamespace(id=1, range_min=1200, range_max=2000, homing_offset=300)
        robot.bus.calibration["shoulder_pan"] = calibration
        robot.bus.read_calibration.return_value["shoulder_pan"] = calibration
        low, high = read_joint_bounds(robot)
        np.testing.assert_allclose([low[0], high[0]], np.array([-400, 400]) * 360 / 4095)
        with self.assertRaises(ValueError):
            move(robot, Step("超出实测限位", np.array([40., 0, 0, 0, 0]), 70), self.cfg, False)
        robot.bus.sync_write.assert_not_called()
        robot.bus.read_calibration.return_value["shoulder_pan"] = SimpleNamespace(
            id=1, range_min=1200, range_max=2001, homing_offset=300,
        )
        with self.assertRaisesRegex(ValueError, "EEPROM"):
            read_joint_bounds(robot)

    def test_guard_rejects_invalid_opening_and_relative_jump(self):
        robot = SimFollower()
        bounds = joint_bounds(self.cfg, read_joint_bounds(robot))
        with self.assertRaisesRegex(ValueError, "夹爪开度"):
            send_pose(robot, [0, 0, 0, 0, 0, 101], bounds)
        with self.assertRaisesRegex(RuntimeError, "相差超过"):
            send_pose(robot, [10, 0, 0, 0, 0, 70], bounds)
        robot.bus.sync_write.assert_not_called()

    def test_goal_is_encoded_on_the_inside_of_a_soft_limit(self):
        robot = SimFollower()
        low, high = joint_bounds(self.cfg, read_joint_bounds(robot))
        low[0] = -0.04  # Driver truncation of this endpoint would encode -0.044°.
        sent = send_pose(robot, [-0.04, 0, 0, 0, 0, 70], (low, high), actual=robot.state)
        self.assertGreaterEqual(sent[0], low[0])
        self.assertEqual(robot.bus.sync_write.call_args.args[1]["shoulder_pan"], 2048)
        self.assertIs(robot.bus.sync_write.call_args.kwargs["normalize"], False)

    @patch("kaola_arm.follower.time.sleep")
    def test_settling_aborts_on_tracking_error_or_dropped_block(self, sleep):
        for failure, delta in (("跟随误差", [9, 0, 0, 0, 0, 0]), ("持物开度异常", [0, 0, 0, 0, 0, -20])):
            with self.subTest(failure=failure):
                robot = SimFollower()
                robot.state[-1] = 30
                initial = robot.get_observation()
                interrupted = dict(zip(initial, robot.state + delta))
                robot.get_observation = Mock(side_effect=[initial, initial, interrupted])
                with self.assertRaisesRegex(RuntimeError, failure):
                    move(robot, Step("持物", np.zeros(5), 10, True), self.cfg, True)
                self.assertEqual(sleep.call_count, 1)
                sleep.reset_mock()

    @patch("kaola_arm.perception.cv2.VideoCapture")
    def test_shared_camera_and_single_target(self, open_camera):
        cam = open_camera.return_value
        cam.get.return_value = 1
        frame = self.frame.copy()
        frame[:,320:] = 0
        cam.read.return_value = (True, frame)
        cfg = dict(self.cfg, camera="/dev/demo")
        with camera_session(cfg) as stream:
            for _ in range(2):
                centers, _ = capture_scene(cfg, stream, ("blue",))
                self.assertEqual(list(centers), ["blue"])
        open_camera.assert_called_once()
        cam.release.assert_called_once()
        self.assertEqual(cam.grab.call_count, 7)

    def test_color_filters_and_gap(self):
        frame = self.frame.copy()
        frame[195:225,459:461] = 180
        cv2.rectangle(frame, (20,20), (80,85), (255,0,0), -1)
        frame[5:130,5:100] = (255,0,0)
        for vision in ({"blue":{"roi":[70,90,320,480]}}, {"blue":{"max_area_fraction":.03}}):
            centers = detect(frame, vision)
            np.testing.assert_allclose(centers["blue"], self.centers["blue"])
            np.testing.assert_allclose(centers["red"], self.centers["red"])
        with self.assertRaisesRegex(ValueError, "blue"):
            detect(frame, {"blue":{"hsv":[[[40,100,50],[50,255,255]]]}})

    @patch("kaola_arm.follower.verify_live")
    @patch("kaola_arm.follower.align")
    @patch("kaola_arm.follower.time")
    def test_open_loop_without_feedback_calibration(self, clock, align, verify):
        clock.monotonic.side_effect = (i * 0.05 for i in range(10000))
        self.cfg.pop("visual_feedback")
        execute(SimFollower(), self.plan(), self.cfg, self.centers, None, observation_joints=self.cfg["home_deg"], feedback=False)
        align.assert_not_called()
        verify.assert_not_called()

    @patch("kaola_arm.follower.move", side_effect=KeyboardInterrupt)
    def test_keyboard_interrupt_preserves_gripper_command(self, interrupted):
        robot = SimFollower()
        with self.assertRaises(KeyboardInterrupt):
            execute(robot, self.plan(), self.cfg, self.centers, None, observation_joints=self.cfg["home_deg"])
        robot.bus.disable_torque.assert_called_once()
        self.assertNotIn("gripper", robot.bus.sync_write.call_args.args[1])

    def test_wrong_start(self):
        robot = SimFollower()
        robot.state[0] = 20
        with self.assertRaisesRegex(ValueError, "姿态"):
            execute(robot, self.plan(), self.cfg, self.centers, None, observation_joints=self.cfg["home_deg"])
        robot.bus.disable_torque.assert_not_called()


if __name__ == "__main__":
    unittest.main()
