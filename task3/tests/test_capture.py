"""无设备测试，覆盖主从臂保护边界、真实数据格式与视角顺序。"""

import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np
import torch

from task3.act import Normalize, split
from task3.cameras import PairBuffer, check_timing, model_image
from task3.controls import Controls
from task3.episodes import FRONT, STATE, WRIST, Recorder, dataset, episode
from task3.live import live, replay_data, run_once
from task3.station import check_ports, check_start, settings


def images(i):
    bgr = np.full((720, 1280, 3), (100, 0, 254), np.uint8)
    front = model_image(np.full((530, 848, 3), (1, 2, 3), np.uint8))
    return (
        front,
        model_image(bgr),
        np.full((530, 848), 4000 + i, np.uint16),
        {"wrist_s": i / 15, "front_s": i / 15, "wrist_id": i, "front_id": 2 * i, "depth_scale_mm": 0.1},
    )


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.pose = np.array([*self.cfg["station"]["home_deg"], self.cfg["station"]["grip_open"]])

    def record(self, layout, kind="demo", result="success", shift=0):
        with Recorder(self.root, self.cfg, layout=layout, colors="BGO", kind=kind, camera={}) as rec:
            for i in range(3):
                pair = images(i)
                state = self.pose + shift + i * 0.1
                row = dict(
                    pair[3],
                    state_s=i / 15,
                    sent_s=i / 15 + 0.01,
                    limited=True,
                    state=state.tolist(),
                    action=(state + 0.5).tolist(),
                    sent=(state + 0.1).tolist(),
                )
                rec.append(pair, row)
            rec.status = result
        return rec.path

    def test_round_trip_and_training_only_stats(self):
        path = self.record("a")
        self.record("b", shift=2)
        self.record("a", result="failed")
        self.record("a", kind="policy")
        groups, setup = split(self.root, ["b"])
        self.assertEqual(groups["train"], [path])
        self.assertEqual(len(groups["val"]), 1)
        with self.assertRaises(ValueError):
            split(self.root, ["a", "b"])
        np.testing.assert_allclose(setup["stats"][STATE]["mean"], self.pose + 0.1)
        meta, rows = episode(path)
        self.assertEqual(meta["quality"]["limited_frames"], 3)
        raw = cv2.imread(str(path / "depth/000001.png"), cv2.IMREAD_UNCHANGED)
        self.assertEqual(raw.dtype, np.uint16)
        np.testing.assert_array_equal(raw, images(1)[2])
        data = dataset(path, 15, 20)
        batch = next(iter(torch.utils.data.DataLoader(data, batch_size=1)))
        self.assertEqual(batch["action_is_pad"].sum(), 17)
        np.testing.assert_allclose(batch["action"][0, 0], rows[0]["action"])
        _, replay = replay_data(path, self.cfg)
        np.testing.assert_allclose(replay[0], rows[0]["sent"])
        norm = Normalize(setup["stats"], "cpu")
        actual = norm.live(images(0), rows[0]["state"])
        for key in (FRONT, WRIST, STATE):
            torch.testing.assert_close(norm(batch)[key], actual[key])

    def test_write_failure_is_not_accepted(self):
        with patch("task3.episodes.cv2.imwrite", return_value=False), self.assertRaises(OSError):
            self.record("a")
        self.assertFalse((self.root / "demos").exists())

    def test_depth_off_and_abort(self):
        self.cfg["save_depth"] = False
        rejected = self.record("a", result="interrupted")
        self.assertEqual(rejected.parent.name, "rejected")
        self.assertFalse((rejected / "depth").exists())
        with self.assertRaises(ValueError):
            replay_data(rejected, self.cfg)

    def test_pair_closest_and_no_reuse(self):
        buf = PairBuffer(self.cfg)
        now = time.monotonic()
        for i, delay in enumerate((0.08, 0.04, 0.01)):
            buf.queues[0].append((i, None, {"front_s": now - delay, "front_id": i}))
        buf.queues[1].append((9, None, {"wrist_s": now - 0.042}))
        self.assertEqual(buf.get()[:2], (1, 9))
        with self.assertRaisesRegex(RuntimeError, "超时"):
            buf.get(timeout=0)
        with self.assertRaisesRegex(RuntimeError, "失步"):
            check_timing({"front_s": now - 0.1, "wrist_s": now}, self.cfg, now)

    def test_rgb_order_and_padding(self):
        front, wrist, *_ = images(0)
        self.assertEqual(front.shape, (280, 448, 3))
        self.assertEqual(front[30, 40].tolist(), [3, 2, 1])
        self.assertEqual(wrist[70, 40].tolist(), [254, 0, 100])
        self.assertFalse(wrist[0].any())

    def test_missing_or_same_port_and_pose(self):
        cfg = self.cfg
        with self.assertRaises(ValueError):
            check_ports(cfg, True)
        cfg.update(leader_port=cfg["station"]["port"], leader_id="other", max_relative_target=2.0)
        with self.assertRaisesRegex(ValueError, "串口"):
            check_ports(cfg, True)
        with self.assertRaisesRegex(ValueError, "起点"):
            check_start(self.pose, self.pose + 10, cfg)

    def test_no_default_motion(self):
        with patch("task3.live.streams") as streams:
            for mode in ("rollout", "record", "practice"):
                with self.assertRaisesRegex(ValueError, "execute"):
                    live(SimpleNamespace(command=mode, execute=False), self.cfg)
            live(SimpleNamespace(command="replay", episode=self.record("a"), execute=False), self.cfg)
            streams.assert_not_called()

    def test_quit_priority(self):
        ui = Controls(None)
        ui.terminal = False
        ui.keys.extend(" pcr\nq")
        self.assertEqual(ui.poll(), "q")
        self.assertIsNone(ui.poll())

    @patch("task3.live.hold")
    @patch("task3.live.send")
    @patch("task3.live.read_state")
    def test_stale_or_quit_no_send(self, read, send, hold):
        read.return_value = self.pose
        model = Mock()
        model.predict.return_value = self.pose
        ui, buffer = Mock(), Mock()
        buffer.get.return_value = images(1)
        args = SimpleNamespace(speed=1, command="rollout")
        args_tuple = (args, self.cfg, ui, buffer, Mock(), None, None, model, None, self.pose)
        ui.poll.return_value = "q"
        self.assertEqual(run_once(*args_tuple), "interrupted")
        ui.poll.return_value = None
        with self.assertRaisesRegex(RuntimeError, "过期"):
            run_once(*args_tuple)
        self.assertEqual(model.reset.call_count, 2)
        self.assertEqual(hold.call_count, 2)
        send.assert_not_called()

    @patch("task3.live.hold")
    @patch("task3.live.send")
    @patch("task3.live.read_leader")
    @patch("task3.live.read_state")
    def test_single_step_logging(self, read, leader, send, hold):
        read.return_value = self.pose
        leader.return_value = self.pose + 2
        send.return_value = (self.pose + 1).tolist()
        ui, buffer, rec = Mock(), Mock(), Mock()
        pair = images(0)
        buffer.get.return_value = pair
        pair[3].update(front_s=time.monotonic(), wrist_s=time.monotonic())
        args = SimpleNamespace(speed=1, command="record")
        ui.poll.side_effect = [None, "save"]
        status = run_once(args, self.cfg, ui, buffer, Mock(), Mock(), rec, None, None, None)
        self.assertEqual(status, "success")
        row = rec.append.call_args.args[1]
        self.assertTrue(row["limited"])
        self.assertEqual(row["sent"], send.return_value)
        self.assertEqual(row["action"], leader.return_value.tolist())
        hold.assert_called_once()

    @patch("task3.live.streams")
    def test_timeout_preserves_probe_report(self, streams):
        from task3.live import probe

        streams.return_value.__enter__.return_value = (Mock(), {})
        streams.return_value.__enter__.return_value[0].get.side_effect = RuntimeError("模拟掉线")
        with self.assertRaisesRegex(RuntimeError, "模拟掉线"):
            probe(SimpleNamespace(root=self.root, no_preview=True, seconds=1), self.cfg)
        self.assertIn('"completed": false', next((self.root / "checks").glob("*.json")).read_text())

    @patch("task3.live.hold")
    @patch("task3.live.send")
    def test_timeout_stops_before_next_command(self, send, hold):
        self.cfg["max_seconds"] = 1
        with patch("task3.live.time.monotonic", side_effect=[0, 0, 1.01]):
            result = run_once(
                SimpleNamespace(speed=1, command="practice"),
                self.cfg,
                Mock(),
                Mock(),
                Mock(),
                Mock(),
                None,
                None,
                None,
                None,
            )
        self.assertEqual(result, "timeout")
        send.assert_not_called()
        hold.assert_called_once()

    @patch("task3.station.check_ports")
    def test_read_only_check_never_changes_torque(self, _):
        from contextlib import ExitStack

        from task3.station import verify_arms

        self.cfg.update(leader_port="disconnected", leader_id="mock")
        with ExitStack() as stack:
            leader = stack.enter_context(patch("lerobot.teleoperators.so_leader.SO101Leader")).return_value
            follower = stack.enter_context(patch("lerobot.robots.so_follower.SO101Follower")).return_value
            stack.enter_context(patch("kaola_arm.follower.read_joint_bounds", return_value=np.zeros((2, 5))))
            stack.enter_context(patch("kaola_arm.follower.motor_snapshot", return_value=(self.pose, {})))
            verify_arms(self.cfg)
            for arm in (leader, follower):
                arm.configure.assert_not_called()
                arm.bus.write.assert_not_called()
                arm.bus.sync_write.assert_not_called()
                arm.bus.disconnect.assert_called_once_with(disable_torque=False)
