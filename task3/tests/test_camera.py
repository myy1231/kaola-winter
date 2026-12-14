"""检查视差校正、机位报警、异常清理。可指定独立历史样本回归实测帧。"""

import json
import os
from pathlib import Path
from unittest import TestCase, skipUnless
from unittest.mock import patch

import numpy as np

from task3.gemini import Gemini, apply_disparity_shift_mm, check_bare_table_plane
from task3.station import settings


class CalibrationTests(TestCase):
    def test_profiles_and_depth_zero(self):
        cfg = settings()
        low = Gemini(cfg)
        cfg["front_profile"] = [1280, 800, 10]
        high = Gemini(cfg)
        self.assertNotEqual(low.c, high.c)
        for cam in (low, high):
            z = apply_disparity_shift_mm(np.array([0, 4000], np.uint16), 0.1, cam.c)
            np.testing.assert_allclose(z, [0, 1 / (1 / 400 + cam.c)], rtol=1e-6)

    def test_drift(self):
        x, y = np.mgrid[-150:150:8, -100:100:8]
        points = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 390)))

        def check(p):
            return check_bare_table_plane(p, np.array([0, 0, -1]), 390).passed

        self.assertTrue(check(points))
        self.assertFalse(check(points + [0, 0, 4]))
        points[:, 2] += np.round(points[:, 0] * 0.04).astype(int)
        self.assertFalse(check(points))

    @patch("task3.gemini.load_sdk")
    def test_auto_restored_on_failure(self, load):
        sdk = load.return_value
        devices = sdk.Context.return_value.query_devices.return_value
        devices.get_count.return_value = 1
        device = devices.get_device_by_index.return_value
        device.get_device_info.return_value.get_name.return_value = "Gemini 305"
        device.get_current_preset_name.return_value = "Default"
        align = sdk.AlignFilter.return_value
        align.get_config_value.side_effect = [1, 1, 0]
        device.get_bool_property.return_value = True
        pipeline = sdk.Pipeline.return_value
        pipeline.wait_for_frames.side_effect = RuntimeError("模拟开流失败")
        with self.assertRaisesRegex(RuntimeError, "模拟开流失败"), Gemini(settings()).stream():
            self.fail("异常开流不应产生有效相机")
        self.assertEqual(device.set_bool_property.call_count, 6)
        pipeline.stop.assert_called_once()

    @skipUnless(os.getenv("TASK3_ARCHIVE"), "可选的 12 月 11 日历史数据未指定")
    def test_archived_frames(self):
        folder = Path(os.environ["TASK3_ARCHIVE"])
        for profile in ([848, 530, 30], [1280, 800, 10]):
            cfg = settings()
            cfg["front_profile"] = profile
            cam = Gemini(cfg)
            name = f"{cam.width}x{cam.height}"
            meta = json.loads((folder / f"{name}_meta.json").read_text())
            param = meta["camera_param"]
            p = param["rgb_intrinsic"]
            cam.K = np.array([[p["fx"], 0, p["cx"]], [0, p["fy"], p["cy"]], [0, 0, 1.0]])
            cam.dist = np.array(
                [param["rgb_distortion"][k] for k in ["k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"]]
            )
            with np.load(folder / f"{name}_depth_frames.npz") as archive:
                depth = archive["depth_raw"]
            self.assertGreaterEqual(len(depth), 7)
            frames = [apply_disparity_shift_mm(raw, meta["depth_scale_mm"], cam.c) for raw in depth]
            for i in range(len(frames) - 6):
                cam._check_startup_plane(np.median(frames[i : i + 7], axis=0))
            print(name, "通过历史窗口", len(frames) - 6)
