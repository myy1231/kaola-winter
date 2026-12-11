"""Capture two independent default and native-resolution far measurements, then a close-range control."""
import argparse
import json
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from gemini305_d2c_check import _import_pyorbbecsdk, capture_paired_frames


PROFILES = (
    ("default_1", "Default", 848, 530, 30),
    ("default_2", "Default", 848, 530, 30),
    ("native_1", "Default", 1280, 800, 10),
    ("native_2", "Default", 1280, 800, 10),
    ("close_range", "Close Range Default", 848, 530, 30),
)


def record_series(directory, sdk_path):
    ob = _import_pyorbbecsdk(sdk_path)
    context = ob.Context()
    devices = context.query_devices()
    device = devices.get_device_by_index(0)
    serial = device.get_device_info().get_serial_number()
    if device.get_device_info().get_name() != "Orbbec Gemini 305":
        raise ValueError("Expected an Orbbec Gemini 305")
    directory.mkdir(parents=True, exist_ok=False)
    original = device.get_current_preset_name()
    failed = []
    try:
        for name, preset, width, height, fps in PROFILES:
            try:
                run = capture_paired_frames(ob, device, preset, width, height, fps, "SW_TD1", 30, 4.0)
                stamps = run["timestamps"]
                if len(stamps) != 30 or len({s["depth_device_us"] for s in stamps}) != 30:
                    raise ValueError(f"Expected 30 distinct depth frames, received {len(stamps)} pairs")
                raw = np.stack(run["depths_aligned"])
                if raw.dtype != np.uint16 or raw.shape != (30, height, width):
                    raise ValueError("Unexpected depth format")
                if not cv2.imwrite(str(directory / f"{name}_rgb.png"), run["rgbs"][15]):
                    raise OSError("Cannot save representative RGB frame")
                np.savez_compressed(directory / f"{name}_depth_frames.npz", depth_uint16=raw)
                meta = {"case": name, "preset": preset, "profile": f"{width}x{height}@{fps}",
                        "align_mode": "D2C_SW", "align_filter_config": run["align_filter_config"],
                        "camera_param": run["camera_param"], "depth_scale_mm": run["scale_mm"],
                        "serial": serial, "timestamps": stamps, "captured_at": datetime.now().astimezone().isoformat()}
                (directory / f"{name}_meta.json").write_text(json.dumps(meta, indent=2) + "\n")
            except (RuntimeError, ValueError, OSError) as error:
                failed.append(name)
                (directory / f"{name}_failure.txt").write_text(str(error) + "\n")
    finally:
        device.load_preset(original)
    if failed:
        raise RuntimeError(f"Incomplete captures: {', '.join(failed)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="new output directory")
    parser.add_argument("--sdk-path", help="path containing pyorbbecsdk")
    args = parser.parse_args()
    record_series(args.directory, args.sdk_path)
