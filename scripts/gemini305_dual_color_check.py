"""Capture a static Gemini 305 stereo pair and the factory geometry for those streams."""

import argparse
import json
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

from gemini305_d2c_check import (
    _import_pyorbbecsdk,
    load_confirmed_preset,
    serialize_distortion,
    serialize_extrinsic,
    serialize_intrinsic,
)


def color_profiles(ob, pipe, sensor):
    """Index decodable profiles by geometry and rate, preferring MJPG for USB."""
    formats = (ob.OBFormat.MJPG, ob.OBFormat.YUYV, ob.OBFormat.RGB, ob.OBFormat.BGR)
    available = pipe.get_stream_profile_list(sensor)
    profiles = {}
    for index in range(available.get_count()):
        profile = available.get_stream_profile_by_index(index).as_video_stream_profile()
        fmt = profile.get_format()
        if fmt in formats:
            key = (profile.get_width(), profile.get_height(), profile.get_fps())
            if key not in profiles or formats.index(fmt) < formats.index(profiles[key].get_format()):
                profiles[key] = profile
    return profiles


def frame_image(ob, frame):
    fmt = frame.get_format()
    data = np.frombuffer(frame.get_data(), dtype=np.uint8)
    height, width = frame.get_height(), frame.get_width()
    if fmt == ob.OBFormat.MJPG:
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
    elif fmt == ob.OBFormat.YUYV:
        image = cv2.cvtColor(data.reshape(height, width, 2), cv2.COLOR_YUV2BGR_YUY2)
    elif fmt == ob.OBFormat.RGB:
        image = cv2.cvtColor(data.reshape(height, width, 3), cv2.COLOR_RGB2BGR)
    elif fmt == ob.OBFormat.BGR:
        image = data.reshape(height, width, 3).copy()
    else:
        raise ValueError(f"Unexpected color format: {fmt}")
    if image is None or image.shape != (height, width, 3):
        raise ValueError(f"Invalid {fmt} color image, expected {width}x{height}")
    return image


def capture_pair(ob, device, requested_profile=None):
    pipe = ob.Pipeline(device)
    left = color_profiles(ob, pipe, ob.OBSensorType.LEFT_COLOR_SENSOR)
    right = color_profiles(ob, pipe, ob.OBSensorType.RIGHT_COLOR_SENSOR)
    common = left.keys() & right.keys()
    if not common:
        raise RuntimeError(f"No matching stereo profiles. Left: {sorted(left)}, right: {sorted(right)}")
    if requested_profile is None:
        key = min(sorted(common), key=lambda p: (abs(p[0] - 848), abs(p[1] - 530), abs(p[2] - 30)))
    else:
        key = tuple(requested_profile)
        if key not in common:
            raise ValueError(f"Stereo profile {key} unavailable. Available: {sorted(common)}")
    config = ob.Config()
    config.enable_stream(left[key])
    config.enable_stream(right[key])
    config.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
    pipe.enable_frame_sync()
    pipe.start(config)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            frames = pipe.wait_for_frames(500)
            if frames is None:
                continue
            left_frame, right_frame = frames.get_left_color_frame(), frames.get_right_color_frame()
            if left_frame is None or right_frame is None:
                continue
            left_time, right_time = left_frame.get_timestamp_us(), right_frame.get_timestamp_us()
            if abs(left_time - right_time) >= 500_000 / key[2]:
                continue
            left_profile = left_frame.get_stream_profile().as_video_stream_profile()
            right_profile = right_frame.get_stream_profile().as_video_stream_profile()
            geometry = {"left_to_right": serialize_extrinsic(left_profile.get_extrinsic_to(right_profile))}
            for side, profile, stamp in (("left", left_profile, left_time), ("right", right_profile, right_time)):
                geometry[side] = {
                    "device_timestamp_us": stamp, "format": str(profile.get_format()),
                    "fps": profile.get_fps(),
                    "intrinsic": serialize_intrinsic(profile.get_intrinsic()),
                    "distortion": serialize_distortion(profile.get_distortion()),
                }
            return frame_image(ob, left_frame), frame_image(ob, right_frame), geometry
        raise RuntimeError(f"No complete stereo pair within half a frame period at {key} in 10 s")
    finally:
        pipe.stop()


def record(directory, sdk_path, requested_profile=None):
    if directory.exists():
        raise FileExistsError(directory)
    ob = _import_pyorbbecsdk(sdk_path)
    ctx = ob.Context()
    devices = ctx.query_devices()
    for index in range(devices.get_count()):
        device = devices.get_device_by_index(index)
        if device.get_device_info().get_name() == "Orbbec Gemini 305":
            break
    else:
        raise RuntimeError("No Orbbec Gemini 305 found")
    original = device.get_current_preset_name()
    if not original:
        raise RuntimeError("Could not read the original preset")
    try:
        preset = load_confirmed_preset(device, "Dual Color Streams")
        left, right, metadata = capture_pair(ob, device, requested_profile)
    finally:
        load_confirmed_preset(device, original)

    metadata.update(preset=preset, serial=device.get_device_info().get_serial_number())
    directory.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=directory.parent) as temp:
        staging = Path(temp) / "pair"
        staging.mkdir()
        for name, image in (("left.png", left), ("right.png", right)):
            if not cv2.imwrite(str(staging / name), image):
                raise OSError(f"Could not save {name}")
        (staging / "camera.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        staging.rename(directory)
    print(f"Saved stereo pair and calibration to {directory}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="new directory for left.png, right.png and camera.json")
    parser.add_argument("--sdk-path", help="directory containing the pyorbbecsdk package")
    parser.add_argument("--profile", nargs=3, type=int, metavar=("WIDTH", "HEIGHT", "FPS"),
                        help="require an exact stereo profile (default: closest to 848x530 at 30 fps)")
    args = parser.parse_args()
    record(args.directory, args.sdk_path, args.profile)
