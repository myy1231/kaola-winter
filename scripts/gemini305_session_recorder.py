#!/usr/bin/env python3
"""Continuous paired RGB + D2C depth recorder for Orbbec Gemini 305.

Hardware safety: read-only Gemini 305 camera capture only; zero robot/serial access.
Follows project calibration discipline:
  - Default preset + SW_TD1 AlignFilter (TargetDistortion=1, MatchTargetRes=1, GapFillCopy=0)
  - Enable Color AE + Depth AE + Color AWB first, warm up to converge, then lock
  - Always restore Color AE + Depth AE + Color AWB in finally on exit
  - Gate readiness on whole-image valid depth ratio >= 75% and distinct depth timestamps
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import queue
import signal
import sys
import threading
import time
from typing import Any
from zoneinfo import ZoneInfo

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from gemini305_d2c_check import (
    _import_pyorbbecsdk,
    load_confirmed_preset,
    read_align_filter_config,
    serialize_camera_param,
)

PROFILES: dict[str, tuple[int, int, int]] = {
    "1280x800": (1280, 800, 10),
    "848x530": (848, 530, 30),
}
ALIGN_CFG: dict[str, float] = {
    "TargetDistortion": 1.0,
    "MatchTargetRes": 1.0,
    "GapFillCopy": 0.0,
}
SH_TZ = ZoneInfo("Asia/Shanghai")
CALIB_REF = "outputs/gemini305-eval/session-20261211-190139/06_highprec_calib/final_gemini305_calibration.json"


def _write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def _prop(ob: Any, name: str) -> Any | None:
    return getattr(ob.OBPropertyID, name, None)


def _set_bool(dev: Any, ob: Any, prop_name: str, value: bool, errors: dict[str, str]) -> None:
    p = _prop(ob, prop_name)
    if p is None:
        errors[f"missing_{prop_name}"] = "property not found"
        return
    try:
        dev.set_bool_property(p, value)
    except Exception as exc:
        errors[f"set_{prop_name}"] = str(exc)


def _read_camera_controls(dev: Any, ob: Any) -> tuple[dict[str, Any], dict[str, str]]:
    vals: dict[str, Any] = {}
    errs: dict[str, str] = {}
    bool_props = (
        ("color_ae", "OB_PROP_COLOR_AUTO_EXPOSURE_BOOL"),
        ("color_awb", "OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL"),
        ("depth_ae", "OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL"),
    )
    int_props = (
        ("color_exposure", "OB_PROP_COLOR_EXPOSURE_INT"),
        ("color_gain", "OB_PROP_COLOR_GAIN_INT"),
        ("color_wb", "OB_PROP_COLOR_WHITE_BALANCE_INT"),
        ("depth_exposure", "OB_PROP_DEPTH_EXPOSURE_INT"),
        ("depth_gain", "OB_PROP_DEPTH_GAIN_INT"),
    )
    for key, pname in bool_props:
        p = _prop(ob, pname)
        if p is None:
            continue
        try:
            vals[key] = bool(dev.get_bool_property(p))
        except Exception as exc:
            errs[f"read_{key}"] = str(exc)
    for key, pname in int_props:
        p = _prop(ob, pname)
        if p is None:
            continue
        try:
            vals[key] = int(dev.get_int_property(p))
        except Exception as exc:
            errs[f"read_{key}"] = str(exc)
    return vals, errs


def _restore_auto_controls(dev: Any, ob: Any) -> dict[str, str]:
    errs: dict[str, str] = {}
    _set_bool(dev, ob, "OB_PROP_COLOR_AUTO_EXPOSURE_BOOL", True, errs)
    _set_bool(dev, ob, "OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL", True, errs)
    _set_bool(dev, ob, "OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL", True, errs)
    return errs


def main() -> int:
    parser = argparse.ArgumentParser(description="Continuous paired RGB+D2C recorder for Orbbec Gemini 305.")
    parser.add_argument("--out-dir", type=Path, required=True, help="Output directory for frames and metadata.")
    parser.add_argument("--profile", choices=sorted(PROFILES), default="1280x800", help="Capture profile.")
    parser.add_argument("--warmup-s", type=float, default=2.5, help="AE/AWB convergence warmup duration (s).")
    parser.add_argument("--max-duration-s", type=float, default=900.0, help="Safety timeout (s).")
    parser.add_argument("--min-valid-ratio", type=float, default=0.75, help="Whole-image valid depth threshold.")
    args = parser.parse_args()

    out_dir: Path = args.out_dir.resolve()
    rgb_dir = out_dir / "rgb"
    depth_dir = out_dir / "depth"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    depth_dir.mkdir(parents=True, exist_ok=True)
    stop_flag = out_dir / "STOP"

    stop_event = threading.Event()

    def _handle_sig(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    ob = _import_pyorbbecsdk(None)
    ctx = ob.Context()
    devs = ctx.query_devices()
    matching = [
        devs.get_device_by_index(i)
        for i in range(devs.get_count())
        if devs.get_device_by_index(i).get_device_info().get_name() == "Orbbec Gemini 305"
    ]
    if len(matching) != 1:
        raise RuntimeError(f"Expected 1 Orbbec Gemini 305, found {len(matching)}")
    dev = matching[0]
    dev_info = dev.get_device_info()

    width, height, fps = PROFILES[args.profile]
    preset = load_confirmed_preset(dev, "Default")

    pipe = ob.Pipeline(dev)
    cfg = ob.Config()
    c_prof = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
        width, height, ob.OBFormat.MJPG, fps
    )
    d_prof = pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_video_stream_profile(
        width, height, ob.OBFormat.Y16, fps
    )
    cfg.enable_stream(c_prof)
    cfg.enable_stream(d_prof)
    cfg.set_align_mode(ob.OBAlignMode.DISABLE)

    align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
    for k, v in ALIGN_CFG.items():
        align.set_config_value(k, v)
    align_readback = read_align_filter_config(align)
    if any(align_readback[k] != v for k, v in ALIGN_CFG.items()):
        raise RuntimeError(f"Unexpected AlignFilter readback: {align_readback}")

    # Background disk writer so capture loop never blocks on PNG/JPG encoding.
    write_q: queue.Queue[tuple[Path, Path, np.ndarray, np.ndarray, dict[str, Any]] | None] = queue.Queue(maxsize=120)
    writer_stats = {"written": 0, "dropped_queue_full": 0, "errors": 0}
    jsonl_path = out_dir / "frames.jsonl"

    def _writer_loop() -> None:
        with jsonl_path.open("a", encoding="utf-8", buffering=1) as fp:
            while True:
                item = write_q.get()
                if item is None:
                    write_q.task_done()
                    break
                rgb_path, depth_path, rgb_img, depth_img, record = item
                try:
                    ok_rgb = cv2.imwrite(str(rgb_path), rgb_img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                    ok_dep = cv2.imwrite(str(depth_path), depth_img, [int(cv2.IMWRITE_PNG_COMPRESSION), 1])
                    if not (ok_rgb and ok_dep):
                        raise OSError("Failed to write rgb or depth image")
                    fp.write(json.dumps(record, ensure_ascii=False) + "\n")
                    writer_stats["written"] += 1
                except Exception as exc:
                    writer_stats["errors"] += 1
                    print(f"[writer_error] {exc}", flush=True)
                finally:
                    write_q.task_done()

    writer_thread = threading.Thread(target=_writer_loop, daemon=True)
    writer_thread.start()

    pipe.start(cfg)
    try:
        # Step 1: Enable AE/AWB first so exposure converges to current lighting.
        enable_errs = _restore_auto_controls(dev, ob)
        t_warm = time.monotonic()
        while time.monotonic() - t_warm < args.warmup_s and not stop_event.is_set():
            pipe.wait_for_frames(500)

        converged_ctrl, converged_errs = _read_camera_controls(dev, ob)

        # Step 2: Lock exposure & white balance to prevent hand-entry flicker.
        lock_errs: dict[str, str] = {}
        _set_bool(dev, ob, "OB_PROP_COLOR_AUTO_EXPOSURE_BOOL", False, lock_errs)
        _set_bool(dev, ob, "OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL", False, lock_errs)
        _set_bool(dev, ob, "OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL", False, lock_errs)

        t_settle = time.monotonic()
        while time.monotonic() - t_settle < 1.0 and not stop_event.is_set():
            pipe.wait_for_frames(500)

        locked_ctrl, locked_read_errs = _read_camera_controls(dev, ob)
        cam_param = serialize_camera_param(pipe.get_camera_param())

        # Step 3: Verify >= 3 consecutive valid paired frames before signaling READY.
        last_depth_us: int | None = None
        consecutive_good = 0
        frame_idx = 0
        ready_signaled = False
        depth_scale_mm = 0.1
        t_start = time.monotonic()
        last_status_t = t_start

        while not stop_event.is_set() and not stop_flag.exists():
            if time.monotonic() - t_start > args.max_duration_s:
                print("[recorder] Reached max duration, stopping.", flush=True)
                break
            fs = pipe.wait_for_frames(500)
            if fs is None:
                continue
            cf_raw = fs.get_color_frame()
            df_raw = fs.get_depth_frame()
            if cf_raw is None or df_raw is None:
                continue

            fs_aligned = align.process(fs)
            if fs_aligned is None:
                continue
            fs_aligned = fs_aligned.as_frame_set()
            cf = fs_aligned.get_color_frame()
            df = fs_aligned.get_depth_frame()
            if cf is None or df is None:
                continue

            depth_us = int(df.get_timestamp_us())
            color_us = int(cf.get_timestamp_us())
            if depth_us == last_depth_us:
                continue
            last_depth_us = depth_us

            rgb = cv2.imdecode(np.frombuffer(cf.get_data(), dtype=np.uint8), cv2.IMREAD_COLOR)
            if rgb is None:
                continue
            depth_u16 = (
                np.frombuffer(df.get_data(), dtype=np.uint16).reshape(df.get_height(), df.get_width()).copy()
            )
            depth_scale_mm = float(df.get_depth_scale())
            valid_ratio = float((depth_u16 > 0).mean())
            mean_luma = float(cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY).mean())

            if not ready_signaled:
                if valid_ratio >= args.min_valid_ratio:
                    consecutive_good += 1
                else:
                    consecutive_good = 0
                if consecutive_good < 3:
                    continue

                now_iso = datetime.now(SH_TZ).isoformat()
                meta = {
                    "started_at": now_iso,
                    "out_dir": str(out_dir),
                    "calibration_ref": CALIB_REF,
                    "device": {
                        "name": str(dev_info.get_name()),
                        "serial_number": str(dev_info.get_serial_number()),
                        "firmware_version": str(dev_info.get_firmware_version()),
                        "connection_type": str(dev_info.get_connection_type()),
                    },
                    "preset": preset,
                    "profile": args.profile,
                    "width": width,
                    "height": height,
                    "fps": fps,
                    "align_mode": "SW_TD1",
                    "align_filter_config": align_readback,
                    "depth_scale_mm": depth_scale_mm,
                    "camera_param": cam_param,
                    "controls_enable_errors": enable_errs,
                    "controls_converged": converged_ctrl,
                    "controls_converged_errors": converged_errs,
                    "controls_lock_errors": lock_errs,
                    "controls_locked": locked_ctrl,
                    "controls_locked_read_errors": locked_read_errs,
                }
                _write_json(out_dir / "meta.json", meta)
                # Also save an immediate preview frame for quick inspection.
                cv2.imwrite(str(out_dir / "preview_ready_rgb.jpg"), rgb, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                ready_info = {
                    "ready_at": now_iso,
                    "profile": args.profile,
                    "valid_depth_ratio": round(valid_ratio, 4),
                    "mean_luma": round(mean_luma, 2),
                    "depth_scale_mm": depth_scale_mm,
                    "controls_locked": locked_ctrl,
                }
                _write_json(out_dir / "ready.json", ready_info)
                print(f"READY {json.dumps(ready_info, ensure_ascii=False)}", flush=True)
                ready_signaled = True

            if valid_ratio < args.min_valid_ratio:
                continue

            frame_idx += 1
            now_unix = time.time()
            now_mono = time.monotonic()
            now_iso = datetime.now(SH_TZ).isoformat()
            rgb_name = f"rgb/{frame_idx:06d}.jpg"
            dep_name = f"depth/{frame_idx:06d}.png"
            rec = {
                "frame_idx": frame_idx,
                "wall_time_iso": now_iso,
                "wall_unix_s": round(now_unix, 6),
                "monotonic_s": round(now_mono, 6),
                "color_device_us": color_us,
                "depth_device_us": depth_us,
                "valid_depth_ratio": round(valid_ratio, 4),
                "rgb_mean_luma": round(mean_luma, 2),
                "rgb_file": rgb_name,
                "depth_file": dep_name,
            }
            try:
                write_q.put_nowait((out_dir / rgb_name, out_dir / dep_name, rgb, depth_u16, rec))
            except queue.Full:
                writer_stats["dropped_queue_full"] += 1

            if now_mono - last_status_t >= 5.0:
                print(
                    f"[recording] frames={frame_idx} written={writer_stats['written']} "
                    f"qsize={write_q.qsize()} valid={valid_ratio:.1%} luma={mean_luma:.1f}",
                    flush=True,
                )
                last_status_t = now_mono

    finally:
        # Always restore auto exposure & auto white balance before stopping!
        restore_errs = _restore_auto_controls(dev, ob)
        try:
            pipe.stop()
        except Exception as exc:
            print(f"[stop_error] {exc}", flush=True)
        write_q.put(None)
        writer_thread.join(timeout=15.0)
        summary = {
            "stopped_at": datetime.now(SH_TZ).isoformat(),
            "frames_captured": frame_idx if "frame_idx" in locals() else 0,
            "writer_stats": writer_stats,
            "restore_auto_errors": restore_errs,
        }
        _write_json(out_dir / "summary.json", summary)
        print(f"STOPPED {json.dumps(summary, ensure_ascii=False)}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
