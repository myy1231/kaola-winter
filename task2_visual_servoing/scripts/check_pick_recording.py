"""离线核对 M2.1 采样、原图、决策与流式写入。可并排比较多轮日志。"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict, deque
import json
from pathlib import Path

import cv2
import numpy as np

from .run_task2_pick_stack import _sample_q


def _summary(seconds):
    if not seconds:
        return None
    return dict(zip(("p50", "p95", "max"), np.round(np.percentile(seconds, [50, 95, 100])*1000, 3).tolist()))


def _check_file(path, source, row, meta):
    if source == "wrist":
        suffix = meta.get("wrist_format", "png")
        if path.name != f'{row["frame_seq"]:08d}.{suffix}' or not path.is_file():
            return False
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        return image is not None and image.shape == (*reversed(meta["image_size"]), 3) and image.dtype == np.uint8
    width, height = meta["profile"][:2]
    with np.load(path, allow_pickle=False) as frame:
        bgr, mask = frame["bgr"], frame["robot_mask"]
        if not (float(frame["timestamp_s"]) == row["gemini_frame_s"]
                and bgr.shape == (height, width, 3) and bgr.dtype == np.uint8
                and mask.shape == (height, width) and mask.dtype == np.uint8):
            return False
        if meta.get("gemini_mode", "rgbd") == "rgb":
            return "depth_mm" not in frame
        z = frame["depth_mm"]
        return z.shape == mask.shape and z.dtype == np.float32 and np.isfinite(z).all() and z.min() >= 0


def _check_images(r, meta, saving, files, issues):
    wrist_key = "raw_bmp" if meta.get("wrist_format") == "bmp" else "raw_png"
    for source, key, stamp, full in (("wrist", wrist_key, "frame_seq", "queue_full"),
                                     ("gemini", "gemini_npz", "gemini_frame_s", "gemini_queue_full")):
        if source == "wrist" and r["event"] in ("pick_plunge_guard", "pick_post_lift_frame"):
            continue
        if r[full]:
            issues[full] += 1
        if not r[key]:
            if saving and meta[source] and r[stamp] is not None and not r[full]:
                issues[source + "_missing_path"] += 1
            continue
        if not saving or not meta[source] or r[stamp] is None:
            issues[source + "_unexpected_file"] += 1
            continue
        file = Path(r[key])
        if file in files[source]:
            if files[source][file] != r[stamp]:
                issues[source + "_reused_path"] += 1
            continue
        files[source][file] = r[stamp]
        try:
            valid = _check_file(file, source, r, meta)
        except Exception:
            valid = False
        if not valid:
            issues[source + "_bad_file"] += 1


def audit(path: Path) -> dict:
    """核对已消费的帧。无新帧与跳号独立计数，配对成功不代表控制达频。"""
    if path.is_dir():
        path = path / "motion.jsonl"
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    headers = [r for r in rows if r["event"] == "pick_recording"]
    if len(headers) != 1:
        raise ValueError(f"{path} 缺少唯一的 pick_recording，旧日志无法核验")
    meta = headers[0]
    count = meta["observe_samples"]
    issues, stats = Counter(), Counter()
    events = {}
    for r in rows:
        kind = r["event"]
        if kind == "error":
            issues["run_error"] += 1
        if kind in ("pick_decision", "pick_stream", "observe_end"):
            key = kind, r["sample_id"]
            if key in events:
                issues["duplicate_event"] += 1
            events[key] = r
    samples = [r for r in rows if r["event"] in ("pick_sample", "descent", "pick_guard")]
    if not samples or (count is not None and len(samples) != count):
        issues["sample_count"] += 1
    files = {"wrist": {}, "gemini": {}}
    for frame in (r for r in rows if r["event"] == "pick_post_lift_frame"):
        # 追抓可用纯 RGB，抬升复核始终要求同步深度。
        stats["post_lift_frames"] += 1
        _check_images(frame, {**meta, "gemini_mode": "rgbd"}, True, files, issues)
    for guard in (r for r in rows if r["event"] == "pick_plunge_guard"):
        stats["plunge_guards"] += 1
        if guard["gemini_s"] is not None and guard["gemini_s"] != guard["gemini_frame_s"]:
            issues["gemini_mismatch"] += 1
        _check_images(guard, meta, True, files, issues)
    intervals, processing, stream_intervals = [], [], []
    last_sent = None
    stages = defaultdict(list)
    blocks = [[] for _ in range(4)]
    wrist_age, gemini_age = {True: [], False: []}, {True: [], False: []}
    history = deque(maxlen=14)
    comparing = meta.get("compare", False)
    last_cycle, seq, received = None, -1, -np.inf
    for index, r in enumerate(samples, 1):
        sid = r["sample_id"]
        if sid != index:
            issues["sample_sequence"] += 1
        saving = meta["wrist"] and (not comparing or count // 4 < index <= 3 * count // 4)
        if r.get("recording", saving) != saving:
            issues["recording_mode"] += 1
        if history and history[-1][0] >= r["joint_s"]:
            issues["joint_order"] += 1
        history.append((r["joint_s"], np.asarray(r["joint_deg"])))
        while history and history[0][0] < r["history_start_s"]:
            history.popleft()
        if not history or history[0][0] != r["history_start_s"]:
            issues["history"] += 1
        if not (r["read_start_s"] <= r["joint_s"] <= r["read_end_s"]
                and abs((r["read_start_s"] + r["read_end_s"]) / 2 - r["joint_s"]) < 1e-6
                and len(r["joint_deg"]) == 5 and np.isfinite(r["joint_deg"]).all()):
            issues["joint"] += 1
        if r["frame_seq"] is not None:
            stats["wrist_frames"] += 1
            if not (r["frame_seq"] > seq and received < r["receive_s"] <= r["read_start_s"]
                    and abs(r["receive_s"] - meta["latency_s"] - r["exposure_est_s"]) < 1e-6
                    and len(r["q_image_deg"]) == 5 and np.isfinite(r["q_image_deg"]).all()):
                issues["wrist_timing"] += 1
            if history:
                q, dq = _sample_q(history, r["exposure_est_s"])
                if not (np.allclose(q, r["q_image_deg"], rtol=0, atol=1e-8)
                        and np.allclose(dq, r["dq_image_rad_s"], rtol=0, atol=1e-8)):
                    issues["interpolation"] += 1
            if seq >= 0:
                stats["skipped_wrist_sequences"] += max(0, r["frame_seq"] - seq - 1)
            seq, received = r["frame_seq"], r["receive_s"]
            if r["exposure_est_s"] < r["history_start_s"]:
                stats["history_clamped"] += 1
        else:
            stats["no_new_wrist"] += 1
        if r["gemini_s"] is not None:
            stats["gemini_targets"] += 1
            if meta["gemini"] and r["gemini_s"] != r["gemini_frame_s"]:
                issues["gemini_mismatch"] += 1
        if meta["gemini"] and r["gemini_frame_s"] is None:
            stats["no_fresh_gemini"] += 1
        _check_images(r, meta, saving, files, issues)
        if r["event"] == "pick_guard":
            stats["guards"] += 1
            continue
        end = events.pop(("observe_end" if count else "pick_decision", sid), None)
        if not end:
            issues["missing_end"] += 1
            continue
        finished = end["completed_s" if count else "decision_s"]
        if finished < r["read_end_s"] or r["cycle_s"] > r["read_start_s"]:
            issues["cycle_timing"] += 1
        processing.append(finished - r["cycle_s"])
        for name, ms in r.get("stage_ms", {}).items():
            if ms is not None:
                stages[name].append(ms / 1000)
        if r["receive_s"] is not None:
            wrist_age[saving].append(finished - r["receive_s"])
        if r["gemini_s"] is not None:
            gemini_age[saving].append(finished - r["gemini_s"])
        if last_cycle is not None:
            dt = r["cycle_s"] - last_cycle
            if dt <= 0:
                issues["cycle_order"] += 1
            intervals.append(dt)
            if comparing and index <= count:
                block, offset = divmod(index - 1, count // 4)
                if offset:
                    blocks[block].append(dt)
        # 平滑移动、闭爪和抬升包含阻塞操作，不当作常规伺服周期统计。
        action = end.get("action")
        last_cycle = r["cycle_s"] if count or action in ("HOLD", "STREAM_JOINTS") else None
        if action == "STREAM_JOINTS":
            stream = events.pop(("pick_stream", sid), None)
            if not stream or not finished <= stream["completed_s"] or not isinstance(stream["sent"], bool):
                issues["stream"] += 1
            else:
                stats["sent" if stream["sent"] else "veto"] += 1
                if stream["sent"]:
                    if last_sent is not None:
                        dt_write = stream["completed_s"] - last_sent
                        if dt_write <= 0:
                            issues["stream_order"] += 1
                        stream_intervals.append(dt_write)
                    last_sent = stream["completed_s"]
        elif not count and action != "HOLD":
            last_sent = None
    if events:
        issues["unpaired_events"] += len(events)
    for source, seen in files.items():
        if meta[source]:
            closed = [r for r in rows if r["event"] == source + "_frames_closed"]
            if len(closed) != 1 or closed[0]["failed"]:
                issues[source + "_writer"] += 1
            if not seen:
                issues[source + "_empty"] += 1
    if not stats["wrist_frames"]:
        issues["no_wrist_data"] += 1
    comparison = None
    if comparing:
        off, on = blocks[0] + blocks[3], blocks[1] + blocks[2]
        comparison = dict(blocks_ms=[_summary(b) for b in blocks],
                          off_ms=_summary(off), on_ms=_summary(on), n_off=len(off), n_on=len(on),
                          wrist_age_off_ms=_summary(wrist_age[False]), wrist_age_on_ms=_summary(wrist_age[True]),
                          gemini_age_off_ms=_summary(gemini_age[False]), gemini_age_on_ms=_summary(gemini_age[True]))
    # 周期总时长包含长尾；不用中位周期倒数估计实际频率。
    cycle_hz = round(len(intervals) / sum(intervals), 3) if intervals and min(intervals) > 0 else None
    graph = next((r["cuda_graph"] for r in rows if r["event"] == "wrist_yolo"), None)
    return dict(run=path.parent.name, comparison=comparison, paired=not issues, issues=dict(issues), samples=len(samples),
                mode="observe" if count else "control", stats=dict(stats),
                gemini_mode=meta.get("gemini_mode", "rgbd"),
                wrist_age_ms=_summary(wrist_age[False] + wrist_age[True]),
                gemini_age_ms=_summary(gemini_age[False] + gemini_age[True]),
                stream_intervals=len(stream_intervals), stream_interval_ms=_summary(stream_intervals),
                files={k: len(v) for k, v in files.items()}, intervals=len(intervals),
                cycle_ms=_summary(intervals), to_end_ms=_summary(processing), cycle_hz=cycle_hz, cuda_graph=graph,
                stage_ms={k: dict(n=len(v), **_summary(v)) for k, v in stages.items()},
                over_1_5_periods=sum(dt > 1.5 * meta["period_s"] for dt in intervals))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+", help="本轮目录或 motion.jsonl")
    failed = False
    for path in parser.parse_args(argv).logs:
        try:
            report = audit(path)
        except (OSError, KeyError, ValueError, TypeError) as error:
            report = dict(run=str(path), paired=False, error=str(error))
        print(json.dumps(report, ensure_ascii=False, allow_nan=False))
        failed |= not report["paired"]
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
