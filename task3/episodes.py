"""每回合是一个可独立读取的本地 LeRobotDataset，另存深度、实际下发目标和实测时间。"""

import json
import shutil
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

from .cameras import HEIGHT, WIDTH
from .station import KEYS

FRONT = "observation.images.front"
WRIST = "observation.images.wrist"
STATE = "observation.state"
TASK = "Pick the blue cube and place it inside the orange frame."
REPO = "local/kaola_task3"
FEATURES = {
    **{
        key: {"dtype": "image", "shape": (HEIGHT, WIDTH, 3), "names": ["height", "width", "channels"]}
        for key in (FRONT, WRIST)
    },
    **{key: {"dtype": "float32", "shape": (6,), "names": list(KEYS)} for key in (STATE, "action")},
}


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def summary(rows):
    stamps = np.array([r["state_s"] for r in rows])
    skew = [abs(r["front_s"] - r["wrist_s"]) * 1000 for r in rows]
    latency = [(r["sent_s"] - min(r["wrist_s"], r["front_s"])) * 1000 for r in rows]
    elapsed = stamps[-1] - stamps[0]
    return {
        "frames": len(rows),
        "measured_hz": (len(rows) - 1) / float(elapsed) if elapsed > 0 else None,
        "max_interval_ms": float(np.diff(stamps).max(initial=0) * 1000),
        "skew_ms_p50_p95": np.percentile(skew, [50, 95]).tolist(),
        "receive_to_sent_ms_p50_p95": np.percentile(latency, [50, 95]).tolist(),
        "limited_frames": sum(r["limited"] for r in rows),
    }


class CaptureDataset(LeRobotDataset):
    """LeRobot 0.4.4 的图片写入扩展点。低压缩无损 PNG，磁盘错误必须传播到控制端。"""

    def _save_image(self, image, fpath, compress_level=1):
        bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        if not cv2.imwrite(str(fpath), bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            raise OSError(f"RGB 图写入失败 {fpath}")


class Recorder:
    """写盘在单独线程中串行执行。队列积压、线程出错时让控制端停止，绝不静默丢帧。"""

    def __init__(self, root, cfg, *, kind, layout, colors, camera):
        self.root = Path(root)
        self.path = self.root / ".partial" / str(time.time_ns())
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.meta = {
            "kind": kind,
            "layout": layout,
            "colors": colors,
            "task": TASK,
            "fps": cfg["fps"],
            "depth": cfg["save_depth"],
            "front_profile": cfg["front_profile"],
            "camera": camera,
            "wrist_size": cfg["station"]["image_size"],
            "joints": KEYS,
            "robot_id": cfg["station"]["robot_id"],
            "leader_id": cfg["leader_id"],
            "max_relative_target": cfg["max_relative_target"],
        }
        w, h, _ = cfg["front_profile"]
        estimate = cfg["max_seconds"] * cfg["fps"] * (WIDTH * HEIGHT * 12 + 2 * w * h * cfg["save_depth"])
        if shutil.disk_usage(self.path.parent).free < estimate + 2**30:
            raise OSError("磁盘空间不足以保存完整回合及临时图像")
        self.dataset = CaptureDataset.create(
            REPO, cfg["fps"], FEATURES.copy(), root=self.path, robot_type="so_follower", use_videos=False
        )
        if cfg["save_depth"]:
            (self.path / "depth").mkdir()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending = deque()
        self.rows = []
        self.status = "interrupted"

    def __enter__(self):
        return self

    def _write(self, index, pair, row):
        front, wrist, depth, _ = pair
        if self.meta["depth"]:
            w, h, _ = self.meta["front_profile"]
            if depth.dtype != np.uint16 or depth.shape != (h, w):
                raise ValueError("原始深度格式或尺寸不符")
            path = self.path / "depth" / f"{index:06d}.png"
            if not cv2.imwrite(str(path), depth, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                raise OSError(f"深度图写入失败 {path}")
        self.dataset.add_frame(
            {
                FRONT: front,
                WRIST: wrist,
                "task": TASK,
                STATE: np.array(row["state"], np.float32),
                "action": np.array(row["action"], np.float32),
            }
        )

    def check(self):
        while self.pending and self.pending[0].done():
            self.pending[0].result()
            self.pending.popleft()
        if len(self.pending) >= 16:
            raise RuntimeError("写盘持续落后，暂停采集并检查磁盘性能")

    def append(self, pair, row):
        self.check()
        self.pending.append(self.pool.submit(self._write, len(self.rows), pair, row))
        self.rows.append(row)

    def __exit__(self, exc_type, exc, tb):
        self.pool.shutdown(wait=True)
        try:
            self.check()
            if self.rows:
                self.dataset.save_episode()
        finally:
            self.dataset.finalize()
        if not self.rows:
            shutil.rmtree(self.path)
            return
        if exc_type:
            self.status = "interrupted"
        group = (
            "rollouts" if self.meta["kind"] == "policy" else ("demos" if self.status == "success" else "rejected")
        )
        dest = self.root / group / self.path.name
        dest.parent.mkdir(parents=True, exist_ok=True)
        self.meta.update(outcome=self.status, quality=summary(self.rows))
        write_json(self.path / "task3.json", self.meta)
        with (self.path / "timing.jsonl").open("w") as log:
            for row in self.rows:
                log.write(json.dumps(row, allow_nan=False) + "\n")
        self.path.rename(dest)
        self.path = dest
        print(f"\n{self.status} {dest}\n{self.meta['quality']}")


def episode(path):
    meta = json.loads((path / "task3.json").read_text())
    with (path / "timing.jsonl").open() as f:
        rows = [json.loads(line) for line in f]
    if not rows or meta["quality"]["frames"] != len(rows) or meta["joints"] != list(KEYS):
        raise ValueError(f"回合不完整或关节顺序不符 {path}")
    return meta, rows


def dataset(path, fps, chunk):
    if not (path / "meta/info.json").is_file():
        raise ValueError(f"本地数据集缺失 {path}")
    data = LeRobotDataset(REPO, root=path, delta_timestamps={"action": [i / fps for i in range(chunk)]})
    if data.fps != fps or data.num_episodes != 1:
        raise ValueError("训练要求相同帧率，每个目录一个回合")
    return data
