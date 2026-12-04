"""按任务保存动作反馈和用于复盘的关键帧。"""

from contextlib import contextmanager
from contextvars import ContextVar
from datetime import datetime
import json
import time

import cv2

from .planning import JOINTS


class RunRecording:
    def __init__(self, directory, stream):
        self.directory = directory
        self.stream = stream
        self.started = time.monotonic()
        self.frame_count = 0

    def write(self, event, **data):
        row = {"elapsed_s": round(time.monotonic() - self.started, 6), "event": event, **data}
        self.stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")

    def motion(self, step, phase, actual, ticks, goal):
        self.write(
            "motion", step=step, phase=phase,
            joints_deg=actual[:5].tolist(), gripper_percent=float(actual[-1]),
            present_ticks={name: int(tick) for name, tick in ticks.items()},
            goal_joints_deg=goal[:5].tolist(), goal_gripper_percent=float(goal[-1]),
        )

    def frame(self, label, image, joints):
        self.frame_count += 1
        path = self.directory / f"{self.frame_count:02d}-{label}.png"
        if not cv2.imwrite(str(path), image):
            raise OSError(f"相机原图保存失败 {path}")
        self.write("frame", label=label, image=path.name, joints_deg=joints.tolist())


current_recording = ContextVar("current_recording", default=None)


@contextmanager
def record_run(directory):
    directory.mkdir(parents=True, exist_ok=True)
    # 独占日志文件，误用旧目录时在连接硬件前退出。
    with (directory / "motion.jsonl").open("x", encoding="utf-8", buffering=1) as stream:
        recording = RunRecording(directory, stream)
        recording.write("start", time=datetime.now().astimezone().isoformat(), joint_names=list(JOINTS))
        token = current_recording.set(recording)
        try:
            yield recording
        finally:
            current_recording.reset(token)
