"""双路采集使用同一主机单调时钟。配对误差是接收时差，不代表曝光同步。"""

import time
from collections import deque
from contextlib import contextmanager
from threading import Condition, Thread

import cv2
import numpy as np

from .gemini import Gemini

WIDTH, HEIGHT = 448, 280


def model_image(bgr, mask=None):
    """屏蔽外置视野中工作区以外的像素，等比例缩放并黑边填充，统一输出 HWC RGB。"""
    if mask is not None:
        x, y, w, h = cv2.boundingRect(mask)
        if not w or not h:
            raise ValueError("工作区投影为空")
        bgr = cv2.bitwise_and(bgr, bgr, mask=mask)[y : y + h, x : x + w]
    h, w = bgr.shape[:2]
    scale = min(WIDTH / w, HEIGHT / h)
    w, h = round(w * scale), round(h * scale)
    rgb = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    x, y = (WIDTH - w) // 2, (HEIGHT - h) // 2
    rgb[y : y + h, x : x + w] = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)[:, :, ::-1]
    return rgb


def check_timing(info, cfg, now):
    age = now - min(info["front_s"], info["wrist_s"])
    skew = abs(info["front_s"] - info["wrist_s"])
    if age * 1000 > cfg["max_age_ms"] or skew * 1000 > cfg["max_skew_ms"]:
        raise RuntimeError(f"相机过期或失步，最旧帧 {age * 1000:.1f} ms，时差 {skew * 1000:.1f} ms")


class PairBuffer:
    """每路仅保留最近几帧，以较慢相机最新帧为基准，另一侧选最近的未使用帧。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.queues = [deque(maxlen=6), deque(maxlen=6)]
        self.cv = Condition()
        self.closed = False
        self.error = None
        self.last_front = None

    def capture(self, index, read):
        try:
            while not self.closed:
                item = read()
                if item is not None:
                    with self.cv:
                        self.queues[index].append(item)
                        self.cv.notify_all()
        except Exception as exc:  # noqa: BLE001 - 后台线程须把取流错误交回控制线程
            with self.cv:
                self.error = exc
                self.cv.notify_all()

    def get(self, timeout=0.30):
        with self.cv:
            if not self.cv.wait_for(lambda: self.error or all(self.queues), timeout):
                raise RuntimeError("等待新的双路图像超时")
            if self.error:
                raise RuntimeError(f"取流失败 {self.error}") from self.error
            front, wrist = self.queues
            if self.cfg["front_profile"][2] >= 15:
                target = wrist[-1][2]["wrist_s"]
                i = min(range(len(front)), key=lambda n: abs(front[n][2]["front_s"] - target))
                j = len(wrist) - 1
            else:
                target = front[-1][2]["front_s"]
                j = min(range(len(wrist)), key=lambda n: abs(wrist[n][2]["wrist_s"] - target))
                i = len(front) - 1
            rgb, depth, info = front[i]
            local, _, extra = wrist[j]
            for queue, count in ((front, i + 1), (wrist, j + 1)):
                for _ in range(count):
                    queue.popleft()
        if self.last_front is not None and info["front_id"] <= self.last_front:
            raise RuntimeError("Gemini 帧序号重复或倒退")
        self.last_front = info["front_id"]
        info = {**info, **extra}
        check_timing(info, self.cfg, time.monotonic())
        return rgb, local, depth, info


@contextmanager
def streams(cfg):
    from kaola_arm.perception import camera_session

    pair = PairBuffer(cfg)
    station = cfg["station"]
    with Gemini(cfg).stream() as front, camera_session(station) as wrist:
        seq = 0

        def read_wrist():
            nonlocal seq
            ok, bgr = wrist.read()
            stamp = time.monotonic()
            if not ok or list(bgr.shape[1::-1]) != station["image_size"]:
                raise RuntimeError("腕部相机无图或分辨率错误")
            seq += 1
            return model_image(bgr), None, {"wrist_id": seq, "wrist_s": stamp}

        def read_front():
            data = front.read()
            if data is not None:
                bgr, depth, info = data
                return model_image(bgr, front.roi), depth, info

        threads = [
            Thread(target=pair.capture, args=(i, read), daemon=True)
            for i, read in enumerate((read_front, read_wrist))
        ]
        try:
            for thread in threads:
                thread.start()
            pair.get(timeout=5)
            yield pair, front.meta
        finally:
            pair.closed = True
            for thread in threads:
                if thread.is_alive():
                    thread.join(timeout=5.5)
