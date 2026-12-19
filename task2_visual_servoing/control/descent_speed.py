"""按相机接收时刻复核缓降测速，保留两帧差分作即时拦截。"""

from collections import deque

import numpy as np


class SpeedReview:
    """连续三帧做带截距的 XY 直线拟合。丢失连续性后重建窗口。"""

    def __init__(self, settings: dict):
        self.limit = settings["push_speed_mm_s"]
        self.settle = settings["settle_speed_mm_s"]
        self.timeout = settings["lost_s"]
        self.samples = deque(maxlen=3)
        self.pending_since = None
        self.trend = None

    def reset(self):
        self.samples.clear()
        self.pending_since = self.trend = None

    def fit(self, stamp: float, xy: np.ndarray) -> float | None:
        """只更新趋势，不执行暂停判定，供单独的三帧对照组使用。"""
        if self.samples and stamp <= self.samples[-1][0]:
            return self.trend
        self.samples.append((stamp, xy.copy()))
        if len(self.samples) == 3:
            times, points = zip(*self.samples)
            t = np.asarray(times) - np.mean(times)
            self.trend = float(np.linalg.norm(t @ (np.asarray(points) - points[0])) / (t @ t))
        return self.trend

    def update(self, now: float, stamp: float, xy: np.ndarray, speed: float | None) -> str:
        """返回 pass、hold 或 retreat。调用方须先检查位置、时效、速度有效性等硬保护。"""
        if self.pending_since is not None and now - self.pending_since >= self.timeout:
            return "retreat"
        if self.samples and stamp <= self.samples[-1][0]:
            return "hold" if self.pending_since is not None else "pass"
        if speed is None:
            self.reset()
        self.fit(stamp, xy)
        if speed is None:
            return "hold"
        if self.pending_since is None:
            if speed <= self.limit and (self.trend is None or self.trend <= self.limit):
                return "pass"
            # 初次超限先保持。瞬时值和拟合值共享最新样本，不能作为两份证据。
            self.pending_since = now
        elif self.trend is not None and self.trend > self.limit and speed > self.settle:
            return "retreat"
        elif speed <= self.settle and self.trend is not None and self.trend <= self.settle:
            self.pending_since = None
            return "pass"
        return "hold"
