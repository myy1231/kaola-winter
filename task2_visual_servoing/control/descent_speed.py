"""按相机接收时刻复核缓降测速，保留两帧差分作即时拦截。"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SpeedReviewResult:
    """当前控制周期的复核结果，独立于换态时清空的测速窗口。"""

    status: str = "idle"
    trend: float | None = None
    verdict: str | None = None
    reason: str | None = None


class SpeedReview:
    """瞬时测速与多帧线性拟合趋势联合复核；丢失连续性后重建窗口。"""

    def __init__(self, settings: dict):
        review_cfg = settings.get("descent_speed_review") or {}
        self.limit = float(settings["push_speed_mm_s"])
        self.resume_speed = float(review_cfg.get("resume_speed_mm_s", settings["settle_speed_mm_s"]))
        # 保留 settle 属性名，兼容既有测试与离线脚本。
        self.settle = self.resume_speed
        self.confirm_instant = float(review_cfg.get("confirm_instant_mm_s", settings["settle_speed_mm_s"]))
        self.timeout = float(review_cfg.get("confirm_timeout_s", settings["lost_s"]))
        self.window_frames = int(review_cfg.get("window_frames", 3))
        self.max_sample_span_s = float(review_cfg.get("max_sample_span_s", 0.35))
        self.samples: deque[tuple[float, np.ndarray]] = deque(maxlen=self.window_frames)
        self.pending_since: float | None = None
        self.trend: float | None = None
        self.last_instant: float | None = None
        self.last_verdict: str = "idle"
        self.last_reason: str = ""
        self._last_fast_step: np.ndarray | None = None

    def reset(self) -> None:
        self.samples.clear()
        self.pending_since = self.trend = self.last_instant = self._last_fast_step = None
        self.last_verdict = "idle"
        self.last_reason = ""

    def seed(self, stamp: float, xy: np.ndarray) -> None:
        """进入缓降时写入起始锚点样本，消除头两帧无多帧趋势的空窗。"""
        self.reset()
        self.samples.append((float(stamp), np.asarray(xy, dtype=float).copy()))

    def fit(self, stamp: float, xy: np.ndarray) -> float | None:
        """只更新多帧趋势速度（mm/s），不执行暂停判定，供单独的多帧对照组使用。"""
        if self.samples and stamp <= self.samples[-1][0]:
            return self.trend
        self.samples.append((float(stamp), np.asarray(xy, dtype=float).copy()))
        while len(self.samples) > 1 and self.samples[-1][0] - self.samples[0][0] > self.max_sample_span_s:
            self.samples.popleft()
        if len(self.samples) >= self.window_frames:
            times, points = zip(*self.samples)
            t = np.asarray(times, dtype=float) - np.mean(times)
            denom = float(t @ t)
            if denom > 0.0:
                pts = np.asarray(points, dtype=float)
                self.trend = float(np.linalg.norm(t @ (pts - pts[0])) / denom)
            else:
                self.trend = None
        else:
            self.trend = None
        return self.trend

    @staticmethod
    def _same_direction(a: np.ndarray | None, b: np.ndarray | None, min_cos: float = 0.3) -> bool:
        if a is None or b is None:
            return False
        na = float(np.linalg.norm(a))
        nb = float(np.linalg.norm(b))
        return na > 1e-6 and nb > 1e-6 and float((a @ b) / (na * nb)) > min_cos

    def status_name(self) -> str:
        """返回供 motion.jsonl 记录的简洁复核状态。"""
        if self.last_verdict == "retreat":
            return "expired" if self.last_reason == "review_timeout" else "confirmed"
        if self.pending_since is not None:
            return "pending"
        return "idle"

    def snapshot(self) -> SpeedReviewResult:
        return SpeedReviewResult(self.status_name(), self.trend, self.last_verdict, self.last_reason)

    def update(self, now: float, stamp: float, xy: np.ndarray, speed: float | None) -> str:
        """返回 pass、hold 或 retreat。调用方须先检查位置、时效、速度有效性等硬保护。"""
        if self.pending_since is not None and now - self.pending_since >= self.timeout:
            self.last_verdict = "retreat"
            self.last_reason = "review_timeout"
            return "retreat"
        if self.samples and stamp <= self.samples[-1][0]:
            if self.pending_since is not None:
                self.last_verdict = "hold"
                self.last_reason = "duplicate_stamp_hold"
                return "hold"
            self.last_verdict = "pass"
            self.last_reason = "ok"
            return "pass"
        prev_xy = self.samples[-1][1].copy() if self.samples else None
        xy_arr = np.asarray(xy, dtype=float)
        if speed is None:
            self.reset()
            self.fit(stamp, xy_arr)
            self.last_verdict = "hold"
            self.last_reason = "velocity_missing_hold"
            return "hold"

        self.last_instant = float(speed)
        # 只比较相邻新帧的超速位移。缓存帧不推进，中间任一未超速步都打断连续性。
        previous_fast_step = self._last_fast_step
        self._last_fast_step = xy_arr - prev_xy if speed > self.limit and prev_xy is not None else None
        self.fit(stamp, xy_arr)

        if self.pending_since is None:
            if speed <= self.limit and (self.trend is None or self.trend <= self.limit):
                self.last_verdict = "pass"
                self.last_reason = "ok"
                return "pass"
            # 初次超限先保持。瞬时值和拟合值共享最新样本，不能作为两份证据。
            self.pending_since = now
            self.last_verdict = "hold"
            self.last_reason = "speed_spike_hold"
            return "hold"

        # 复核期收到独立新帧：多帧趋势确认超速，或连续两帧同向超速均立即确认回退。
        if self.trend is not None and self.trend > self.limit and speed > self.confirm_instant:
            self.last_verdict = "retreat"
            self.last_reason = "confirmed_motion"
            return "retreat"
        if self._same_direction(previous_fast_step, self._last_fast_step):
            self.last_verdict = "retreat"
            self.last_reason = "confirmed_sustained_speed"
            return "retreat"
        if speed <= self.resume_speed and self.trend is not None and self.trend <= self.resume_speed:
            self.pending_since = None
            self.last_verdict = "pass"
            self.last_reason = "resumed"
            return "pass"
        self.last_verdict = "hold"
        self.last_reason = "confirming_hold"
        return "hold"
