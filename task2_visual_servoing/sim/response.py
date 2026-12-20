"""离线五轴编码器响应。输入已下发角度，连杆柔度仅在后续 FK 中计算。"""

from bisect import bisect_right
from dataclasses import dataclass

import numpy as np

from ..core.kinematics import JOINTS


def vector(values):
    v = np.array(values, dtype=float)
    if v.shape != (5,) or not np.isfinite(v).all():
        raise ValueError("Expected five finite joint values")
    return v


@dataclass(frozen=True)
class Response:
    tau_s: np.ndarray
    deadband_deg: np.ndarray
    gravity_deg_per_nm: np.ndarray
    delay_s: np.ndarray

    def __post_init__(self):
        for key in ("tau_s", "deadband_deg", "gravity_deg_per_nm", "delay_s"):
            value = vector(getattr(self, key))
            if (value < 0).any() or (key == "tau_s" and (value == 0).any()):
                raise ValueError(f"Invalid response parameter {key}")
            value.setflags(write=False)
            object.__setattr__(self, key, value)

    @classmethod
    def reference(cls):
        return cls(np.full(5, .038), np.zeros(5), np.zeros(5), np.zeros(5))

    def record(self):
        return dict(joints=list(JOINTS), tau_s=self.tau_s.tolist(), deadband_deg=self.deadband_deg.tolist(),
                    gravity_deg_per_nm=self.gravity_deg_per_nm.tolist(), delay_s=self.delay_s.tolist())

    @classmethod
    def parse(cls, data):
        if data["joints"] != list(JOINTS):
            raise ValueError("Incompatible joint order")
        return cls(data["tau_s"], data["deadband_deg"], data["gravity_deg_per_nm"], data["delay_s"])

    def advance(self, current, goal, dt):
        residual = goal - current
        travel = residual - np.clip(residual, -self.deadband_deg, self.deadband_deg)
        return current - np.expm1(-np.maximum(dt, 0.)/self.tau_s)*travel


class EncoderPlant:
    """虚拟时钟按秒。命令分段保持，每轴有独立纯延迟，可回查历史曝光时刻。"""

    def __init__(self, kin, initial_deg, response):
        self.kin, self.response = kin, response
        self.times = [0.]
        self.states = [vector(initial_deg)]
        self.goals = [self.states[0].copy()]

    def at(self, t):
        if not np.isfinite(t):
            raise ValueError("Nonfinite query time")
        effective = t-self.response.delay_s
        current, goal, dt = np.empty((3, 5))
        for i, stamp in enumerate(effective):
            j = max(0, bisect_right(self.times, stamp)-1)
            current[i], goal[i], dt[i] = self.states[j][i], self.goals[j][i], stamp-self.times[j]
        return self.response.advance(current, goal, dt)

    def command(self, t, goal):
        if not np.isfinite(t) or t < self.times[-1]:
            raise ValueError("Nonfinite or out-of-order command")
        target = vector(goal)
        torque = self.kin.gravity_torques_nm(target*self.kin.sign+self.kin.offset)
        # 以各轴延迟前的共同命令时钟推进。仅查询时对每轴分别平移时间。
        current = self.response.advance(self.states[-1], self.goals[-1], t-self.times[-1])
        self.states.append(current)
        self.goals.append(target + torque*self.response.gravity_deg_per_nm)
        self.times.append(t)
