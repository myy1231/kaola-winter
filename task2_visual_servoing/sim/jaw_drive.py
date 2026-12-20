"""离线夹爪空载参考轨迹，单位 s、tick。接触后的实际轴角由物理引擎推进。"""

from dataclasses import dataclass
from math import ceil, copysign, sqrt

import numpy as np


@dataclass(frozen=True)
class JawDrive:
    tau_s: float
    deadband_tick: float
    sweep_delay_s: float
    motion_delay_s: float
    speed_tick_s: float
    acceleration_tick_s2: float

    def __post_init__(self):
        values = (self.tau_s, self.deadband_tick, self.sweep_delay_s, self.motion_delay_s,
                  self.speed_tick_s, self.acceleration_tick_s2)
        if not np.isfinite(values).all() or min(values) < 0 or min(self.tau_s, self.speed_tick_s,
                                                                  self.acceleration_tick_s2) == 0:
            raise ValueError("Invalid jaw response")

    def predict(self, times, commands, initial_tick, *, acceleration, sweep=False, query=None):
        """以 45 档为辨识基准。其他加速度设置按比例外推，不能代替实测。"""
        times, commands = np.asarray(times, float), np.asarray(commands, float)
        query = times if query is None else np.atleast_1d(np.asarray(query, float))
        if (times.ndim != 1 or len(times) < 2 or times.shape != commands.shape or
                not np.isfinite([times, commands]).all() or np.any(np.diff(times) <= 0) or
                query.ndim != 1 or not query.size or not np.isfinite(query).all() or query.max() > times[-1] or
                not np.isfinite([initial_tick, acceleration]).all() or acceleration <= 0):
            raise ValueError("Invalid jaw command schedule")
        stamp, x, v = float(times[0]), float(initial_tick), 0.
        acceleration = self.acceleration_tick_s2 * acceleration/45.
        positions, knots = [x], [stamp]
        for i, duration in enumerate(np.diff(times)):
            pieces = ceil(duration/.002)
            dt = float(duration/pieces)
            target = float(commands[i])
            dv = acceleration*dt
            for j in range(pieces):
                r = target-x
                d = max(abs(r)-self.deadband_tick, 0.)
                goal = copysign(min(self.speed_tick_s, d/self.tau_s, sqrt(2*acceleration*d)), r)
                v += min(max(goal-v, -dv), dv)
                x += v*dt
                positions.append(x)
                knots.append(stamp+(j+1)*dt)
            stamp = times[i+1]
        return np.interp(query-(self.sweep_delay_s if sweep else self.motion_delay_s), knots, positions)
