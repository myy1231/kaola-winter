"""单块桌面示范的六轴目标。只做计算，无总线写操作。"""

import numpy as np

from .station import MOTORS

# isort: split
from kaola_arm.geometry import forward, model_mapping, validate_path

DEG = 360 / 4095
# 只在已核实 1461～2977 刻度和 220 力矩限制的蓝臂使用。
CLOSE, OPEN = 1792, 2150


class TableTrial:
    def __init__(self, station, bounds, origin, pose):
        self.station = station
        self.bounds = bounds
        self.origin = np.array([origin[m] for m in MOTORS])
        self.pose = pose.copy()
        g = station["geometry"]
        self.sign, self.zero = model_mapping(g)
        self.tcp = np.array(g["tcp_offset_mm"])
        self.floor = g["pick"]["work_z_mm"]
        self.opened = False
        self.hint = ""
        if (
            not 16 <= self.floor <= 20
            or station["gripper_ticks"]["close_goal_tick"] != CLOSE
        ):
            raise ValueError("工位抓取高度或闭爪刻度已变更")

    def tool(self, q):
        return forward(q[:5] * self.sign + self.zero, self.tcp)

    def allowed(self, q):
        lo, hi = self.bounds
        if np.any(q < lo) or np.any(q > hi):
            return False
        tool = self.tool(q)
        x, y, z = tool[:3, 3]
        # 桌边和侧边留余量。低位限制夹爪倾斜，防止侧着下探。
        return (
            165 <= x <= 380
            and abs(y) <= 190
            and self.floor <= z <= 260
            and (z > 60 or (tool[2, 2] < -0.65 and abs(tool[2, 0]) < 0.25))
        )

    def step(self, last, actual, delta):
        if not np.isfinite(delta).all():
            raise ValueError("灰臂反馈异常")
        prev = np.array([last[m] for m in MOTORS])
        measured = np.array([actual[m] for m in MOTORS])
        lag = np.array([60] * 5 + [76])
        if np.any(abs(prev - measured) > lag):
            raise RuntimeError("从臂跟随滞后，停止下发")
        current = self.pose[:5] + (measured[:5] - self.origin[:5]) * DEG
        previous = self.pose[:5] + (prev[:5] - self.origin[:5]) * DEG
        z = self.tool(current)[2, 3]
        if z < 7:
            raise RuntimeError("夹持中心过低，停止下发")
        change = self.origin[:5] + np.rint(delta[:5] / DEG).astype(int) - prev[:5]
        # 统一缩放五轴增量，避免单独裁剪使末端绕行。低位进一步限速。
        limit = 5 if z < 65 else 14
        largest = max(abs(change))
        if largest * DEG > 18:
            raise RuntimeError("主臂超前超过 18°，停止追赶")
        scale = min(1.0, limit / max(largest, 1))
        self.hint = "请放慢，等蓝臂跟上" if largest * DEG > 6 else ""
        goal = prev.copy()
        for _ in range(6):
            step = np.rint(change * scale).astype(int)
            candidate = previous + step * DEG
            if self.allowed(candidate) and np.all(
                abs(prev[:5] + step - measured[:5]) <= lag[:5]
            ):
                goal[:5] += step
                break
            scale *= 0.5
            self.hint = "已到范围边缘，请略往回调"
        # 张开到抓取下限后不再允许夹爪向机械零位加压。开度随手柄变化。
        self.opened |= bool(prev[-1] >= CLOSE)
        low = CLOSE if self.opened else self.origin[-1]
        requested = np.clip(
            self.origin[-1] + round(delta[-1] * 1.5 * 1516 / 100), low, OPEN
        )
        goal[-1] = np.clip(
            requested,
            max(prev[-1] - 30, measured[-1] - 76),
            min(prev[-1] + 30, measured[-1] + 76),
        )
        end = self.pose[:5] + (goal[:5] - self.origin[:5]) * DEG
        validate_path(self.station, previous, end, bounds=self.bounds)
        return dict(zip(MOTORS, goal.tolist(), strict=True))
