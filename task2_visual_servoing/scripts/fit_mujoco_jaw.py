"""只读复核 2026-12-20 空爪实录。用闭合方向拟合 MJCF 角度，用回程独立评分。"""

import argparse
import json
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.geometry import set_arm
from ..sim.scene import Layout, load_scene
from ..sim.trajectory import planned_samples
from .check_mujoco_trajectory import finger_distances_mm


def fit_tick_angle(ticks, angles):
    """仅对采样范围内的空爪做线性插值。以 1800 tick 为参数参考点。"""
    x, y = np.asarray(ticks, float), np.asarray(angles, float)
    if (x.ndim != 1 or y.shape != x.shape or len(x) < 3 or not np.isfinite([x, y]).all()
            or np.ptp(x) < 200):
        raise ValueError("Insufficient tick coverage")
    slope, intercept = np.polyfit(x - 1800, y, 1)
    if slope <= 0:
        raise ValueError("Unexpected gripper direction")
    return float(slope), float(intercept)


class JawView:
    """仅适用于本次固定机位及 Home 姿态。只渲染活动指的外观网格。"""

    def __init__(self, cfg, kin, camera):
        self.model, self.data = load_scene(cfg, kin, "1280x800", Layout())
        self.kin = kin
        mesh = self.model.mesh("moving_jaw_so101_v1").id
        ids = np.flatnonzero((self.model.geom_dataid == mesh) & (self.model.geom_group == 2))
        self.geom, = ids
        self.model.geom_group[self.geom] = 5
        self.groups = np.array([0, 0, 0, 0, 0, 1], np.uint8)
        # 固定框只截取指尖与指身，避开转轴、固定指和背景上的机械臂。
        self.v, self.u = np.mgrid[170:290, 340:494]
        pixels = np.c_[self.u.ravel(), self.v.ravel()].astype(float)
        xy = cv2.undistortPointsIter(pixels[:, None], camera["K"], camera["dist"], None, None,
                                     (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-9))
        pose = camera["T_base_ext"]
        self.origin = pose[:3, 3].copy()/1000
        rays = np.c_[xy[:, 0], np.ones(len(xy))] @ pose[:3, :3].T
        self.rays = (rays / np.linalg.norm(rays, axis=1)[:, None]).ravel()
        self.ids = np.empty(len(xy), np.int32)
        self.distances = np.empty(len(xy))

    def mask(self, angle):
        self.data.joint("gripper").qpos[0] = np.deg2rad(angle)
        mj.mj_forward(self.model, self.data)
        mj.mj_multiRay(self.model, self.data, self.origin, self.rays, self.groups,
                       1, -1, self.ids, self.distances, len(self.ids), 2.)
        return self.ids.reshape(self.v.shape) == self.geom

    def score(self, observed, angle):
        predicted = self.mask(angle)
        return float(np.sum(predicted & observed) / np.sum(predicted | observed))

    def measure(self, path):
        records = json.loads(path.read_text(encoding="utf-8"))
        ticks = [r["ticks"]["gripper"] for r in records]
        if len(ticks) != 6 or np.ptp(ticks) > 2:
            raise ValueError(f"Unsettled feedback in {path}")
        pose = np.array(records[-1]["position"])
        set_arm(self.model, self.data, self.kin, pose[:5], pose[5])
        nominal = float(np.degrees(self.data.joint("gripper").qpos[0]))
        image = cv2.imread(str(path.with_suffix(".png")))
        if image is None or image.shape[:2] != (800, 1280):
            raise ValueError(f"Missing 1280x800 image for {path}")
        hsv = cv2.cvtColor(image[self.v, self.u], cv2.COLOR_BGR2HSV)
        # 诊断蓝色打印件，独立于方块 HSV 阈值。
        observed = cv2.inRange(hsv, (90, 100, 45), (130, 255, 255)) != 0
        if not observed.any():
            raise ValueError(f"Empty jaw mask for {path}")
        candidates = np.arange(nominal-10, nominal+21, 2.)
        best = max(candidates, key=lambda a: self.score(observed, a))
        if best in (candidates[0], candidates[-1]):
            raise ValueError(f"Angle search reached boundary for {path}")
        angle = max(np.arange(best-2, best+2.01, .2), key=lambda a: self.score(observed, a))
        row = dict(sample=path.stem, tick=float(np.median(ticks)), nominal_deg=nominal,
                   observed_deg=float(angle), nominal_iou=self.score(observed, nominal),
                   best_iou=self.score(observed, angle))
        return row, observed


def probe_grip(cfg, kin, rows, slope, intercept):
    """对照默认规划闭爪末端。仅比较处于夹持区间内的实测空爪反馈。"""
    layout = Layout()
    model, data = load_scene(cfg, kin, "1280x800", layout)
    closed = None
    for sample in planned_samples(cfg, kin, layout):
        if sample.phase == "close":
            closed = sample
        if sample.phase == "lift":
            break
    if closed is None:
        raise ValueError("Missing nominal close pose")
    quat = np.roll(Rotation.from_matrix(closed.blue[:3, :3]).as_quat(), 1)
    data.joint("blue_cube_free").qpos[:] = np.r_[closed.blue[:3, 3]/1000, quat]
    low, high = cfg["gripper_ticks"]["holding_tick_range"]
    result = []
    for row in rows:
        tick = row["tick"]
        if low <= tick <= high:
            set_arm(model, data, kin, closed.q, closed.opening)
            gaps = dict(tick=tick)
            for name, angle in (("nominal_mm", row["nominal_deg"]),
                                ("candidate_mm", slope*(tick-1800)+intercept)):
                data.joint("gripper").qpos[0] = np.deg2rad(angle)
                mj.mj_forward(model, data)
                gaps[name] = finger_distances_mm(model, data)
            result.append(gaps)
    return result


def analyze(folder: Path) -> dict:
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    rows = []
    for session, count in (("sweep2", 3), ("sweep3", 9)):
        source = folder/session
        with np.load(source/"camera.npz", allow_pickle=False) as camera:
            view = JawView(cfg, kin, camera)
        paths = sorted(source.glob("??_????.json"))
        if len(paths) != count:
            raise ValueError(f"Expected {count} steady samples in {source}")
        for path in paths:
            row, observed = view.measure(path)
            row["session"] = session
            rows.append(row)
            if len(rows) == 7:
                slope, intercept = fit_tick_angle([r["tick"] for r in rows], [r["observed_deg"] for r in rows])
            if len(rows) > 7:
                prediction = slope*(row["tick"] - 1800) + intercept
                row.update(predicted_deg=prediction, predicted_iou=view.score(observed, prediction))
    test = rows[7:]
    return dict(slope_deg_per_tick=slope, angle_at_1800_deg=intercept,
                train_tick_bounds=[min(r["tick"] for r in rows[:7]), max(r["tick"] for r in rows[:7])],
                return_nominal_mean_iou=float(np.mean([r["nominal_iou"] for r in test])),
                return_predicted_mean_iou=float(np.mean([r["predicted_iou"] for r in test])),
                return_angle_mae_deg=float(np.mean([abs(r["predicted_deg"]-r["observed_deg"]) for r in test])),
                probe=probe_grip(cfg, kin, rows, slope, intercept), rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(analyze(parser.parse_args().folder), indent=2, allow_nan=False))
