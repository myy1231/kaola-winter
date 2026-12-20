"""用 Gemini 实拍的板边四角检查腕部实体。角点只用于评分，不解相机位姿。"""

import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.geometry import CV_TO_GL, MOUNT_PLATE_MM, camera_pose, lenses, pose_mm, set_arm
from ..sim.scene import Layout, load_scene

ANNOTATIONS = Path(__file__).resolve().parents[1] / "sim/data/wrist_board_20261218.csv"


def measure(cfg):
    kin = SO101Kinematics(cfg)
    lens = lenses(cfg, "1280x800")["gemini305"]
    model, data = load_scene(cfg, kin, "1280x800", Layout())
    pcb = model.geom("wrist_camera_pcb")
    side, thickness = pcb.size[[0, 2]] * 2000
    # 以模块背面为 Z=0，局部 (+Y, -X) 角开始，按相机模块的轴序标点。
    corners = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) / 2
    errors = {}
    with ANNOTATIONS.open(encoding="utf-8") as fp:
        for row in csv.DictReader(fp):
            q = [float(row[f"q{i}_deg"]) for i in range(1, 6)]
            uv = np.array([[float(row[f"{k}{i}_px"]) for k in "uv"] for i in range(1, 5)])
            set_arm(model, data, kin, q, cfg["grip_open"])
            mj.mj_forward(model, data)
            body = data.body("wrist_camera_module")
            back = pose_mm(body.xpos, body.xmat)
            # 原 Task 1 安装原点与 a50149e 光心对齐方案，两者仅作负对照。
            front = back.copy()
            front[:3, 3] -= back[:3, 2] * (MOUNT_PLATE_MM + thickness)
            legacy = camera_pose(data, "wrist_cam") @ CV_TO_GL
            legacy[:3, 3] += 24.5 * legacy[:3, 2]
            session = errors.setdefault(row["session"], {})
            for name, pose, edge in (("optical", legacy, side), ("front", front, side),
                                     ("back_32", back, 32.), ("model", back, side)):
                points = corners @ pose[:3, :3].T * edge + pose[:3, 3]
                pixels = lens.project(points, camera_pose(data, "gemini305"))
                session.setdefault(name, []).append(np.linalg.norm(pixels - uv, axis=1))
    return {
        key: dict(poses=len(values["model"]),
                  rmse_px={k: float(np.sqrt(np.mean(np.square(v)))) for k, v in values.items()})
        for key, values in errors.items()
    }


if __name__ == "__main__":
    print(json.dumps(measure(load_config()), indent=2, allow_nan=False))
