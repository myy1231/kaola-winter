"""检查独立场景 Home 布局和视域，可导出带 home 关键帧的本机 MJCF。"""

import argparse
from dataclasses import asdict, replace
from itertools import product
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.geometry import camera_pose, lenses, numbers
from ..sim.scene import HISTORICAL, Layout, load_scene, scene_xml


def inspect_scene(cfg, layout, profile, export=None):
    kin = SO101Kinematics(cfg)
    model, data = load_scene(cfg, kin, profile, layout)
    if export is not None:
        root = ET.fromstring(scene_xml(cfg, kin, profile, layout))
        ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="home",
                      qpos=numbers(data.qpos), ctrl=numbers(data.ctrl))
        ET.indent(root)
        with export.open("x", encoding="utf-8") as stream:
            stream.write(ET.tostring(root, encoding="unicode"))
        model = mj.MjModel.from_xml_path(str(export))
        data = mj.MjData(model)
        mj.mj_resetDataKeyframe(model, data, model.key("home").id)
        mj.mj_forward(model, data)
    views = {}
    for name, lens in lenses(cfg, profile).items():
        views[name] = {}
        for color in ("blue", "green"):
            geom = data.geom(color + "_cube_geom")
            offsets = np.array(list(product((-1, 1), repeat=3))) * model.geom(geom.id).size
            corners = (geom.xpos + offsets @ geom.xmat.reshape(3, 3).T)*1000
            uv = lens.project(corners, camera_pose(data, name))
            views[name][color] = int(np.count_nonzero(
                ((uv >= 0) & (uv < [lens.width, lens.height])).all(axis=1)))
    overlaps = [{"geoms": [model.geom(i).name for i in contact.geom], "depth_mm": -1000*contact.dist}
                for contact in data.contact if contact.dist < -1e-8]
    return dict(layout=asdict(layout), profile=profile, in_frame_corners=views, overlaps=overlaps,
                passed=not overlaps and all(n == 8 for view in views.values() for n in view.values()))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("848x530", "1280x800"), default="848x530")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--historical", action="store_true")
    mode.add_argument("--riser-mm", type=float, default=0.)
    parser.add_argument("--export", type=Path, help="new .xml path (absolute meshdir)")
    args = parser.parse_args()
    layout = HISTORICAL if args.historical else replace(Layout(), riser_mm=args.riser_mm)
    result = inspect_scene(load_config(), layout, args.profile, args.export)
    print(json.dumps(result, indent=2))
    return int(not result["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
