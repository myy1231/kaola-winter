"""离线分离张爪 FK 遮罩和实际网格遮挡对盲区下探守卫的影响。"""

import argparse
import json

import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import State
from ..core.kinematics import SO101Kinematics
from ..sim.scene import Layout
from ..sim.sensors import Cameras
from ..sim.trajectory import planned_samples
from .run_task2_pick_stack import _pick_machine


def plunge_samples(cfg, kin, layout):
    path = []
    hover = pregrasp = None
    for index, sample in enumerate(planned_samples(cfg, kin, layout)):
        if sample.phase == "pick_hover":
            hover = sample.q
        if sample.phase == "descent":
            pregrasp = sample.q
        if sample.phase == "plunge":
            path.append((index, sample.q))
        if sample.phase == "close":
            break
    if not path or hover is None or pregrasp is None:
        raise ValueError("Missing hover, descent or plunge in planned path")
    return hover, pregrasp, path


def inspect_plunge(*, profile="848x530", riser_mm=0., yaw_deg=8.):
    if not 0 <= riser_mm <= 30 or not 0 <= yaw_deg < 90:
        raise ValueError("Expected a 0–30 mm riser and yaw in [0, 90) degrees")
    cfg = load_config()
    cfg["gemini305"]["profile"] = [*map(int, profile.split("x")), 30]
    kin = SO101Kinematics(cfg)
    layout = Layout(blue=(*Layout().blue[:2], yaw_deg), riser_mm=riser_mm)
    target = np.r_[layout.blue[:2], cfg["geometry"]["table_z_mm"] + kin.cube_edge_mm + riser_mm]
    hover, pregrasp, path = plunge_samples(cfg, kin, layout)

    # 每点都给守卫一帧同姿态、无延迟的新观测。即使已拒绝，仍离线检查余下的规划点。
    results = {}
    for backend in ("light", "mesh"):
        camera = Cameras(cfg, kin, backend, 7, layout.blue[2])
        for masked in (False, True):
            machine = _pick_machine(cfg, kin, kin.bounds, False)
            machine.state = State.FINAL_GRASP
            machine._plunge_xy = kin.forward_tcp(pregrasp)[:2, 3]
            initial = camera.external(0., target, hover, hover, diagnostic_without_mask=not masked)
            if machine._external(0., initial) is None:
                raise ValueError("No valid initial Gemini anchor")
            machine._descent_external = initial.center_xyz_base_mm.copy()
            rows = []
            for index, q in path:
                # 虚拟时间只用于零帧龄检查，采样密度来自规划器。
                stamp = index / cfg["motion"]["control_hz"]
                ext = camera.external(stamp, target, q, q, diagnostic_without_mask=not masked)
                accepted = machine.final_grasp_observation_ok(stamp, q, None, ext)
                shift = None if ext is None else float(np.linalg.norm(ext.center_xyz_base_mm-machine._descent_external))
                reason = None
                if not accepted:
                    if ext is None:
                        reason = "no_detection"
                    elif machine._external(stamp, ext) is None:
                        reason = "invalid_estimate"
                    elif shift > cfg["state_machine"]["push_shift_mm"]:
                        reason = "shift"
                    else:
                        reason = "tcp_corridor"
                rows.append(dict(index=index, tcp_z_mm=float(kin.forward_tcp(q)[2, 3]), feedback_deg=q.tolist(),
                                 shift_mm=shift, confidence=None if ext is None else float(ext.confidence),
                                 reason=reason, **camera.stats[-1]))
            name = backend + ("_fk" if masked else "_no_fk")
            rejected = [r for r in rows if r["reason"]]
            results[name] = dict(anchor_mm=machine._descent_external.tolist(), rejected=len(rejected),
                                 first_rejected=rejected[0] if rejected else None, rows=rows)
    return dict(profile=profile, riser_mm=riser_mm, yaw_deg=yaw_deg, samples=len(path), cases=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("848x530", "1280x800"), default="848x530")
    parser.add_argument("--riser-mm", type=float, default=0.)
    parser.add_argument("--yaw-deg", type=float, default=8.)
    print(json.dumps(inspect_plunge(**vars(parser.parse_args())), indent=2, allow_nan=False))
