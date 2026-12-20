"""Scan prescribed P1 trajectories. A clear retreat is not a validated grasp or release."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import json

import mujoco as mj
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.contacts import contact_kind, finger_kind
from ..sim.scene import Layout, load_scene
from ..sim.trajectory import planned_samples
from .check_mujoco_trajectory import _cube_distance_mm, forward_sample


FIELD = Layout((308.04, 82.34, -19.78), (292.38, -70.95, 24.91), None, (289.59, -61.20, -17.38))
# 18:55 blue contour anchor, 18:57 green check. Assume the frame has not moved since 18:42.
FAR = replace(FIELD, blue=(317.71, 140.30, 2.21), green=(292.45, -71.07, 25.29))


def layouts():
    yield "default", Layout()
    yield "field", FIELD
    yield "far", FAR
    yield "far_blue_only", replace(FIELD, blue=FAR.blue)
    yield "centered", replace(FIELD, green=(*FIELD.target[:2], FIELD.green[2]))
    for dx in (-10, 10):
        yield f"green_x{dx:+}", replace(FIELD, green=(FIELD.green[0]+dx, *FIELD.green[1:]))


def cases():
    for name, layout in layouts():
        for yaw in sorted({*range(-45, 45, 5), -17.38, 24.91, layout.green[2]}):
            yield name, replace(layout, green=(*layout.green[:2], yaw))


def boundary_cases():
    """Repeat selected controls with finer steps where the sampled contact state changes."""
    angles = {
        "field": (-44.99, -44.9, -44, -43, -42, -41, 5, 6, 7, 8, 9, 44, 44.9, 45),
        "far": (-44.99, -44.9, -44, 24, 25, 25.1, 25.2, 25.3, 25.4, 26, 44, 44.9, 45),
        "far_blue_only": (25.1, 25.2, 25.3, 25.4, 26),
    }
    for name, layout in layouts():
        for yaw in angles.get(name, ()):
            yield name, replace(layout, green=(*layout.green[:2], yaw))


def separation_mm(model, data, cube, finger):
    """Positive projection gaps certify separation independently of mj_geomDistance.

    Try box face and edge-cross-edge axes. For a mesh, project all vertices
    (also bounds its convex hull). A nonpositive result is inconclusive.
    """
    a = data.geom_xmat[cube].reshape(3, 3)
    b = data.geom_xmat[finger].reshape(3, 3)
    cross = np.cross(a.T[:, None], b.T[None, :]).reshape(-1, 3)
    axes = np.vstack([a.T, b.T, cross])
    axes = axes[np.linalg.norm(axes, axis=1) > 1e-8]
    axes /= np.linalg.norm(axes, axis=1, keepdims=True)
    center = axes @ (data.geom_xpos[finger] - data.geom_xpos[cube])
    radius = abs(axes @ a) @ model.geom_size[cube]
    local = axes @ b
    kind = model.geom_type[finger]
    size = model.geom_size[finger]
    if kind == mj.mjtGeom.mjGEOM_MESH:
        mesh = model.geom_dataid[finger]
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
        projected = local @ vertices.T
        gap = np.maximum(center + projected.min(axis=1), -center - projected.max(axis=1))
    elif kind == mj.mjtGeom.mjGEOM_BOX:
        gap = abs(center) - abs(local) @ size
    elif kind == mj.mjtGeom.mjGEOM_SPHERE:
        gap = abs(center) - size[0]
    elif kind == mj.mjtGeom.mjGEOM_CAPSULE:
        gap = abs(center) - size[0] - abs(local[:, 2])*size[1]
    else:
        raise ValueError("Unsupported finger geometry")
    return float(np.max(gap-radius)*1000)


def inspect(case):
    name, layout = case
    row = dict(name=name, layout=asdict(layout), yaw_deg=layout.green[2])
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    try:
        samples = list(planned_samples(cfg, kin, layout))
    except ValueError as exc:
        return dict(row, status="unplanned", reason=str(exc))
    model, data = load_scene(cfg, kin, "848x530", layout)
    retreat_q = np.array([s.q for s in samples if s.phase == "retreat"])
    if not len(retreat_q):
        raise ValueError("No retreat samples")
    xy = np.array([kin.forward_tcp(q)[:2, 3] for q in retreat_q])
    row.update(retreat_samples=len(retreat_q), f5_span_deg=float(np.ptp(retreat_q[:, 4])),
               max_tcp_xy_from_first_mm=float(np.linalg.norm(xy-xy[0], axis=1).max()))
    other = Counter()
    hits = []
    gaps = {}
    unresolved = []
    verified = []
    cube = model.geom("blue_cube_geom").id
    fingers = [(j, finger_kind(model, model.geom(j))) for j in range(model.ngeom)
               if model.geom_group[j] in (3, 4) and finger_kind(model, model.geom(j))]
    for i, sample in enumerate(samples):
        forward_sample(model, data, kin, sample)
        retreat = sample.phase == "retreat"
        if retreat:
            for j, finger in fingers:
                try:
                    gap = _cube_distance_mm(model, data, cube, j)
                except ValueError:
                    gap = 0.
                method = "distance"
                if gap == 0.:
                    gap = separation_mm(model, data, cube, j)
                    record = dict(index=i, geom=j, lower_bound_mm=gap)
                    if gap <= 1e-6:
                        unresolved.append(record)
                        continue
                    verified.append(record)
                    method = "projection_lower_bound"
                if finger not in gaps or gap < gaps[finger]["mm"]:
                    gaps[finger] = dict(mm=gap, index=i, method=method)
        for contact in data.contact:
            if contact_kind(model, contact.geom, sample.phase) != "forbidden":
                continue
            if not retreat:
                other[sample.phase] += 1
                continue
            geoms = [model.geom(j) for j in contact.geom]
            hits.append(dict(index=i, depth_mm=float(-1000*contact.dist),
                             pair=[g.name or f"geom#{g.id}" for g in geoms],
                             fingers=[finger_kind(model, g) for g in geoms if finger_kind(model, g)]))
    status = "contact" if hits else ("uncertain" if unresolved else "clear")
    return dict(row, status=status, samples=len(samples), unresolved=unresolved, verified=verified,
                other_forbidden_contacts=other, closest=gaps, hit_samples=len({h["index"] for h in hits}),
                first=hits[0] if hits else None, peak=max(hits, key=lambda h: h["depth_mm"], default=None))


def scan(workers, boundaries=False):
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(inspect, boundary_cases() if boundaries else cases()))
    return dict(counts=Counter(r["status"] for r in rows), rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--boundaries", action="store_true", help="Run the separate yaw refinement set")
    args = parser.parse_args()
    print(json.dumps(scan(args.workers, args.boundaries), indent=2, allow_nan=False))
