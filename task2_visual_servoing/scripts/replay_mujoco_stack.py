"""离线自由块叠放回放。默认只出诊断，--require-pass 要求所有离线检查通过。"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import json
from math import cos, radians, sin
from pathlib import Path

import mujoco as mj

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.dynamics import ContactModel
from ..sim.scene import Layout, load_scene
from ..sim.trajectory import planned_samples
from ..sim.transport import CANDIDATE, Motion, replay, stack_reference


@dataclass(frozen=True)
class Case:
    name: str
    physics: ContactModel = CANDIDATE
    motion: Motion = Motion()
    perturbation: tuple = (0., 0., 0.)


def cases():
    yield Case("nominal")
    yield Case("baseline", ContactModel())
    for name, values in {
        "friction": (.15, .25, .3, .4, .65, 1.),
        "mass_g": (10., 40., 80.),
        "margin_mm": (0., .75, 1., 1.5),
        "torque_nm": (.075, .15, .3),
        "arm_inertia": (100., 10000.),
        "stiffness": (8.,),
        "solref_ms": (4.,),
    }.items():
        for value in values:
            yield Case(f"{name}={value:g}", replace(CANDIDATE, **{name: value}))
    for name, values in {
        "dt_s": (.0005, .00125, .0025),
        "closed_tick": (1805, 1811),
        "check_s": (1.3,),
        "acceleration": (45,),
        "encoder_stress": (True,),
    }.items():
        for value in values:
            yield Case(f"{name}={value}", motion=Motion(**{name: value}))
    for axis, name in enumerate(("dx_mm", "dy_mm", "dyaw_deg")):
        for value in (-2., 2.):
            delta = tuple(value if i == axis else 0. for i in range(3))
            yield Case(f"{name}={value:g}", perturbation=delta)


def run_batch(job):
    cfg, planned, samples, batch = job
    kin = SO101Kinematics(cfg)
    model, data = load_scene(cfg, kin, "848x530", planned)
    initial = model.qpos0.copy()
    references = {}
    results = []
    for case in batch:
        motion = case.motion
        if motion not in references:
            references[motion] = stack_reference(cfg, kin, samples, motion)
        blue = tuple(x+dx for x, dx in zip(planned.blue, case.perturbation, strict=True))
        if blue != planned.blue:
            # 扰动只改变蓝块初值，规划输入、框和垫台保持原位。
            angle = radians(blue[2])/2
            model.qpos0[6:8] = [v/1000 for v in blue[:2]]
            model.qpos0[9:13] = [cos(angle), 0., 0., sin(angle)]
        try:
            report = replay(cfg, model, data, case.physics, references[motion])
        finally:
            model.qpos0[:] = initial
        results.append(dict(case=asdict(case), **report))
    return results


def run(cfg, layout, samples, suite, jobs):
    if jobs < 1 or not suite or len({case.name for case in suite}) != len(suite):
        raise ValueError("Expected a nonempty suite, unique case names and positive worker count")
    jobs = min(jobs, len(suite))
    groups = [(cfg, layout, samples, suite[i::jobs]) for i in range(jobs)]
    if jobs == 1:
        return run_batch(groups[0])
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        results = {r["case"]["name"]: r for batch in pool.map(run_batch, groups) for r in batch}
    return [results[case.name] for case in suite]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--riser-mm", type=float, default=0.)
    parser.add_argument("--suite", action="store_true", help="整组单因素对照")
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--require-pass", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cfg = load_config()
    layout = Layout(riser_mm=args.riser_mm)
    samples = [(row.phase, row.q) for row in planned_samples(cfg, SO101Kinematics(cfg), layout)]
    scenarios = list(cases()) if args.suite else [Case("nominal")]
    results = run(cfg, layout, samples, scenarios, args.jobs)
    passed = sum(r["simulation_pass"] for r in results)
    output = dict(mujoco=mj.__version__, layout=asdict(layout), planned_steps=len(samples),
                  passed=passed, total=len(results), results=results)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, allow_nan=False, indent=2)+"\n")
    print(f"Simulation checks {passed}/{len(results)}")
    return 2 if args.require_pass and passed < len(results) else 0


if __name__ == "__main__":
    raise SystemExit(main())
