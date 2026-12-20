"""联用低速空爪扫描和快速开合实录，辨识未接触时的夹爪响应。"""

import argparse
from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from ..sim.jaw_drive import JawDrive


@dataclass
class Series:
    label: str
    times: np.ndarray
    actual: np.ndarray
    commands: np.ndarray
    acceleration: int
    sweep: bool = False


def series(label, rows, acceleration, sweep=False):
    times, actual, goal = np.array(rows, dtype=float).T
    # 两种记录都在下发前保存上一指令。用下一行记录恢复本周期目标，不使用下一行反馈。
    return Series(label, times-times[0], actual, np.r_[goal[1:], goal[-1]], acceleration, sweep)


def read_sweep(path):
    rows = []
    with path.open(encoding="utf-8") as fp:
        for line in fp:
            r = json.loads(line)
            rows.append((r["tq"], r["ticks"]["gripper"], r["goal"]))
    if not rows:
        raise ValueError(f"Empty jaw log: {path}")
    data = np.array(rows, dtype=float)
    gaps = np.flatnonzero(np.diff(data[:, 0]) > .25)+1
    return [series(path.parent.name, chunk, 25, True) for chunk in np.split(data, gaps) if len(chunk) >= 5]


def read_motion(path, acceleration):
    # Task 1 只读归档。由同帧百分比与原始反馈核对本机换算，不用目标作反馈。
    records = {}
    reached_contact = False
    with path.open(encoding="utf-8") as fp:
        for line in fp:
            r = json.loads(line)
            if r.get("event") != "motion" or r["step"] not in ("起始张爪", "闭爪夹紧蓝块", "松爪释放蓝块"):
                continue
            tick = r["present_ticks"]["gripper"]
            if abs(1461+15.16*r["gripper_percent"]-tick) > .1:
                raise ValueError(f"Different gripper calibration in {path}")
            if r["step"] == "闭爪夹紧蓝块" and (tick < 1850 or reached_contact):
                # 排除可能开始接触的最后一段。截断后的末条指令不参与评分。
                reached_contact = True
                continue
            goal = round(1461+15.16*r["goal_gripper_percent"])
            records.setdefault(r["step"], []).append((r["elapsed_s"], tick, goal))
    return [series(label, rows, acceleration) for label, rows in records.items() if len(rows) >= 10]


def errors(drive, runs):
    return np.concatenate([(drive.predict(r.times, r.commands, r.actual[0], acceleration=r.acceleration,
                                          sweep=r.sweep)-r.actual)[1:] for r in runs])


def fit(slow, fast):
    if not slow or not fast:
        raise ValueError("Both low-speed and fast trajectory segments are required")
    opt = least_squares(lambda p: errors(JawDrive(*p), slow+fast), [.04, 4., .059, .035, 678., 4050.],
                        bounds=([.003, 0., 0., 0., 100., 675.], [.2, 15., .15, .15, 2500., 22500.]),
                        loss="soft_l1", f_scale=1.5, diff_step=2e-4)
    if not opt.success:
        raise RuntimeError(opt.message)
    return JawDrive(*opt.x.tolist())


def analyze(sweep, fast, validate, changed):
    paths = [p.resolve() for p in (fast, validate, changed)]
    if len(set(paths)) != 3:
        raise ValueError("Expected distinct motion logs")
    groups = [read_sweep(sweep / f"sweep{idx}/samples.jsonl") for idx in (2, 3)]
    groups += [read_motion(p, a) for p, a in zip(paths, (45, 45, 25), strict=True)]
    if not all(groups):
        raise ValueError("Missing usable gripper segments")
    drive = fit(groups[0], groups[2])
    results = []
    for i, runs in enumerate(groups):
        label = runs[0].label if i < 2 else paths[i-2].parent.name
        err = errors(drive, runs)
        results.append(dict(log=label, training=i in (0, 2), acceleration=runs[0].acceleration,
                            segments=len(runs), samples=len(err), rmse_tick=float(np.sqrt(np.mean(err**2))),
                            p95_tick=float(np.percentile(abs(err), 95)), max_tick=float(np.max(abs(err)))))
    # 保留跨档预测误差。另按 25 档唯一快动作分别复算开合，只作敏感性边界。
    sensitivity = {}
    for r in groups[-1]:
        def residual(x):
            adjusted = replace(drive, acceleration_tick_s2=x[0]*45/r.acceleration)
            return errors(adjusted, [r])
        opt = least_squares(residual, [2000.], bounds=([400.], [8000.]), loss="soft_l1", f_scale=1.5)
        sensitivity[r.label] = dict(acceleration_tick_s2=float(opt.x[0]),
                                    rmse_tick=float(np.sqrt(np.mean(opt.fun**2))))
    return dict(drive=asdict(drive), runs=results, in_sample_25=sensitivity)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sweep", type=Path, help="session-20261220-0300")
    parser.add_argument("fast", type=Path, help="010046 motion.jsonl")
    parser.add_argument("validate", type=Path, help="012334 motion.jsonl")
    parser.add_argument("changed", type=Path, help="014443 motion.jsonl")
    print(json.dumps(analyze(**vars(parser.parse_args())), indent=2, allow_nan=False))
