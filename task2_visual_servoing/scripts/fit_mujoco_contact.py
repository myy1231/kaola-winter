"""用 12 月 18 日历史闭爪试验筛选有效接触参数，持物读数及松爪位移分开检查。"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from itertools import product
import json
from pathlib import Path

import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics, wrap_angle_90
from ..sim.dynamics import DATA, ContactModel, Reference, simulate
from ..sim.scene import Layout, load_scene

# 233700 的 MJPEG 左上角标。每项为 cN_close / cN_post_open 首帧（从 0 起）及显示秒数。
STAGES = ((218, 23.05, 252, 26.50), (576, 59.16, 610, 62.56), (940, 95.87, 972, 99.08))


def extract(root, cfg):
    """只取无遮挡的起点、撤爪后的终点、关节快照和夹爪反馈。"""
    rows = []
    for session in ("233700", "232712", "233933"):
        directory = root / f"session-20261218-{session}"
        manifest = json.loads((directory / "capture_manifest.json").read_text())
        if manifest["cube_edge_mm"] != cfg["gemini305"]["cube_edge_mm"] or any(
                manifest[k] != cfg["geometry"][k]
                for k in ("base_mount_transform", "model_zero_deg", "gravity_compliance_deg_per_nm")):
            raise ValueError(f"Calibration mismatch: {directory.name}")
        training = session == "233700"
        for i in (range(1, 4) if training else (0,)):
            if training:
                path = directory / f"cycle_{i:02}.json"
                data = json.loads(path.read_text())
                q0, q1 = data["q_pre_close_deg"], data["q_post_close_deg"]
                start = data["pre_close_gripper_tick"]
                tilt = data["grasp_tilt_deg"]
                before, after = data["p_before"], data["p_after"]
                reading = data["post_close_gripper"]
            else:
                path = directory / "capture_manifest.json"
                # 多姿态实录仅存有刚闭爪时的反馈，按固定姿态及典型张爪值复算。
                q0 = q1 = manifest["pickup_q_grasp_deg"]
                start = 2146
                tilt = manifest["pickup_grasp_tilt_deg"]
                before, after = manifest["pickup_cube_pose"], None
                reading = manifest["pickup_gripper"]
            if not reading["held"]:
                raise ValueError(f"Expected a loaded grasp: {path}")

            def pose(p):
                return [*p["center_xyz_base_mm"][:2], p["yaw_deg"]]

            rows.append(dict(source=str(path.relative_to(root)), training=training, tilt_deg=tilt,
                             stage_marks=list(STAGES[i-1]) if training else None,
                             q_start_deg=q0, q_end_deg=q1, start_tick=start, before=pose(before),
                             after=pose(after) if after else None, observed_tick=reading["tick"],
                             observed_load=reading["load"]))
    return rows


def history_reference(kin, trial, dt, *, check_s=.8):
    # 51dfa42 采集脚本将开合限制为 1% (15 tick)，两条独立循环均按 25 ms 下发。
    # 轨迹中缺少逐次写入时间。0.8 s 取读数，10° 由录像确定开爪时刻，25° 固定姿态另留 0.5 s。
    marks = trial["stage_marks"]
    opening = round((marks[3]-marks[1])/.025) if marks else 52
    count = round(check_s/.025)
    if not 0 < count < opening or abs(count*.025-check_s) > 1e-8:
        raise ValueError("Grasp check outside observed interval or 25 ms grid")
    phases = ["rest"]*6 + ["close"]*count + ["hold"]*(opening-count)
    if marks is not None:
        phases += ["open"]*48
    start = trial["start_tick"]
    times = np.arange(len(phases)+1)*.025
    i = np.arange(len(times))-6
    commands = np.clip(start-15*(i+1), 1792, start)
    # 开启从预设持物窗口中点起步，不用这次闭爪的实测值来驱动。
    commands[i >= opening] = np.minimum(2150, 1817+15*(i[i >= opening]-opening+1))
    t = np.clip(i[:, None]/24, 0., 1.)
    q = (1-t)*np.array(trial["q_start_deg"]) + t*np.array(trial["q_end_deg"])
    return Reference.build(kin, times, q, commands, phases, start, 45, dt)


def prepare(trials, dt, *, check_s=.8):
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    rows = []
    for trial in trials:
        layout = Layout(blue=tuple(trial["before"]), source=None, target=None)
        model, data = load_scene(cfg, kin, "848x530", layout)
        rows.append((trial, model, data, history_reference(kin, trial, dt, check_s=check_s)))
    return rows


def compare(rows, physics):
    results = []
    for trial, model, data, ref in rows:
        states = simulate(model, data, physics, ref)
        close = states["close"]
        xy0 = np.array(trial["before"][:2])
        result = dict(source=trial["source"], training=trial["training"], tilt_deg=trial["tilt_deg"],
                      observed_tick=trial["observed_tick"], predicted_tick=close["jaw_tick"],
                      error_tick=close["jaw_tick"]-trial["observed_tick"],
                      drift_tick=states["hold"]["jaw_tick"]-close["jaw_tick"],
                      bilateral=close["bilateral"] and states["hold"]["bilateral"],
                      extrapolated=close["extrapolated"], torque_nm=close["torque_nm"],
                      peak_mm=max(s.get("peak_penetration_mm", 0.) for s in states.values()),
                      close_shift_mm=float(np.linalg.norm(close["blue"]["center_mm"][:2]-xy0)))
        if trial["after"] is not None:
            measured = np.array(trial["after"][:2])
            final = states["open"]["blue"]
            xy = np.array(final["center_mm"][:2])
            result.update(observed_shift_mm=float(np.linalg.norm(measured-xy0)),
                          predicted_shift_mm=float(np.linalg.norm(xy-xy0)),
                          residual_xy_mm=float(np.linalg.norm(xy-measured)),
                          residual_yaw_deg=wrap_angle_90(final["yaw_deg"]-trial["after"][2]))
        results.append(result)
    return results


def score(results):
    # 只用三次训练闭爪。手指接触数量优先，松爪终点和两次不同倾角的读数均不参与。
    train = [r for r in results if r["training"]]
    if not train:
        raise ValueError("Missing training grasp")
    return dict(misses=sum(not r["bilateral"] for r in train),
                rmse_tick=float(np.sqrt(np.mean([r["error_tick"]**2 for r in train]))))


def sweep(args):
    trials, dt, cases = args
    rows = prepare([r for r in trials if r["training"]], dt)
    return [dict(model=asdict(p), **score(compare(rows, p))) for p in cases]


def candidates(trials, dt, jobs):
    grid = [ContactModel(k, mu, m, t) for k, mu, m, t in product(
        [1., 2., 4., 8., 16.], [.15, .2, .25, .3, .4, .65, 1., 1.5],
        [i*.25 for i in range(9)], [4., 8.])]
    if not 1 <= jobs <= len(grid):
        raise ValueError("Invalid pool size")
    batches = [(trials, dt, grid[i::jobs]) for i in range(jobs)]
    if jobs == 1:
        ranking = sweep(batches[0])
    else:
        with ProcessPoolExecutor(max_workers=jobs) as pool:
            ranking = [case for batch in pool.map(sweep, batches) for case in batch]
    return sorted(ranking, key=lambda r: (r["misses"], r["rmse_tick"], tuple(r["model"].values())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--history", type=Path, help="原树 outputs/p1-tcp-calib")
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, help="写出独立的离线候选快照")
    args = parser.parse_args()
    trials = extract(args.history, load_config()) if args.history else json.loads(
        (DATA / "grip_trials_20261218.json").read_text())
    ranking = candidates(trials, .001, args.jobs)
    selected = ContactModel(**ranking[0]["model"])
    rows = prepare(trials, .001)
    controls = []
    for dt, check in ((.0005, .8), (.00125, .8), (.001, .75), (.001, .85)):
        repeat = compare(prepare(trials, dt, check_s=check), selected)
        controls.append(dict(dt_s=dt, check_s=check, **score(repeat), trials=repeat))
    results = dict(dt_s=.001, check_s=.8, ranking=ranking, baseline=compare(rows, ContactModel()),
                   selected=compare(rows, selected), sensitivity=controls)
    if args.candidate:
        candidate = dict(source="grip_trials_20261218.json", dt_s=.001, check_s=.8,
                         grid_size=len(ranking), **ranking[0], trials=results["selected"])
        args.candidate.parent.mkdir(parents=True, exist_ok=True)
        args.candidate.write_text(json.dumps(candidate, indent=2, allow_nan=False)+"\n")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")
    print(ranking[0])


if __name__ == "__main__":
    main()
