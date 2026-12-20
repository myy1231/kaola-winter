"""只读 motion.jsonl 辨识空爪五轴响应。用整段留出回放评估电机角和 FK 末端误差。"""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from ..config.loader import load_config
from ..core.kinematics import JOINTS, SO101Kinematics
from ..sim.response import EncoderPlant, Response


@dataclass
class Segment:
    mode: str
    time: np.ndarray
    actual: np.ndarray
    sent: np.ndarray
    torque: np.ndarray


def segments(path, kin):
    """时间戳为日志秒。actual 是发送前读数，sent 从该行起生效。保持和重启均断段。"""
    rows = []
    result = []

    def flush():
        if len(rows) >= 5:
            t = np.array([r[0] for r in rows])
            y = np.array([r[1] for r in rows])
            u = np.array([r[2] for r in rows])
            result.append(Segment(rows[0][3], t-t[0], y, u,
                                  kin.gravity_torques_nm(u*kin.sign+kin.offset)))
        rows.clear()

    last = -np.inf
    with path.open(encoding="utf-8") as fp:
        for line in fp:
            if not line.strip():
                continue
            row = json.loads(line)
            event = row["event"]
            if event in ("hold", "freeze", "error", "smooth_start", "smooth_done"):
                flush()
            if event not in ("stream", "smooth_moving", "smooth_settling"):
                continue
            stamp = float(row["t"])
            actual = np.array(row["actual"][:5], dtype=float)
            sent = np.array(row["sent"][:5], dtype=float)
            if (not np.isfinite(stamp) or stamp <= last or actual.shape != (5,) or sent.shape != (5,)
                    or not np.isfinite([actual, sent]).all()):
                raise ValueError(f"Invalid time or joint vector in {path} at {stamp}")
            mode = "stream" if event == "stream" else "smooth"
            if rows and (stamp-last > .15 or mode != rows[-1][3]):
                flush()
            rows.append((stamp, actual, sent, mode))
            last = stamp
    flush()
    if not result:
        raise ValueError(f"No usable command segments: {path}")
    return result


def predict_axis(segment, axis, params):
    """先沿原指令时间线积分，再平移采样时刻。每段只用首个编码器角作初值。"""
    tau, band, gain, delay = params
    t = segment.time
    targets = segment.sent[:, axis] + gain*segment.torque[:, axis]
    x = segment.actual[0, axis]
    states = [x]
    alpha = -np.expm1(-np.diff(t)/tau)
    for goal, a in zip(targets[:-1].tolist(), alpha.tolist(), strict=True):
        error = goal-x
        if error > band:
            x += (error-band)*a
        elif error < -band:
            x += (error+band)*a
        states.append(x)
    indices = np.searchsorted(t, t-delay, side="right").clip(min=1)-1
    dt = np.maximum(t-delay-t[indices], 0.)
    state = np.array(states)[indices]
    error = targets[indices]-state
    return state-np.expm1(-dt/tau)*(error-np.clip(error, -band, band))


def fit(training):
    params = []
    for axis in range(5):
        excitation = np.concatenate([s.sent[:, axis] for s in training])
        if np.ptp(excitation) < 1.:
            raise ValueError(f"Insufficient excitation on {JOINTS[axis]}")

        def residual(x):
            return np.concatenate([(predict_axis(s, axis, x)-s.actual[:, axis])[1:] for s in training])

        # 纯延迟和时间常数相关，保留多起点及独立的按日志复核。
        starts = ((.010, .55, 3., .095), (.04, .35, 3., .008),
                  (.060, 1.5, 5., .025), (.016, 1., 8., .002))
        options = [least_squares(residual, start, loss="soft_l1", f_scale=.45, max_nfev=100,
                                 bounds=([.003, 0., 0., 0.], [.2, 4., 25., .18]), ftol=2e-6)
                   for start in starts]
        best = min(options, key=lambda r: r.cost)
        if not best.success:
            raise RuntimeError(f"Fit failed for {JOINTS[axis]}: {best.message}")
        values = best.x.copy()
        if max(np.max(abs(s.torque[:, axis])) for s in training) < 1e-4:
            values[2] = 0.
        params.append(values)
    return Response(*np.array(params).T)


def rollout(kin, segment, response):
    """验证使用虚拟设备接口，逐时刻先读反馈再下发，禁止回灌实测中间状态。"""
    plant = EncoderPlant(kin, segment.actual[0], response)
    predicted = []
    for stamp, goal in zip(segment.time, segment.sent, strict=True):
        predicted.append(plant.at(stamp))
        plant.command(stamp, goal)
    return np.array(predicted)


def evaluate(kin, series, response):
    joint_errors, tcp_errors, kinds = [], [], []
    for s in series:
        pred = rollout(kin, s, response)[1:]
        actual = s.actual[1:]
        # 仅评分时调用与实机相同的柔度 FK，避免把连杆形变加到编码器上。
        diff = np.array([kin.forward_tcp(p)[:3, 3] - kin.forward_tcp(y)[:3, 3]
                         for p, y in zip(pred, actual, strict=True)])
        joint_errors.extend(pred-actual)
        tcp_errors.extend(np.linalg.norm(diff, axis=1))
        kinds.extend([s.mode]*len(pred))
    result = {}
    for name in ("all", *sorted(set(kinds))):
        take = np.ones(len(kinds), bool) if name == "all" else np.array(kinds) == name
        joints, tcp = np.array(joint_errors)[take], np.array(tcp_errors)[take]
        result[name] = dict(samples=len(tcp), axis_rmse_deg=np.sqrt(np.mean(joints**2, axis=0)).tolist(),
                            tcp_rmse_mm=float(np.sqrt(np.mean(tcp**2))), tcp_p95_mm=float(np.percentile(tcp, 95)),
                            tcp_max_mm=float(tcp.max()))
    return result


def analyze(train, validate, *, cross_check=False):
    kin = SO101Kinematics(load_config())
    paths = [p.resolve() for p in [*train, *validate]]
    if not train or not validate or len(set(paths)) != len(paths):
        raise ValueError("Separate training and validation logs required")
    if cross_check and len(train) < 2:
        raise ValueError("Cross-check requires at least two training runs")
    logs = [segments(path, kin) for path in paths]
    # 复制同一日志或复用同一段也会泄露验证集。只比较时刻和指令，不用反馈做选择。
    seen = set()
    for group in logs:
        commands = {(s.time.tobytes(), s.sent.tobytes()) for s in group}
        if seen.intersection(commands):
            raise ValueError("Duplicated command segment across logs")
        seen.update(commands)
    training = logs[:len(train)]
    model = fit([s for group in training for s in group])
    output = dict(model=model.record(), logs=[])
    for i, (path, group) in enumerate(zip(paths, logs, strict=True)):
        row = dict(log=f"{path.parent.name}/{path.name}", train=i < len(train), segments=len(group),
                   reference=evaluate(kin, group, Response.reference()), fitted=evaluate(kin, group, model))
        if cross_check and i < len(train):
            excluded = fit([s for j, other in enumerate(training) if j != i for s in other])
            row.update(leave_one_log_out=excluded.record(), independent=evaluate(kin, group, excluded))
        output["logs"].append(row)
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=Path, nargs="+", required=True)
    parser.add_argument("--validate", type=Path, nargs="+", required=True)
    parser.add_argument("--cross-check", action="store_true", help="Leave out each training run once")
    print(json.dumps(analyze(**vars(parser.parse_args())), indent=2, allow_nan=False))
