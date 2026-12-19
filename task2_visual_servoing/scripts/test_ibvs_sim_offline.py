"""30 Hz closed-loop wrist IBVS simulation. No SDK, serial or video devices."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.ibvs_controller import StackedIBVSController
from ..control.m21_state_machine import ActionType, M21StateMachine, State
from ..core.kinematics import SO101Kinematics
from ..core.servo_bus import SMOOTH_FEEDBACK_LIMIT_DEG, minimum_jerk_samples
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..perception.wrist_tracker import WristBlueTracker

DEFAULT_OUTPUT = Path(__file__).resolve().parents[1] / "tests" / "ibvs_sim_summary.json"


@dataclass
class ScenarioResult:
    scenario: str
    passed: bool
    final_state: str
    final_xy_mm: float | None
    mean_moving_lag_mm: float | None
    safety_violations: int
    min_workspace_margin_mm: float
    boundary_braking_steps: int
    descent_retreats: int
    push_to_retreat_s: float | None
    external_recoveries: int
    settled_recovery_xy_mm: float | None
    elapsed_s: float
    plunge_occluded_frames: int
    transitions: list[tuple[float, str, str]]
    failure: str | None = None


def render_top(kin: SO101Kinematics, q_deg: np.ndarray, target: np.ndarray, size: tuple,
               *, yaw_deg: float = 0.0, ruler: bool = False,
               jitter_px: tuple[float, float] = (0., 0.)) -> np.ndarray:
    """Rasterize the textured top face through the calibrated wrist camera."""
    camera = kin.forward_camera(q_deg)
    theta = np.deg2rad(yaw_deg)
    rotation = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    corners = np.array([[-20, -20], [20, -20], [20, 20], [-20, 20]], dtype=float)
    # Sample edges to preserve lens distortion on the simulated contour.
    t = np.linspace(0, 1, 13, endpoint=False)[:, None, None]
    boundary = (corners + t * (np.roll(corners, -1, axis=0) - corners)).transpose(1, 0, 2).reshape(-1, 2)
    xyz = target + np.c_[boundary @ rotation.T, np.zeros(len(boundary))]
    cam = (xyz - camera[:3, 3]) @ camera[:3, :3]
    image = np.full((size[1], size[0], 3), 38, dtype=np.uint8)
    if np.any(cam[:, 2] <= 0):
        return image
    uv = cv2.projectPoints(cam, np.zeros(3), np.zeros(3), kin.K, kin.dist)[0][:, 0]
    uv += jitter_px
    if not np.isfinite(uv).all() or np.max(abs(uv)) > 1e5:
        return image
    cv2.fillPoly(image, [np.rint(uv).astype(np.int32)], (220, 63, 18))
    if ruler:
        # A clipped thin strip challenges the projected-area/aspect guard.
        y0, y1 = float(np.min(uv[:, 1])), float(np.max(uv[:, 1]))
        cv2.rectangle(image, (0, round(y0)), (size[0], round(y0 + 0.36 * (y1 - y0))),
                      (118, 118, 118), cv2.FILLED)
    return image


def _target_at(scenario: str, initial: np.ndarray, t: float,
               tracking_t: float | None, push_t: float | None) -> tuple[np.ndarray, bool]:
    result = initial.copy()
    since = 0.0 if tracking_t is None else t - tracking_t
    moving = False
    if scenario == "moving":
        tau = np.clip(since - 0.12, 0, 1.85)
        result[:2] += [7 * np.sin(2.1 * tau), 40 * tau]
        moving = 0.2 < since < 1.92
    elif scenario == "push" and push_t is not None:
        result[1] += 35 * np.clip((t - push_t) / 0.10, 0, 1)
    elif scenario == "boundary":
        if since < 2.05:
            result[1] += min(65.0, 40.0 * max(0.0, since - 0.15))
        elif since < 3.0:
            result[1] += 185.0
        else:
            result[:2] = [240, -80]
    return result, moving


def run_scenario(scenario: str, *, feedforward: bool = True) -> ScenarioResult:
    cfg = load_config()
    if not feedforward:
        cfg["ibvs"]["k_ff"] = 0.0
    kin = SO101Kinematics(cfg)
    controller = StackedIBVSController(cfg, kin)
    machine = M21StateMachine(cfg, kin, controller, track_only=scenario == "boundary")
    tracker = WristBlueTracker(cfg, kin)
    dt = 1.0 / cfg["ibvs"]["control_hz"]
    lag = 1 - np.exp(-dt / 0.038)
    initial = {
        "static": [227.0, -17.0, 60.0],
        "moving": [226.0, -51.0, 40.0],
        "push": [227.0, -12.0, 44.0],
        "boundary": [208.0, 181.0, 40.0],
    }[scenario]
    initial = np.array(initial)
    initial_pose = initial.copy()
    initial_pose[0] += 13
    initial_pose[1] -= 12
    initial_pose[2] += 65
    q = kin.topdown_ik(initial_pose, 25, None, seed=np.array([-5, -38, 35, 78, -77]))
    qdot = np.zeros(5)
    desired = q.copy()
    delayed = (q.copy(), qdot.copy(), initial.copy(), 0.0, False)
    tracking_t = push_t = retreat_t = recovered_t = None
    final_xy = recovery_xy = None
    safety_violations = brake_steps = retreats = external_recoveries = occluded_frames = 0
    min_margin = float("inf")
    lags = []
    transitions = [(0.0, machine.state.name, "startup")]
    prev_state = machine.state
    active_action = None
    segments = None
    phase = None
    settle = 0
    failure = None
    next_external = 0.0
    external = None
    for index in range(round(26 / dt)):
        t = index * dt
        if machine.state == State.IBVS_DESCENT and push_t is None and scenario == "push":
            if kin.forward_tcp(q)[2, 3] < initial[2] + 49:
                push_t = t
        cube, moving = _target_at(scenario, initial, t, tracking_t, push_t)
        if t >= next_external - 1e-9:
            # A separate RGB-D camera updates at half the wrist cadence.
            sample = cube if index == 0 else delayed[2]
            external = (ExternalCubeEstimate(sample.copy(), float(sample[2]), 1700, 0.98, 0.98,
                                              (320, 240, 45, 45), t)
                        if kin.point_in_workspace(sample[:2]) else None)
            next_external = t + 2 * dt
        camera_q, camera_dq, camera_target, stamp, occluded = delayed
        image = render_top(kin, camera_q, camera_target, cfg["image_size"], ruler=occluded)
        z_top = machine.z_top_mm if machine.z_top_mm is not None else cube[2]
        obs = tracker.observe(image, stamp, camera_q, camera_dq, z_top, external=machine._external(t, external))
        if phase == "plunge" and active_action is not None and kin.forward_tcp(camera_q)[2, 3] < z_top + 12:
            # The fingers straddle the block and hide the wrist top during the plunge.
            obs = None
            occluded_frames += 1
        if moving and machine.state == State.IBVS_TRACK:
            lags.append(float(np.linalg.norm(kin.forward_tcp(q)[:2, 3] - cube[:2])))

        if active_action is not None:
            if phase == "plunge" and not machine.final_grasp_observation_ok(t, q, obs, external):
                machine.complete_action(t, active_action, False, "Guard interrupted plunge", interrupted=True)
                active_action = None
                desired = q.copy()
            else:
                sample = next(segments, None)
                if sample is None:
                    settle = settle + 1 if np.max(abs(desired - q)) < 0.14 else 0
                    if settle >= 3:
                        if phase == "plunge":
                            final_xy = float(np.linalg.norm(kin.forward_tcp(q)[:2, 3] - cube[:2]))
                            if final_xy > 2.0:
                                machine.complete_action(t, active_action, False, "Simulated grasp missed")
                                active_action = None
                            else:
                                phase = "lift"
                                settle = 0
                                segments = minimum_jerk_samples(q, active_action.lift_deg, np.full(5, 0.72))
                        else:
                            machine.complete_action(t, active_action, True)
                            active_action = None
                else:
                    desired = sample
        else:
            action = machine.step(t, q, qdot, obs, external)
            if action.kind == ActionType.STREAM_JOINTS:
                desired = action.q_deg
                brake_steps += int(action.boundary_braking)
            elif action.kind in (ActionType.SMOOTH_MOVE, ActionType.EXECUTE_GRASP):
                if action.reason == "External re-acquisition":
                    external_recoveries += 1
                active_action = action
                phase = "plunge" if action.kind == ActionType.EXECUTE_GRASP else "move"
                segments = minimum_jerk_samples(q, action.q_deg, np.full(5, 0.65 if action.fine else 0.95),
                                               via=action.via_deg)
                settle = 0
            elif action.kind == ActionType.ABORT:
                failure = action.reason
                break
            else:
                desired = q.copy()

        if machine.state != prev_state:
            transitions.append((round(t, 3), machine.state.name, machine.last_transition_reason))
            if machine.state == State.IBVS_TRACK and tracking_t is None:
                tracking_t = t
            if prev_state == State.IBVS_DESCENT and machine.state == State.IBVS_TRACK:
                retreats += 1
                if push_t is not None and retreat_t is None:
                    retreat_t = t - push_t
            if machine.state == State.IBVS_TRACK and external_recoveries:
                recovered_t = t
            prev_state = machine.state
        if machine.state == State.DONE:
            break

        if (scenario == "boundary" and recovered_t is not None and machine.state == State.IBVS_TRACK
                and obs is not None and not obs.partial_occlusion and t - recovered_t > 0.35):
            recovery_xy = float(np.linalg.norm(kin.forward_tcp(q)[:2, 3] - cube[:2]))
            if recovery_xy < 1.5:
                break

        next_q = q + lag * (desired - q)
        try:
            kin.check_step_safety(q, desired, max_step_deg=SMOOTH_FEEDBACK_LIMIT_DEG)
            kin.check_step_safety(q, next_q)
        except ValueError as error:
            failure = str(error)
            safety_violations += 1
            break
        for offset in (kin.open_tcp_mm, kin.tcp_offset_mm):
            margin = kin.workspace_signed_margin_mm(kin.forward_tcp(next_q, offset)[:2, 3])
            min_margin = min(min_margin, margin)
        # Capture at this tick and deliver that exact exposure one tick later.
        ruler = scenario == "moving" and tracking_t is not None and 0.42 < t - tracking_t < 0.53
        delayed = (q.copy(), qdot.copy(), cube.copy(), t, ruler)
        qdot = np.deg2rad(next_q - q) / dt
        q = next_q

    picked = machine.state == State.DONE and final_xy is not None and final_xy < 1.5
    passed = safety_violations == 0 and min_margin > 0
    if scenario == "boundary":
        passed &= (external_recoveries > 0 and recovery_xy is not None and recovery_xy < 1.5
                   and brake_steps > 0 and min_margin < 14
                   and any(state == "LOST_RECOVERY" for _, state, _ in transitions))
    else:
        passed &= picked and occluded_frames > 0
        if scenario == "push":
            passed &= retreats >= 1 and retreat_t is not None and retreat_t <= 0.15
    if not passed and failure is None:
        failure = "Scenario completion or metric threshold was not met"
    return ScenarioResult(scenario, bool(passed), machine.state.name, final_xy,
                          float(np.mean(lags)) if lags else None, safety_violations, min_margin,
                          brake_steps, retreats, retreat_t, external_recoveries, recovery_xy, t,
                          occluded_frames, transitions, failure)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args(argv)
    cv2.setNumThreads(1)
    results = [run_scenario(name) for name in ("static", "moving", "push", "boundary")]
    baseline = run_scenario("moving", feedforward=False)
    moving_lag = results[1].mean_moving_lag_mm
    baseline_lag = baseline.mean_moving_lag_mm
    improved = moving_lag is not None and baseline_lag is not None and moving_lag < baseline_lag
    results[1].passed &= improved
    if not improved:
        results[1].failure = "External velocity feedforward did not reduce mean lag"
    report = {
        "all_passed": all(r.passed for r in results) and baseline.safety_violations == 0,
        "control_hz": 30,
        "camera_latency_frames": 1,
        "servo_time_constant_s": 0.038,
        "scenarios": [asdict(r) for r in results],
        "moving_without_feedforward": asdict(baseline),
        "feedforward_lag_reduction_pct": 100 * (1 - moving_lag / baseline_lag) if improved else None,
    }
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{'Scenario':<11} {'Result':<6} {'Final XY mm':>12} {'Lag mm':>8} {'Min margin mm':>14} {'Safety violations':>17}")
    for item in results:
        error = "—" if item.final_xy_mm is None else f"{item.final_xy_mm:.3f}"
        lag = "—" if item.mean_moving_lag_mm is None else f"{item.mean_moving_lag_mm:.3f}"
        print(f"{item.scenario:<11} {'PASS' if item.passed else 'FAIL':<6} {error:>12} {lag:>8} "
              f"{item.min_workspace_margin_mm:>14.3f} {item.safety_violations:>17}")
    print(f"Moving lag without feedforward: {baseline_lag} mm")
    print(f"JSON: {args.output}")
    return 0 if report["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
