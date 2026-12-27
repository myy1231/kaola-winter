# Task 2 — Dual-Paradigm Visual Servoing & RGB-D Perception (`task2_visual_servoing`)

This module implements **Task 2** on the `task2` branch using the **SO-ARM101 Pro follower arm**, a **wrist-mounted USB RGB camera**, and an external **Orbbec Gemini 305 RGB-D camera** (no leader arm required). It follows a two-stage closed-loop architecture:

- **M2.1 — Eye-in-Hand IBVS Pick:** Gemini 305 measures the bare-table height via D2C at startup. The blue cube rests flat on the table (center height fixed by table plane + half-edge length) and may translate or rotate prior to hover lock. Wrist RGB drives a 5-task weighted damped least-squares (DLS) IBVS controller (`25°` nominal tracking and descent pitch). After hover lock, the default static-descent mode continues wrist centering and camera health monitoring; enable `state_machine.check_plunge_shift` for active push protection. Entry tilt prioritizes `0°–5°` (or the measured pre-grasp tilt with fingertip-clearance fallback at far reach).
- **M2.2 — Eye-to-Hand Look-at-Both PBVS Stacking:** Targets a stationary, pencil-textured `40 × 40 × 40 mm` green cube inside the orange frame (top surface `~37.6 mm`). Combines model-based RGB-D 3D contour joint fitting, forward-kinematics blue-gripper occlusion masking, 30 Hz PBVS, a 7-state guarded finite state machine, and a 3-state depth hand/void safety guard. After compliant placement and vertical retreat, the arm returns to `home_deg` for same-frame stacking verification.

> **Baseline Isolation:** This module uses standalone configs (`config/task2.json` and `config/gemini305_calibration.json`) and never modifies Task 1 baseline code (`src/`) or `config/local.json`.

---

## Module Structure

| Subdirectory | Responsibility |
| --- | --- |
| `config/` | Task 2 control/perception config (`task2.json`), 2026-12-11 sealed Gemini 305 extrinsics (`gemini305_calibration.json`), wrist intrinsics (`wrist_camera.json`), table clearance envelope, and `loader.py` |
| `core/` | Kinematics & gravity compliance model (`kinematics.py`), mutex-guarded servo bus with synchronous 6-axis health polling (`servo_bus.py`), and wrist camera stream (`wrist_stream.py`) |
| `perception/` | Gemini 305 RGB-D stream & bare-table sanity check (`gemini305_rgbd.py`), model-based green-cube RGB-D contour fitter (`cube_model_rgbd.py`), wrist blue-cube tracker (`wrist_tracker.py`), and camera-encoder latency calibration (`wrist_latency.py`) |
| `control/` | M2.1 IBVS controller, state machine & descent speed profiles (`ibvs_controller.py`, `m21_state_machine.py`, `descent_speed.py`); M2.2 PBVS controller & guarded FSM (`pbvs_controller.py`, `m22_state_machine.py`) |
| `scripts/` | Real-robot entry points, read-only bench diagnostics, deterministic offline replay tools, and lightweight simulation regressions |
| `tests/` | Unit tests covering IBVS/PBVS, bare-table checks, wrist latency, synchronized frame recording, serial port exclusion, and fault recovery (`25` modules, `461+` tests) |

---

## Common Commands

Run all commands from the repository root after activating `.venv-arm` (`source .venv-arm/bin/activate`).

### 1. Offline Unit Tests, Replay & Lightweight Simulation (No Hardware)

```bash
# Full Task 2 unit test suite
python -m unittest discover -s task2_visual_servoing/tests -t . -v

# Lightweight offline closed-loop regressions (IBVS & PBVS)
python -m task2_visual_servoing.scripts.test_ibvs_sim_offline
python -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline

# Replay startup bare-table NPZ or historical gemini/ frame directories
python -m task2_visual_servoing.scripts.replay_bare_table <startup_plane.npz_or_dir>

# Read-only replay of wrist YOLO and first-grasp decisions on a recorded descent (requires local weights & raw frames)
python -B -m task2_visual_servoing.scripts.replay_wrist_descent --cpu <run_dir>

# Replay static-pick control after first hover lock using 5-axis response from the sibling simulation worktree
python -B -m task2_visual_servoing.scripts.replay_static_pick <run_dir> --sim-root ../kaola-winter-task2-sim --sweep

# Verify dual-camera synchronized recording and telemetry pairing
python -m task2_visual_servoing.scripts.check_pick_recording <run_dir>
```

**Additional `replay_static_pick` options:**
- Replace `<run_dir>` with `--near-grid` to evaluate 48 synthetic near/mid-workspace poses (with the green cube placed outside the grasp zone during contact checks).
- Add `--response-sweep` to compare 10 five-axis servo response profiles (`60` combinations per start pose when combined with `--sweep`).
- Add `--close-s 0.80 0.85` for standalone MuJoCo hold verification, or `--linked --green-pose 239 -85 37.6 12` to test linked transfer planning toward a specified green cube pose.

### 2. Read-Only Diagnostics & Supervised Real-Robot Execution

`scripts/task2-so101-save` automatically archives each run's console output, startup bare-table snapshot, motion telemetry, overlay images, JSON report, and optional raw camera frames into `/mnt/e/kaola-winter/task2-so101-runs/` (`E:\kaola-winter\task2-so101-runs`), printing the created directory at startup. Historical runs remain readable under `outputs/task2-so101-runs/`.

```bash
# Offline config & pipeline dry-run
scripts/task2-so101-save dry-run

# Read-only startup checks: bare-table plane check first, then green-cube RGB-D localization
scripts/task2-so101-save check --plane-only
scripts/task2-so101-save check

# Stationary read-only observation (validates 30 Hz cycle rate & dual-camera pairing; no arm motion)
scripts/task2-so101-save observe 180
scripts/task2-so101-save observe 360 --compare-frames

# Supervised real-robot motion (verify workspace clearance & serial exclusivity first)
# pick and full runs require an empty gripper (homing to home_deg before Gemini check);
# stack starts while holding the cube and skips homing.
scripts/task2-so101-save pick --track-only   # Wrist tracking only (no grasp)
scripts/task2-so101-save pick                # M2.1 pick only (--pick-only)
scripts/task2-so101-save stack               # M2.2 stack only
scripts/task2-so101-save                     # Full M2.1 + M2.2 pick-and-stack pipeline
```

> **Note:** The legacy standalone script `scripts/run_m21_ibvs_pick.py` is frozen/archived. All real-robot M2.1 single-stage runs should use `run_task2_pick_stack.py --pick-only` (invoked via `scripts/task2-so101-save pick`).

---

## Internal Documentation Index (Chinese Engineering Logs)

Detailed design specifications, calibration reports, and day-to-day real-robot logs are maintained in Chinese under `docs/`:

- [Task 2 Architecture, Progress Summary & Interface Contracts (Chinese)](../docs/Task2视觉伺服与深度感知规划.md)
- [Real-Robot Bring-Up, Staged Execution & Troubleshooting Handbook (Chinese)](../docs/Task2实机调试与协作学习手册.md)
- [Wrist Latency Calibration, 30 Hz Profiling & Sync Recording Notes (Chinese)](../docs/Task2腕部时序与缓降对照.md)
- [Gemini 305 Sealed Calibration Baseline & Engineering Constraints (Chinese)](../docs/Gemini305标定基线与工程铁律.md)
- Offline MuJoCo simulation records (maintained independently on `codex/task2-sim`):
  ```bash
  git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md | sed -n '1,/^---$/p'
  ```
