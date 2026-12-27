# KAOLA Winter — Tabletop Manipulation on SO-ARM101 Pro

> **Current branch:** `task2` — Task 2 Dual-Paradigm Visual Servoing & RGB-D Stacking (module guide: [task2_visual_servoing/README.md](task2_visual_servoing/README.md)).
>
> **Other branches:** [`main`](https://github.com/myy1231/kaola-winter/tree/main) (Project Landing & Task 1) · [`codex/task2-sim`](https://github.com/myy1231/kaola-winter/tree/codex/task2-sim) (Offline MuJoCo Platform) · [`task3`](https://github.com/myy1231/kaola-winter/tree/task3) (Next Stage)

**Platform:** Windows + WSL2 Ubuntu (Python 3.12, PyTorch, OpenCV, YOLO-Seg, LeRobot 0.4.4, MuJoCo 3.3.7) · **Robot:** Seeed Studio SO-ARM101 Pro · **Sensors:** Wrist USB RGB + Orbbec Gemini 305 RGB-D

An end-to-end robotics manipulation repository built around the low-cost 6-DOF **SO-ARM101 Pro** manipulator. Starting from high-precision multi-camera and kinematic calibration, the project progresses from **monocular geometric pick-and-place (Task 1)** to **real-time dual-paradigm visual servoing and RGB-D cube stacking (Task 2)** with an independent MuJoCo physics verification suite, and lays the foundation for **dual-view visuomotor imitation learning**.

---

## Project Overview & Stage Matrix

| Stage | Branch | Status | Sensing | Core Methodology | Primary Entry Point |
| --- | --- | --- | --- | --- | --- |
| **Task 1** | [`main`](https://github.com/myy1231/kaola-winter/tree/main) | Completed (Real-Robot Closed Loop) | Eye-in-Hand Wrist RGB | YOLO-Seg + planar projection + 2-view hover refinement + analytical IK + 40 Hz min-jerk trajectory | `src/run_pick_place.py`, `scripts/task1-so101-save` |
| **Task 2 (Real-Robot & P0)** | `task2` *(current)* | Real-Robot Baseline Achieved | Wrist RGB + External Gemini 305 RGB-D | **M2.1** 5-task weighted DLS IBVS chasing & static-descent pick + **M2.2** model-based RGB-D contour fitting & 30 Hz Look-at-Both PBVS stacking | [task2_visual_servoing/README.md](task2_visual_servoing/README.md), `scripts/task2-so101-save` |
| **Task 2 (Offline Sim)** | [`codex/task2-sim`](https://github.com/myy1231/kaola-winter/tree/codex/task2-sim) | Active Offline Platform | Calibrated Virtual Dual Cameras | Independent MuJoCo 3.3.7 dual-cube/dual-camera alignment, collision, visibility & release dynamics replay | `task2_visual_servoing/sim/` |
| **Next Stage** | [`task3`](https://github.com/myy1231/kaola-winter/tree/task3) | In Development | Dual-View RGB + Leader–Follower Teleop | Dual-view visuomotor imitation learning on the shared SO-ARM101 hardware | [task3/README.md](https://github.com/myy1231/kaola-winter/blob/task3/task3/README.md) |

---

## System Architecture

```mermaid
flowchart TB
    subgraph HW["Hardware & Calibration Foundation"]
        ARM["SO-ARM101 Pro Follower (6-DOF STS3215)"]
        WRIST["Eye-in-Hand Wrist USB Camera (1280x720, 0.36 px RMS)"]
        EXT["External Orbbec Gemini 305 RGB-D (0.284 px BA, Disparity Calibrated)"]
        LEADER["SO-ARM101 Pro Leader Arm (Teleoperation)"]
    end

    subgraph T1["Task 1 (main) — Monocular Geometric Pick-and-Place"]
        T1P["YOLO-Seg + Planar Projection + 2-View Hover Refinement"]
        T1C["Analytical IK + 40 Hz Min-Jerk + Collision Walls + Gravity Trim"]
        T1P --> T1C
    end

    subgraph T2["Task 2 (task2 / codex/task2-sim) — Dual-Paradigm Visual Servoing & Stacking"]
        M21["M2.1: Eye-in-Hand 5-Task Weighted DLS IBVS (56 ms Latency Sync)"]
        M22["M2.2: Eye-to-Hand RGB-D Contour Fitting + FK Masking + 30 Hz PBVS FSM"]
        SIM["Offline MuJoCo 3.3.7 Dual-Camera Verification (codex/task2-sim)"]
        M21 --> M22
        SIM -. "Offline Replay & Audit" .-> M22
    end

    subgraph NEXT["Next Stage (task3) — Dual-View Imitation Learning"]
        IL["Leader-Follower Teleop + Dual-View Visuomotor Policy"]
    end

    WRIST --> T1P
    ARM --> T1C
    WRIST --> M21
    EXT --> M21
    EXT --> M22
    ARM --> M21
    ARM --> M22
    WRIST --> IL
    EXT --> IL
    LEADER --> IL
    ARM --> IL
```

---

## Hardware & Calibration Highlights

### Hardware Setup

| Component | Configuration & Role |
| --- | --- |
| **Follower Arm** | SO-ARM101 Pro (blue, 6 × Feetech STS3215 servos, mounted to WSL2 via `usbipd-win`) — used across all stages |
| **Leader Arm** | SO-ARM101 Pro (grey, independent EEPROM calibration) — used for teleoperation in `task3` |
| **Wrist Camera** | USB RGB camera rigidly mounted to Joint 5 (`wrist_roll`) gripper housing (stationary relative to fixed jaw during grasping; Windows DirectShow stream) |
| **External Depth Camera** | Orbbec Gemini 305 RGB-D (`Default` + `SW_TD1` preset, attached to WSL2 via `usbipd-win`) |
| **Compute Environments** | `.venv-arm` (real-robot control, perception, PyTorch, YOLO-Seg, LeRobot 0.4.4, `pyorbbecsdk`); `.venv-mujoco` (optional MuJoCo 3.3.7 offline kinematics & collision verification; real-robot loops never depend on MuJoCo) |

### Quantitative Calibration Baseline

| Subsystem | Method | Verified Metric |
| --- | --- | --- |
| **Wrist Intrinsics (`1280×720`)** | `8×5` chessboard (`25 mm` squares) | Reprojection RMS **`0.36 px`** |
| **Gemini 305 Joint Extrinsics** | 6-pose joint Bundle Adjustment (`1280×800`, 240 corners) | Reprojection RMSE **`0.284 px`** (Gemini) / **`0.665 px`** (wrist); pure-RGB 3D consistency **`0.35–0.70 mm`** (max `1.20 mm`); per-pose std `1.60 mm` / `0.200°` |
| **Resolution-Specific Disparity Correction** | 1-parameter inverse-depth shift $z_{\text{true}} = (1/z_{\text{meas}} + c)^{-1}$ | `1280×800` 6-pose LOOCV **`0.733 mm`** ($c = 4.894 \times 10^{-5}\ \text{mm}^{-1}$); separate parameter for `848×530` ($c = 5.309 \times 10^{-5}\ \text{mm}^{-1}$) |
| **Startup Bare-Table Sanity Gate** | Temporal-variance & RGB-texture weighted RANSAC plane check | Gate thresholds: normal **`≤ 1.0°`**, height **`≤ 3.0 mm`**, inliers **`≥ 40%`**; continuous color/depth AE + color AWB (`1.5 s` warm-up) |
| **Kinematic Leveling & Gravity Compliance** | 20-pose side-view ArUco leveling + F2/F3 compliance (`task2` branch) | Independent 3D localization RMSE **`1.36 mm`**; hover/triangulation error reduced **`8–10 mm → 1.0 mm`** |
| **Multi-Pose Centered TCP Calibration** | 8-pose roll-sweep + 3-round open-gap verification (`task2` branch) | Centered at `Y_tool = 0.0 mm`; net closed-jaw push **`[+0.47, +0.39] mm`**, yaw shift **`≤ 0.7°`** |

---

## Completed & Active Engineering Milestones

### Task 1 — Monocular Geometric Pick-and-Place (`main`)

**Objective:** Autonomously detect a `40 mm` blue cube placed inside a pink source frame (`100 × 100 mm` inner opening) using only the wrist-mounted RGB camera, grasp it cleanly without fiducial markers, and place it completely inside an orange target frame.

**Pipeline & Key Design Choices**
- **Markerless Monocular Localization:** Combines YOLO-Seg segmentation with calibrated planar projection, two-view triangulation, and close-range hover refinement, with automatic 3D-projected mask fallback when the pink frame clips at the image edge.
- **Collision-Aware Grasp Planning:** Analytical 5-DOF IK aligns `wrist_roll` with cube side faces (`25°` nominal top-down entry with `18° / 32°` tilted fallback candidates), enforces physical collision walls around both frames, and applies tiered misalignment fallbacks.
- **Smooth Motion & Gravity Compensation:** 40 Hz minimum-jerk joint interpolation with phase-aware speed profiles (`pick_lift` and `place_up` routed through fine slow segments), directional gravity feedforward trim, and soft braking on motion faults.

| Task 1 Verification Metric | Measured Result |
| --- | --- |
| Markerless tabletop steady grasp | **3 / 3 consecutive successes** (`> 5 s` hover, zero slip) |
| Close-range hover refinement error | **`0.8 mm`** |
| Secondary settling lift overshoot (after torque-proportional trim & cooldown upgrade) | Reduced **`+14.19 mm → +0.59 mm`** (zero overshoot) |
| Real-robot centered grasp & drop acceptance (`task2` compliance upgrade) | Plunge disturbance **`0.2 mm`**, net jaw push **`2.9 mm`**, target frame placement offset **`6.28 mm`** |
| Offline unit test coverage (`tests/`) | **14 test modules** (geometry, triangulation, segmentation/occlusion, grasp fallback, motion profile, bridge) |

---

### Task 2 — Dual-Paradigm Visual Servoing & RGB-D Cube Stacking (`task2` & `codex/task2-sim`)

**Objective:** Perform autonomous two-stage closed-loop manipulation without a leader arm: (**M2.1**) track and grasp a movable `40 mm` blue cube using eye-in-hand IBVS, then (**M2.2**) transfer and stack it onto a stationary `40 × 40 × 40 mm` green cube inside the orange frame using external RGB-D PBVS (target accuracy: **`≤ 2–3 mm`** center offset, **`≤ 2°`** modulo-90° yaw error).

#### M2.1 — Eye-in-Hand IBVS Pick
- **5-Task Weighted DLS IBVS:** Drives the wrist RGB camera (`25°` nominal tracking and descent tilt) to center, align, and track the blue cube in image space; Gemini 305 D2C measures the table plane once at startup, keeping motion phases lightweight on external RGB.
- **Latency Synchronization & Real-Time Loop:** Applies **`56 ms`** camera-encoder latency compensation with pose-history interpolation, 3-frame joint velocity estimation, synchronous 6-axis servo health polling, and CUDA Graph warm-up (reducing gated loop latency from **`36.13 ms → 15.76 ms`** and lifting full-loop rate from **`19.46 Hz → 28.93 Hz`**).
- **Protected Static Descent & Plunge:** Maintains wrist-camera centering during descent, selects optimal entry tilt with fingertip clearance fallback, and supports push-detection (`check_plunge_shift`) and stall/freeze guards.

#### M2.2 — Eye-to-Hand Look-at-Both PBVS Stacking
- **Model-Based RGB-D Perception:** Avoids brittle neural RGB-D pose predictors by fitting a calibrated 3D cube contour jointly over RGB edges and disparity-corrected depth (`cube_model_rgbd.py`), paired with forward-kinematics masking of the blue gripper to eliminate self-occlusion.
- **Guarded 30 Hz PBVS Control:** Operates a **7-state guarded FSM** (`m22_state_machine.py`) and a **3-state depth hand/void safety guard** scoped strictly to the calibrated workspace ROI.
- **Kinematics-Aware Placement & Release:** Compares all four 90°-equivalent target yaws prior to transfer to maximize `wrist_roll` margin away from joint braking zones, enforces an **`18°`** placement normal boundary (synthetic `21.2°` false-accept rate dropped **`66/96 → 0/96`**), executes compliant release with channel-guarded retreat, and performs post-retreat verification at `home_deg`.

#### Offline MuJoCo Verification (`codex/task2-sim`)
- An independent MuJoCo 3.3.7 simulation platform mirrors the calibrated follower arm, wrist camera, Gemini 305 extrinsics, and dual-cube workspace to audit geometric alignment, low-view occlusions, trajectory collisions (P1), and grasp/transfer/release dynamics (P2) offline.

#### Key Real-World Engineering Challenges Solved

| Real-World Failure Mode | Root Cause Identified | Implemented Engineering Solution |
| --- | --- | --- |
| **Textureless Cube Depth Collapse** | Plain solid-color 40 mm blocks drop stereo correspondence on Gemini 305 | Pencil-textured cube surfaces, `2–3 px` inward mask erosion before top-plane median/quantile estimation, and resolution-specific disparity calibration |
| **45° Oblique Centroid Bias (`+2 to +4 mm`)** | Height/brightness threshold centroids bleed onto the visible `+X` side face | Calibrated 3D cube contour joint fitting combined with M2.1 IBVS and M2.2 Look-at-Both relative differencing |
| **Manual Exposure Lock Collapse** | Gemini 305 manual exposure registers read back power-on defaults; disabling AE caused underexposure | Enforced continuous color/depth AE + color AWB throughout streaming with `1.5 s` warm-up and startup bare-table validation |
| **Asymmetric Single-Hinge Jaw Push (`14–16 mm`)** | Uncentered TCP shifted the cube laterally during closing and induced asymmetric compliance | Multi-pose TCP re-anchoring at `Y_tool = 0.0 mm`, open-jaw clearance delta (`-3.75 mm`), and F2/F3 gravity compliance modeling |
| **Wrist-Roll Braking Stall During Descent** | Arbitrary symmetric target yaw pushed Joint 5 near its limit during fine PBVS corrections | Pre-transfer 90°-equivalent yaw selection maximizing `wrist_roll` margin (e.g., increasing minimum margin `3.08° → 33.46°` in replay) |

**Verification Status:** Current `task2` baseline verified on real hardware by the project lead (2026-12-25), supported by **25 unit test modules (`461+` passing tests)**, lightweight offline IBVS/PBVS simulations, and deterministic recording, descent, and bare-table replay tools.

---

## Future Work

Building on the calibrated dual-camera SO-ARM101 Pro platform, the next stage focuses on dual-view visuomotor imitation learning using the leader–follower teleoperation setup (`task3` branch). Upcoming work will investigate how different visual representations affect policy generalization across object layouts and appearance variations, and explore combining learned policies with closed-loop visual servoing for more reliable, generalizable tabletop manipulation.

---

## Repository & Branch Organization

Each stage is developed on an isolated branch and directory. **Task 2 and Task 3 strictly preserve the Task 1 baseline (`src/` and `config/local.json`)** so Task 1 remains independently reproducible at all times.

| Branch | Directory / Scope | Module Guide |
| --- | --- | --- |
| [`main`](https://github.com/myy1231/kaola-winter/tree/main) | Task 1 geometric pick-and-place (`src/`, `config/`, `tests/`) + shared SO-101 models | [models/so101/README.md](models/so101/README.md) |
| `task2` *(current)* | Task 2 visual servoing & RGB-D stacking (`task2_visual_servoing/`) | [task2_visual_servoing/README.md](task2_visual_servoing/README.md) |
| [`codex/task2-sim`](https://github.com/myy1231/kaola-winter/tree/codex/task2-sim) | Independent MuJoCo 3.3.7 dual-camera/dual-cube offline validation platform | `task2_visual_servoing/README.md` on `codex/task2-sim` |
| [`task3`](https://github.com/myy1231/kaola-winter/tree/task3) | Dual-view leader–follower imitation learning (`task3/`) | [task3/README.md](https://github.com/myy1231/kaola-winter/blob/task3/task3/README.md) |

### Key Directories

- `task2_visual_servoing/` — Self-contained Task 2 perception, IBVS/PBVS controllers, guarded state machines, configs, offline replay tools, and unit tests.
- `src/kaola_arm/`, `src/kaola_vision/`, `src/run_pick_place.py` — Task 1 kinematics, calibration, YOLO-Seg localization, and pick-and-place pipeline.
- `config/` — Task 1 local arm/camera configs (`local.json`, `wrist-camera.json`, `intrinsics.json`).
- `models/so101/` — Upstream SO-101 URDF and read-only Task 1 MuJoCo baseline ([models/so101/README.md](models/so101/README.md), [models/so101/mujoco/README.md](models/so101/mujoco/README.md)).
- `stage2_imitation/` — Archived single-view imitation learning prototype retained for reference and safety-wrapper reuse ([stage2_imitation/README.md](stage2_imitation/README.md)).
- `docs/` & `AGENTS.md` — Internal Chinese engineering logs, detailed calibration reports, troubleshooting playbooks, and multi-agent collaboration protocols (preserved verbatim).

---

## Quick Start (`task2` Branch)

### 1. Offline Tests & Simulations (No Hardware Required)

```bash
# Activate the main Python environment
source .venv-arm/bin/activate

# Run the full Task 2 unit test suite
python -m unittest discover -s task2_visual_servoing/tests -t . -v

# Run lightweight offline IBVS and PBVS closed-loop regressions
python -m task2_visual_servoing.scripts.test_ibvs_sim_offline
python -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline
```

### 2. Read-Only Diagnostics & Guarded Real-Robot Execution

> **Safety Notice:** Verify workspace clearance, serial port exclusivity, and hardware emergency stop readiness before enabling servo torque. All physical runs require on-site human supervision.

```bash
# Dry-run config and pipeline check
scripts/task2-so101-save dry-run

# Read-only bare-table plane check and RGB-D green-cube diagnostics
scripts/task2-so101-save check --plane-only
scripts/task2-so101-save check

# Read-only stationary observation (verifies 30 Hz timing & frame pairing without motion)
scripts/task2-so101-save observe 180

# Supervised real-robot execution
scripts/task2-so101-save pick --track-only   # Wrist IBVS tracking only (no grasp)
scripts/task2-so101-save pick                # M2.1 pick only (--pick-only)
scripts/task2-so101-save stack               # M2.2 stack only (starts holding cube)
scripts/task2-so101-save                     # Full M2.1 pick + M2.2 stack pipeline
```

For full module architecture, replay scripts, and diagnostic flags, see [task2_visual_servoing/README.md](task2_visual_servoing/README.md).
