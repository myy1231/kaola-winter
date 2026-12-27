# Task 3 — Dual-View ACT Imitation Learning & Visual Representation Benchmark (`task3`)

> **Branch:** `task3` · **Baseline Isolation:** Reuses shared calibration and [stage2_imitation/guardedfollower.py](../stage2_imitation/guardedfollower.py) without modifying Task 1 code (`src/`) or `config/local.json`.
>
> **Internal real-robot acceptance checklist & session logs:** [Real-Robot Acceptance Log (Chinese)](实机验收.md)

This module implements dual-view leader–follower imitation learning on **SO-ARM101 Pro** using **LeRobot 0.4.4 `ACTPolicy`** and `LeRobotDataset`. The benchmark compares frozen and fine-tuned **ResNet50** (Group C) against **DINOv2** (Group D) visual representations on a three-color tabletop cube selection task (blue target cube among green and orange distractors, placed into the orange target frame), including a controlled **fixed-position, color-swap** generalization protocol.

---

## Quick Start (Offline — No Hardware Required)

Run from the `task3` worktree root using the shared WSL2 Python 3.12 environment:

```bash
source ~/projects/kaola-winter/.venv-arm/bin/activate
python -m task3 --help
python -m task3 doctor
python -m task3 smoke --group C1 --pretrained
```

`smoke` synthesizes two episodes in a temporary directory, verifies lossless depth export, replay pre-checks, two training steps, validation, checkpoint reload, and policy inference, then cleans up. Pass `--device cpu` to run on CPU, or omit `--pretrained` for fully offline execution without downloading torchvision ImageNet V2 weights. All datasets and checkpoints stay local.

If setting up a fresh worktree, install the isolated Orbbec SDK (git-ignored) after activating `.venv-arm`:

```bash
python -m pip install --no-deps --target task3/.sdk pyorbbecsdk2==2.1.3
```

Run unit tests (and optional regression against the archived 2026-12-11 bare-table dataset):

```bash
python -m unittest discover -s task3/tests -v

# Optional: include 2026-12-11 dual-resolution bare-table archive regression
export TASK3_ARCHIVE="$HOME/projects/kaola-winter/outputs/gemini305-eval/session-20261211-190139/07_independent_verify/bare_table_blue_ae"
python -m unittest discover -s task3/tests -v
```

---

## Real-Robot Bring-Up, Rehearsal & Recording

> **Safety Notice:** Always inspect cameras (`cameras`) and both arms (`verify-arms`) independently first. Motion commands require `--execute` and interactive confirmation (`C`) before configuring torque. On exit, follower torque remains enabled — physically support the arm before taking over. Software shortcuts (`Q`/`Esc` quit, `Enter` accept episode, `R` mark failed, `P` unrecorded practice teleop) never replace a physical emergency stop.

1. **Read-only alignment rehearsal (no follower motion):**
   ```bash
   python -m task3 --root task3/runs/pilot rehearse --relative
   python -m task3 --root task3/runs/pilot rehearse --pick-place
   ```
   Remove `--relative` for exact per-axis alignment rehearsal.
2. **Training & offline policy check:**
   ```bash
   ROOT=task3/runs/pilot
   python -m task3 --root "$ROOT" train --group C1 --val-layout pilot02 --out "$ROOT/c1"
   python -m task3 --root "$ROOT" train --group C2 --val-layout pilot02 --out "$ROOT/c2"
   EP="$ROOT/demos/<episode_id>"
   python -m task3 --root "$ROOT" predict "$EP" --checkpoint "$ROOT/c1/best"
   ```
   - Place `--root` before the subcommand and keep single-cube, three-color, and blind-test runs in separate roots.
   - Each episode is stored as an independent `LeRobotDataset` with `task3.json` (layout, camera settings, quality summary), `timing.jsonl` (monotonic/device timestamps, commands, feedback), and frame-paired lossless `uint16` PNG depth maps (`depth/000000.png`).
   - Only `Enter`-confirmed episodes go to `demos/`; failed/aborted runs save to `rejected/`, and policy evaluations save to `rollouts/`.
   - Checkpoints (`best/`, `last/`) are selected by normalized validation MAE over non-padded action steps.

---

## Code Map

| File & Entry Point | Responsibility |
| --- | --- |
| [gemini.py](gemini.py) (`Gemini.stream`) | Loads resolution-specific calibration, enforces continuous AE/AWB with `1.5 s` warm-up readback, and runs a 7-frame bare-table sanity check |
| [cameras.py](cameras.py) (`model_image`, `PairBuffer.get`) | Generates letterboxed `448 × 280` dual-view RGB frames paired by host receive timestamp |
| [rehearsal.py](rehearsal.py) (`Rehearsal.update`) | Manages read-only leader–follower alignment countdown and startup state transitions |
| [live.py](live.py) (`run_once`), [station.py](station.py) (`send`) | Loops 6-DOF follower feedback, leader/ACT targets, and step-clamped commands via [guardedfollower.py](../stage2_imitation/guardedfollower.py) |
| [episodes.py](episodes.py) (`Recorder`) | Saves teleop targets as training labels, executed commands for replay, and lossless `uint16` depth PNGs |
| [act.py](act.py) (`train`, `Predictor.predict`) | Group C1 (frozen ResNet50) / C2 (joint fine-tuning) ACT training and action-chunk inference (`chunk_size=20`, `n_action_steps=4`) |

---

## Benchmark Protocol Overview

### Scene & Controlled Color-Swap Test
- Three identical `40 × 40 × 40 mm` pencil-textured cubes (blue, green, orange) are placed outside the fixed orange target frame.
- **Full success** requires selecting and lifting the blue cube, transporting it without slip, and releasing it so its base rests completely inside the orange target frame.
- **Fixed-position, color-swap test:** Fixes three reachable coordinates (`P1`, `P2`, `P3`) and runs all 6 color permutations in randomized order to test genuine visual discrimination rather than spatial memorization (a position-only policy scores at most `2/6`).

### Visual Backbone Ablation Design (Groups C vs. D)

| Experiment | Visual Encoder (Shared Across Both Views) | Training Regime | Primary Comparison |
| --- | --- | --- | --- |
| **C1** | ResNet50 (`IMAGENET1K_V2`, `layer4` feature map) | Frozen backbone + trained projection & ACT | End-to-end dual-view baseline |
| **C2** | ResNet50 (initialized from C1) | Joint end-to-end fine-tuning | Fine-tuning gain over C1 |
| **D1** | DINOv2 ViT-S/14 (`x_norm_patchtokens` pooled to `14 × 9`) | Frozen backbone + trained projection & ACT | Pretrained visual representation vs. C1 |
| **D2** | DINOv2 ViT-S/14 | Joint end-to-end fine-tuning (optional) | Comparison vs. D1 and C2 |

All groups share identical `448 × 280` dual-view RGB inputs (`observation.images.front`, `observation.images.wrist`), 6-DOF follower state (`observation.state`), dataset splits, action normalization, ACT architecture (`chunk_size=20`, `n_action_steps=4` at `15 Hz`), training budget, seeds, and paired blind evaluation layouts.

---

## References

- [ACT: Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware](https://arxiv.org/abs/2304.13705)
- [LeRobot 0.4.4 ACT Documentation](https://huggingface.co/docs/lerobot/v0.4.4/en/act) · [Real-Robot Imitation Learning](https://huggingface.co/docs/lerobot/v0.4.4/en/il_robots)
- [DINOv2: Learning Robust Visual Features without Supervision](https://arxiv.org/abs/2304.07193) · [facebookresearch/dinov2](https://github.com/facebookresearch/dinov2)
- Internal Chinese engineering docs: [Gemini 305 Calibration Baseline (Chinese)](../docs/Gemini305标定基线与工程铁律.md) · [Task 3 Real-Robot Acceptance Log (Chinese)](实机验收.md)
