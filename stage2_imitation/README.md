# Archived Prototype — Single-View Leader–Follower Imitation Learning (ACT)

> **Archive Notice:** This directory holds an early single-view imitation learning prototype archived for historical reference and safety-wrapper reuse (e.g., `guardedfollower.py` workspace limits). Active dual-view imitation learning development lives on the [`task3`](https://github.com/myy1231/kaola-winter/tree/task3) branch ([`task3/README.md`](https://github.com/myy1231/kaola-winter/blob/task3/task3/README.md)).

This standalone module has its own entry point, config, and run outputs; Task 1 pick-and-place code and tests do not import it. It wraps **LeRobot 0.4.4** local tools ([LeRobot Imitation Learning Guide](https://huggingface.co/docs/lerobot/v0.4.4/en/il_robots)).

```bash
source .venv-arm/bin/activate
cp -n stage2_imitation/settings.json stage2_imitation/local.json
```

Map both controller boards and the camera into WSL2, calibrate leader and follower arms with `lerobot-calibrate` (reusing the existing calibrated follower ID), and fill in serial ports, calibration IDs, camera path, resolution, FPS, and episode duration in `stage2_imitation/local.json`. `safety_config` references the calibrated follower config (relative to the config file's directory) so recording, replay, and rollout all validate per-frame absolute joint limits and path bounds.

`max_relative_target` caps per-step command deltas relative to follower feedback (globally or per joint: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll` in degrees, `gripper` in `0–100`). Out-of-bounds commands abort the run while attempting to hold joint positions and gripper state. Servo torque remains enabled on exit — physically support the arm and payload before powering off or taking over.

---

## 1. Teleoperation Recording & Replay

```bash
python stage2_imitation/run.py --config stage2_imitation/local.json record --count 1
python stage2_imitation/run.py --config stage2_imitation/local.json replay 0
python stage2_imitation/run.py --config stage2_imitation/local.json record --append --count 3
```

Use `--reset-seconds` (default `60 s`) to adjust inter-episode reset time. Requested leader actions are recorded as `action` and follower encoder feedback as `observation.state`. Replay connects only the follower arm and streams recorded actions at dataset FPS.

## 2. Training ACT

```bash
python stage2_imitation/run.py --config stage2_imitation/local.json train --episodes 0 2 --steps 2000 --batch-size 4 --device cpu
```

Omit `--episodes` to train on all episodes under `runs/demos` (checkpoints saved to `runs/act`; override with global `--root`). Use `--device cuda` when a compatible GPU is available. Hold out evaluation layouts strictly outside the training set.

## 3. Real-Robot Evaluation & Comparison

```bash
python stage2_imitation/run.py --config stage2_imitation/local.json rollout --trial 1 --checkpoint stage2_imitation/runs/act/checkpoints/last/pretrained_model
```

Each rollout saves to `runs/eval_trial_<N>`. To compare geometric pick-and-place (`geometry`) against ACT (`act`) on paired layouts, record outcomes in a CSV with columns `layout,trial,method,success` (`1` or `0`) and summarize with:

```bash
python stage2_imitation/compare.py results.csv
```
