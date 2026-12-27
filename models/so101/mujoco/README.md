# SO-ARM101 Pro Follower MuJoCo Model

`scene.xml` models the 5-axis follower arm, moving gripper jaw, wrist camera, tabletop, a `40 mm` blue cube, and two solid collidable square frames modeled from the workspace CAD reference (`source_frame` in pink and `target_frame` in orange). In Task 1, the wrist camera locates the blue cube inside the pink frame, picks it up, and places its base completely inside the orange frame.

`follower.xml` provides the standalone follower arm and wrist camera, while `wrist_camera.xml` defines the mount bracket, camera enclosure, and virtual viewpoint. Both MJCF files load meshes from this directory and target **MuJoCo 3.3.7**.

> **Baseline Boundary:** This directory is a read-only Task 1 baseline asset. Task 2's dual-cube, dual-camera MuJoCo scenes and offline physics verification are maintained independently in `task2_visual_servoing/sim/` on the `codex/task2-sim` branch, referencing these meshes read-only.

---

## Interactive Viewing in WSL2 Ubuntu

Launch the tabletop scene directly using the local shell shortcut:

```bash
mujoco-so101
```

Or run the full command from the repository root (other worktrees can share `~/projects/kaola-winter/.venv-mujoco/bin/python`):

```bash
DISPLAY="${DISPLAY:-:0}" \
GALLIUM_DRIVER=d3d12 \
MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
.venv-mujoco/bin/python -m mujoco.viewer \
  --mjcf=models/so101/mujoco/scene.xml
```

In the viewer:
- Select keyframe `0` (`observe`) under **Simulation → Key** and click **Load key**.
- Switch between `overview` and `wrist_cam` under **Rendering → Camera**.
- Adjust `wrist_roll` under **Control** to inspect wrist-camera rotation, or change `gripper` while holding the first five joints fixed to verify moving-jaw actuation.

In Python, load the model with `mujoco.MjModel.from_xml_path(path)` and reset to the observation pose via `mujoco.mj_resetDataKeyframe(model, data, model.key("observe").id)`. Actuator `data.actuator("wrist_roll").ctrl[0]` sets the Joint 5 target angle in radians. Call `mujoco.mj_step(model, data)`, then `renderer.update_scene(data, camera="wrist_cam")` and `renderer.render()` at `1280 × 720` to match the nominal field-of-view aspect ratio ([MuJoCo 3.3.7 Python API](https://mujoco.readthedocs.io/en/3.3.7/python.html)).

---

## Checking Planned Trajectories

Export a nominal trajectory via the pick-and-place CLI (`plan --trajectory-out /tmp/so101-trajectory.json`), then run collision verification from the repository root:

```bash
.venv-mujoco/bin/python models/so101/mujoco/check_trajectory.py /tmp/so101-trajectory.json
```

The checker evaluates the start pose and every waypoint with at most `1°` per-axis interpolation step size. On contact, it exits non-zero and reports the first colliding segment, progress fraction, and geom pair. Base, mounting plate, and camera bracket use CAD bounding boxes; base-to-shoulder mounting contact is excluded while standard parent-child filtering follows MuJoCo defaults ([MuJoCo 3.3.7 Collision Detection](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#collision-detection)).

Pass `--scene <custom_scene.xml>` to test measured physical frame positions. Gripper openness (`0–100`) maps linearly across model actuator limits. Payload contact, cable routing, compliance under load, and closed-loop online adjustments still require physical validation.

---

## Geometry & Coordinate Sources

| Component | Model Source & Notes |
| --- | --- |
| **Links & Joints** | Single-part 3D-printed STL meshes imported at `1 mm = 0.001 m`; joint origins, axes, limits, and `gripper_frame_link` come from the project URDF ([TheRobotStudio SO-101 STEP](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO101)). |
| **Servos & Collisions** | Upstream STS3215 reference meshes (nominal C047 body `45.23 × 24.73 × 35 mm`); inertia, position actuator gains, and jaw collision geoms follow MuJoCo Menagerie ([C047 Datasheet](https://files.seeedstudio.com/products/Feetech/108090003_FEETECH_ST-3215-C047-Datasheet.pdf#page=6), [MuJoCo Menagerie SO-101](https://github.com/google-deepmind/mujoco_menagerie/tree/0059d4335f8156206f63a35662313385f7ad6d74/robotstudio_so101)). |
| **Controller Board** | Seeed 3D-printed mounting plate STL paired with a nominal `42 × 25 mm` driver board envelope. |
| **Wrist Camera Mount** | Hex-nut mount STL aligned to `gripper_link` via the two `8.10 mm`-spaced M3 holes and mating surface ([SO-101 Wrist Mount](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module)). |
| **Wrist Camera** | Envelope based on the Seeed `100079619` module (`38 × 38 mm` PCB, `1.6 mm` thickness, `24.50 mm` lens depth); nominal `100°` diagonal FOV mapped to `60.59°` vertical FOV ([Seeed Camera Specs](https://www.seeedstudio.com/Camera-Module-OV9732-1MP-100-USB2-0-USB2-0-L38-W38-H16-05mm-p-6982.html)). |
| **Pink & Orange Frames** | Modeled from workspace CAD: `120 × 120 mm` outer footprint, `100 × 100 mm` inner aperture, `10 mm` wall width, `10 mm` height, all four walls collidable. Placed symmetrically at `(0.27, +0.09) m` (`source_frame`) and `(0.27, -0.09) m` (`target_frame`). |
| **Tabletop & Blue Cube** | `620 × 500 mm` tabletop; `40 mm` blue cube (`20 g` nominal simulation mass) centered inside the pink frame. |

`wrist_cam` and its bracket are rigidly attached to `gripper_link` (output of Joint 5), independent of the moving jaw branch. To apply empirical hand-eye calibration (`tool_from_camera` in millimeters, OpenCV axes), convert translation to meters and convert axes via `T_gripper_from_tool @ T_tool_from_opencv @ diag(1, -1, -1, 1)` (pre-multiplying by `inv(T_gripper_from_module)` when keeping `wrist_camera_module` as parent).

Follower MJCF structure and servo/jaw collision meshes are adapted from the MuJoCo Menagerie commit above; 3D-printed link and mount meshes come from TheRobotStudio's open-source SO-ARM100 repository. See the Apache 2.0 license included in this directory.
