# SO-101 Follower Arm Kinematic Model

This directory stores the upstream `so101_new_calib.urdf` and license from TheRobotStudio, pinned to commit `141aea7bcac2744d92998e30268c413202a56f96`. Kinematic solvers use the joint origins, rotation axes, joint limits, and gripper reference frame directly without loading visual meshes. Physical joint zeros, sign conventions, and empirical TCP offsets are calibrated against this reference model ([upstream URDF](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_new_calib.urdf)).

For ready-to-load MJCF assets, 3D-printed structural meshes, and the wrist camera model, see [mujoco/README.md](mujoco/README.md).
