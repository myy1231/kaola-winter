# SO-ARM101 Pro 从臂 MuJoCo 模型

`scene.xml` 包含五轴从臂、活动夹指、腕部相机、桌面、边长 40 mm 的蓝色正方体，以及按 `目标框架2.SLDPRT` 建模的两个同尺寸有碰撞实体方框（粉色抓取框 `source_frame` 与橙色目标框 `target_frame`）。第一阶段用相机识别粉色框中的蓝色物块，由从臂夹起，再将蓝块放到橙色框内侧围出的桌面上，验收时蓝块底面应完整落在橙色框内。 [第一阶段任务记录](../../../docs/项目设备与当前方案.md)

`follower.xml` 是可单独加载的从臂和腕部相机。`wrist_camera.xml` 描述支架、相机外形与视角。两份可加载的 MJCF 均使用同目录下的网格，支持项目的 MuJoCo 3.3.7。

> **基线边界**：本目录为 Task 1 只读基线资产。Task 2 的蓝绿双块、双相机场景与 MuJoCo 离线验证独立维护在 `codex/task2-sim` 分支的 `task2_visual_servoing/sim/`，仅只读复用本目录模型与网格。

## 在 WSL2 Ubuntu 中查看

在这台电脑的 Ubuntu 终端运行快捷命令即可加载桌面场景。

```bash
mujoco-so101
```

在项目根目录执行完整启动命令如下（若在其他 worktree 中，可共用主目录的 `~/projects/kaola-winter/.venv-mujoco/bin/python`）。

```bash
DISPLAY="${DISPLAY:-:0}" \
GALLIUM_DRIVER=d3d12 \
MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
.venv-mujoco/bin/python -m mujoco.viewer \
  --mjcf=models/so101/mujoco/scene.xml
```

在左侧 **Simulation** 的 **Key** 选中 `observe` 对应的第 0 个关键帧，再点 **Load key**。从 **Rendering → Camera** 选择 `overview` 看整臂，选择 `wrist_cam` 看腕部。可以在 **Control** 中小幅拖动 `wrist_roll`，观察相机转动。保持前五轴目标不动，再改变 `gripper`，观察活动夹指开合。

Python 中用 `mujoco.MjModel.from_xml_path(path)` 加载场景，用 `mujoco.mj_resetDataKeyframe(model, data, model.key("observe").id)` 恢复观察姿态及关节目标。`data.actuator("wrist_roll").ctrl[0]` 是轴 5 的目标角，单位为弧度。`mujoco.mj_step(model, data)` 推进一步仿真，再由 `renderer.update_scene(data, camera="wrist_cam")` 选择视角，`renderer.render()` 输出 RGB 图像。使用 1280 × 720 可以保持名义视场比例。 [MuJoCo 3.3.7 Python 文档](https://mujoco.readthedocs.io/en/3.3.7/python.html) · [查看器界面实现](https://github.com/google-deepmind/mujoco/blob/3.3.7/simulate/simulate.cc)

## 检查规划轨迹

用抓放入口的 `plan --trajectory-out /tmp/so101-trajectory.json` 导出名义轨迹，再从项目根目录执行下面的命令。

```bash
.venv-mujoco/bin/python models/so101/mujoco/check_trajectory.py /tmp/so101-trajectory.json
```

检查包含起点和每个路点，关节空间的相邻采样点每轴相差最多 1°。发现接触时，程序返回非零状态并给出第一处接触所在区段、进度和碰撞体。底座、安装板和相机支架使用 CAD 包络盒，驱动板使用原有尺寸。底座与肩部的安装接触单独排除，其余碰撞对遵循 MuJoCo 的默认父子连杆过滤。 [MuJoCo 3.3.7 碰撞检测](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#collision-detection)

结果以场景的桌面、粉色框与橙色框摆位和名义安装尺寸为准。实测摆位可以写入同目录的场景副本，再用 `--scene` 传入。夹爪的 0–100 开度按模型端点换算，离线照片缺少起始开度时采用第一条指令的开度。搬运蓝块、线束、负载响应和在线修正后的路径仍需现场验证。

## 尺寸和坐标来源

| 部位 | 模型依据 |
|---|---|
| 结构件和关节 | 外形使用 `D:\桌面\kaola\3D打印件安装` 的单件 STL，按 1 mm = 0.001 m 导入。关节原点、转轴、限位和 `gripper_frame_link` 工具系取自项目的 URDF。 [TheRobotStudio SO-101 设计](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO101) |
| 舵机和碰撞 | STS3215 使用上游参考网格。C047 图纸标注的名义壳体尺寸为 45.23 × 24.73 × 35 mm，具体外形和舵盘以规格图为准。惯量、位置执行器增益和夹指碰撞体沿用 Menagerie 的仿真参数。 [C047 规格书](https://files.seeedstudio.com/products/Feetech/108090003_FEETECH_ST-3215-C047-Datasheet.pdf#page=6) · [Menagerie 模型及许可证](https://github.com/google-deepmind/mujoco_menagerie/tree/0059d4335f8156206f63a35662313385f7ad6d74/robotstudio_so101) |
| 控制板 | 导入 Seeed 打印安装板 STL。驱动板用 42 × 25 mm 的外形表示，板厚和安装偏移为名义值。 |
| 腕部支架 | 使用 Windows 目录中的六角螺母版 STL，按 STEP 两个从臂侧 M3 孔的 8.10 mm 孔距和接触面配准到 `gripper_link`。 [支架和安装说明](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module) |
| 腕部相机 | 暂按候选 Seeed 100079619 模块的 38 × 38 mm 板、1.6 mm 板厚和 24.50 mm 镜头总深度建包络。相机侧 CAD 支架孔距为 27 × 27 mm，候选板孔距为 28 × 28 mm，实物孔位和支架适配须实测。渲染按标称 100° 对角视场换算为 60.59° 垂直视场，安装姿态用支架安装平面的名义值。 [Seeed 相机规格](https://www.seeedstudio.com/Camera-Module-OV9732-1MP-100-USB2-0-USB2-0-L38-W38-H16-05mm-p-6982.html) · [相机尺寸图](https://download.kamami.pl/p1209886-100079619-spec_img_1_1.png) |
| 粉色框与橙色框 | 均按 `目标框架2.SLDPRT` 核对，外轮廓 120 × 120 mm，内开口 100 × 100 mm，壁宽 10 mm，高 10 mm。四面框壁均可发生碰撞，开口内的蓝块由桌面承托。仿真中粉色抓取框（`source_frame`，位于 `(0.27, +0.09)` m）和橙色目标框（`target_frame`，位于 `(0.27, -0.09)` m）对称固定在桌面上。 |
| 桌面与蓝块 | 桌面为 620 × 500 mm。蓝块边长 40 mm，仿真质量暂按 20 g，初始居中放在粉色框内的桌面上。两个方框与蓝块的位置使用仿真摆位。 |

`wrist_cam` 和支架刚性固定在轴 5 输出侧的 `gripper_link` 下。活动夹指是独立支路。实机标定后，`tool_from_camera` 的平移须由毫米转为米，并将 OpenCV 相机轴转换为 MuJoCo 相机轴。若在 `gripper_link` 下设置相机，所需局部变换为 `T_gripper_from_tool @ T_tool_from_opencv @ diag(1, -1, -1, 1)`。若保留当前 `wrist_cam` 的父级 `wrist_camera_module`，再从左侧乘 `T_gripper_from_module` 的逆。夹指摩擦、舵机响应和真实视场以实测为准。 [项目腕部相机标定说明](../../../docs/腕部相机抓放.md)

从臂的 MJCF 和舵机、夹指碰撞网格改编自上表所列的 MuJoCo Menagerie 提交。打印件和腕部支架网格来自 TheRobotStudio 的开源 SO-ARM100 仓库。模型目录附有 Apache 2.0 许可证。
