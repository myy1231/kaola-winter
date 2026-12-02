# MuJoCo 3.3.7 入门教程

在已配置好的 WSL2 Ubuntu 中，你可以先用查看器拨动 SO-101 的第 5 轴，再用 Python 指定关节目标、读取腕部相机，最后把虚拟画面送进项目的 OpenCV 蓝块识别流程。实验在仿真里运行，无需连接机械臂或 USB 相机。

## 准备 SO-101 样例

在同一个 Ubuntu 终端依次执行本教程的命令。下面的设置让查看器和相机渲染使用这台电脑上的 NVIDIA 显卡，样例和生成的图片都放在 `~/mujoco-so101-tutorial`。

```bash
export KAOLA=/home/myy1231/projects/kaola-winter
export MUJOCO_PY="$KAOLA/.venv-mujoco/bin/python"
export MUJOCO_DEMO="$HOME/mujoco-so101-tutorial"
export DISPLAY="${DISPLAY:-:0}"
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA

"$MUJOCO_PY" -m pip show mujoco

"$KAOLA/.venv-arm/bin/python" - <<'PY'
import os
from huggingface_hub import snapshot_download

folder = snapshot_download(
    repo_id="lerobot/so101-tabletop-mujoco",
    revision="4684f500b94d07194f2c860314c4e27cb9349e8c",
    local_dir=os.environ["MUJOCO_DEMO"],
    allow_patterns=[
        "so101_tabletop.xml", "robotstudio_so101/so101.xml",
        "robotstudio_so101/assets/*", "textures/wood.png",
    ],
)
print(folder)
PY
```

确认输出的 MuJoCo 版本为 `3.3.7`。`snapshot_download` 只下载这个实验要用的模型、网格和纹理。两个 XML 分别描述 SO-101 机械臂，以及带桌子、彩色方块和放置盒的场景。读取模型时要保留网格与纹理的目录结构。 [LeRobot SO-101 桌面样例](https://huggingface.co/lerobot/so101-tabletop-mujoco)

## 在查看器里转动第 5 轴

```bash
"$MUJOCO_PY" -m mujoco.viewer --mjcf="$MUJOCO_DEMO/robotstudio_so101/so101.xml"
```

1. 左键拖动旋转观察视角，滚轮缩放。按空格切换运行和暂停。
2. 在运行状态下展开右侧的 **Control**，小幅拖动 `wrist_roll` 滑块。这个滑块给位置执行器设目标角。展开 **Joint** 可以查看关节位置，比较指令和位置是否一致。
3. 在左侧 **Rendering → Camera** 选择 `wrist_cam`，再次拖动 `wrist_roll`。观察相机视角怎样随手腕转动。选回 `Free` 就能从外部观察机械臂。

`--mjcf` 指定模型文件。这一步加载的是机械臂本体，下一步会把它装到桌面场景里。 [MuJoCo 3.3.7 查看器](https://mujoco.readthedocs.io/en/3.3.7/python.html#interactive-viewer) · [界面实现](https://github.com/google-deepmind/mujoco/blob/3.3.7/simulate/simulate.cc)

## 用 Python 控制关节并拍照

关闭查看器后，在原终端运行下面的代码。实验会把手腕目标增加 **15°**，然后保存转动前后的腕部画面，以及转动后的固定相机画面。

```bash
"$MUJOCO_PY" - <<'PY'
import os
from pathlib import Path

import mujoco
import numpy as np

root = Path(os.environ["MUJOCO_DEMO"])
scene = mujoco.MjSpec.from_file(str(root / "so101_tabletop.xml"))
arm = mujoco.MjSpec.from_file(str(root / "robotstudio_so101" / "so101.xml"))
for field in dir(arm.option):
    if not field.startswith("_"):
        setattr(scene.option, field, getattr(arm.option, field))
scene.attach(arm, site="so101_mount", prefix="")
model = scene.compile()
data = mujoco.MjData(model)

# 同时设置初始关节位置和执行器目标，避免一开始回到零位。
home_deg = {
    "shoulder_pan": 0, "shoulder_lift": -60, "elbow_flex": 60,
    "wrist_flex": 35, "wrist_roll": 0, "gripper": 25,
}
for joint, angle_deg in home_deg.items():
    angle_rad = np.deg2rad(angle_deg)
    data.joint(joint).qpos[0] = angle_rad
    data.actuator(joint).ctrl[0] = angle_rad
mujoco.mj_forward(model, data)


def save_view(renderer, camera, filename):
    renderer.update_scene(data, camera=camera)
    rgb = renderer.render()
    height, width, _ = rgb.shape
    path = root / filename
    with path.open("wb") as image:
        image.write(f"P6\n{width} {height}\n255\n".encode("ascii"))
        image.write(rgb.tobytes())
    print(f"{camera}: {width}×{height} RGB → {path}")


with mujoco.Renderer(model, height=480, width=640) as renderer:
    save_view(renderer, "wrist_cam", "wrist-before.ppm")
    data.actuator("wrist_roll").ctrl[0] = np.deg2rad(15)
    mujoco.mj_step(model, data, nstep=200)
    mujoco.mj_forward(model, data)
    save_view(renderer, "wrist_cam", "wrist-after.ppm")
    save_view(renderer, "front", "front.ppm")

wrist_deg = np.rad2deg(data.joint("wrist_roll").qpos[0])
print(f"仿真时间 {data.time:.2f} 秒，手腕实际角 {wrist_deg:.2f}°")
PY
```

| 关键函数和数据 | 用途 |
|---|---|
| `MjSpec.from_file(path)`、`attach(arm, site=...)`、`compile()` | 输入两个 XML，把机械臂接到桌面模型的 `so101_mount` 安装点，编译出可运行的 `model`。循环复制的是样例机械臂的物理设置，第一次学习时可以先跳过循环细节。 |
| `MjData(model)`、`data.actuator(name).ctrl`、`data.joint(name).qpos` | `data` 存放当前状态。`ctrl` 是这个模型的位置执行器目标，`qpos` 是实际关节位置。在 Python 中为这个模型赋角度时用弧度。 |
| `mj_step(model, data, nstep=200)` | 根据控制输入推进 200 个物理步，更新仿真时间和关节状态。`mj_forward` 根据当前状态更新物体和相机位姿。 |
| `update_scene(data, camera=...)`、`render()` | 选择相机并渲染当前状态，返回 `(480, 640, 3)` 的 RGB 数组。`save_view` 的文件操作只是把数组保存成 OpenCV 能读取的 PPM 图片。 |

这段代码推进约 1 秒的仿真时间，手腕实际角应向 `15°` 靠近。可以把目标改成 `-15°` 再跑一次，比较腕部画面如何变化。 [MuJoCo 3.3.7 Python API](https://mujoco.readthedocs.io/en/3.3.7/python.html)

## 用项目的 OpenCV 流程识别蓝块

先跑固定相机帧，再对照腕部相机转动前后的两帧。项目的图片入口会用 `cv2.imread` 读成 BGR，再转 HSV，输出蓝块掩膜 `blue_mask.png` 和标注图 `localized.png`。如果直接把 MuJoCo 的 RGB 数组传给项目的 BGR 接口，先用 `cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)` 转换通道顺序。

```bash
for image in front wrist-before wrist-after; do
    "$KAOLA/.venv/bin/python" "$KAOLA/src/run_detection.py" \
        --image "$MUJOCO_DEMO/$image.ppm" \
        --output "$MUJOCO_DEMO/detection/$image"
done
```

打开三个输出目录里的 `localized.png` 和 `blue_mask.png`。比较蓝块中心有没有移动、轮廓是否完整，以及腕部转动后还能不能检出蓝块。样例还有一块红方块，项目的红色检测也可能给它加标注，这次练习看蓝色结果即可。

用上面的参数试跑时，固定相机在约 `(320, 306)` 检出蓝块，腕部相机转动前未检出，转到 `15°` 后在约 `(87, 141)` 检出。打开相应的标注图对照蓝块是否进入画面，像素坐标从图像左上角开始计数。

## 常见问题

- **提示找不到 `mujoco`**。用教程中的 `"$MUJOCO_PY"` 启动 Python。新开终端时先执行开头的环境变量设置。
- **提示找不到网格或纹理**。重新执行下载命令，确认 `so101.xml` 和 `assets` 在同一个 `robotstudio_so101` 目录下。
- **查看器启动时报 `DISPLAY` 或 GLFW 错误**。在这台机器的 WSL2 Ubuntu 终端重试，先执行开头的 `DISPLAY` 和显卡设置。 [WSL 图形应用](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps)

## 改成项目自己的抓放场景

- **相机安装**。把虚拟相机固定在 `wrist_roll` 输出侧的夹爪主体上。单独调 `gripper` 时，相机应保持原位。按手眼标定结果填写相机在该刚体下的位置和朝向，再用相机内参匹配视野。
- **桌面布局**。运行 `mujoco-so101` 打开项目场景，查看边长 40 mm 的蓝块，以及按 `目标框架2.SLDPRT` 建模的粉色抓取框与橙色目标框。先从固定相机确认布局，再用腕部相机看框壁对低处物体的遮挡。 [项目场景说明](../models/so101/mujoco/README.md)
- **下探与接触**。把规划器输出的关节目标逐段送给仿真，暂停在下探和抬起阶段查看夹爪。程序里可用 `data.ncon` 和 `data.contact` 查看当前接触，核对参与接触的是夹爪与蓝块，还是夹爪与桌面。

项目的相机安装关系和实机标定步骤见 [腕部相机抓放](/home/myy1231/projects/kaola-winter/docs/腕部相机抓放.md)。
