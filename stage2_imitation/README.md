# 第二阶段 · 主臂示教与 ACT

> **归档提示**：本目录为早期单视角模仿学习原型，已归档仅供代码复用与历史参考（例如 `guardedfollower.py` 工位保护）。当前正式双视角主从臂模仿学习请在 `task3` 分支查看 `task3/README.md`（跨分支只读：`git show task3:task3/README.md`）。

这个目录有自己的入口、配置和数据。第一阶段的抓放程序、VS Code 运行任务和测试集均无须加载它。进入第二阶段时，从项目根目录激活 Python 3.12 环境，再单独运行下列命令。它调用 LeRobot 0.4.4 的本地工具，官方流程见[实机模仿学习](https://huggingface.co/docs/lerobot/v0.4.4/en/il_robots)。

```bash
source .venv-arm/bin/activate
cp -n stage2_imitation/settings.json stage2_imitation/local.json
```

在 WSL 中分别映射两块控制板和摄像头。按实物确认端口和名称，分别完成 `lerobot-calibrate --teleop.type=so101_leader --teleop.port="$LEADER_PORT" --teleop.id="$LEADER_ID"` 与从臂校准，之前已校准的从臂可沿用原 ID。在本地配置填入两个串口、两个校准 ID、相机路径、实测宽高、可稳定达到的帧率和每回合秒数。`safety_config` 指向本工位已标定的从臂配置，相对路径以第二阶段配置文件所在目录为准。录制、回放和策略评估都读取实际舵机限位，并校验每帧关节的绝对角度与运动路径。开始时将从臂置于工位限位内、有支撑的姿态。

`max_relative_target` 是每次命令相对于从臂反馈允许的最大变化，可填正数，也可按 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex`、`wrist_roll` 和 `gripper` 分别填写。前五轴单位为度，夹爪单位为 0～100 开度。数据中的 `action` 表示请求的动作，电机反馈保存在 `observation.state`。越界动作会中止当前运行，程序会尝试保持关节位置并保留夹爪命令。第二阶段退出时默认保留从臂力矩，现场需先支撑从臂和物块，再接管或断电。

## 1. 采集与回放

```bash
python stage2_imitation/run.py --config stage2_imitation/local.json record --count 1
python stage2_imitation/run.py --config stage2_imitation/local.json replay 0
python stage2_imitation/run.py --config stage2_imitation/local.json record --append --count 3
```

多回合录制时，`reset_seconds` 控制回合间重新摆放的时间，默认 60 秒。也可单次使用 `record --count 3 --reset-seconds 10` 覆盖，无须用方向键跳过等待。

主臂发送动作给从臂，LeRobot 在同一采集循环保存桌面 RGB 图、六个关节状态、动作、回合编号和采样时间戳。这是软件循环对齐，USB 相机曝光和串口反馈的延迟仍需实测。回放只接从臂，按示教集记录的帧率逐帧发送动作。将从臂置于对应回合的起始位，物块和框放在示教位置，观察是否复现抓放。记录哪些回合成功，并检查图像是否缺帧、动作是否被持续限幅。

## 2. 训练并保存 ACT

```bash
python stage2_imitation/run.py --config stage2_imitation/local.json train --episodes 0 2 --steps 2000 --batch-size 4 --device cpu
```

示例选择成功回合 0 和 2，实际按你的记录填写。未指定 `--episodes` 会使用全部回合。ACT 用桌面相机图与关节状态预测一段未来动作。训练样本、归一化统计及模型检查点遵循 LeRobot 格式。建议把用于最终验收的摆放留到独立试验，保证不进入训练集。首次使用默认 ResNet 骨干可能需要下载预训练权重，有兼容的 GPU 环境时可指定 `--device cuda`。

默认示教集位于本目录的 `runs/demos`，训练输出在 `runs/act`。可用全局参数 `--root` 指定另一组实验目录。上面的步数仅用于演示命令，实际需要按留出试验调整。

## 3. 新摆放上的真机评估

```bash
python stage2_imitation/run.py --config stage2_imitation/local.json rollout --trial 1 --checkpoint stage2_imitation/runs/act/checkpoints/last/pretrained_model
```

此命令会驱动真实从臂。选择训练中没出现过的摆放，使用采集时相同的关节校准、相机视角、图像尺寸、帧率和起始姿态。策略回合单独保存为 `runs/eval_trial_1`，每次使用新试验序号。采集、训练和评估默认只写本地。预训练权重下载与本地数据上传是不同操作。

在同一摆放上分别运行第一阶段几何抓放与第二阶段策略，人工按“夹起并完整放入框内”记录成功与失败。CSV 列为 `layout,trial,method,success`，方法填 `geometry` 或 `act`，结果填 1 或 0。同一摆放、同一次重复各有两种方法的记录。用 `python stage2_imitation/compare.py 实验结果.csv` 汇总两种方法的成功数、总数和成功率。
