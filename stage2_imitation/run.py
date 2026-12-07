"""第二阶段独立入口。仅在显式执行相应子命令时启动 LeRobot 0.4.4。"""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
DATASET = "local/kaola_demos"


def required(cfg, key):
    value = cfg.get(key)
    if value is None or value == "":
        raise ValueError(f"请填写第二阶段配置 {key}")
    return value


def positive(cfg, key):
    value = required(cfg, key)
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{key} 必须为正数")
    return value


def relative_target(cfg):
    value = required(cfg, "max_relative_target")
    if isinstance(value, dict):
        return {motor: positive(value, motor) for motor in value}
    return positive(cfg, "max_relative_target")


def commands(parser):
    sub = parser.add_subparsers(dest="action", required=True)
    record = sub.add_parser("record", help="主臂示教，按回合写入本地数据集")
    record.add_argument("--count", type=int, default=1)
    record.add_argument("--reset-seconds", type=float, help="回合之间重新摆放物块的秒数")
    record.add_argument("--append", action="store_true", help="向已有示教集追加回合")
    replay = sub.add_parser("replay", help="在从臂上回放指定回合")
    replay.add_argument("episode", type=int)
    train = sub.add_parser("train", help="用选定示教回合训练 ACT")
    train.add_argument("--steps", type=int, required=True)
    train.add_argument("--episodes", type=int, nargs="+", help="保留的成功示教回合，从 0 开始")
    train.add_argument("--device", default="cpu", choices=["cpu", "cuda"])
    train.add_argument("--batch-size", type=int, default=8)
    rollout = sub.add_parser("rollout", help="单次真机策略评估，保存评估回合")
    rollout.add_argument("--trial", type=int, required=True)
    rollout.add_argument("--checkpoint", type=Path, required=True)
    rollout.add_argument("--device", default="cpu", choices=["cpu", "cuda"])


def build_command(args, cfg, root, config_dir=HERE):
    """用参数数组调用上游工具；路径含空格时仍作为一个参数传递。"""
    data = root / "demos"
    dataset = [f"--dataset.repo_id={DATASET}", f"--dataset.root={data}"]
    if args.action == "train":
        if min(args.steps, args.batch_size) < 1:
            raise ValueError("训练步数和批量必须为正")
        meta = json.loads((data / "meta/info.json").read_text())
        command = ["lerobot_train", *dataset, "--policy.type=act", f"--policy.device={args.device}",
                   "--policy.push_to_hub=false", "--wandb.enable=false", "--eval_freq=0",
                   f"--steps={args.steps}", f"--batch_size={args.batch_size}", f"--output_dir={root / 'act'}"]
        if args.episodes is not None:
            if any(i < 0 or i >= meta["total_episodes"] for i in args.episodes) or len(set(args.episodes)) != len(args.episodes):
                raise ValueError("训练回合越界或重复")
            command.append("--dataset.episodes=" + json.dumps(args.episodes))
        return command

    follower = required(cfg, "follower_port")
    safety_file = (config_dir / required(cfg, "safety_config")).resolve(strict=True)
    robot = ["--robot.type=kaola_so101_follower", "--robot.discover_packages_path=stage2_imitation",
             f"--robot.port={follower}", f"--robot.safety_file={safety_file}",
             f"--robot.id={required(cfg, 'follower_id')}", "--robot.use_degrees=true",
             "--robot.max_relative_target=" + json.dumps(relative_target(cfg))]
    if args.action == "replay":
        meta = json.loads((data / "meta/info.json").read_text())
        if not 0 <= args.episode < meta["total_episodes"]:
            raise ValueError("回放回合越界")
        return ["lerobot_replay", *robot, *dataset, f"--dataset.episode={args.episode}", "--play_sounds=false"]

    camera = {"type": "opencv", "index_or_path": required(cfg, "camera")}
    for k in ("width", "height", "fps"):
        camera[k] = positive(cfg, k)
        if type(camera[k]) is not int:
            raise ValueError(f"{k} 应为正整数")
    # record 的同一控制循环中采集 RGB、从臂观测和动作，写入 LeRobotDataset。
    # 人工示教和策略评估时使用完全相同的图像键、关节单位和帧率。
    command = ["lerobot_record", *robot, "--robot.cameras=" + json.dumps({"desk": camera}),
               f"--dataset.fps={camera['fps']}", f"--dataset.episode_time_s={positive(cfg, 'episode_seconds')}",
               f"--dataset.single_task={required(cfg, 'task')}", "--dataset.video=false",
               "--dataset.push_to_hub=false", "--play_sounds=false"]
    if args.action == "record":
        leader = required(cfg, "leader_port")
        if Path(leader).resolve() == Path(follower).resolve() or args.count <= 0:
            raise ValueError("需要不同的主从串口和正的回合数")
        if data.exists() != args.append:
            raise ValueError("新建数据集使用 record，已有数据集使用 record --append")
        reset = args.reset_seconds if args.reset_seconds is not None else cfg.get("reset_seconds", 60)
        if type(reset) not in (int, float) or not math.isfinite(reset) or reset < 0:
            raise ValueError("回合重置秒数必须是非负有限数值")
        command.append(f"--dataset.reset_time_s={reset}")
        return command + dataset + ["--teleop.type=so101_leader", f"--teleop.port={leader}",
                                    f"--teleop.id={required(cfg, 'leader_id')}", "--teleop.use_degrees=true",
                                    f"--dataset.num_episodes={args.count}", f"--resume={str(args.append).lower()}"]
    # 每个策略试验单独保存，避免把策略输出混入专家示教或覆盖先前的试验。
    if args.trial < 0 or not (args.checkpoint / "config.json").is_file():
        raise ValueError("请提供有效的试验序号和本地 pretrained_model 目录")
    name = f"eval_trial_{args.trial}"
    dest = root / name
    if dest.exists():
        raise ValueError(f"试验目录已存在 {dest}")
    return command + [f"--policy.path={args.checkpoint.resolve()}", f"--policy.device={args.device}",
                      f"--dataset.repo_id=local/{name}", f"--dataset.root={dest}", "--dataset.num_episodes=1"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=HERE / "settings.json")
    parser.add_argument("--root", type=Path, default=HERE / "runs")
    commands(parser)
    args = parser.parse_args()
    try:
        project = HERE.parent
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        command = build_command(args, cfg, args.root.resolve(), config_dir=args.config.resolve().parent)
        env = os.environ.copy()
        env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(project / "src"), env.get("PYTHONPATH"))))
        subprocess.run([sys.executable, "-m", "lerobot.scripts." + command[0], *command[1:]],
                       cwd=project, env=env, check=True)
    except (ValueError, OSError, KeyError, TypeError, subprocess.CalledProcessError) as e:
        parser.exit(1, f"第二阶段停止：{e}\n")


if __name__ == "__main__":
    main()
