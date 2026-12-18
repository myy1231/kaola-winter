"""Task 3 · SO-ARM101 双视角 ACT + ResNet50。默认不会驱动机械臂。"""

import argparse
import os
import sys
from importlib.metadata import version
from pathlib import Path

from .station import HERE, settings


def parser():
    p = argparse.ArgumentParser(prog="python -m task3", description=__doc__)
    p.add_argument("--config", type=Path, help="默认优先读取 task3/local.json")
    p.add_argument("--root", type=Path, default=HERE / "runs", help="每个数据批次的根目录")
    p.set_defaults(speed=1.0, count=1)
    commands = p.add_subparsers(dest="command", required=True)
    commands.add_parser("doctor", help="只检查环境和配置，不连接设备")
    rehearsal = commands.add_parser("rehearse", help="只读演练双手对齐、倒计时和录制按键，不驱动机械臂")
    rehearsal.add_argument("--relative", action="store_true", help="只读试算相对起点，无需逐轴精确对齐")
    rehearsal.add_argument("--pick-place", action="store_true", help="只读相对抓放，虚拟腕俯仰 55°，张开后接管夹爪")
    commands.add_parser("verify-arms", help="只读主从臂校准及反馈，不切换力矩")
    for name, desc in (
        ("cameras", "双相机裸桌自检、预览和接收时差报告"),
        ("practice", "主从遥操作练习，不录制"),
        ("record", "主臂示教，连续录制同一布局"),
        ("replay", "默认离线检查轨迹，--execute 才回放"),
        ("rollout", "单次受保护的自主执行，不连接主臂"),
        ("train", "训练官方 ACT + ResNet50"),
        ("predict", "验证本地模型并保存离线预测"),
        ("smoke", "临时合成数据，跑通录制格式、训练与推理"),
    ):
        cmd = commands.add_parser(name, help=desc)
        if name in ("cameras", "practice", "record", "replay", "rollout"):
            cmd.add_argument("--no-preview", action="store_true", help="只从前台终端读取快捷键")
            if name != "cameras":
                cmd.add_argument("--execute", action="store_true", help="允许现场连接和控制真实机械臂")
        if name in ("record", "rollout"):
            cmd.add_argument("--layout", required=True, help="摆放位置组，同组换色仍用同一编号")
            cmd.add_argument(
                "--colors",
                choices=["B", "BGO", "BOG", "GBO", "GOB", "OBG", "OGB"],
                required=True,
                help="按 P1 P2 P3 输入蓝 B、绿 G、橙 O，单块填 B",
            )
        if name in ("train", "predict", "rollout", "smoke"):
            cmd.add_argument("--device", choices=["cuda", "cpu"], default="cuda")
        if name in ("predict", "rollout"):
            cmd.add_argument("--checkpoint", type=Path, required=True)
        if name in ("replay", "predict"):
            cmd.add_argument("episode", type=Path)
        if name in ("train", "smoke"):
            cmd.add_argument("--group", choices=["C1", "C2"], default="C1")
        if name == "cameras":
            cmd.add_argument("--seconds", type=int, default=60)
        if name == "record":
            cmd.add_argument("--count", type=int, default=1)
        if name == "replay":
            cmd.add_argument("--speed", type=float, default=0.5, help="回放速度倍数，范围 (0,1]")
        if name == "train":
            cmd.add_argument("--val-layout", nargs="+", required=True)
            cmd.add_argument("--out", type=Path, required=True, help="新建实验目录，拒绝覆盖")
            cmd.add_argument("--steps", type=int, default=10000)
            cmd.add_argument("--batch-size", type=int, default=4)
            cmd.add_argument("--seed", type=int, default=42)
            cmd.add_argument("--val-every", type=int, default=1000)
        if name == "smoke":
            cmd.add_argument("--pretrained", action="store_true", help="使用正式 ImageNet 权重，首次需下载")
    return p


def doctor(cfg):
    import torch

    from kaola_arm.geometry import joint_bounds

    from .gemini import load_sdk
    from .station import check_ports

    print("Python", sys.version.split()[0], "LeRobot", version("lerobot"), "PyTorch", torch.__version__)
    print("GPU", torch.cuda.get_device_name() if torch.cuda.is_available() else "CUDA 不可用")
    print("外置", cfg["front_profile"], "腕部", cfg["station"]["camera"], "采集 Hz", cfg["fps"])
    print("工位五轴允许范围（度，尚未叠加 EEPROM）", joint_bounds(cfg["station"]))
    try:
        print("Orbbec", load_sdk().__file__)
    except ImportError as exc:
        print("待安装 Orbbec SDK", exc)
    print("串口候选", sorted(str(path) for path in Path("/dev/serial/by-id").glob("*")))
    for key in ("leader_port", "leader_id", "max_relative_target"):
        if cfg[key] is None:
            print("待现场确认", key)
    if cfg["leader_port"]:
        check_ports(cfg, True, require_cap=False)


def main():
    args = parser().parse_args()
    args.root = args.root.resolve()
    if args.count < 1 or not 0 < args.speed <= 1 or getattr(args, "seconds", 1) <= 0:
        raise ValueError("检查回合数、回放速率和测试时长")
    os.environ["HF_HUB_OFFLINE"] = "1"
    if hasattr(args, "device"):
        import torch

        if args.device == "cuda" and not torch.cuda.is_available():
            raise ValueError("CUDA 不可用，可指定 --device cpu")
        torch.set_num_threads(min(4, torch.get_num_threads()))
    if args.command == "train":
        from .act import train

        best = train(
            args.root,
            args.out,
            args.val_layout,
            group=args.group,
            steps=args.steps,
            batch_size=args.batch_size,
            device=args.device,
            seed=args.seed,
            val_every=args.val_every,
        )
        print("最佳模型", best)
    elif args.command == "predict":
        from .act import offline
        from .live import report

        results = offline(args.checkpoint, args.episode, args.device)
        report(
            args.root,
            "predictions",
            {"episode": str(args.episode), "checkpoint": str(args.checkpoint), "predicted": results.tolist()},
        )
    else:
        cfg = settings(args.config)
        if args.command == "doctor":
            doctor(cfg)
        elif args.command == "rehearse":
            from .rehearsal import rehearse

            rehearse(cfg, args.root, relative=args.relative, pick_place=args.pick_place)
        elif args.command == "smoke":
            from .smoke import smoke

            smoke(cfg, args)
        else:
            from .live import live, probe, report

            if args.command == "verify-arms":
                from .station import verify_arms

                result = verify_arms(cfg)
                print(result)
                report(args.root, "arms", result)
            elif args.command == "cameras":
                probe(args, cfg)
            else:
                live(args, cfg)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("操作中断，请现场确认机械臂状态。")
    except (OSError, ValueError, KeyError, RuntimeError, ImportError) as error:
        sys.exit(f"Task 3 停止，{error}")
