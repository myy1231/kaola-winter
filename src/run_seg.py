"""Task 1 YOLO11m-Seg 分割模型的数据准备、采图、训练与离线回放入口。"""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from kaola_vision.seg_dataset import (
    collect_labeled_groups,
    export_yolo_seg_dataset,
    import_run_images,
)
from kaola_vision.segmentation import SegModel, resolve_device

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WORK_DIR = ROOT / "outputs" / "yolo-seg"
DEFAULT_RUNS_DIR = ROOT / "outputs" / "task1-so101-runs"
DEFAULT_CONFIG = ROOT / "config" / "local.json"


def _win_path(path: Path) -> str:
    try:
        out = subprocess.check_output(["wslpath", "-w", str(path.resolve())], text=True).strip()
        if out:
            return out
    except Exception:
        pass
    return str(path.resolve())


def cmd_prepare(args: argparse.Namespace) -> None:
    images_dir = args.work_dir / "dataset" / "images"
    added, total = import_run_images(args.runs_dir, images_dir)
    labeled = collect_labeled_groups(images_dir)
    labeled_count = sum(len(v) for v in labeled.values())
    print(f"本次新导入 {added} 张原图，标注目录现有 {total} 张图片（已标注 {labeled_count} 张，共 {len(labeled)} 组）。")
    print("请在 Windows X-AnyLabeling 中按 Ctrl+U 打开以下目录，用多边形（或 SAM 辅助）标注三类：")
    print("  类别名：blue_cube / pink_frame / orange_frame（蓝爪和绿色等杂物均不标）")
    print(f"  目录路径：{_win_path(images_dir)}")


def cmd_capture(args: argparse.Namespace) -> None:
    from kaola_arm.perception import camera_session

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    out_dir = args.work_dir / "dataset" / "images" / args.group
    out_dir.mkdir(parents=True, exist_ok=True)
    with camera_session(cfg) as cam:
        ok, frame = cam.read()
        if not ok or frame is None:
            raise RuntimeError("腕部摄像头取图失败")
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    dst = out_dir / f"cap-{stamp}.png"
    if not cv2.imwrite(str(dst), frame):
        raise OSError(f"无法保存图片到 {dst}")
    print(f"已保存原图：{dst}")


def cmd_train(args: argparse.Namespace) -> None:
    images_dir = args.work_dir / "dataset" / "images"
    export_dir = args.work_dir / "exported"
    summary = export_yolo_seg_dataset(
        images_dir,
        export_dir,
        val_ratio=args.val_ratio,
        test_groups=tuple(args.test_group or ()),
        synth_occlude_per_image=args.synth_occlude,
        seed=args.seed,
    )
    counts = summary["counts"]
    print(
        f"数据集导出完成：train={counts['train']} (+合成遮挡 {counts['synth_train']})，"
        f"val={counts['val']}，test={counts['test']}"
    )
    print(f"训练组：{summary['train_groups']}")
    print(f"验证组：{summary['val_groups']}")
    if summary["test_groups"]:
        print(f"独立测试组：{summary['test_groups']}")

    from ultralytics import YOLO

    device = resolve_device(args.device)
    print(f"开始训练 {args.model}（device={device}, imgsz={args.imgsz}, epochs={args.epochs}, batch={args.batch}）...")
    model = YOLO(args.model)
    project_dir = args.work_dir / "training"
    results = model.train(
        data=str(summary["data_yaml"]),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=device,
        project=str(project_dir),
        name=args.name,
        exist_ok=True,
        retina_masks=True,
        copy_paste=0.30,
        mosaic=0.80,
        degrees=15.0,
        scale=0.35,
        fliplr=0.50,
        flipud=0.20,
        hsv_h=0.015,
        hsv_s=0.45,
        hsv_v=0.35,
        patience=30,
        workers=args.workers,
    )
    save_dir = Path(getattr(results, "save_dir", project_dir / args.name))
    best_pt = save_dir / "weights" / "best.pt"
    print(f"训练完成！最佳权重：{best_pt}")


def _load_run_frames(run_dir: Path) -> list[tuple[str, Path, np.ndarray]]:
    motion_path = run_dir / "motion.jsonl"
    if not motion_path.is_file():
        raise ValueError(f"未找到动作记录：{motion_path}")
    frames: list[tuple[str, Path, np.ndarray]] = []
    for line in motion_path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        row = json.loads(line)
        if row.get("event") != "frame":
            continue
        stage = str(row.get("label") or row.get("stage") or "")
        rel_file = row.get("image") or row.get("file") or row.get("path")
        joints = row.get("joints_deg")
        if not rel_file or not joints or len(joints) < 5:
            continue
        img_path = run_dir / rel_file
        if img_path.is_file():
            frames.append((stage, img_path, np.asarray(joints[:5], dtype=float)))
    return frames


def cmd_replay(args: argparse.Namespace) -> None:
    from kaola_arm.geometry import load_camera
    from kaola_arm.perception import check_observation_frame, check_second_view_frame, detect_stage1_scene
    from kaola_arm.wrist import camera_at

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    load_camera(cfg, args.config)
    if args.height_reference:
        cfg["stage1_task"]["height_reference"] = args.height_reference

    seg_model = SegModel(args.seg_weights, device=args.device) if args.seg_weights else None
    table_z = float(cfg["geometry"]["table_z_mm"])

    records = _load_run_frames(args.run_dir)
    first_views = [(p, q) for s, p, q in records if s == "first-view"]
    second_views = [(p, q) for s, p, q in records if s == "second-view"]
    if not first_views or not second_views:
        raise ValueError(f"{args.run_dir} 中缺少 first-view 或 second-view 帧记录")

    first_path, first_q = first_views[-1]
    first_img = cv2.imread(str(first_path))
    cam_a = camera_at(cfg, first_q)
    mode_name = f"YOLO-Seg ({args.seg_weights.name})" if seg_model is not None else "HSV + 6D轮廓对齐"
    print(f"=== 回放目录：{args.run_dir.name} | 前端：{mode_name} | 首帧：{first_path.name} ===")

    use_rim = cfg["stage1_task"].get("height_reference") == "pink_frame"
    try:
        rim = check_observation_frame(first_img, {}, cfg, cam_a, use_rim, check_cube=True, seg_model=seg_model)
    except ValueError as exc:
        print(f"  [FAIL] {first_path.name}: {exc}")
        print(f"回放汇总：0/{len(second_views)} 组通过")
        return

    passed = 0
    for sec_path, sec_q in second_views:
        sec_img = cv2.imread(str(sec_path))
        cam_b = camera_at(cfg, sec_q)
        try:
            check_second_view_frame(sec_img, cfg, cam_b, rim, seg_model=seg_model)
            scene = detect_stage1_scene(
                first_img, cfg, cam_a,
                second_view=(sec_img, cam_b),
                on_table=args.on_table,
                seg_model=seg_model,
            )
            cube = scene["blue_cube_3d"]
            top_h = cube["top_z_mm"] - table_z
            low, high = cube["top_z_range_mm"]
            err_str = ""
            if args.expected_height_mm is not None:
                err_str = f" | 测高偏差 {top_h - args.expected_height_mm:+.1f} mm"
            print(
                f"  [PASS] {sec_path.name}: method={cube['method']} | "
                f"顶面高={top_h:.1f} mm ({low - table_z:.1f}–{high - table_z:.1f}) | "
                f"倾角={cube['tilt_deg']:.1f}° | IoU={cube['silhouette_iou']:.3f} | "
                f"边缘误差={cube['max_outline_error_px']:.2f} px | "
                f"视差={cube['min_ray_angle_deg']:.1f}°{err_str}"
            )
            passed += 1
        except Exception as exc:
            print(f"  [FAIL] {sec_path.name}: {exc}")

    print(f"回放汇总：{passed}/{len(second_views)} 组通过")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK_DIR)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    sub = parser.add_subparsers(dest="command", required=True)

    p_prep = sub.add_parser("prepare", help="从运行日志导入原图到 YOLO-Seg 标注目录")
    p_prep.add_argument("--runs-dir", type=Path, default=DEFAULT_RUNS_DIR)

    p_cap = sub.add_parser("capture", help="从腕部相机单拍一张原图加入数据集")
    p_cap.add_argument("--group", required=True, help="场景分组名，如 tilted-01 / occlude-green-01")

    p_train = sub.add_parser("train", help="导出标注并训练 YOLO11m-Seg 模型（默认使用 RTX 5060 GPU）")
    p_train.add_argument(
        "--model",
        default=str(DEFAULT_WORK_DIR / "pretrained" / "yolo11m-seg.pt"),
        help="预训练权重，默认使用已缓存的 yolo11m-seg.pt",
    )
    p_train.add_argument("--epochs", type=int, default=100)
    p_train.add_argument("--imgsz", type=int, default=1280)
    p_train.add_argument("--batch", type=int, default=4)
    p_train.add_argument("--device", default="auto", help="auto / cuda:0 / cpu")
    p_train.add_argument("--name", default="task1-seg")
    p_train.add_argument("--val-ratio", type=float, default=0.2)
    p_train.add_argument("--test-group", action="append", help="留作独立测试的场景分组名，可多次指定")
    p_train.add_argument("--synth-occlude", type=int, default=2, help="每张训练图额外合成的异色杂物遮挡样本数")
    p_train.add_argument("--workers", type=int, default=4)
    p_train.add_argument("--seed", type=int, default=42)

    p_rep = sub.add_parser("replay", help="离线回放实机日志，验证新 6D 视觉方案与分割权重效果")
    p_rep.add_argument("run_dir", type=Path, help="outputs/task1-so101-runs/run-... 目录")
    p_rep.add_argument("--seg-weights", type=Path, default=None, help="可选：训练好的 YOLO11m-Seg .pt 权重")
    p_rep.add_argument("--device", default="auto")
    p_rep.add_argument("--height-reference", choices=["pink_frame", "kinematics"], default=None)
    p_rep.add_argument("--on-table", action="store_true")
    p_rep.add_argument("--expected-height-mm", type=float, default=None, help="已知蓝块顶面离桌高度（mm），如 40")

    args = parser.parse_args()
    if args.command == "prepare":
        cmd_prepare(args)
    elif args.command == "capture":
        cmd_capture(args)
    elif args.command == "train":
        cmd_train(args)
    elif args.command == "replay":
        cmd_replay(args)


if __name__ == "__main__":
    main()
