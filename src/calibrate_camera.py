"""镜头内参标定、去畸变预览与关节正解复核。"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from kaola_arm.geometry import forward
from kaola_arm.planning import vector


def intrinsics(paths, pattern, square):
    if min(pattern) < 3 or not np.isfinite(square) or square <= 0:
        raise ValueError("需要有效的棋盘内角点数和方格边长（毫米）")
    # 棋盘本地坐标只用于拟合内参，每张照片都可以有不同的棋盘姿态。
    board = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    board[:, :2] = np.mgrid[:pattern[0], :pattern[1]].T.reshape(-1, 2) * square
    views = []
    size = None
    for path in paths:
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None or (size and size != gray.shape[::-1]):
            raise ValueError(f"无法读取或分辨率不一致：{path}")
        size = gray.shape[::-1]
        ok, corners = cv2.findChessboardCornersSB(gray, pattern)
        if ok:
            # 重复传入同一张照片不会增加可观测的棋盘姿态。
            # 用对应角点的 RMS 位移筛掉同姿态连拍，也考虑棋盘索引反向。
            threshold = max(1., np.hypot(*size) * 0.002)
            if all(np.sqrt(np.mean(np.sum((corners - ordered) ** 2, axis=-1))) > threshold
                   for seen in views for ordered in (seen, seen[::-1])):
                views.append(corners)
        else:
            print(f"未找到完整棋盘，跳过 {path}")
    if len(views) < 3:
        raise ValueError("至少需要三张不同倾角的完整棋盘照片")
    rms, K, dist, _, _ = cv2.calibrateCamera([board] * len(views), views, size, None, None)
    if not np.isfinite(rms) or not np.isfinite(K).all() or not np.isfinite(dist).all():
        raise ValueError("内参拟合失败")
    return dict(image_size=size, K=K.tolist(), dist=dist.ravel().tolist(), rms_px=rms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmds = parser.add_subparsers(dest="command", required=True)
    k = cmds.add_parser("intrinsics")
    k.add_argument("--corners", type=int, nargs=2, required=True, metavar=("COLS", "ROWS"))
    k.add_argument("--square-mm", type=float, required=True)
    k.add_argument("images", type=Path, nargs="+")
    fk = cmds.add_parser("fk", help="由五个实测电机角复核模型预测的夹持中心")
    fk.add_argument("--config", required=True, type=Path)
    fk.add_argument("--joints", nargs=5, type=float, required=True)
    preview = cmds.add_parser("undistort", help="导出去畸变预览，用直线和棋盘观察校正效果")
    preview.add_argument("--intrinsics", type=Path, required=True)
    preview.add_argument("image", type=Path)
    for sub in (k, preview):
        sub.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == "fk":
            g = json.loads(args.config.read_text())["geometry"]
            signs = vector(g["model_sign"], 5, "model_sign")
            if not np.all(np.isin(signs, [-1, 1])):
                raise ValueError("model_sign 只接受 ±1")
            q = vector(args.joints, 5, "电机角") * signs + vector(g["model_zero_deg"], 5, "model_zero_deg")
            pose = forward(q, vector(g["tcp_offset_mm"], 3, "tcp_offset_mm"))
            print("模型 TCP 毫米", pose[:3, 3].round(3).tolist(), "工具 Z 方向", pose[:3, 2].round(4).tolist())
            return
        if args.command == "undistort":
            cam = json.loads(args.intrinsics.read_text())
            frame = cv2.imread(str(args.image))
            if frame is None or list(frame.shape[1::-1]) != cam["image_size"]:
                raise ValueError("预览图片缺失或分辨率不符")
            corrected = cv2.undistort(frame, np.asarray(cam["K"], float), np.asarray(cam["dist"], float))
            ok, data = cv2.imencode(args.out.suffix, corrected)
            if not ok:
                raise ValueError("预览编码失败")
            with args.out.open("xb") as f:
                f.write(data.tobytes())
            return
        result = intrinsics(args.images, tuple(args.corners), args.square_mm)
        print("棋盘重投影 RMS (px)", result["rms_px"])
        with args.out.open("x", encoding="utf8") as f:
            json.dump(result, f, indent=2, allow_nan=False)
    except (ValueError, KeyError, OSError, cv2.error) as exc:
        parser.exit(1, f"标定失败：{exc}\n")


if __name__ == "__main__":
    main()
