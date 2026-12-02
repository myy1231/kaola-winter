"""用普通棋盘或 ChArUco 采集配对数据并求解腕部手眼变换。"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from kaola_arm.follower import read_pose, session
from kaola_arm.perception import camera_session
from kaola_arm.wrist import rigid, stationary, tool_pose

CHESSBOARD = (8, 5)  # 实物横向 9 格、纵向 6 格。


# 编号使棋盘旋转后仍能识别同一个物理角点。打印后的格宽作为拟合输入。
def board(square):
    if not np.isfinite(square) or square <= 0:
        raise ValueError("方格实测边长必须为正")
    return cv2.aruco.CharucoBoard((7, 5), square, square * .7,
                                  cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))


def chessboard_points(square):
    if not np.isfinite(square) or square <= 0:
        raise ValueError("方格实测边长必须为正")
    cols, rows = CHESSBOARD
    points = np.zeros((cols * rows, 3), dtype=np.float32)
    points[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square
    return points


def chessboard_corners(gray):
    """检测完整的 8×5 内角点，按同一个物理角点和轴向排列。"""
    found, corners = cv2.findChessboardCornersSB(gray, CHESSBOARD)
    if not found:
        flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        found, corners = cv2.findChessboardCornersSB(gray, CHESSBOARD, flags=flags)
    if not found:
        raise ValueError("未检测到完整的 8×5 内角点")

    cols, rows = CHESSBOARD
    grid = corners.reshape(rows, cols, 2)
    across = grid[0, -1] - grid[0, 0]
    down = grid[-1, 0] - grid[0, 0]
    if across[0] * down[1] - across[1] * down[0] < 0:
        grid = grid[:, ::-1]

    # 9×6 方格绕法线转 180° 时黑白互换。检查内部各格中心的颜色，
    # 选定从黑色外角向内的第一个交点为原点。距离纸边的留白不参与计算。
    centers = (grid[:-1, :-1] + grid[:-1, 1:] + grid[1:, :-1] + grid[1:, 1:]) * .25
    x, y = np.rint(centers).astype(int).transpose(2, 0, 1)
    intensities = gray[y, x]
    even = np.indices(intensities.shape).sum(axis=0) % 2 == 0
    contrast = np.median(intensities[~even]) - np.median(intensities[even])
    if abs(contrast) < 10:
        raise ValueError("棋盘黑白对比不足，无法确定角点方向")
    if contrast < 0:
        grid = grid[::-1, ::-1]
    return np.ascontiguousarray(grid.reshape(-1, 1, 2))


def board_pose(path, target, cam, *, chessboard=False):
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None or list(image.shape[::-1]) != cam["image_size"]:
        raise ValueError(f"图片缺失或分辨率不符 {path}")
    if chessboard:
        world, corners = target, chessboard_corners(image)
    else:
        corners, ids, _, _ = cv2.aruco.CharucoDetector(target).detectBoard(image)
        if ids is None or len(ids) < 6 or target.checkCharucoCornersCollinear(ids):
            raise ValueError(f"有效棋盘角点不足 {path}")
        world = target.getChessboardCorners()[ids.ravel()]
    ok, r, t = cv2.solvePnP(world, corners, np.asarray(cam["K"], float), np.asarray(cam["dist"], float))
    if not ok:
        raise ValueError(f"棋盘姿态求解失败 {path}")
    T = np.eye(4)
    T[:3,:3] = cv2.Rodrigues(r)[0]
    T[:3,3] = t.ravel()
    if np.min((world @ T[:3,:3].T + T[:3,3])[:,2]) <= 0:
        raise ValueError(f"棋盘不在相机前方 {path}")
    return T


def fit_handeye(pairs, checks, corners, limit):
    """固定棋盘经每组变换还原后，在基座系的角点应当重合。检查集不参与求解。"""
    if len(pairs) < 4 or not checks or not np.isfinite(limit) or limit <= 0:
        raise ValueError("至少四组拟合、一组独立验证，并指定允许的正毫米误差")
    arms, boards = zip(*pairs)
    axes = np.array([cv2.Rodrigues(arms[0][:3,:3].T @ T[:3,:3])[0].ravel() for T in arms[1:]])
    if np.linalg.svd(axes, compute_uv=False)[1] < np.deg2rad(5):
        raise ValueError("姿态变化不足，请绕两个不平行轴改变腕部姿态")
    R, t = cv2.calibrateHandEye([T[:3,:3] for T in arms], [T[:3,3] for T in arms],
                                [T[:3,:3] for T in boards], [T[:3,3] for T in boards],
                                method=cv2.CALIB_HAND_EYE_PARK)
    X = np.eye(4)
    X[:3,:3], X[:3,3] = R, t.ravel()
    rigid(X)
    def points(pair):
        T = pair[0] @ X @ pair[1]
        return corners @ T[:3,:3].T + T[:3,3]
    mean = np.mean([points(p) for p in pairs], axis=0)
    for group in (pairs, checks):
        error = max(np.linalg.norm(points(p)-mean, axis=1).max() for p in group)
        print(f"棋盘角点最大偏差 {error:.2f} mm")
        if error > limit:
            raise ValueError("棋盘跨姿态偏差超限")
    return X


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("board")
    b.add_argument("output", type=Path)
    capture = sub.add_parser("capture")
    capture.add_argument("--config", required=True, type=Path)
    capture.add_argument("directory", type=Path)
    f = sub.add_parser("fit")
    for command in (capture, f):
        command.add_argument("--board", dest="board_type", choices=("charuco", "chessboard"),
                             default="charuco", help="chessboard 对应 8×5 内角点")
    for key in ("config", "intrinsics", "out"):
        f.add_argument("--"+key, required=True, type=Path)
    for key in ("fit", "check"):
        f.add_argument("--"+key, nargs="+", required=True, type=Path)
    for key in ("square-mm","max-error-mm"):
        f.add_argument("--"+key, type=float, required=True)
    a = parser.parse_args()
    if a.cmd == "board":
        with a.output.open("xb") as out:
            out.write(cv2.imencode(".png", board(10).generateImage((1400,1000)))[1].tobytes())
        return
    cfg = json.loads(a.config.read_text())
    use_chessboard = a.board_type == "chessboard"
    if a.cmd == "capture":
        with session(cfg) as robot, camera_session(cfg) as camera:
            before = read_pose(robot)[:5]
            for _ in range(5):
                if not camera.grab():
                    raise ValueError("刷新图像失败")
            ok, image = camera.read()
            q = read_pose(robot)[:5]
            stationary(before, q, cfg)
            if not ok or list(image.shape[1::-1]) != cfg["image_size"]:
                raise ValueError("无法取得标定分辨率图像")
        if use_chessboard:
            chessboard_corners(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        a.directory.mkdir(parents=True, exist_ok=False)
        if not cv2.imwrite(str(a.directory/"frame.png"), image):
            raise ValueError("图片保存失败")
        (a.directory/"joints.json").write_text(json.dumps(q.tolist()))
        return
    cam = json.loads(a.intrinsics.read_text())
    target = chessboard_points(a.square_mm) if use_chessboard else board(a.square_mm)
    points = target if use_chessboard else target.getChessboardCorners()
    paths = [p.resolve() for p in a.fit + a.check]
    if len(set(paths)) != len(paths):
        raise ValueError("采样目录重复")
    pairs = []
    for path in paths:
        try:
            pose = board_pose(path / "frame.png", target, cam, chessboard=use_chessboard)
            joints = json.loads((path / "joints.json").read_text())
            pairs.append((tool_pose(cfg["geometry"], joints), pose))
        except (OSError, ValueError, cv2.error) as error:
            raise ValueError(f"手眼样本 {path.name} 无效，{error}") from error
    X = fit_handeye(pairs[:len(a.fit)], pairs[len(a.fit):], points, a.max_error_mm)
    result = {k:cam[k] for k in ("K","dist","image_size")}
    result.update(camera_mount="wrist", tool_from_camera=X.tolist())
    with a.out.open("x") as out:
        json.dump(result, out, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()
