"""P1-1 离线标定、逐姿留一验证和诊断。结果仅写入报告目录。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.p1_kinematics_model import (
    DEFAULT_CONFIG, MARKER_SIZE_HELP, Model, forward_tool_compliant, load_model, marker_corners_local_mm,
    project_marker_corners,
)
from task2_visual_servoing.config.loader import load_config

DIMENSIONS = {"M0": 6, "M1": 10, "M2": 12, "M3": 13}
PARAMETERS = ["tx_mm", "ty_mm", "tz_mm", "rx_rad", "ry_rad", "rz_rad",
              "dq1_deg", "dq2_deg", "dq3_deg", "dq4_deg", "k2", "k3", "k4"]


@dataclass
class Session:
    model: Model
    T_ext_base: np.ndarray
    K: np.ndarray
    dist: np.ndarray
    size: float
    files: list[Path]
    q: np.ndarray
    uv: np.ndarray
    depth: np.ndarray
    depth_weight: float = 0.

    def without(self, index):
        keep = np.arange(len(self.q)) != index
        return replace(self, files=[f for i, f in enumerate(self.files) if i != index],
                       q=self.q[keep], uv=self.uv[keep], depth=self.depth[keep])

    def project(self, x, size=None):
        T, zero, flex = unpack(x, self.model)
        return project_marker_corners(self.q, zero, flex, T, self.size if size is None else size,
                                      self.T_ext_base, self.K, self.dist, self.model)


def read_session(args, cfg):
    root = args.session_dir
    manifest = json.loads((root / "capture_manifest.json").read_text(encoding="utf-8"))
    if manifest.get("profile", [1280, 800])[:2] != [1280, 800]:
        raise ValueError("P1 requires the 1280x800 Gemini model")
    size = args.marker_size_mm if args.marker_size_mm is not None else manifest["marker_size_mm"]
    if not 0 < size <= 35.:
        raise ValueError("Invalid black square size")
    files, angles, corners, depth = [], [], [], []
    for item in manifest["poses"]:
        path = root / item["file"]
        data = json.loads(path.read_text(encoding="utf-8"))
        std = data["corner_std_px"]
        if (data["detected_frames"] < args.min_detect_frames or std is None
                or not 0 <= std <= args.max_corner_std_px):
            print(f"Excluded {path.name} by detection/dispersion filter")
            continue
        q = np.array(data["q_actual_deg"], float)
        uv = np.array(data["corners_px"], float)
        if q.shape != (5,) or uv.shape != (4, 2) or not np.isfinite(np.r_[q, uv.ravel()]).all():
            raise ValueError(f"Malformed observation in {path}")
        files.append(path)
        angles.append(q)
        corners.append(uv)
        z = data.get("depth_mm")
        depth.append(z if z is not None and np.isfinite(z) and z > 0 else np.nan)
    if len(files) < 4:
        raise ValueError("Need at least four usable poses for leave-one-pose-out calibration")
    mount = np.asarray(
        manifest.get("base_mount_transform", cfg["geometry"].get("base_mount_transform", np.eye(4))),
        dtype=float,
    )
    return Session(load_model(cfg), np.linalg.inv(manifest["T_base_ext"]) @ mount, np.array(manifest["K"], float),
                   np.array(manifest["dist"], float), size, files, np.array(angles), np.array(corners),
                   np.array(depth), args.depth_weight)


def unpack(x, model):
    """电机零位增量定义在 URDF 系，F5 与贴纸绕轴旋转不可分，始终固定。"""
    T = np.eye(4)
    T[:3, 3] = x[:3]
    T[:3, :3] = Rotation.from_rotvec(x[3:6]).as_matrix()
    zero = model.zero_deg.astype(float)
    if len(x) >= 10:
        zero[:4] += x[6:10]
    flex = np.zeros(5)
    coefficients = x[10:]
    flex[1:1+len(coefficients)] = coefficients
    return T, zero, flex


def tools(q, model, zero, flex):
    return forward_tool_compliant(q, model.sign, zero, flex, model.chain, model.masses, model.coms_m)


def initialize(session):
    """IPPE_SQUARE 双解按法向和可用深度消歧，再在 tool 系做平移中位数和弦距均值。"""
    m = session.model
    nominal = tools(session.q, m, m.zero_deg, np.zeros(5))
    local = marker_corners_local_mm(session.size)
    estimates = []
    for T, uv, depth in zip(nominal, session.uv, session.depth, strict=True):
        count, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            local, uv, session.K, session.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        for i in range(count):
            marker = np.eye(4)
            marker[:3, :3] = cv2.Rodrigues(rvecs[i])[0]
            marker[:3, 3] = tvecs[i].ravel()
            if not np.isfinite(marker).all() or marker[2, 3] <= 0:
                continue
            relative = np.linalg.solve(session.T_ext_base @ T, marker)
            score = np.arccos(np.clip(relative[0, 2], -1., 1.))
            if np.isfinite(depth):
                score += abs(marker[2, 3] - depth) / 20.
            candidates.append((score, relative))
        if candidates:
            estimates.append(min(candidates, key=lambda pair: pair[0])[1])
    if not estimates:
        raise ValueError("No usable IPPE solutions")
    Ts = np.stack(estimates)
    return np.r_[np.median(Ts[:, :3, 3], axis=0),
                 Rotation.from_matrix(Ts[:, :3, :3]).mean().as_rotvec()]


def fit(session, x0, omit=None, *, free_size=False):
    if omit is not None:
        session = session.without(omit)
    n = len(x0)
    lo = np.r_[np.full(6, -np.inf), [-15.]*4, [-5.]*3][:n]
    hi = np.r_[np.full(6, np.inf), [15.]*4, [30.]*3][:n]
    if free_size:
        x0 = np.r_[x0, np.clip(session.size, 10. + 1e-6, 32. - 1e-6)]
        lo, hi = np.r_[lo, 10.], np.r_[hi, 32.]
    with_depth = np.isfinite(session.depth)

    def residual(x):
        uv, pts = session.project(x[:n], x[-1] if free_size else None)
        r = (uv - session.uv).ravel()
        if session.depth_weight:
            dz = pts[with_depth, :, 2].mean(axis=1) - session.depth[with_depth]
            r = np.r_[r, session.depth_weight * dz]
        return r

    result = least_squares(residual, x0, method="trf", bounds=(lo, hi),
                           loss="soft_l1", f_scale=1., x_scale="jac")
    if not result.success:
        raise RuntimeError(result.message)
    return result


def errors(session, x):
    uv, pts = session.project(x)
    delta = uv - session.uv
    # 每角点二维欧氏误差，按各自光轴深度和 fx/fy 换算等效横向毫米误差。
    lateral = delta * pts[:, :, 2:] / session.K.diagonal()[:2]
    return np.sqrt(np.mean(np.sum(np.stack((delta, lateral))**2, axis=-1), axis=2)).T


def depth_statistics(session, x):
    dz = session.project(x)[1][:, :, 2].mean(axis=1) - session.depth
    valid = dz[np.isfinite(dz)]
    if not len(valid):
        return None
    return dict(count=len(valid), mean_mm=valid.mean(), std_mm=valid.std(),
                rmse_mm=np.sqrt(np.mean(valid**2)), max_abs_mm=np.max(abs(valid)),
                per_pose_mm=[v if np.isfinite(v) else None for v in dz])


def uncertainty(result):
    # 使用 soft_l1 有效雅可比的 SVD 计算 s²(JᵀJ)⁻¹；数值差分雅可比容差取 1e-4*s[0]，
    # 防止有限差分噪声将结构秩亏（如固定 F5）误判为满秩。
    J = result.jac
    _, s, vt = np.linalg.svd(J, full_matrices=False)
    rank = int(np.sum(s > s[0] * 1e-4)) if len(s) and s[0] > 0 else 0
    info = dict(rank=rank, singular_values=s, sigma=None, covariance=None)
    if rank == J.shape[1]:
        variance = (result.fun @ result.fun) / (len(result.fun)-rank)
        cov = variance * (vt.T / s**2) @ vt
        info.update(condition_number=s[0] / s[-1], covariance=cov,
                    sigma=dict(zip(PARAMETERS, np.sqrt(np.diag(cov)))))
    return info


def home_shift(cfg, model, zero, flex):
    home = np.array(cfg["home_deg"])
    old = tools(home, model, model.zero_deg, np.zeros(5))
    new = tools(home, model, zero, flex)
    correction = np.linalg.solve(new, old)
    wrist = np.asarray(cfg["geometry"]["camera"]["tool_from_camera"])
    return dict(translation_mm=np.linalg.norm(new[:3, 3]-old[:3, 3]),
                rotation_deg=np.rad2deg(Rotation.from_matrix(correction[:3, :3]).magnitude()),
                T_tool_cam_adjusted=correction @ wrist)


def fit_chain(session):
    """每条 M0 → M3 链只从传入的姿态初始化，折间不共享参数。"""
    seed = initialize(session)
    results = {}
    for name, dim in DIMENSIONS.items():
        results[name] = fit(session, np.pad(seed, (0, dim-len(seed))))
        seed = results[name].x
    return results


def calibrate(session, cfg):
    models = {}
    held = {name: [] for name in DIMENSIONS}
    ranks = {name: [] for name in DIMENSIONS}
    for i in range(len(session.q)):
        for name, fold in fit_chain(session.without(i)).items():
            ranks[name].append(uncertainty(fold)["rank"])
            held[name].append(errors(session, fold.x)[i])

    for name, full in fit_chain(session).items():
        seed = full.x
        T, zero, flex = unpack(seed, session.model)
        train = errors(session, seed)
        deficient = [i for i, rank in enumerate(ranks[name]) if rank != DIMENSIONS[name]]
        entry = dict(T_tool_marker=T, model_zero_deg=zero, dq0_deg=zero-session.model.zero_deg,
                     k_flex_deg_per_nm=flex, parameters=dict(zip(PARAMETERS, seed)),
                     uncertainty=uncertainty(full), fold_ranks=ranks[name],
                     rank_deficient_folds=len(deficient), rank_deficient_pose_indices=deficient,
                     depth=depth_statistics(session, seed), active_bounds=full.active_mask)
        for label, values in (("train", train), ("loocv", np.array(held[name]))):
            px, mm = np.sqrt(np.mean(values**2, axis=0))
            entry[label] = dict(rmse_px=px, rmse_mm=mm, per_pose_px=values[:, 0], per_pose_mm=values[:, 1])
        if name in ("M1", "M2"):
            entry["home_shift"] = home_shift(cfg, session.model, zero, flex)
        models[name] = entry
        print(f"{name} LOOCV {entry['loocv']['rmse_px']:.4f} px")
        if name == "M2":
            size = fit(session, seed, free_size=True).x[-1]

    # 在最小留一误差的 2% 范围内优先选参数少的模型。
    eligible = {name: m["loocv"]["rmse_px"] for name, m in models.items()
                if m["uncertainty"]["rank"] == DIMENSIONS[name] and not m["rank_deficient_folds"]}
    selected = None
    if eligible:
        minimum = min(eligible.values())
        selected = next(name for name, score in eligible.items() if score <= minimum*1.02 + 1e-8)
    else:
        print("WARNING: No full-rank model across the full fit and all folds.", file=sys.stderr)
    return dict(poses=[f.name for f in session.files], marker_size_mm=session.size,
                model_sign=session.model.sign, baseline_zero_deg=session.model.zero_deg,
                depth_weight_px_per_mm=session.depth_weight, models=models, recommended_model=selected,
                printer_scale=dict(marker_size_mm=size, delta_from_16_mm=size-16.,
                                   delta_from_input_mm=size-session.size))


def report(result):
    models = result["models"]
    selected = result["recommended_model"]
    lines = [
        "# P1-1 多姿态标定", "",
        f"采用 {len(result['poses'])} 个姿态，黑框边长 {result['marker_size_mm']:.3f} mm。"
        "M0 仅拟合贴纸，M1 增加 F1–F4 零位，M2 再加 F2/F3 柔度，M3 再加 F4 柔度。"
        "F5 零位固定。", "",
        (f"**建议优先复核 {selected}**。" if selected else
         "**警告：所有模型均存在全量或留一训练秩亏，无可推荐模型。**"), "",
        "仅在全量和每个训练折均满秩的模型中按留一像素 RMSE 选择，"
        "相对最小值差距不超过 2% 时优先参数较少的模型。负柔度、参数触界或秩亏时应复查数据。"
        "本程序不会写回配置。", "",
        "|模型|训练 px|训练 mm|留一 px|留一 mm|全量秩|秩亏折数 rank_deficient_folds|留出姿态索引|触界参数|",
        "|---|---:|---:|---:|---:|---:|---:|---|---|",
    ]
    for name, m in models.items():
        a, b = m["train"], m["loocv"]
        active = ", ".join(p for p, flag in zip(PARAMETERS, m["active_bounds"]) if flag)
        omitted = ", ".join(f"{i} ({result['poses'][i]})" for i in m["rank_deficient_pose_indices"])
        lines.append(f"|{name}|{a['rmse_px']:.4f}|{a['rmse_mm']:.4f}|{b['rmse_px']:.4f}|"
                     f"{b['rmse_mm']:.4f}|{m['uncertainty']['rank']}/{DIMENSIONS[name]}|"
                     f"{m['rank_deficient_folds']}|{omitted or '无'}|{active or '无'}|")
    scale = result["printer_scale"]
    weight = result["depth_weight_px_per_mm"]
    lines += ["", "每次留出一个完整姿态，仅用其余姿态初始化并拟合 M0 至 M3。索引从筛选后的 poses[0] 起算。"
              "RMSE 按二维角点距离统计，等效横向误差按各角点 Z 和 fx、fy 换算。",
              "", "## D1 打印比例", "",
              f"M2 放开边长后为 {scale['marker_size_mm']:.4f} mm，相对 16 mm 偏差 "
              f"{scale['delta_from_16_mm']:+.4f} mm，相对输入偏差 {scale['delta_from_input_mm']:+.4f} mm。",
              "", "## D2 深度核验", "", "相机系标记中心预测 Z 减去内缩区域校正深度中位数，单位 mm。",
              f"深度参与拟合，权重 {weight:g} px/mm，核验不再独立。" if weight else "深度未参与残差，作为独立核验。",
              "", "|模型|有效姿态|均值|标准差|RMSE|最大绝对误差|", "|---|---:|---:|---:|---:|---:|"]
    for name, m in models.items():
        d = m["depth"]
        lines.append(f"|{name}|{d['count']}|{d['mean_mm']:.3f}|{d['std_mm']:.3f}|"
                     f"{d['rmse_mm']:.3f}|{d['max_abs_mm']:.3f}|" if d else f"|{name}|0|—|—|—|—|")
    lines += ["", "## D3 拟合参数与可辨识性", "",
              "旋转用旋转向量表示，dq 为 URDF 零位增量，k 单位为 deg/(N·m)。"
              "± 为有效雅可比线性化的近似 1σ，未包含外参误差。",
              "", "|参数|M0|M1|M2|M3|", "|---|---:|---:|---:|---:|"]
    for key in PARAMETERS:
        row = [key]
        for m in models.values():
            params = m["parameters"]
            cell = f"{params[key]:.5f}" if key in params else "—"
            sigma = m.get("uncertainty", {}).get("sigma")
            if sigma and key in sigma:
                cell += f" ± {sigma[key]:.5f}"
            row.append(cell)
        lines.append("|" + "|".join(row) + "|")
    for name in ("M1", "M2"):
        u = models[name]["uncertainty"]
        s = ", ".join(f"{v:.4g}" for v in u["singular_values"])
        lines += ["", f"{name} 秩 {u['rank']}/{DIMENSIONS[name]}，奇异值为 {s}。"]
    lines += ["", "## D4 Home 手眼补偿", "",
              "以下补偿使 Home 处的基座到腕部相机变换保持不变，其他姿态需独立复核。"]
    for name in ("M1", "M2"):
        shift = models[name]["home_shift"]
        lines += ["", f"{name} 相对 M0 平移 {shift['translation_mm']:.4f} mm，"
                  f"旋转 {shift['rotation_deg']:.4f}°。补偿后的 T_tool_cam 为", "",
                  "~~~", np.array2string(shift["T_tool_cam_adjusted"], precision=7), "~~~"]
    return "\n".join(lines) + "\n"


def draw_comparison(session, result, path):
    """等间隔取样，三组角点共用同一裁剪窗口。缺图时在空白底图标明。"""
    indices = np.linspace(0, len(session.q)-1, min(12, len(session.q)), dtype=int)
    canvas = np.zeros((40 + 240*((len(indices)+3)//4), 960, 3), np.uint8)
    layers = [(session.uv, (0, 255, 0), "Detected")]
    for name, color in (("M0", (0, 0, 255)), ("M2", (255, 255, 0))):
        params = result["models"][name]["parameters"]
        layers.append((session.project(np.array(list(params.values())))[0], color, name))
    for i, (_, color, label) in enumerate(layers):
        cv2.putText(canvas, label, (16+160*i, 28), cv2.FONT_HERSHEY_SIMPLEX, .7, color, 2)
    for tile, idx in enumerate(indices):
        stem = session.files[idx].stem
        image = session.files[idx].with_name(stem + "_rgb.png")
        rgb = cv2.imread(str(image)) if image.exists() else None
        center = session.uv[idx].mean(axis=0)
        radius = max(36., max(np.max(abs(points[idx]-center)) for points, _, _ in layers) + 9.)
        scale = 120. / radius
        A = np.column_stack((np.eye(2)*scale, 120. - center*scale))
        patch = (cv2.warpAffine(rgb, A, (240, 240)) if rgb is not None
                 else np.full((240, 240, 3), 35, np.uint8))
        for j, (points, color, _) in enumerate(layers):
            for point in (points[idx]-center)*scale + 120.:
                cv2.circle(patch, tuple(np.rint(point).astype(int)), 6-2*j, color, 1, cv2.LINE_AA)
        cv2.putText(patch, stem + (" (no RGB)" if rgb is None else ""), (5, 19),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1, cv2.LINE_AA)
        y, x = 40 + tile//4*240, tile%4*240
        canvas[y:y+240, x:x+240] = patch
    if not cv2.imwrite(str(path), canvas):
        raise OSError(f"Cannot save {path}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--session-dir", type=Path, required=True)
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--marker-size-mm", type=float, help=MARKER_SIZE_HELP + "默认读取采集清单。")
    p.add_argument("--min-detect-frames", type=int, default=4)
    p.add_argument("--max-corner-std-px", type=float, default=1.)
    p.add_argument("--depth-weight", type=float, default=0., help="辅助深度残差权重 px/mm")
    p.add_argument("--out-dir", type=Path)
    args = p.parse_args()
    if (args.min_detect_frames < 1 or min(args.max_corner_std_px, args.depth_weight) < 0
            or not np.isfinite([args.max_corner_std_px, args.depth_weight]).all()):
        p.error("Invalid filter or depth weight")
    cfg = load_config(args.config)
    session = read_session(args, cfg)
    result = calibrate(session, cfg)
    out = args.out_dir or args.session_dir / "fit_result"
    out.mkdir(parents=True, exist_ok=True)
    (out / "calibration_result.json").write_text(
        json.dumps(result, default=lambda v: v.tolist(), allow_nan=False, indent=2)+"\n", encoding="utf-8")
    (out / "calibration_report.md").write_text(report(result), encoding="utf-8")
    draw_comparison(session, result, out / "reprojection_before_after.png")
    print(out)


if __name__ == "__main__":
    main()
