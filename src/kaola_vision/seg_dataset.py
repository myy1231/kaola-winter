"""YOLO11m-Seg 数据集准备、X-AnyLabeling 多边形解析与随机异色遮挡增强。"""

from __future__ import annotations

import json
import random
import shutil
from pathlib import Path

import cv2
import numpy as np

from .segmentation import SEG_CLASSES

LABEL_ALIASES: dict[str, int] = {
    "blue_cube": 0,
    "blue": 0,
    "blue_block": 0,
    "pink_frame": 1,
    "pink": 1,
    "orange_frame": 2,
    "orange": 2,
}

# 用于合成遮挡增强的多样异色表（BGR），重点覆盖绿色杂物及常见桌面异色物体。
OCCLUDER_PALETTE_BGR: tuple[tuple[int, int, int], ...] = (
    (45, 165, 55),    # 亮绿杂物
    (35, 120, 40),    # 深绿杂物
    (60, 195, 115),   # 黄绿杂物
    (40, 200, 220),   # 黄色杂物
    (45, 55, 200),    # 红色杂物
    (55, 55, 60),     # 深灰/黑杂物
    (225, 228, 232),  # 白色杂物
    (165, 90, 130),   # 紫色杂物
)

IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".bmp"}
DEFAULT_STAGE_KEYWORDS = ("first-view", "second-view", "pick-hover", "post-place")


def import_run_images(
    runs_dir: Path,
    images_root: Path,
    *,
    include_stages: tuple[str, ...] = DEFAULT_STAGE_KEYWORDS,
) -> tuple[int, int]:
    """从 task1-so101-runs 日志目录导入观察与悬停原图，按轮次目录分组。

    返回 `(新导入张数, 现有总张数)`。
    """
    images_root.mkdir(parents=True, exist_ok=True)
    added = 0
    if runs_dir.is_dir():
        for run_dir in sorted(p for p in runs_dir.iterdir() if p.is_dir()):
            for img_path in sorted(run_dir.iterdir()):
                if img_path.suffix.lower() not in IMAGE_EXTS:
                    continue
                if include_stages and not any(k in img_path.stem for k in include_stages):
                    continue
                dst_dir = images_root / run_dir.name
                dst_dir.mkdir(parents=True, exist_ok=True)
                dst = dst_dir / img_path.name
                if not dst.exists():
                    shutil.copy2(img_path, dst)
                    added += 1

    total = sum(
        1 for p in images_root.rglob("*") if p.is_file() and p.suffix.lower() in IMAGE_EXTS
    )
    return added, total


def parse_xanylabeling_polygons(json_path: Path) -> tuple[int, int, list[tuple[int, np.ndarray]]]:
    """解析 X-AnyLabeling 原生 JSON 中的多边形标注。

    返回 `(width, height, [(class_id, polygon_xy_float32), ...])`。
    """
    data = json.loads(json_path.read_text(encoding="utf-8"))
    width = int(data.get("imageWidth") or 0)
    height = int(data.get("imageHeight") or 0)
    items: list[tuple[int, np.ndarray]] = []

    for shape in data.get("shapes") or []:
        raw_label = str(shape.get("label") or "").strip().lower()
        if raw_label not in LABEL_ALIASES:
            continue
        cls_id = LABEL_ALIASES[raw_label]
        shape_type = str(shape.get("shape_type") or "polygon").lower()
        pts = np.asarray(shape.get("points") or [], dtype=np.float32)
        if shape_type == "rectangle" and pts.shape == (2, 2):
            x0, y0 = np.minimum(pts[0], pts[1])
            x1, y1 = np.maximum(pts[0], pts[1])
            pts = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 3 or not np.isfinite(pts).all():
            continue
        items.append((cls_id, pts))

    return width, height, items


def _polygons_to_yolo_lines(
    items: list[tuple[int, np.ndarray]], width: int, height: int
) -> list[str]:
    lines: list[str] = []
    for cls_id, poly in items:
        clipped = np.column_stack((
            np.clip(poly[:, 0] / float(width), 0.0, 1.0),
            np.clip(poly[:, 1] / float(height), 0.0, 1.0),
        ))
        if len(clipped) < 3:
            continue
        coords = " ".join(f"{x:.6f} {y:.6f}" for x, y in clipped)
        lines.append(f"{cls_id} {coords}")
    return lines


def _mask_to_polygons(mask: np.ndarray, *, min_area: float = 150.0) -> list[np.ndarray]:
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        return []

    def simplify(contour: np.ndarray) -> np.ndarray:
        eps = max(0.002 * cv2.arcLength(contour, True), 1.0)
        return cv2.approxPolyDP(contour, eps, True).reshape(-1, 2).astype(np.float32)

    polys: list[np.ndarray] = []
    for cnt, (_, _, child, parent) in zip(contours, hierarchy[0]):
        if parent >= 0 or cv2.contourArea(cnt) < min_area:
            continue
        outer = simplify(cnt)
        if len(outer) < 3:
            continue
        # YOLO stores one path per instance. Trace a hole and return over the
        # same bridge so the polygon fill keeps the hole empty.
        bridges: dict[int, list[np.ndarray]] = {}
        while child >= 0:
            hole = simplify(contours[child])
            if len(hole) >= 3:
                d2 = np.sum((outer[:, None] - hole[None, :]) ** 2, axis=2)
                start, end = np.unravel_index(np.argmin(d2), d2.shape)
                bridges.setdefault(start, []).append(
                    np.concatenate((hole[end:], hole[:end + 1], outer[start:start + 1]))
                )
            child = hierarchy[0, child, 0]
        path = [part for i in range(len(outer)) for part in (outer[i:i + 1], *bridges.get(i, ()))]
        polys.append(np.concatenate(path))
    return polys


def synthesize_occluded_sample(
    image: np.ndarray,
    items: list[tuple[int, np.ndarray]],
    rng: random.Random,
) -> tuple[np.ndarray, list[tuple[int, np.ndarray]]] | None:
    """在蓝块边缘随机叠加 1 个异色杂物块（遮挡 12%–36%），同步裁切标注多边形。"""
    h, w = image.shape[:2]
    blue_polys = [poly for cls_id, poly in items if cls_id == 0]
    if not blue_polys:
        return None

    target_poly = rng.choice(blue_polys)
    blue_mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(blue_mask, [np.rint(target_poly).astype(np.int32)], 255)
    blue_area = int(np.count_nonzero(blue_mask))
    if blue_area < 400:
        return None

    bx, by, bw, bh = cv2.boundingRect(np.rint(target_poly).astype(np.int32))
    side = max(bw, bh)
    occluder_mask = np.zeros((h, w), np.uint8)

    # 在蓝块四周选一个靠近边缘的位置放置旋转矩形杂物，使遮挡比例落在 [12%, 36%]。
    placed = False
    for _ in range(18):
        angle = rng.uniform(0.0, 2.0 * np.pi)
        dist = rng.uniform(0.32, 0.68) * side
        cx = bx + bw * 0.5 + np.cos(angle) * dist
        cy = by + bh * 0.5 + np.sin(angle) * dist
        ow = rng.uniform(0.45, 1.05) * side
        oh = rng.uniform(0.45, 1.05) * side
        rot = rng.uniform(0.0, 180.0)
        box = cv2.boxPoints(((cx, cy), (ow, oh), rot))
        cand = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(cand, np.rint(box).astype(np.int32), 255)
        overlap = int(np.count_nonzero(cand & blue_mask)) / float(blue_area)
        if 0.12 <= overlap <= 0.36:
            occluder_mask = cand
            placed = True
            break

    if not placed:
        return None

    # 给合成杂物加上轻微渐变光照与噪声，避免模型只记住纯平色块。
    aug = image.copy()
    base_color = np.array(rng.choice(OCCLUDER_PALETTE_BGR), dtype=np.float32)
    ys, xs = np.nonzero(occluder_mask)
    oy0, oy1 = int(ys.min()), int(ys.max()) + 1
    ox0, ox1 = int(xs.min()), int(xs.max()) + 1
    patch_h, patch_w = oy1 - oy0, ox1 - ox0
    grad_x = np.linspace(rng.uniform(0.85, 1.0), rng.uniform(1.0, 1.15), patch_w, dtype=np.float32)
    grad_y = np.linspace(rng.uniform(0.88, 1.0), rng.uniform(1.0, 1.12), patch_h, dtype=np.float32)
    shading = np.outer(grad_y, grad_x)[:, :, None]
    np_rng = np.random.default_rng(rng.randrange(1 << 30))
    noise = np_rng.normal(0.0, 4.5, size=(patch_h, patch_w, 3)).astype(np.float32)
    textured = np.clip(base_color[None, None, :] * shading + noise, 0, 255).astype(np.uint8)

    # 边缘 1 px 羽化，模拟真实相机 PSF。
    soft = cv2.GaussianBlur(occluder_mask[oy0:oy1, ox0:ox1].astype(np.float32) / 255.0, (3, 3), 0.6)[:, :, None]
    roi = aug[oy0:oy1, ox0:ox1].astype(np.float32)
    aug[oy0:oy1, ox0:ox1] = np.clip(roi * (1.0 - soft) + textured.astype(np.float32) * soft, 0, 255).astype(np.uint8)

    # 同步从所有目标标注多边形里扣除被杂物遮挡的像素。
    new_items: list[tuple[int, np.ndarray]] = []
    for cls_id, poly in items:
        m = np.zeros((h, w), np.uint8)
        cv2.fillPoly(m, [np.rint(poly).astype(np.int32)], 255)
        if not np.any(m & occluder_mask):
            new_items.append((cls_id, poly))
            continue
        orig_area = int(np.count_nonzero(m))
        m[occluder_mask > 0] = 0
        if int(np.count_nonzero(m)) < max(180, int(0.35 * orig_area)):
            continue
        for sub_poly in _mask_to_polygons(m):
            new_items.append((cls_id, sub_poly))

    if not any(cls_id == 0 for cls_id, _ in new_items):
        return None
    return aug, new_items


def collect_labeled_groups(images_root: Path) -> dict[str, list[tuple[Path, Path]]]:
    """扫描所有已标注（旁边存在同名 .json）的原图，按子目录名分组。"""
    groups: dict[str, list[tuple[Path, Path]]] = {}
    if not images_root.is_dir():
        return groups
    for img_path in sorted(images_root.rglob("*")):
        if not img_path.is_file() or img_path.suffix.lower() not in IMAGE_EXTS:
            continue
        json_path = img_path.with_suffix(".json")
        if not json_path.is_file():
            continue
        rel = img_path.relative_to(images_root)
        group = rel.parts[0] if len(rel.parts) > 1 else "default"
        groups.setdefault(group, []).append((img_path, json_path))
    return groups


def export_yolo_seg_dataset(
    images_root: Path,
    export_dir: Path,
    *,
    val_ratio: float = 0.2,
    test_groups: tuple[str, ...] = (),
    synth_occlude_per_image: int = 2,
    seed: int = 42,
) -> dict:
    """将 X-AnyLabeling 多边形标注按组导出为 Ultralytics YOLO-Seg 数据集与 data.yaml。"""
    groups = collect_labeled_groups(images_root)
    if not groups:
        raise ValueError(f"在 {images_root} 下未找到任何已标注图片（同名 .json）")

    rng = random.Random(seed)
    test_set = set(test_groups)
    remaining = [g for g in sorted(groups) if g not in test_set]
    rng.shuffle(remaining)

    if len(remaining) == 1:
        train_groups = remaining
        val_groups = remaining
    else:
        val_count = max(1, int(round(len(remaining) * val_ratio)))
        val_count = min(val_count, len(remaining) - 1)
        val_groups = remaining[:val_count]
        train_groups = remaining[val_count:]

    if export_dir.exists():
        shutil.rmtree(export_dir)

    splits: dict[str, list[str]] = {
        "train": train_groups,
        "val": val_groups,
    }
    if test_set:
        splits["test"] = [g for g in sorted(groups) if g in test_set]

    counts = {"train": 0, "val": 0, "test": 0, "synth_train": 0}
    for split, split_groups in splits.items():
        img_out = export_dir / "images" / split
        lbl_out = export_dir / "labels" / split
        img_out.mkdir(parents=True, exist_ok=True)
        lbl_out.mkdir(parents=True, exist_ok=True)

        for group in split_groups:
            for img_path, json_path in groups[group]:
                image = cv2.imread(str(img_path))
                if image is None:
                    continue
                h, w = image.shape[:2]
                jw, jh, items = parse_xanylabeling_polygons(json_path)
                if jw > 0 and jh > 0 and (jw != w or jh != h):
                    scale = np.array([w / float(jw), h / float(jh)], dtype=np.float32)
                    items = [(cid, poly * scale) for cid, poly in items]
                lines = _polygons_to_yolo_lines(items, w, h)
                if not lines:
                    continue

                stem = f"{group}__{img_path.stem}"
                dst_img = img_out / f"{stem}{img_path.suffix.lower()}"
                shutil.copy2(img_path, dst_img)
                (lbl_out / f"{stem}.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
                counts[split] += 1

                if split == "train" and synth_occlude_per_image > 0:
                    for aug_idx in range(synth_occlude_per_image):
                        synth = synthesize_occluded_sample(image, items, rng)
                        if synth is None:
                            continue
                        aug_img, aug_items = synth
                        aug_lines = _polygons_to_yolo_lines(aug_items, w, h)
                        if not aug_lines:
                            continue
                        aug_stem = f"{stem}__occ{aug_idx + 1}"
                        cv2.imwrite(str(img_out / f"{aug_stem}.png"), aug_img)
                        (lbl_out / f"{aug_stem}.txt").write_text("\n".join(aug_lines) + "\n", encoding="utf-8")
                        counts["synth_train"] += 1

    if counts["train"] == 0:
        raise ValueError("训练集中没有有效的多边形标注，请检查标签名是否为 blue_cube / pink_frame / orange_frame")

    yaml_lines = [
        f"path: {export_dir.resolve()}",
        "train: images/train",
        "val: images/val",
    ]
    if counts["test"] > 0:
        yaml_lines.append("test: images/test")
    yaml_lines.append("names:")
    for cid, cname in sorted(SEG_CLASSES.items()):
        yaml_lines.append(f"  {cid}: {cname}")
    data_yaml = export_dir / "data.yaml"
    data_yaml.write_text("\n".join(yaml_lines) + "\n", encoding="utf-8")

    return {
        "data_yaml": data_yaml,
        "counts": counts,
        "train_groups": train_groups,
        "val_groups": val_groups,
        "test_groups": splits.get("test", []),
    }
