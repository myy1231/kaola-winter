"""验证抗遮挡 6D 渲染对齐、绿色杂物遮挡、搭粉框斜放、大基线选位及 YOLO11m-Seg 数据导出链路。"""

import json
import random
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from kaola_arm.feedback import verify_stage1_transfer
from kaola_arm.follower import choose_second_view_joints
from kaola_arm.geometry import joint_bounds, load_camera
from kaola_arm.grasp import _grasp_directions
from kaola_arm.perception import SceneNotFound, check_cube_view, check_pink_outer_edges, detect_stage1_scene
from kaola_arm.wrist import camera_at
from kaola_vision.contour_localization import _supports_pink_quad, edge_samples, pink_edges_supported
from kaola_vision.cube_pose import cube_geometry
from kaola_vision.hsv_segmentation import color_exclusion_mask, segment_colors
from kaola_vision.pink_reference import _camera_from_pink_mask, _camera_from_segments, rim_points
from kaola_vision.pipeline import analyze_frame, fit_cube_pose_3d
from kaola_vision.seg_dataset import export_yolo_seg_dataset, parse_xanylabeling_polygons, synthesize_occluded_sample
from kaola_vision.segmentation import SegModel, estimate_occluder_mask
from kaola_vision.triangulation import CubePoseNotFound, triangulate_cube

from test_rim_pick import PINK, SQUARE, TABLE, scene_image, supported_block

ROOT = Path(__file__).resolve().parents[1]


def paint_green_occluder(image, camera, center_xyz, size_mm=(32.0, 32.0, 42.0), color_bgr=(40, 175, 45)):
    """在指定基座 3D 位置叠加一块绿色杂物（覆盖其后方蓝块局部像素）。"""
    from kaola_vision.cube_pose import UNIT_CORNERS

    verts = np.asarray(center_xyz, float) + UNIT_CORNERS * np.asarray(size_mm, float)
    uv = cv2.projectPoints(
        verts, camera["rvec"], camera["t_mm"],
        np.asarray(camera["K"], float), np.asarray(camera["dist"], float),
    )[0].reshape(-1, 2)
    hull = cv2.convexHull(np.rint(uv).astype(np.int32))
    cv2.fillConvexPoly(image, hull, color_bgr)
    return image


class SegAndOcclusionTests(unittest.TestCase):
    def setUp(self):
        path = ROOT / "config/local.json"
        self.cfg = json.loads(path.read_text(encoding="utf-8"))
        load_camera(self.cfg, path)
        self.home = np.array(self.cfg["home_deg"])
        self.bounds = joint_bounds(self.cfg)

    def test_wide_baseline_second_view_exceeds_18_deg(self):
        cam0 = camera_at(self.cfg, self.home)
        bottom = np.column_stack((PINK + SQUARE * 20.0, np.full(4, TABLE)))
        frame0 = scene_image(cam0, bottom, np.eye(3))
        _, _, res0 = analyze_frame(frame0, self.cfg["vision"], colors=("pink", "blue"))
        q2 = choose_second_view_joints(
            self.cfg, self.home, self.bounds,
            target_uv=res0["blue"].center,
            wide_baseline=True,
        )
        cam2 = camera_at(self.cfg, q2)
        R0 = cv2.Rodrigues(cam0["rvec"])[0]
        R2 = cv2.Rodrigues(cam2["rvec"])[0]
        o0 = -R0.T @ cam0["t_mm"]
        o2 = -R2.T @ cam2["t_mm"]
        target = np.r_[PINK, TABLE + 20.0]
        r0 = (target - o0) / np.linalg.norm(target - o0)
        r2 = (target - o2) / np.linalg.norm(target - o2)
        ray_angle = float(np.degrees(np.arccos(np.clip(float(r0 @ r2), -1.0, 1.0))))
        self.assertGreaterEqual(ray_angle, 18.0)

    def test_green_clutter_partial_occlusion_pose_and_grasp_avoidance(self):
        """绿色杂物遮挡蓝块一角（约 20%–30%）时：不误拒观测、位姿不被推偏、且抓取方向自动避开杂物。"""
        cam_a = camera_at(self.cfg, self.home)
        q_wide = self.home + np.array([-28.0, 18.0, -14.0, -8.0, 0.0])
        cam_b = camera_at(self.cfg, q_wide)

        yaw = 12.0
        rot = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
        bottom = np.column_stack(((SQUARE * 20.0) @ rot[:2, :2].T + PINK, np.full(4, TABLE)))
        true_center = np.r_[PINK, TABLE + 20.0]

        # 在蓝块偏向相机侧 +Y 方向放一块绿色杂物，使其在画面上盖住蓝块约 20%–30% 的边角。
        green_pos = np.array([PINK[0] - 26.0, PINK[1] + 22.0, TABLE + 21.0])
        img_a = paint_green_occluder(scene_image(cam_a, bottom, rot), cam_a, green_pos)
        img_b = paint_green_occluder(scene_image(cam_b, bottom, rot), cam_b, green_pos)

        # 验证在线杂物掩膜准确捕获绿色杂物且不在空桌面误报。
        _, masks_a, res_a = analyze_frame(img_a, self.cfg["vision"], colors=("pink", "orange", "blue"))
        valid_a, clutter_a = estimate_occluder_mask(
            img_a, masks_a["blue"], pink_mask=masks_a["pink"], orange_mask=masks_a["orange"],
        )
        self.assertGreater(int(np.count_nonzero(clutter_a)), 200)
        self.assertGreater(int(np.count_nonzero(valid_a == 0)), 200)

        # 验证观测核验不会因绿块咬掉一角而误报“蓝块外轮廓存在明显缺口”。
        check_cube_view(img_a, res_a, masks_a["pink"], self.cfg, cam_a)

        # 验证抗遮挡 6D 求解器不被绿块推偏。
        scene = detect_stage1_scene(img_a, self.cfg, cam_a, second_view=(img_b, cam_b))
        cube = scene["blue_cube_3d"]
        np.testing.assert_allclose(cube["center_xyz_mm"], true_center, atol=4.5)
        self.assertLess(cube["tilt_deg"], 6.0)
        self.assertIn("clutter_directions_base", cube)
        self.assertGreater(len(cube["clutter_directions_base"]), 0)

        # 验证抓取侧面选择优先避开杂物所在轴向。
        clutter_dir = [1.0, 0.0]
        dirs = _grasp_directions(self.cfg, true_center[:2], np.eye(3), self.home, clutter_dirs=[clutter_dir])
        best_normal = dirs[0][2]
        self.assertLess(abs(float(best_normal[:2] @ np.array(clutter_dir))), 0.3)

    def test_tilted_on_rim_with_occlusion_render_compare(self):
        """蓝块一边搭在粉框上（倾角 18°）且有近壁遮挡时，抗遮挡 6D 求解器稳定收敛。"""
        from kaola_vision.pink_reference import rim_points

        cam_a = camera_at(self.cfg, self.home)
        bottom, rot = supported_block(180, 18)
        true_center = bottom.mean(axis=0) + 20.0 * rot[:, 2]
        img_a = scene_image(cam_a, bottom, rot, occlude=True)
        _, _, res_a = analyze_frame(img_a, self.cfg["vision"], colors=("pink", "blue"))
        rim = rim_points({"center_xy_mm": PINK.tolist(), "angle_deg": 0.0}, self.cfg["stage1_task"], TABLE)
        q_b = choose_second_view_joints(
            self.cfg, self.home, self.bounds, target_uv=res_a["blue"].center, rim=rim, wide_baseline=True,
        )
        cam_b = camera_at(self.cfg, q_b)
        img_b = scene_image(cam_b, bottom, rot, occlude=True)
        scene = detect_stage1_scene(img_a, self.cfg, cam_a, second_view=(img_b, cam_b))
        cube = scene["blue_cube_3d"]
        np.testing.assert_allclose(cube["center_xyz_mm"], true_center, atol=3.5)
        self.assertAlmostEqual(cube["tilt_deg"], 18.0, delta=3.5)

    def test_xanylabeling_polygon_export_and_synthetic_occlusion(self):
        """验证 X-AnyLabeling 多边形 JSON 解析、随机异色遮挡合成增强与按组导出。"""
        with TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            images_root = tmp_path / "images"
            for grp in ("group_a", "group_b"):
                gdir = images_root / grp
                gdir.mkdir(parents=True)
                img = np.full((360, 640, 3), (170, 185, 195), np.uint8)
                cv2.rectangle(img, (240, 120), (340, 220), (200, 130, 30), -1)
                img_path = gdir / "01.png"
                cv2.imwrite(str(img_path), img)
                payload = {
                    "imageWidth": 640,
                    "imageHeight": 360,
                    "shapes": [
                        {
                            "label": "blue_cube",
                            "shape_type": "polygon",
                            "points": [[240, 120], [340, 120], [340, 220], [240, 220]],
                        },
                        {
                            "label": "pink_frame",
                            "shape_type": "polygon",
                            "points": [[180, 80], [400, 80], [400, 280], [180, 280]],
                        },
                    ],
                }
                img_path.with_suffix(".json").write_text(json.dumps(payload), encoding="utf-8")

            w, h, items = parse_xanylabeling_polygons(images_root / "group_a" / "01.json")
            self.assertEqual((w, h), (640, 360))
            self.assertEqual([cid for cid, _ in items], [0, 1])

            img = cv2.imread(str(images_root / "group_a" / "01.png"))
            synth = synthesize_occluded_sample(img, items, random.Random(7))
            self.assertIsNotNone(synth)
            aug_img, aug_items = synth
            self.assertEqual(aug_img.shape, img.shape)
            self.assertTrue(any(cid == 0 for cid, _ in aug_items))

            export_dir = tmp_path / "exported"
            summary = export_yolo_seg_dataset(images_root, export_dir, synth_occlude_per_image=2, seed=42)
            self.assertTrue(summary["data_yaml"].is_file())
            self.assertEqual(summary["counts"]["train"], 1)
            self.assertEqual(summary["counts"]["val"], 1)
            self.assertGreaterEqual(summary["counts"]["synth_train"], 1)
            self.assertTrue(set(summary["train_groups"]).isdisjoint(set(summary["val_groups"])))

    def test_occluded_ring_uses_visible_sides_and_keeps_other_rings_separate(self):
        from kaola_vision.contour_localization import locate_color

        pink = np.zeros((320, 600), np.uint8)
        blue = np.zeros_like(pink)
        cv2.rectangle(pink, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(blue, (138, 20), (180, 275), 255, -1)
        pink[blue > 0] = 0
        result = locate_color(pink, "pink", blue_mask=blue)
        self.assertEqual(result.candidate_count, 1)
        np.testing.assert_allclose(result.center, [160, 150], atol=1)
        self.assertGreater(cv2.boundingRect(result.contour)[2], 220)

        # 两个独立的完整框同时碰到一块蓝色遮挡物时，仍须报告歧义。
        cv2.rectangle(pink, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(pink, (340, 40), (560, 260), 255, 14)
        blue.fill(0)
        cv2.rectangle(blue, (268, 130), (342, 175), 255, -1)
        pink[blue > 0] = 0
        self.assertEqual(locate_color(pink, "pink", blue_mask=blue).candidate_count, 2)

    def test_non_blue_clutter_bridges_split_pink_frame_and_passes_outer_edge_gate(self):
        """大号绿色杂物跨压粉框将粉框截成两段（无蓝块桥接）时，HSV 与外边核验均能恢复唯一粉框；桌面空缺仍被拒绝。"""
        cam = camera_at(self.cfg, self.home)
        bottom = np.column_stack((PINK + SQUARE * 20.0, np.full(4, TABLE)))
        clean_img = scene_image(cam, bottom, np.eye(3))
        _, _, base_res = analyze_frame(clean_img, self.cfg["vision"], colors=("pink", "orange", "blue"))
        base_center = np.asarray(base_res["pink"].center, float)
        quad = cv2.approxPolyDP(base_res["pink"].contour, 8.0, True).reshape(-1, 2).astype(float)

        # 用两块绿色杂物分别压断粉框两条对边的中段（每条边挡住约 35%），将粉框掩膜截成两段独立连通域，且远离蓝块。
        img_green = clean_img.copy()
        img_table = clean_img.copy()
        table_bgr = tuple(int(c) for c in np.median(clean_img[:40, :40].reshape(-1, 3), axis=0))
        for edge_idx in (0, 2):
            p0, p1 = quad[edge_idx], quad[(edge_idx + 1) % 4]
            mid = 0.5 * (p0 + p1)
            inward = base_center - mid
            inward = inward / max(float(np.linalg.norm(inward)), 1e-6)
            edge_dir = (p1 - p0) / max(float(np.linalg.norm(p1 - p0)), 1e-6)
            half_w = 0.16 * float(np.linalg.norm(p1 - p0))
            # 沿框壁方向宽约 32%、法向跨越内外壁（外扩 10 px、内伸 36 px），彻底切断该侧粉框像素。
            poly = np.rint(np.array([
                mid - half_w * edge_dir - 10.0 * inward,
                mid + half_w * edge_dir - 10.0 * inward,
                mid + half_w * edge_dir + 36.0 * inward,
                mid - half_w * edge_dir + 36.0 * inward,
            ])).astype(np.int32)
            cv2.fillConvexPoly(img_green, poly, (40, 175, 45))
            cv2.fillConvexPoly(img_table, poly, table_bgr)

        # 确认绿色杂物确实把原始粉框掩膜截成了至少两段。
        from kaola_vision.hsv_segmentation import segment_colors
        raw_pink = segment_colors(img_green, self.cfg["vision"], colors=("pink",))["pink"]
        raw_cnts, _ = cv2.findContours(raw_pink, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        big_cnts = [c for c in raw_cnts if cv2.contourArea(c) > 200]
        self.assertGreaterEqual(len(big_cnts), 2)

        # 绿块压断的两段粉框应被杂物桥接恢复，且通过 check_cube_view / check_pink_outer_edges。
        _, masks_g, res_g = analyze_frame(img_green, self.cfg["vision"], colors=("pink", "orange", "blue"))
        self.assertEqual(res_g["pink"].candidate_count, 1)
        np.testing.assert_allclose(res_g["pink"].center, base_center, atol=6.0)
        check_cube_view(img_green, res_g, masks_g["pink"], self.cfg, cam)

        # 若相同位置是空桌面断裂（无杂物），不能误合并成完整粉框。
        _, _, res_t = analyze_frame(img_table, self.cfg["vision"], colors=("pink", "orange", "blue"))
        self.assertNotEqual(res_t["pink"].candidate_count, 1)

    def test_yolo_seg_preserves_single_pink_instance_across_split_and_keeps_two_separate(self):
        """YOLO-Seg 单实例被低对比度物体截成两段时保留同实例归属；双独立实例不误合并；缺整边仍拒绝。"""
        class StubSegModel:
            def __init__(self, pink_insts, blue_mask):
                self._pink_insts = pink_insts
                self._blue = blue_mask

            def segment_colors(self, frame, vision=None, colors=None):
                merged_pink = np.zeros(frame.shape[:2], np.uint8)
                for m in self._pink_insts:
                    merged_pink |= m
                out = {"pink": merged_pink, "blue": self._blue.copy(), "orange": np.zeros_like(merged_pink)}
                return out if colors is None else {c: out[c] for c in colors}

            def segment_instances(self, frame, vision=None, color="pink"):
                return [m.copy() for m in self._pink_insts] if color == "pink" else []

        frame = np.full((320, 600, 3), (175, 190, 200), np.uint8)
        blue = np.zeros((320, 600), np.uint8)
        cv2.rectangle(blue, (135, 125), (185, 175), 255, -1)

        # 1) 单个 pink_frame 实例在上下对边各被截断 30%（无蓝色/异色杂物桥接），同实例应直接合并并通过几何核验。
        inst_split = np.zeros((320, 600), np.uint8)
        cv2.rectangle(inst_split, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(inst_split, (130, 20), (190, 70), 0, -1)
        cv2.rectangle(inst_split, (130, 235), (190, 285), 0, -1)
        stub_one = StubSegModel([inst_split], blue)
        _, _, res_one = analyze_frame(frame, None, colors=("pink", "blue"), seg_model=stub_one)
        self.assertEqual(res_one["pink"].candidate_count, 1)
        np.testing.assert_allclose(res_one["pink"].center, [160, 150], atol=2.0)

        # 2) 两个独立的 pink_frame 实例，即使中间有蓝块接触，也必须保持歧义（candidate_count == 2）。
        inst_a = np.zeros((320, 600), np.uint8)
        inst_b = np.zeros((320, 600), np.uint8)
        cv2.rectangle(inst_a, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(inst_b, (340, 40), (560, 260), 255, 14)
        blue_bridge = np.zeros((320, 600), np.uint8)
        cv2.rectangle(blue_bridge, (268, 130), (342, 175), 255, -1)
        stub_two = StubSegModel([inst_a, inst_b], blue_bridge)
        _, _, res_two = analyze_frame(frame, None, colors=("pink", "blue"), seg_model=stub_two)
        self.assertEqual(res_two["pink"].candidate_count, 2)

        # 3) 单实例但缺失整条上边与下边（可见率 < 30% 且无遮挡解释），必须拒绝。
        inst_broken = np.zeros((320, 600), np.uint8)
        cv2.rectangle(inst_broken, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(inst_broken, (80, 20), (240, 70), 0, -1)
        cv2.rectangle(inst_broken, (80, 235), (240, 285), 0, -1)
        stub_broken = StubSegModel([inst_broken], np.zeros_like(blue))
        _, _, res_broken = analyze_frame(frame, None, colors=("pink", "blue"), seg_model=stub_broken)
        self.assertEqual(res_broken["pink"].candidate_count, 0)

    def test_yolo_seg_merges_split_pink_instances_when_fragment_is_rectangular(self):
        """YOLO-Seg 将被遮挡的单个粉框拆成多个实例且大残片本身满足矩形度时，仍能合并还原完整粉框。"""
        class StubSplitSegModel:
            def __init__(self, pink_insts, blue_mask):
                self._pink_insts = pink_insts
                self._blue = blue_mask

            def segment_colors(self, frame, vision=None, colors=None):
                merged_pink = np.zeros(frame.shape[:2], np.uint8)
                for m in self._pink_insts:
                    merged_pink |= m
                out = {"pink": merged_pink, "blue": self._blue.copy(), "orange": np.zeros_like(merged_pink)}
                return out if colors is None else {c: out[c] for c in colors}

            def segment_instances(self, frame, vision=None, color="pink"):
                return [m.copy() for m in self._pink_insts] if color == "pink" else []

        frame = np.full((320, 600, 3), (175, 190, 200), np.uint8)
        # 在左上角与右上角绘制蓝色遮挡与绿色杂物块，真正压断上边与左右竖边，把粉框隔成 2 个独立实例。
        blue_occ = np.zeros((320, 600), np.uint8)
        cv2.rectangle(blue_occ, (38, 28), (112, 125), 255, -1)
        cv2.rectangle(frame, (38, 28), (112, 125), (190, 110, 20), -1)
        cv2.rectangle(frame, (218, 28), (285, 125), (40, 175, 45), -1)

        inst_u = np.zeros((320, 600), np.uint8)
        cv2.rectangle(inst_u, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(inst_u, (35, 25), (285, 122), 0, -1)  # 留出足够高的 U 型残片，其凸包单独满足矩形度

        inst_top = np.zeros((320, 600), np.uint8)
        cv2.rectangle(inst_top, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(inst_top, (35, 80), (285, 275), 0, -1)
        cv2.rectangle(inst_top, (35, 25), (110, 85), 0, -1)
        cv2.rectangle(inst_top, (220, 25), (285, 85), 0, -1)

        stub = StubSplitSegModel([inst_u, inst_top], blue_occ)
        _, _, res = analyze_frame(frame, None, colors=("pink", "blue"), seg_model=stub)
        self.assertEqual(res["pink"].candidate_count, 1)
        np.testing.assert_allclose(res["pink"].center, [160, 150], atol=4.0)
        _, _, _, bh = cv2.boundingRect(res["pink"].contour)
        self.assertGreater(bh, 215)

        # 两个各自完整的独立粉框，仍须保持 candidate_count == 2。
        full_a = np.zeros((320, 600), np.uint8)
        full_b = np.zeros((320, 600), np.uint8)
        cv2.rectangle(full_a, (50, 40), (270, 260), 255, 14)
        cv2.rectangle(full_b, (340, 40), (560, 260), 255, 14)
        _, _, res_two = analyze_frame(frame, None, colors=("pink", "blue"), seg_model=StubSplitSegModel([full_a, full_b], blue_occ))
        self.assertEqual(res_two["pink"].candidate_count, 2)

    def test_render_compare_edge_error_consistent_with_pink_mask_under_zbuf(self):
        """蓝块垫高投影越过完整粉框掩膜且启用 use_zbuf=True 时，free_border 边误差不被误罚虚高。"""
        from kaola_vision.hsv_segmentation import segment_colors
        from kaola_vision.render_compare import RenderView

        cam = camera_at(self.cfg, self.home)
        elevated_z = TABLE + 40.0
        bottom = np.column_stack((PINK + SQUARE * 20.0, np.full(4, elevated_z)))
        rot = np.eye(3)
        true_center = np.r_[PINK, elevated_z + 20.0]

        frame = scene_image(cam, bottom, rot, occlude=True)
        masks = segment_colors(frame, self.cfg["vision"], colors=("pink", "orange", "blue"))
        # 使用真实掩膜构造与现场一致的 valid_mask（包含粉框屏蔽）。
        valid_mask, clutter_mask = estimate_occluder_mask(
            frame, masks["blue"], pink_mask=masks["pink"], orange_mask=masks["orange"],
        )
        rv = RenderView.build(
            frame,
            masks["blue"],
            cam,
            valid_mask=valid_mask,
            clutter_mask=clutter_mask,
            pink_mask=masks["pink"],
            pink_frame_3d={"center_xy_mm": PINK.tolist(), "angle_deg": 0.0},
            task=self.cfg["stage1_task"],
            table_z=TABLE,
        )
        self.assertTrue(np.any(rv.obs_blue & (~rv.pink_valid)))
        iou, edge_err, _ = rv.evaluate(true_center, rot, 40.0, use_zbuf=True)
        self.assertGreater(iou, 0.90)
        self.assertLess(edge_err, 3.0)

    def test_local_config_seg_weights_resolves_to_existing_file(self):
        """正式配置 config/local.json 中指定的默认分割权重路径应解析到有效权重文件。"""
        configured = Path(self.cfg["vision"]["seg_weights"])
        resolved = configured if configured.is_absolute() else ((ROOT / "config" / configured).resolve())
        self.assertTrue(resolved.is_file(), f"未找到默认分割权重: {resolved}")

    def test_recorded_rim_view_passes_live_geometry_gates(self):
        from kaola_arm.perception import check_observation_frame, check_second_view_frame
        from run_seg import _load_run_frames

        folder = ROOT / "outputs/task1-so101-runs/run-20261206-224214-JzyhHN"
        if not (folder / "motion.jsonl").is_file():
            self.skipTest("缺少 22:42 搭框原图")
        views = {label: (cv2.imread(str(path)), camera_at(self.cfg, joints))
                 for label, path, joints in _load_run_frames(folder)}
        first, cam_a = views["first-view"]
        second, cam_b = views["second-view"]
        rim = check_observation_frame(first, {}, self.cfg, cam_a, check_rim=True, check_cube=True)
        check_second_view_frame(second, self.cfg, cam_b, rim)

        wrong_rim = rim.copy()
        wrong_rim[:, 0] += 60
        with self.assertRaises(ValueError):
            check_second_view_frame(second, self.cfg, cam_b, wrong_rim)

    def test_real_failed_run_1410_replay_recovers(self):
        """离线回放 12 月 6 日 14:10 全部 4 次失败的真实日志，验证新 6D 方案能够成功重建。"""
        run_dir = ROOT / "outputs/task1-so101-runs/run-20261206-141003-QOcMAA"
        if not (run_dir / "motion.jsonl").is_file():
            self.skipTest("缺少 14:10 实机日志")

        from run_seg import _load_run_frames

        records = _load_run_frames(run_dir)
        first_views = [(p, q) for s, p, q in records if s == "first-view"]
        second_views = [(p, q) for s, p, q in records if s == "second-view"]
        first_path, first_q = first_views[-1]
        first_img = cv2.imread(str(first_path))
        cam_a = camera_at(self.cfg, first_q)
        table_z = float(self.cfg["geometry"]["table_z_mm"])

        passed = 0
        for sec_path, sec_q in second_views:
            sec_img = cv2.imread(str(sec_path))
            cam_b = camera_at(self.cfg, sec_q)
            try:
                scene = detect_stage1_scene(first_img, self.cfg, cam_a, second_view=(sec_img, cam_b))
                cube = scene["blue_cube_3d"]
                top_h = cube["top_z_mm"] - table_z
                self.assertTrue(32.0 <= top_h <= 48.0, f"{sec_path.name} 测高异常: {top_h:.1f} mm")
                self.assertLess(cube["tilt_deg"], 10.0)
                passed += 1
            except Exception:
                pass
        self.assertGreaterEqual(passed, 3, f"14:10 失败日志中至少应恢复 3/4 组，实际仅 {passed}/{len(second_views)}")


class VisionOcclusionRegressionTests(unittest.TestCase):
    desk = (175, 190, 200)
    blue = (205, 133, 32)
    green = (40, 175, 45)
    cube_offset_px = np.array([190, 150])
    view_colors = ("pink", "orange", "blue")

    def setUp(self):
        self.camera = {
            "image_size": (800, 400),
            "K": np.array([[500., 0., 240.], [0., 500., 200.], [0., 0., 1.]]),
            "dist": np.zeros(5),
            "rvec": np.array([np.pi, 0., 0.]),
            "t_mm": np.array([0., 0., 260.]),
        }
        self.cfg = {
            "stage1_task": {
                "frame_outer_mm": 120., "frame_inner_mm": 100., "frame_height_mm": 10.,
                "cube_edge_mm": 40., "height_reference": "kinematics",
            },
            "geometry": {"table_z_mm": 0.},
            "vision": {"pink": {}, "orange": {}, "blue": {}},
            "visual_feedback": {"blue_area_px2": [3000., 15000.]},
        }
        self.rim = self.rim_at((0., 0.))
        self.seg_model = SegModel.__new__(SegModel)
        self.enterContext(patch.object(self.seg_model, "_predict_instances", side_effect=self.synthetic_instances))

    def synthetic_instances(self, frame):
        masks = segment_colors(frame, colors=self.view_colors)
        return {color: [(1., mask)] if np.any(mask) else [] for color, mask in masks.items()}

    def rim_at(self, xy):
        return rim_points({"center_xy_mm": xy, "angle_deg": 0.}, self.cfg["stage1_task"], 0.)

    def project(self, points, camera=None):
        cam = self.camera if camera is None else camera
        return cv2.projectPoints(points, cam["rvec"], cam["t_mm"], cam["K"], cam["dist"])[0].reshape(-1, 2)

    def scene(self, camera=None):
        frame = np.full((400, 800, 3), self.desk, np.uint8)
        for rim, color in ((self.rim, (160, 100, 210)), (self.rim_at((150., 0.)), (60, 100, 195))):
            uv = np.rint(self.project(rim, camera)).astype(np.int32)
            cv2.fillConvexPoly(frame, uv[:4], color)
            cv2.fillConvexPoly(frame, uv[4:], self.desk)
        return frame

    def paint_cube(self, frame, points=((0, 0), (100, 0), (100, 100), (0, 100))):
        cv2.fillConvexPoly(frame, np.asarray(points, np.int32) + self.cube_offset_px, self.blue)

    def exclude(self, *polygons, offset=(0, 0)):
        self.cfg["vision"]["blue"]["exclude_polygons"] = [
            (np.asarray(poly) + offset).tolist() for poly in polygons
        ]

    def analyze(self, frame, seg_model):
        _, masks, results = analyze_frame(frame, self.cfg["vision"], colors=self.view_colors, seg_model=seg_model)
        return masks, results

    def test_light_finger_shave_and_notch_reach_render_comparison(self):
        for shape, finger, expected_ratio in (
            (((90, 0), (100, 0), (100, 100), (0, 100), (0, 90)),
             ((30, 13), (55, 13), (55, 34), (30, 34)), 0.60),
            (((0, 0), (100, 0), (100, 100), (0, 100)),
             ((25, -10), (75, -10), (75, 48), (25, 48)), 0.75),
        ):
            with self.subTest(expected_ratio=expected_ratio):
                frame = self.scene()
                self.paint_cube(frame, shape)
                self.exclude(finger, offset=self.cube_offset_px)
                masks, results = self.analyze(frame, self.seg_model)
                contour = results["blue"].contour
                self.assertIsNotNone(contour)
                area = cv2.contourArea(contour)
                if expected_ratio == 0.60:
                    _, (width, height), _ = cv2.minAreaRect(contour)
                    self.assertAlmostEqual(area / (width * height), expected_ratio, delta=0.02)
                    self.assertIsNone(self.analyze(frame, None)[1]["blue"].contour)
                else:
                    self.assertAlmostEqual(area / cv2.contourArea(cv2.convexHull(contour)), expected_ratio, delta=0.02)
                    _, (width, height), _ = cv2.minAreaRect(contour)
                    self.assertGreater(area / (width * height), 0.65)
                np.testing.assert_allclose(
                    check_cube_view(frame, results, masks["pink"], self.cfg, self.camera, seg_model=self.seg_model),
                    results["blue"].center,
                )
                pose = dict(cube_geometry([0., 0., 20.], np.eye(3), 40.), method="render_compare")
                with (
                    patch("kaola_vision.render_compare.solve_render_compare_pose", return_value=pose) as render,
                    patch("kaola_vision.triangulation._rigid_cube_pose") as rigid,
                ):
                    scene = detect_stage1_scene(
                        frame, self.cfg, self.camera, second_view=(frame.copy(), self.camera),
                        seg_model=self.seg_model,
                    )
                render.assert_called_once()
                rigid.assert_not_called()
                self.assertEqual(scene["blue_cube_3d"]["method"], "render_compare")
                for view in render.call_args.args[0]:
                    self.assertTrue(np.any(view.obs_blue & ~view.clutter_valid))

    def test_heavy_finger_hull_or_border_is_rejected(self):
        for case, fingers in (
            ("hull", (((18, -8), (82, -8), (82, 58), (18, 58)),)),
            ("border", (((-2, -10), (100, -10), (100, -1), (-2, -1)),
                        ((-10, -2), (-1, -2), (-1, 100), (-10, 100)))),
        ):
            with self.subTest(case=case):
                frame = self.scene()
                self.paint_cube(frame)
                self.exclude(*fingers, offset=self.cube_offset_px)
                masks, results = self.analyze(frame, self.seg_model)
                self.assertIsNotNone(results["blue"].contour)
                with self.assertRaisesRegex(SceneNotFound, "蓝块轮廓接触夹指遮挡区"):
                    check_cube_view(frame, results, masks["pink"], self.cfg, self.camera, seg_model=self.seg_model)

    def test_hsv_still_rejects_light_finger_touch(self):
        frame = self.scene()
        self.paint_cube(frame)
        self.exclude(((-10, -10), (8, -10), (8, -2), (-10, -2)), offset=self.cube_offset_px)
        masks, results = self.analyze(frame, None)
        self.assertIsNotNone(results["blue"].contour)
        with self.assertRaisesRegex(SceneNotFound, "蓝块轮廓接触夹指遮挡区"):
            check_cube_view(frame, results, masks["pink"], self.cfg, self.camera)

    def test_finger_occlusion_disallows_rigid_fallback_when_render_is_ambiguous(self):
        frame = self.scene()
        self.paint_cube(frame)
        self.exclude(((-12, 15), (-2, 15), (-2, 45), (-12, 45)), offset=self.cube_offset_px)
        masks, results = self.analyze(frame, self.seg_model)
        view = (frame, results["blue"].contour, self.camera)
        emask = color_exclusion_mask(frame.shape[:2], self.cfg["vision"]["blue"])
        self.assertFalse(np.any(emask & masks["blue"]))
        for bmask in (masks["blue"], None):
            with (
                self.subTest(explicit_blue_mask=bmask is not None),
                patch("kaola_vision.triangulation._render_compare_fallback", return_value=None) as render,
                patch("kaola_vision.triangulation._rigid_cube_pose") as rigid,
            ):
                with self.assertRaisesRegex(CubePoseNotFound, "夹指遮挡下双视角无法唯一确定蓝块位姿"):
                    triangulate_cube(view, view, 40., exclude_masks=(None, emask), blue_masks=(None, bmask))
                render.assert_called_once()
                rigid.assert_not_called()

    def test_clear_view_routing_preserves_hsv_priority_and_yolo_can_fall_back(self):
        frame = self.scene()
        self.paint_cube(frame)
        _, results = self.analyze(frame, None)
        view = (frame, results["blue"].contour, self.camera)
        rigid_pose = {"method": "rigid"}
        with (
            patch("kaola_vision.triangulation._render_compare_fallback", return_value=None) as render,
            patch("kaola_vision.triangulation._rigid_cube_pose", return_value=rigid_pose) as rigid,
        ):
            self.assertIs(triangulate_cube(view, view, 40.), rigid_pose)
            rigid.assert_called_once()
            render.assert_not_called()
            self.assertIs(triangulate_cube(view, view, 40., prefer_render_compare=True), rigid_pose)
            self.assertEqual(rigid.call_count, 2)
            render.assert_called_once()

    def test_segment_camera_keeps_five_inliers_with_one_outlier(self):
        uv = self.project(self.rim)
        ends = np.roll(uv.reshape(2, 4, 2), -1, axis=1).reshape(8, 2)
        segments = uv[:, None] + np.array([0.20, 0.80])[None, :, None] * (ends - uv)[:, None]
        segments[[3, 7]] = np.nan
        segments[2, 0, 1] += 4.5
        camera = _camera_from_segments(self.camera, self.rim, segments)
        np.testing.assert_allclose(self.project(self.rim, camera), uv, atol=2.0)

    def test_mask_camera_aligns_with_clutter_and_excluded_pixels_removed(self):
        actual = dict(self.camera, t_mm=self.camera["t_mm"] + [3., -3., 0.])
        frame = self.scene(actual)
        cv2.rectangle(frame, (200, 70), (260, 130), self.green, -1)
        finger = ((140, 274), (195, 274), (195, 325), (140, 325))
        cv2.fillConvexPoly(frame, np.asarray(finger), self.desk)
        self.exclude(finger)
        with patch("kaola_vision.pink_reference.cv2.distanceTransform", wraps=cv2.distanceTransform) as distance:
            camera = _camera_from_pink_mask(frame, self.camera, self.rim, self.cfg["vision"], seg_model=self.seg_model)
        self.assertEqual(camera["rim_source"], "mask_align")
        dt_input = distance.call_args.args[0]
        self.assertTrue(np.all(dt_input[70:131, 200:261] == 255))
        self.assertTrue(np.all(dt_input[274:326, 140:196] == 255))
        np.testing.assert_allclose(self.project(self.rim, camera), self.project(self.rim, actual), atol=1.5)
        R = cv2.Rodrigues(camera["rvec"])[0]
        self.assertTrue(np.all(self.rim @ R[2] + camera["t_mm"][2] > 0.))
        self.assertGreater((-R.T @ camera["t_mm"])[2], self.rim[0, 2])

    def test_outer_edges_allow_one_low_visibility_side_with_explanation(self):
        frame = self.scene()
        cv2.rectangle(frame, (110, 70), (305, 110), self.desk, -1)
        pink = segment_colors(frame, colors=("pink",))["pink"]
        u, v, tolerance = edge_samples(self.project(self.rim[:4]))
        distance = cv2.distanceTransform(cv2.bitwise_not(pink), cv2.DIST_L2, 3)
        visibility = (distance[v, u] <= tolerance).mean(axis=1)
        self.assertAlmostEqual(visibility[0], 0.20, delta=0.03)
        self.assertTrue(np.all(visibility[1:] >= 0.30))
        occlusion = np.zeros_like(pink)
        cv2.rectangle(occlusion, (110, 70), (305, 110), 255, -1)
        check_pink_outer_edges(frame, pink, occlusion, self.camera, self.rim)
        occlusion[:, 220:] = 0
        with self.assertRaisesRegex(SceneNotFound, "粉框外边缺少可见边段"):
            check_pink_outer_edges(frame, pink, occlusion, self.camera, self.rim)
        with self.assertRaisesRegex(SceneNotFound, "粉框外边缺少可见边段"):
            check_pink_outer_edges(frame, pink, np.zeros_like(pink), self.camera, self.rim)

    def test_pink_edge_support_thresholds(self):
        for visible, explained, supported in (
            ([.15, .30, .30, .30], [.70, .50, .50, .50], True),
            ([.149, .30, .30, .30], [.70, .50, .50, .50], False),
            ([.15, .30, .30, .30], [.699, .50, .50, .50], False),
            ([.22, .22, .30, .30], [.85, .85, .50, .50], True),
            ([.22, .22, .30, .30], [.85, .849, .50, .50], False),
            ([.22, .219, .30, .30], [.85, .85, .50, .50], False),
            ([.22, .22, .30, .30], [.85, .85, .50, .499], False),
        ):
            with self.subTest(visible=visible, explained=explained):
                self.assertIs(pink_edges_supported(visible, explained), supported)

    def test_contour_and_projected_pink_edges_share_occlusion_rules(self):
        corners = np.array([[20, 20], [220, 20], [220, 220], [20, 220]], dtype=np.int32)
        rim = np.column_stack((corners, np.zeros(4)))
        camera = {"image_size": (241, 241), "K": np.eye(3), "dist": np.zeros(5),
                  "rvec": np.zeros(3), "t_mm": np.array([0., 0., 1.])}
        frame = np.zeros((241, 241, 3), np.uint8)
        u, v, tolerance = edge_samples(corners)
        for name, pink_samples, explained_samples, filled, edge_supported in (
            ("one occluded", (5, 33, 33, 33), (24, 33, 33, 33), False, True),
            ("one unexplained", (5, 33, 33, 33), (0, 33, 33, 33), False, False),
            ("two occluded", (7, 7, 33, 33), (29, 29, 33, 33), False, True),
            ("too little explanation", (7, 7, 33, 33), (29, 28, 33, 33), False, False),
            ("too little visibility", (7, 6, 33, 33), (29, 29, 33, 33), False, False),
            ("filled inside", (7, 7, 33, 33), (29, 29, 33, 33), True, True),
        ):
            with self.subTest(name=name):
                pink = np.zeros(frame.shape[:2], np.uint8)
                occlusion = np.zeros_like(pink)
                # 粉边的距离容差还会覆盖相邻的一个采样点。
                for edge, (visible, explained) in enumerate(zip(pink_samples, explained_samples)):
                    pink[v[edge, :visible], u[edge, :visible]] = 255
                    occlusion[v[edge, :explained], u[edge, :explained]] = 255
                if filled:
                    cv2.rectangle(pink, (70, 70), (170, 170), 255, -1)
                distance = cv2.distanceTransform(cv2.bitwise_not(pink), cv2.DIST_L2, 3)
                visible = distance[v, u] <= tolerance
                explained = visible | (occlusion[v, u] > 0)
                self.assertIs(pink_edges_supported(visible.mean(axis=1), explained.mean(axis=1)), edge_supported)
                self.assertEqual(_supports_pink_quad(corners, distance, occlusion), edge_supported and not filled)
                if edge_supported:
                    check_pink_outer_edges(frame, pink, occlusion, camera, rim)
                else:
                    with self.assertRaisesRegex(SceneNotFound, "粉框外边缺少可见边段"):
                        check_pink_outer_edges(frame, pink, occlusion, camera, rim)

    def test_verify_transfer_fits_placed_cube_with_gripper_and_clutter(self):
        frame = self.scene()
        bottom = np.column_stack(((150., 0.) + SQUARE * 20, np.zeros(4)))
        cube = np.vstack((bottom, bottom + [0., 0., 40.]))
        hull = cv2.convexHull(np.rint(self.project(cube)).astype(np.int32))
        cv2.fillConvexPoly(frame, hull, self.blue)
        finger = ((545, 145), (635, 145), (635, 182), (545, 182))
        self.exclude(finger)
        cv2.fillConvexPoly(frame, np.asarray(finger), self.desk)
        cv2.rectangle(frame, (480, 205), (530, 230), self.green, -1)
        with patch("kaola_vision.pipeline.fit_cube_pose_3d", wraps=fit_cube_pose_3d) as fit:
            verdict = verify_stage1_transfer(frame, self.cfg, self.camera, seg_model=self.seg_model)
        self.assertTrue(verdict["passed"], verdict)
        np.testing.assert_allclose(verdict["placed_cube_center_mm"], [150., 0.], atol=1.5)
        fit.assert_called_once()
        valid_mask = fit.call_args.kwargs["valid_mask"]
        self.assertEqual(valid_mask[172, 590], 0)
        self.assertEqual(valid_mask[218, 515], 0)
        self.assertEqual(valid_mask[205, 586], 255)
        self.assertLess(fit_cube_pose_3d(*fit.call_args.args)["iou"], 0.78)


if __name__ == "__main__":
    unittest.main()
