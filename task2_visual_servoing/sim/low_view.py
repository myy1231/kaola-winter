"""只读 RGB-D 的低位定位对照。两路共用工作区、张爪反馈和实机阈值。"""

from dataclasses import replace

import cv2
import numpy as np

from ..perception.cube_model_rgbd import fit_cube_pose_rgbd, project_cube_silhouette
from ..perception.gemini305_rgbd import (
    ExternalCubeEstimate, blue_mask, detect_blue_cube_from_rgbd, project_robot_exclusion_mask,
)


class LowView:
    def __init__(self, cfg, kin, camera):
        self.gem = cfg["gemini305"]
        self.kin = kin
        self.K, self.dist = camera.K, camera.dist
        self.T, self.roi = camera.T_base_ext, camera.roi
        self.table_z, self.edge = camera.table_z, camera.edge
        self.dilate = round(self.gem["robot_mask_dilate_px"]*camera.width/848)
        self.ray_xy = camera.rays[:, :, :2]
        self.ray_z = camera.rays[:, :, 2]
        self.min_confidence = cfg["state_machine"]["min_external_confidence"]
        self.push_limit = cfg["state_machine"]["push_shift_mm"]

    def mask(self, q):
        return project_robot_exclusion_mask(
            self.roi.shape, self.K, self.dist, self.T, self.kin, q,
            open_gripper=True, dilate_px=self.dilate)

    def depth_mask(self, q, depth, anchor, *, local=False):
        """离线对照。低件仍全遮，高件只在有可靠低处深度的区域恢复观测。"""
        full = self.mask(q)
        if (depth.shape != self.roi.shape or np.shape(anchor) != (3,)
                or not np.isfinite(anchor).all()):
            raise ValueError("Invalid depth image or measured reference")
        near = np.zeros_like(full)
        for points in self.kin.arm_gripper_points_base_mm(q, open_gripper=True):
            # 保留所有可能到达目标附近的 FK 分组，包括两指，各分组独立膨胀。
            if points[:, 2].min() > anchor[2] + 15.:
                continue
            camera = (points - self.T[:3, 3]) @ self.T[:3, :3]
            if camera[:, 2].min() <= 1.:
                return full
            uv = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), self.K, self.dist)[0]
            cv2.fillConvexPoly(near, cv2.convexHull(np.rint(uv).astype(np.int32)), 255)
        size = 2*self.dilate+1
        near = cv2.dilate(near, np.ones((size, size), np.uint8))
        z = self.T[2, 3] + depth*self.ray_z
        invalid = ~np.isfinite(z) | (depth <= 0) | (self.roi == 0)
        uncertain = ((z > anchor[2]+6.) | (z < self.table_z-6.)) & ~invalid
        # 保留原对照的空洞膨胀。局部候选始终排除空洞自身和已知前景的边缘，
        # 再内缩有效轮廓采深度，空洞不参与高度拟合。
        if not local:
            uncertain |= invalid
        radius = max(1, round(self.roi.shape[1]/848))
        uncertain = cv2.dilate(uncertain.astype(np.uint8), np.ones((2*radius+1,)*2, np.uint8))
        keep = (near != 0) | invalid | (uncertain != 0)
        if local:
            # 与轮廓搜索半径一致，远处低矮的底座和缆线不属于可恢复区。
            v, u = np.nonzero((full != 0) & ~keep)
            xy = self.T[:2, 3] + self.ray_xy[v, u]*depth[v, u, None]
            keep[v, u] = np.max(abs(xy-anchor[:2]), axis=1) >= 45.
        return full * keep

    def top(self, bgr, depth, mask, stamp):
        g = self.gem
        est = detect_blue_cube_from_rgbd(
            bgr, depth, self.K, self.dist, self.T, self.roi, g["blue_hsv"], self.table_z,
            g["erode_px"], g["top_percentile"], workspace_xy_mm=self.kin.workspace,
            ignore_mask=mask, max_top_z_mm=g["max_cube_top_z_mm"],
            max_footprint_mm=g["max_cube_footprint_mm"], cube_edge_mm=self.edge)
        return None if est is None else replace(est, timestamp_s=stamp)

    def fit(self, bgr, depth, mask, stamp, prior=None, *, erode_px=None):
        # 悬停时完整轮廓测高。下探时以实测锚点启动搜索，Z 始终自由，不锁定高度。
        return fit_cube_pose_rgbd(
            bgr, depth, self.K, self.dist, self.T, self.roi, self.gem["blue_hsv"],
            min_saturation=165, erode_px=self.gem["erode_px"] if erode_px is None else erode_px,
            cube_edge_mm=self.edge,
            workspace_xy_mm=self.kin.workspace, ignore_mask=mask, timestamp_s=stamp,
            prior_xyz_mm=prior, allow_occluded_top=prior is not None, refine_z=prior is not None)

    def bounded(self, q, bgr, depth, stamp, anchor, contour):
        """全遮罩优先的离线候选。返回估计、采用的遮罩和判定来源，不缓存上帧。"""
        mask = self.mask(q)
        source = "full"
        est = contour
        if est is None or est.confidence < self.min_confidence:
            # 已有超限迹象时，即使置信度低，也不从局部搜索中另挑窗内解。
            if est is not None and np.linalg.norm(est.center_xyz_base_mm-anchor) > self.push_limit:
                return None, mask, "disagreement"
            mask = self.depth_mask(q, depth, anchor, local=True)
            pose = self.fit(bgr, depth, mask, stamp, anchor, erode_px=2)
            est = self.external(pose, bgr, depth, mask)
            source = "local"
        if est is not None:
            # 额外保留约两个像素对应的横向长度。只是离线拒判带，不代表统计误差上界。
            cam_z = (anchor-self.T[:3, 3]) @ self.T[:3, 2]
            margin = 2*cam_z / min(self.K[0, 0], self.K[1, 1])
            shift = np.linalg.norm(est.center_xyz_base_mm-anchor)
            if self.push_limit-margin < shift <= self.push_limit:
                return None, mask, "borderline"
        return est, mask, source

    def silhouette(self, xyz, yaw):
        hull, _ = project_cube_silhouette(xyz, yaw, self.K, self.dist, self.T, cube_edge_mm=self.edge)
        region = np.zeros_like(self.roi)
        cv2.fillConvexPoly(region, np.rint(hull).astype(np.int32), 1)
        return (region != 0) & (self.roi != 0)

    def external(self, pose, bgr, depth, mask):
        """打包现有观测，拒绝无深度或无有效色块的轮廓。保留原始置信度和帧时刻。"""
        if pose is None or pose.measured_top_z_mm is None:
            return None
        region = self.silhouette(pose.center_xyz_base_mm, pose.yaw_deg)
        if mask is not None:
            region &= mask == 0
        x, y, w, h = cv2.boundingRect(region.astype(np.uint8))
        patch = np.s_[y:y+h, x:x+w]
        if not w or not h:
            return None
        blue = blue_mask(bgr[patch], self.gem["blue_hsv"], min_saturation=165)
        area = (blue != 0) & region[patch]
        valid = area & (depth[patch] > 0) & np.isfinite(depth[patch])
        if not valid.any():
            return None
        bbox = cv2.boundingRect(area.astype(np.uint8))
        return ExternalCubeEstimate(pose.center_xyz_base_mm.copy(), pose.measured_top_z_mm,
                                    int(area.sum()), float(valid.sum()/area.sum()), pose.confidence,
                                    (x+bbox[0], y+bbox[1], bbox[2], bbox[3]), pose.timestamp_s)
