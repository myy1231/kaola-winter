"""Task 3 的 Gemini 305。由本项目 Task 2 的 gemini305_rgbd.py 迁移封板几何和开流步骤。

仅自检做反投影。保存的深度是对齐到彩色网格、未经视差校正或补洞的 uint16。
"""

import sys
import time
from contextlib import contextmanager
from dataclasses import dataclass
from importlib import import_module

import cv2
import numpy as np

from .station import HERE


def load_sdk():
    path = HERE / ".sdk"
    if path.is_dir() and str(path) not in sys.path:
        sys.path.insert(0, str(path))
    return import_module("pyorbbecsdk")


@dataclass(frozen=True)
class PlaneCheck:
    """Gemini RGB camera 系平面自检报告，法向夹角用 deg，偏移和残差用 mm。"""

    passed: bool
    normal: np.ndarray
    offset_mm: float
    normal_error_deg: float
    offset_error_mm: float
    inlier_ratio: float
    rmse_mm: float


def apply_disparity_shift_mm(depth_raw_u16: np.ndarray, depth_scale_mm: float, c_inv_mm: float) -> np.ndarray:
    """反投影前应用 1 参数视差零点深度校正，返回 Z 深度图（mm）。

    输入 SDK 原始深度、帧比例尺（mm/原始单位）和当前分辨率的 c（mm⁻¹）。
    c 由封板时的高纹理棋盘格拟合，蓝块用于独立验收。输出保留图像尺寸，
    仍用 0 表示无效深度。
    """
    if not np.isfinite([depth_scale_mm, c_inv_mm]).all() or depth_scale_mm <= 0:
        raise ValueError("Invalid depth scale or disparity shift")
    valid = depth_raw_u16 > 0
    z = depth_raw_u16[valid].astype(np.float64) * depth_scale_mm
    # 双目视差零点偏移在倒数深度域为常数，按 1 / (1/z + c) 逐像素恢复距离。
    denominator = 1.0 / z + c_inv_mm
    corrected = np.zeros(depth_raw_u16.shape, dtype=np.float32)
    corrected[valid] = np.divide(1.0, denominator, out=np.zeros_like(z), where=denominator > 0)
    return corrected


def check_bare_table_plane(
    points_cam_mm: np.ndarray,
    ref_normal: np.ndarray,
    ref_offset_mm: float,
    max_normal_deg: float = 1.0,
    max_offset_mm: float = 3.0,
) -> PlaneCheck:
    """对 Gemini RGB camera 系点云（mm）拟合桌面 n·p+d=0，再比对封板平面。

    返回统一法向符号后的拟合结果、法向差（deg）、偏移差（mm）、内点率和判定。
    """
    points = np.asarray(points_cam_mm, dtype=float)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 30:
        raise ValueError("Too few valid points for bare-table self-check")
    ref_normal = np.asarray(ref_normal, dtype=float)
    magnitude = np.linalg.norm(ref_normal)
    if not np.isfinite(magnitude) or magnitude < 1e-9:
        raise ValueError("Invalid reference table normal")
    ref_normal = ref_normal / magnitude
    rng = np.random.default_rng(42)
    all_points = points
    if len(points) > 2500:
        points = points[rng.choice(len(points), 2500, replace=False)]
    # 用 RANSAC 的点到平面距离挑出台面内点，减弱稀疏杂物的影响。
    best = np.zeros(len(points), dtype=bool)
    for _ in range(160):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal /= norm
        inliers = abs((points - a) @ normal) < 3.0
        if inliers.sum() > best.sum():
            best = inliers
    if best.sum() < 30:
        raise ValueError("No dominant bare-table plane")
    # 在完整的稀疏点云上迭代更新内点，减少随机三点模型带来的偏差。
    inliers = points[best]
    for _ in range(10):
        mean = inliers.mean(axis=0)
        covariance = (inliers - mean).T @ (inliers - mean)
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        if eigenvalues[1] / len(inliers) < 25.0:
            raise ValueError("Bare-table inliers do not span a plane")
        normal = eigenvectors[:, 0]
        best = abs((all_points - mean) @ normal) < 3.0
        if best.sum() < 30:
            raise ValueError("裸桌内点不足")
        inliers = all_points[best]
    if normal @ ref_normal < 0:
        normal = -normal
    offset = float(-normal @ mean)
    normal_error = float(np.rad2deg(np.arccos(np.clip(normal @ ref_normal, -1, 1))))
    offset_error = float(offset - ref_offset_mm / magnitude)
    ratio = float(best.mean())
    rmse = float(np.sqrt(np.mean((inliers @ normal + offset) ** 2)))
    passed = normal_error <= max_normal_deg and abs(offset_error) <= max_offset_mm and ratio >= 0.4
    return PlaneCheck(passed, normal, offset, normal_error, offset_error, ratio, rmse)


def build_workspace_roi_mask(
    image_shape: tuple,
    K: np.ndarray,
    dist: np.ndarray,
    T_base_ext: np.ndarray,
    workspace_xy_mm: np.ndarray,
    z_levels_mm: tuple = (0.0, 90.0),
) -> np.ndarray:
    """将 base 系工作区截面或棱柱（mm）投影到 Gemini RGB 图，生成像素 ROI。"""
    workspace = np.asarray(workspace_xy_mm, dtype=float)
    # RGB 畸变下投影边缘会弯曲，沿边采样能让凸包更完整地覆盖工作区。
    fraction = np.linspace(0, 1, 16)[:, None, None]
    next_vertex = np.roll(workspace, -1, axis=0)
    perimeter = (workspace + fraction * (next_vertex - workspace)).reshape(-1, 2)
    faces = [np.c_[perimeter, np.full(len(perimeter), z)] for z in z_levels_mm]
    vertical = np.concatenate(
        [np.c_[workspace, np.full(len(workspace), z)] for z in np.linspace(min(z_levels_mm), max(z_levels_mm), 16)]
    )
    camera_pts = (np.vstack((*faces, vertical)) - T_base_ext[:3, 3]) @ T_base_ext[:3, :3]
    if np.any(camera_pts[:, 2] <= 0):
        raise ValueError("Gemini workspace prism extends behind camera")
    pixels = cv2.projectPoints(camera_pts, np.zeros(3), np.zeros(3), K, dist)[0]
    mask = np.zeros(image_shape[:2], dtype=np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(np.rint(pixels).astype(np.int32)), 255)
    return mask


def _backproject(depth_mm: np.ndarray, select: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    """去畸变后用对齐深度恢复 Gemini RGB camera 系 XYZ（mm）。"""
    y, x = np.nonzero(select)
    if not len(x):
        return np.empty((0, 3))
    pixels = np.column_stack((x, y)).astype(np.float64)
    xy = cv2.undistortPointsIter(
        pixels[:, None], K, dist, None, None, (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-10)
    )
    z = depth_mm[y, x].astype(float)
    return np.column_stack((xy.reshape(-1, 2) * z[:, None], z))


class Gemini:
    AUTO = ("COLOR_AUTO_EXPOSURE_BOOL", "DEPTH_AUTO_EXPOSURE_BOOL", "COLOR_AUTO_WHITE_BALANCE_BOOL")
    MANUAL = (
        "COLOR_EXPOSURE_INT",
        "COLOR_GAIN_INT",
        "DEPTH_EXPOSURE_INT",
        "DEPTH_GAIN_INT",
        "COLOR_WHITE_BALANCE_INT",
    )

    def __init__(self, cfg):
        self.calibration = cfg["gemini"]
        self.T_base_ext = np.array(self.calibration["T_base_ext"])
        self.width, self.height, self.fps = cfg["front_profile"]
        profile = f"{self.width}x{self.height}"
        self.c = self.calibration["depth_calibration"][profile]["disparity_shift_c_inv_mm"]
        self._auto_ids = ()
        self._streaming = False

    def _set_automation(self, enabled: bool) -> None:
        errors = []
        for prop in self._auto_ids:
            try:
                self.device.set_bool_property(prop, enabled)
                if bool(self.device.get_bool_property(prop)) != enabled:
                    raise RuntimeError(f"Gemini automation property {prop} readback disagrees")
            except Exception as error:  # noqa: BLE001 - 每个自动属性都要尝试恢复
                errors.append(error)
        if errors:
            raise RuntimeError(f"Gemini AE/AWB update failed: {errors}") from errors[0]

    @contextmanager
    def stream(self):
        ob = load_sdk()
        try:
            self._context = ob.Context()
            devices = self._context.query_devices()
            matches = []
            for index in range(devices.get_count()):
                device = devices.get_device_by_index(index)
                if "305" in device.get_device_info().get_name():
                    matches.append(device)
            if len(matches) != 1:
                raise RuntimeError(f"Expected one Gemini 305, found {len(matches)}")
            self.device = matches[0]
            self.device.load_preset("Default")
            deadline = time.monotonic() + 5.0
            preset = None
            while time.monotonic() < deadline:
                try:
                    preset = self.device.get_current_preset_name()
                except Exception:  # noqa: BLE001 - 预设切换期间 SDK 可能暂时无法读取
                    preset = None
                if preset == "Default":
                    break
                time.sleep(0.15)
            if preset != "Default":
                raise RuntimeError("Gemini Default preset readback failed")

            self.pipeline = ob.Pipeline(self.device)
            config = ob.Config()
            for sensor, fmt in (
                (ob.OBSensorType.COLOR_SENSOR, ob.OBFormat.MJPG),
                (ob.OBSensorType.DEPTH_SENSOR, ob.OBFormat.Y16),
            ):
                profiles = self.pipeline.get_stream_profile_list(sensor)
                config.enable_stream(profiles.get_video_stream_profile(self.width, self.height, fmt, self.fps))
            # 关闭管线内对齐，由软件滤镜将深度对到畸变 RGB 像素网格，保留深度空洞。
            config.set_align_mode(ob.OBAlignMode.DISABLE)
            self._align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
            for name, value in (("TargetDistortion", 1.0), ("MatchTargetRes", 1.0), ("GapFillCopy", 0.0)):
                self._align.set_config_value(name, value)
                if self._align.get_config_value(name) != value:
                    raise RuntimeError(f"Gemini alignment readback failed for {name}")
            self._auto_ids = tuple(getattr(ob.OBPropertyID, "OB_PROP_" + p) for p in self.AUTO)
            # 先开彩色和深度 AE、彩色 AWB，避免沿用上次暗曝光造成纯色顶面深度塌陷。
            self._set_automation(True)
            self.pipeline.enable_frame_sync()
            self.pipeline.start(config)
            self._streaming = True
            warm_until = time.monotonic() + 1.5
            while time.monotonic() < warm_until:
                self.pipeline.wait_for_frames(150)
            self._camera_model()
            self._wait_valid_frame()
            # 锁定已经收敛的曝光、增益与白平衡，抑制人手进出造成的亮度变化。
            manual_ids = [getattr(ob.OBPropertyID, "OB_PROP_" + p) for p in self.MANUAL]
            values = [self.device.get_int_property(prop) for prop in manual_ids]
            self._set_automation(False)
            for prop, value in zip(manual_ids, values, strict=True):
                self.device.set_int_property(prop, value)
                if self.device.get_int_property(prop) != value:
                    raise RuntimeError(f"Gemini locked property {prop} readback disagrees")
            settle_until = time.monotonic() + 0.2
            while time.monotonic() < settle_until:
                self.pipeline.wait_for_frames(150)
            # 静态开机自检用七帧中值，动态示教数据不做时域滤波。
            startup = []
            for _ in range(7):
                _, raw, info = self._wait_valid_frame()
                startup.append(apply_disparity_shift_mm(raw, info["depth_scale_mm"], self.c))
            self._check_startup_plane(np.median(startup, axis=0))
            self.meta = {
                "K": self.K.tolist(),
                "dist": self.dist.tolist(),
                "preset": preset,
                "align": "SW_TD1",
                "settings": dict(zip(self.MANUAL, values, strict=True)),
                "calibration": self.calibration,
                "roi_xywh": list(cv2.boundingRect(self.roi)),
                "plane_error_deg": self.plane_report.normal_error_deg,
                "plane_error_mm": self.plane_report.offset_error_mm,
                "plane_inlier_ratio": self.plane_report.inlier_ratio,
            }
            yield self
        finally:
            try:
                if self._auto_ids:
                    self._set_automation(True)
            finally:
                if self._streaming:
                    self.pipeline.stop()
                    self._streaming = False

    def _camera_model(self) -> None:
        """核对 SDK 返回的 RGB 分辨率与请求档位一致，读取内参/畸变并构建工作区像素 ROI。"""
        params = self.pipeline.get_camera_param()
        rgb = params.rgb_intrinsic
        if (rgb.width, rgb.height) != (self.width, self.height):
            raise RuntimeError("Gemini intrinsics profile disagrees with requested profile")
        self.K = np.array([[rgb.fx, 0, rgb.cx], [0, rgb.fy, rgb.cy], [0, 0, 1.0]])
        order = ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
        self.dist = np.array([getattr(params.rgb_distortion, k) for k in order])
        self.roi = build_workspace_roi_mask(
            (self.height, self.width),
            self.K,
            self.dist,
            self.T_base_ext,
            self.calibration["workspace_xy_mm"],
            (self.calibration["table_z_mm"], 100.0),
        )

    def read(self):
        frames = self.pipeline.wait_for_frames(150)
        received = time.monotonic()
        if frames is None or frames.get_depth_frame() is None or frames.get_color_frame() is None:
            return None
        aligned = self._align.process(frames)
        if aligned is None:
            return None
        depth = aligned.as_frame_set().get_depth_frame()
        color = frames.get_color_frame()
        if depth is None:
            return None
        raw = np.frombuffer(depth.get_data(), np.uint16).reshape(self.height, self.width)
        if np.count_nonzero(raw) < 0.75 * raw.size:
            return None
        bgr = cv2.imdecode(np.frombuffer(color.get_data(), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape[:2] != raw.shape:
            raise RuntimeError("Gemini 彩色帧解码失败或与深度尺寸不符")
        scale = depth.get_depth_scale()
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("Gemini 深度比例无效")
        meta = {
            "front_s": received,
            "front_id": color.get_index(),
            "color_device_us": color.get_timestamp_us(),
            "depth_device_us": frames.get_depth_frame().get_timestamp_us(),
            "depth_id": frames.get_depth_frame().get_index(),
            "depth_scale_mm": scale,
        }
        return bgr, raw.copy(), meta

    def _wait_valid_frame(self) -> tuple:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            frame = self.read()
            if frame is not None:
                return frame
        raise RuntimeError("Gemini did not produce a synchronized frame with >=75% valid depth")

    def _check_startup_plane(self, depth: np.ndarray) -> None:
        """对校正后的 RGB 对齐深度（mm）做裸桌自检，失败时阻止启动。

        在工作区投影内采样，拟合 Gemini RGB camera 系平面，和封板记录比对。
        默认要求法向差 ≤ 1 deg、偏移差绝对值 ≤ 3 mm、内点率 ≥ 40%。
        沿桌面平移和面内偏航对该项检查不敏感，须配合物理机位标记。
        """
        ref = self.calibration["bare_table_plane_rgb_cam"]
        floor = self.calibration["table_z_mm"]
        mask = build_workspace_roi_mask(
            depth.shape, self.K, self.dist, self.T_base_ext, self.calibration["workspace_xy_mm"], (floor,)
        )
        # 使用桌面截面的内区并稀疏采样，减少边缘杂点和拟合开销。
        mask = cv2.erode(mask, np.ones((9, 9), np.uint8))
        sample = np.zeros(depth.shape, dtype=bool)
        sample[::4, ::4] = True
        points = _backproject(depth, sample & (mask != 0) & (depth > 0), self.K, self.dist)
        self.plane_report = check_bare_table_plane(points, ref["normal"], ref["offset_mm"])
        if not self.plane_report.passed:
            raise RuntimeError(f"Gemini bare-table self-check failed: {self.plane_report}")
