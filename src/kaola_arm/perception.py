"""复用同一条 V4L2（或 WSL2 下的 DirectShow 管道）视频流，取得连续稳定的目标观测及第一阶段 3D 场景解析。"""

from contextlib import contextmanager
from pathlib import Path
import shutil
import subprocess
from threading import Condition, Thread

import cv2
import numpy as np

from kaola_vision.contour_localization import edge_samples, pink_edges_supported
from kaola_vision.pipeline import analyze_frame, describe, fit_cube_pose_3d

from .geometry import ClippedFrameError

MAX_CONSECUTIVE_SCENE_FAILURES = 15


class _DShowPipeCamera:
    """在 WSL2 中通过宿主机 ffmpeg.exe (DirectShow) 稳定拉取 1280×720 原生 BGR 帧。

    背景：部分等时传输（Isochronous）UVC 摄像头经 usbipd-win 转发到 WSL2 的 vhci_hcd 时会大量丢包
    导致画面大面积黑/绿截断；通过 DirectShow 管道直出原始帧可在保持全部 Python/OpenCV/PyTorch/LeRobot
    代码运行于 WSL2 Ubuntu 的同时获得零丢包、零截断的高清画面。
    """

    def __init__(self, device_name: str, width: int, height: int):
        ffmpeg = shutil.which("ffmpeg.exe")
        if ffmpeg is None:
            # 兜底定位 WinGet 安装路径下的 ffmpeg.exe
            candidates = list(Path("/mnt/c/Users").glob("*/AppData/Local/Microsoft/WinGet/Packages/Gyan.FFmpeg*/ffmpeg*/bin/ffmpeg.exe"))
            if not candidates:
                raise RuntimeError("未在 Windows PATH 中找到 ffmpeg.exe，无法使用 dshow: 摄像头后端")
            ffmpeg = str(candidates[0])
        self.width = width
        self.height = height
        self._frame_bytes = width * height * 3
        self._cond = Condition()
        self._latest = None
        self._error = None
        self._closed = False
        cmd = [
            ffmpeg, "-hide_banner", "-loglevel", "error", "-nostdin", "-rtbufsize", "32M",
            "-f", "dshow", "-video_size", f"{width}x{height}", "-framerate", "30",
            "-vcodec", "mjpeg", "-i", f"video={device_name}", "-an",
            "-vf", "fps=15", "-c:v", "rawvideo", "-threads", "1",
            "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1",
        ]
        self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self._reader = Thread(target=self._drain, daemon=True)
        self._reader.start()

    def _drain(self):
        """后台线程持续排空管道，始终保留最新一帧完整图像，避免缓冲积压造成画面延迟。"""
        stream = self._proc.stdout
        try:
            while not self._closed:
                buf = bytearray()
                while len(buf) < self._frame_bytes:
                    chunk = stream.read(self._frame_bytes - len(buf))
                    if not chunk:
                        raise RuntimeError("DirectShow 摄像头停止输出画面，请检查 USB 连接")
                    buf.extend(chunk)
                with self._cond:
                    self._latest = bytes(buf)
                    self._cond.notify_all()
        except Exception as err:
            with self._cond:
                self._error = err
                self._cond.notify_all()

    def _next_frame(self, timeout_s: float = 5.0):
        with self._cond:
            prev = self._latest
            ready = self._cond.wait_for(
                lambda: (self._latest is not None and self._latest is not prev) or self._error is not None,
                timeout_s,
            )
            if self._error is not None:
                raise self._error
            if not ready:
                raise RuntimeError("等待 DirectShow 摄像头新帧超时")
            return self._latest

    def get(self, prop_id):
        if prop_id == cv2.CAP_PROP_BUFFERSIZE:
            return 1.0
        return 0.0

    def grab(self) -> bool:
        try:
            self._next_frame()
            return True
        except Exception:
            return False

    def read(self):
        try:
            raw = self._next_frame()
            frame = np.frombuffer(raw, np.uint8).reshape(self.height, self.width, 3).copy()
            return True, frame
        except Exception:
            return False, None

    def release(self):
        self._closed = True
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                try:
                    self._proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
        self._reader.join(timeout=1.0)
        if self._proc.stdout:
            self._proc.stdout.close()


def scene_colors(cfg=None):
    """根据配置返回本任务需要检测的颜色列表。"""
    if cfg and (cfg.get("stage1_task") or "pink" in (cfg.get("vision") or {})):
        task = cfg.get("stage1_task") or {}
        return (
            task.get("source_frame_color", "pink"),
            task.get("target_object_color", "blue"),
            task.get("target_frame_color", "orange"),
        )
    return ("blue", "red")


class SceneNotFound(ValueError):
    """画面中缺少可稳定定位的目标，可以到另一观察位重试。"""

    def __init__(self, message, *, color=None, frame=None):
        super().__init__(message)
        self.color = color
        self.frame = frame


def detect(frame, vision=None, colors=None, *, require_complete_frames=False, seg_model=None):
    """单帧检测目标像素中心；第一阶段模式下蓝块自动限定在粉色框内部。"""
    if colors is None:
        colors = ("pink", "blue", "orange") if (vision and "pink" in vision) else ("blue", "red")
    # 若只请求 blue 但配置启用了粉色框，仍需先分割 pink 才能屏蔽蓝色夹爪。
    seg_colors = colors
    if vision and "pink" in vision and "blue" in colors and "pink" not in colors:
        seg_colors = ("pink", *colors)
    _, _, results = analyze_frame(frame, vision, colors=seg_colors, seg_model=seg_model)
    for name in colors:
        if results[name].center is None:
            raise SceneNotFound(f"{name} 定位失败，{describe(results[name])}", color=name)
        if require_complete_frames and name in ("pink", "orange"):
            x, y, w, h = cv2.boundingRect(results[name].contour)
            if x == 0 or y == 0 or x + w == frame.shape[1] or y + h == frame.shape[0]:
                raise SceneNotFound(f"{name} 框边缘超出画面")
    return {name: results[name].center for name in colors}


def _frame_pose_and_center(result, camera, z, task):
    from .geometry import frame_pose_3d, touches_image_border

    pose = frame_pose_3d(result.contour, camera, z, outer_mm=task.get("frame_outer_mm"))
    center = result.center
    if touches_image_border(result.contour, camera["image_size"]):
        xyz = np.array([*pose["center_xy_mm"], z])
        uv = cv2.projectPoints(xyz, camera["rvec"], camera["t_mm"],
                               np.asarray(camera["K"]), np.asarray(camera["dist"]))[0]
        center = tuple(uv.ravel())
    return pose, center


def _pink_pose_and_center(frame, result, cfg, camera):
    task, table = cfg["stage1_task"], cfg["geometry"]["table_z_mm"]
    pose, center = _frame_pose_and_center(result, camera, table + task.get("frame_height_mm", 10.) / 2, task)
    side = task.get("frame_outer_mm")
    if side is not None and np.any(np.abs(np.asarray(pose["size_mm"]) - side) > .15 * side):
        raise SceneNotFound("粉框轮廓与已知外边长不符", color="pink", frame=frame)
    return pose, center


def pink_frame_rim(frame, result, cfg, camera):
    """把本次观察到的粉框定位到桌面，返回内外顶沿的八个基座坐标。"""
    from kaola_vision.pink_reference import rim_points

    task, table = cfg["stage1_task"], cfg["geometry"]["table_z_mm"]
    pose, _ = _pink_pose_and_center(frame, result, cfg, camera)
    return rim_points(pose, task, table)


def check_observation_frame(frame, centers, cfg, camera, check_rim, *, check_cube=False, seg_model=None):
    """在连续五帧稳定后核对裁切双框的尺寸，以及本次测高需要的首帧顶沿。"""
    from .geometry import touches_image_border
    from kaola_vision.pink_reference import RimNotFound, rim_camera, rim_points

    task = cfg["stage1_task"]
    table = cfg["geometry"]["table_z_mm"]
    z = table + task.get("frame_height_mm", 10.) / 2
    colors = ("pink", "orange", "blue") if check_cube else ("pink", "orange")
    _, masks, results = analyze_frame(frame, cfg.get("vision"), colors=colors, seg_model=seg_model)
    world_rim = None
    for name in ("pink", "orange"):
        result = results[name]
        if result.contour is None:
            raise SceneNotFound(f"{name} 定位失败，{describe(result)}", color=name, frame=frame)
        clipped = touches_image_border(result.contour, frame.shape[1::-1])
        reference = name == "pink" and check_rim
        if name == "pink" and check_cube:
            if clipped:
                raise SceneNotFound("粉框缺边或超出画面", color="pink", frame=frame)
            if reference:
                world_rim = pink_frame_rim(frame, result, cfg, camera)
            centers["blue"] = check_cube_view(frame, results, masks["pink"], cfg, camera,
                                              rim=world_rim, seg_model=seg_model)
            continue
        if clipped or reference:
            if list(frame.shape[1::-1]) != list(camera["image_size"]):
                raise ValueError("相机标定分辨率与观察图像不符")
            try:
                pose, center = _frame_pose_and_center(result, camera, z, task)
                if reference:
                    rim_camera(frame, result.contour, camera, rim_points(pose, task, table),
                               vision=cfg.get("vision"), seg_model=seg_model)
            except (ClippedFrameError, RimNotFound) as error:
                raise SceneNotFound(f"{name} {error}", color=name, frame=frame) from error
            if clipped:
                centers[name] = center
    return world_rim


def check_pink_outer_edges(frame, pink_mask, occlusion_mask, camera, rim):
    """沿物理外框的投影核验实拍像素，允许一侧粉边被大幅遮挡。"""
    if list(frame.shape[1::-1]) != list(camera["image_size"]):
        raise ValueError("相机标定分辨率与观察图像不符")
    corners = cv2.projectPoints(rim[:4], camera["rvec"], camera["t_mm"],
                                np.asarray(camera["K"]), np.asarray(camera["dist"]))[0].reshape(4, 2)
    if not np.isfinite(corners).all() or np.any(corners < 0) or np.any(corners > np.array(frame.shape[1::-1]) - 1):
        raise SceneNotFound("粉框外边超出画面", color="pink", frame=frame)
    u, v, tolerance = edge_samples(corners)
    distance = cv2.distanceTransform(cv2.bitwise_not(pink_mask), cv2.DIST_L2, 3)
    visible = distance[v, u] <= tolerance
    explained = visible | (occlusion_mask[v, u] > 0)
    vis_ratio = visible.mean(axis=1)
    exp_ratio = explained.mean(axis=1)
    if not pink_edges_supported(vis_ratio, exp_ratio):
        raise SceneNotFound("粉框外边缺少可见边段", color="pink", frame=frame)


def check_cube_view(frame, results, pink_mask, cfg, camera, *, rim=None, seg_model=None):
    """测量帧须拍全粉框和蓝块；支持垫高、搭框及绿色等未知杂物局部遮挡。"""
    from .geometry import touches_image_border
    from kaola_vision.hsv_segmentation import color_exclusion_mask
    from kaola_vision.segmentation import estimate_frame_clutter_mask, estimate_occluder_mask
    from kaola_vision.triangulation import CubeContourNotFound, full_cube_contour

    pink = results["pink"]
    if pink.contour is None or touches_image_border(pink.contour, frame.shape[1::-1]):
        raise SceneNotFound("粉框缺边或超出画面", color="pink", frame=frame)
    # 定位器用凸包补小断口；在四条外边各取一排采样点，防止凸包把整条缺边也补出来。
    center, contour = _observation_cube(frame, results, cfg, camera, seg_model=seg_model)
    try:
        contour = full_cube_contour(frame, contour, cfg.get("vision"), seg_model=seg_model)
    except CubeContourNotFound as error:
        raise SceneNotFound(str(error), color="blue", frame=frame) from error
    # 由已知边长与实测框位投影四条物理外边。第二视角复用首视角的世界坐标。
    from kaola_vision.pink_reference import RimNotFound, rim_camera

    if rim is None:
        rim = pink_frame_rim(frame, pink, cfg, camera)
    else:
        try:
            camera = rim_camera(frame, pink.contour, camera, rim, vision=cfg.get("vision"), seg_model=seg_model)
        except RimNotFound as error:
            raise SceneNotFound(str(error), color="pink", frame=frame) from error
    covered = np.zeros_like(pink_mask)
    cv2.drawContours(covered, [contour], -1, 255, -1)
    excluded = color_exclusion_mask(pink_mask.shape, (cfg.get("vision") or {}).get("blue"))
    _, clutter_mask = estimate_occluder_mask(
        frame, covered, pink_mask=pink_mask, exclude_mask=excluded,
    )
    pink_clutter = estimate_frame_clutter_mask(
        frame, pink_mask, blue_mask=covered, exclude_mask=excluded,
    )
    pink_occlusion = covered | clutter_mask | pink_clutter
    if excluded is not None:
        pink_occlusion |= excluded
    check_pink_outer_edges(frame, pink_mask, pink_occlusion, camera, rim)
    # 正方体投影应为凸轮廓：若凹缺被检测到的异色杂物或近侧粉框壁合理解释且可见占比 >= 55%，则放行给抗遮挡 6D 求解器。
    hull = cv2.convexHull(contour)
    hull_area = float(cv2.contourArea(hull))
    contour_area = float(cv2.contourArea(contour))
    hull_mask = None
    near_fingers = None
    if seg_model is not None and excluded is not None:
        near_fingers = cv2.dilate(excluded, np.ones((7, 7), np.uint8))
    if hull_area > 0 and contour_area < .90 * hull_area:
        hull_mask = np.zeros_like(pink_mask)
        cv2.drawContours(hull_mask, [hull], -1, 255, -1)
        explained = covered | (hull_mask & (clutter_mask | pink_mask))
        if near_fingers is not None:
            explained |= hull_mask & near_fingers
        explained_area = float(np.count_nonzero(explained))
        if explained_area < .90 * hull_area or contour_area < .55 * hull_area:
            raise SceneNotFound("蓝块外轮廓存在明显缺口", color="blue", frame=frame)
    if excluded is not None and seg_model is None:
        near_fingers = cv2.dilate(excluded, np.ones((7, 7), np.uint8))
        u, v = hull.reshape(-1, 2).T
        if near_fingers[v, u].any():
            raise SceneNotFound("蓝块轮廓接触夹指遮挡区", color="blue", frame=frame)
    elif near_fingers is not None:
        if hull_mask is None:
            hull_mask = np.zeros_like(pink_mask)
            cv2.drawContours(hull_mask, [hull], -1, 255, -1)
        finger_hull_area = float(np.count_nonzero(hull_mask & excluded)) if hull_area > 0 else 0.0
        covered_eroded = cv2.erode(covered, np.ones((3, 3), np.uint8))
        border = (covered > 0) & (covered_eroded == 0)
        finger_border_ratio = float(np.count_nonzero(border & (near_fingers > 0))) / max(
            float(np.count_nonzero(border)), 1.0,
        )
        if finger_hull_area > 0.35 * hull_area or finger_border_ratio > 0.45:
            raise SceneNotFound("蓝块轮廓接触夹指遮挡区", color="blue", frame=frame)
    return center


def check_second_view_frame(frame, cfg, camera, rim, *, seg_model=None):
    """实机与回放共用第二视角的粉边和蓝块检查。"""
    _, masks, results = analyze_frame(frame, cfg.get("vision"), colors=("pink", "blue"), seg_model=seg_model)
    return check_cube_view(frame, results, masks["pink"], cfg, camera, rim=rim, seg_model=seg_model)


def _observation_cube(frame, results, cfg, camera, *, seg_model=None):
    blue = results["blue"]
    if blue.contour is not None:
        return blue.center, blue.contour
    pink = results["pink"]
    if pink.contour is None:
        raise SceneNotFound("粉框未定位", color="pink", frame=frame)
    task = cfg["stage1_task"]
    table = cfg["geometry"]["table_z_mm"]
    try:
        pose, _ = _frame_pose_and_center(pink, camera, table + task.get("frame_height_mm", 10.) / 2, task)
    except ClippedFrameError as error:
        raise SceneNotFound(str(error), color="pink", frame=frame) from error
    recovered = _locate_blue_in_pink_column(frame, pose, camera, cfg.get("vision"), table, task, seg_model=seg_model)
    if recovered is None:
        raise SceneNotFound("未能唯一定位粉框内蓝块", color="blue", frame=frame)
    return recovered


def _locate_blue_in_pink_column(frame, pink_3d, camera, vision, table_z, task, *, seg_model=None):
    """垫高蓝块因透视视差完全移出 2D 粉框时，在粉框正上方 3D 竖直棱柱投影区内检索唯一不触边蓝块。"""
    from kaola_vision.contour_localization import MIN_AREA_FRACTION, MIN_RECTANGULARITY, clean_mask
    from kaola_vision.hsv_segmentation import segment_colors

    rvec = np.asarray(camera["rvec"], float).reshape(3)
    t_mm = np.asarray(camera["t_mm"], float).reshape(3)
    R = cv2.Rodrigues(rvec)[0]
    cam_origin = -R.T @ t_mm
    max_z = min(float(cam_origin[2]) - 40.0, table_z + 140.0)
    if max_z <= table_z:
        return None

    half = float(task.get("frame_outer_mm", 120.0)) / 2.0
    ang = np.deg2rad(pink_3d["angle_deg"])
    c, s = np.cos(ang), np.sin(ang)
    rot = np.array([[c, -s], [s, c]])
    base_xy = (np.array([[-half, -half], [half, -half], [half, half], [-half, half]]) @ rot.T) + pink_3d["center_xy_mm"]
    prism = np.vstack((
        np.column_stack((base_xy, np.full(4, table_z))),
        np.column_stack((base_xy, np.full(4, max_z))),
    ))
    if np.min(prism @ R[2] + t_mm[2]) <= 0:
        return None
    uv = cv2.projectPoints(prism, rvec, t_mm, np.asarray(camera["K"], float),
                           np.asarray(camera["dist"], float))[0].reshape(-1, 2)
    h_img, w_img = frame.shape[:2]
    column_mask = np.zeros((h_img, w_img), np.uint8)
    hull = cv2.convexHull(np.rint(uv).astype(np.int32))
    cv2.fillConvexPoly(column_mask, hull, 255)

    raw_blue = (
        seg_model.segment_colors(frame, vision, colors=("blue",))["blue"]
        if seg_model is not None
        else segment_colors(frame, vision, colors=("blue",))["blue"]
    )
    blue = clean_mask(raw_blue, kernel_size=5)
    settings = (vision or {}).get("blue", {})
    min_area = blue.size * settings.get("min_area_fraction", MIN_AREA_FRACTION)
    max_area = blue.size * settings.get("max_area_fraction", 1.0)
    roi = settings.get("roi")
    min_rect = 0.50 if seg_model is not None else MIN_RECTANGULARITY
    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x + w >= w_img or y + h >= h_img:
            continue
        area = cv2.contourArea(contour)
        if area < min_area or area > max_area:
            continue
        if roi is not None and (x < roi[0] or y < roi[1] or x + w > roi[2] or y + h > roi[3]):
            continue
        rect = cv2.minAreaRect(contour)
        _, (rw, rh), _ = rect
        if rw * rh <= 0 or area / (rw * rh) < min_rect:
            continue
        cand_mask = np.zeros((h, w), np.uint8)
        cv2.drawContours(cand_mask, [contour - np.array([x, y], np.int32)], -1, 255, -1)
        overlap = int(np.count_nonzero(cand_mask & column_mask[y:y + h, x:x + w]))
        if overlap >= max(200, int(0.25 * area)):
            candidates.append((rect[0], contour))
    return candidates[0] if len(candidates) == 1 else None


def detect_stage1_scene(frame, cfg, camera, *, second_view=None, on_table=False, seg_model=None):
    """从观察位解析双框，提供第二视角时使用抗遮挡双视角 6D 求解定位蓝块（不依赖棋盘格、不依赖固定框坐标）。

    返回：
    - centers: 三个目标在图像中的像素中心 {pink, blue, orange}
    - pink_frame_3d: 粉色框在基座系下的动态中心、实测尺寸与朝向
    - orange_frame_3d: 橙色框在基座系下的动态中心、实测尺寸与朝向
    - blue_cube_3d: 粉色框内 40 mm 蓝块的 3D 中心 (cx, cy, cz) 与三维朝向（含杂物避让方向）
    """
    from kaola_vision.hsv_segmentation import color_exclusion_mask
    from kaola_vision.segmentation import clutter_directions_in_base, estimate_occluder_mask

    vision = cfg.get("vision")
    task = cfg.get("stage1_task") or {}
    table_z = float(cfg["geometry"]["table_z_mm"])
    frame_mid_z = table_z + float(task.get("frame_height_mm", 10.0)) / 2.0
    cube_edge = float(task.get("cube_edge_mm", 40.0))

    _, masks, results = analyze_frame(frame, vision, colors=("pink", "orange", "blue"), seg_model=seg_model)
    for name in ("pink", "orange"):
        if results[name].center is None or results[name].contour is None:
            raise ValueError(f"{name} 定位失败，{describe(results[name])}")

    pink_3d, pink_center = _pink_pose_and_center(frame, results["pink"], cfg, camera)
    orange_3d, orange_center = _frame_pose_and_center(results["orange"], camera, frame_mid_z, task)
    blue_center = results["blue"].center
    blue_contour = results["blue"].contour
    if second_view is not None and (blue_center is None or blue_contour is None):
        recovered = _locate_blue_in_pink_column(frame, pink_3d, camera, vision, table_z, task, seg_model=seg_model)
        if recovered is not None:
            blue_center, blue_contour = recovered
    if blue_center is None or blue_contour is None:
        raise ValueError(f"blue 定位失败，{describe(results['blue'])}")

    excluded_a = color_exclusion_mask(masks["blue"].shape, (vision or {}).get("blue"))
    if second_view is None:
        valid_a, clutter_a = estimate_occluder_mask(
            frame, masks["blue"], pink_mask=masks["pink"], orange_mask=masks["orange"], exclude_mask=excluded_a,
        )
        blue_3d = fit_cube_pose_3d(
            masks["blue"], camera, table_z, cube_edge_mm=cube_edge, valid_mask=valid_a,
        )
        clutter_dirs = clutter_directions_in_base(
            clutter_a, np.array([*blue_3d["center_xy_mm"], table_z + cube_edge / 2.0]), camera,
        )
        if clutter_dirs:
            blue_3d["clutter_directions_base"] = clutter_dirs
    else:
        from kaola_vision.triangulation import full_cube_contour, triangulate_cube

        frame_b, cam_b = second_view
        _, masks_b, detections = analyze_frame(frame_b, vision, colors=("pink", "blue"), seg_model=seg_model)
        contour_b = detections["blue"].contour
        if contour_b is None:
            recovered_b = _locate_blue_in_pink_column(frame_b, pink_3d, cam_b, vision, table_z, task, seg_model=seg_model)
            contour_b = recovered_b[1] if recovered_b is not None else None
        if contour_b is None:
            raise ValueError("第二视角未能唯一定位粉色框内的蓝块")
        contour_a = full_cube_contour(frame, blue_contour, vision, seg_model=seg_model)
        contour_b = full_cube_contour(frame_b, contour_b, vision, seg_model=seg_model)

        blue_mask_a = np.zeros(frame.shape[:2], np.uint8)
        cv2.drawContours(blue_mask_a, [contour_a], -1, 255, -1)
        blue_mask_b = np.zeros(frame_b.shape[:2], np.uint8)
        cv2.drawContours(blue_mask_b, [contour_b], -1, 255, -1)
        excluded_b = color_exclusion_mask(blue_mask_b.shape, (vision or {}).get("blue"))
        orange_b = (
            seg_model.segment_colors(frame_b, vision, colors=("orange",))["orange"]
            if seg_model is not None
            else (
                __import__("kaola_vision.hsv_segmentation", fromlist=["segment_colors"]).segment_colors(
                    frame_b, vision, colors=("orange",)
                )["orange"]
                if vision and "orange" in vision
                else None
            )
        )
        valid_a, clutter_a = estimate_occluder_mask(
            frame, blue_mask_a, pink_mask=masks["pink"], orange_mask=masks["orange"], exclude_mask=excluded_a,
        )
        valid_b, clutter_b = estimate_occluder_mask(
            frame_b, blue_mask_b, pink_mask=masks_b["pink"], orange_mask=orange_b, exclude_mask=excluded_b,
        )

        reference = task.get("height_reference", "kinematics")
        if reference == "pink_frame":
            from kaola_vision.pink_reference import pink_cameras, rim_points
            world = rim_points(pink_3d, task, table_z)
            camera, cam_b = pink_cameras((frame, results["pink"].contour, camera),
                                         (frame_b, detections["pink"].contour, cam_b), world,
                                         vision=vision, seg_model=seg_model)
        elif reference != "kinematics":
            raise ValueError("未知的双视角测高参照")
        blue_3d = triangulate_cube(
            (frame, contour_a, camera), (frame_b, contour_b, cam_b), cube_edge,
            support_plane=table_z if on_table else None,
            rim_masks=(masks["pink"], masks_b["pink"]),
            valid_masks=(valid_a, valid_b),
            clutter_masks=(clutter_a, clutter_b),
            blue_masks=(blue_mask_a, blue_mask_b),
            exclude_masks=(excluded_a, excluded_b),
            prefer_render_compare=(seg_model is not None),
            pink_frame_3d=pink_3d,
            task=task,
            table_z=table_z,
        )
        blue_3d["height_reference"] = reference
        if seg_model is not None:
            blue_3d["segmentation_backend"] = "yolo_seg"
        clutter_dirs = clutter_directions_in_base(clutter_a, np.asarray(blue_3d["center_xyz_mm"]), camera)
        clutter_dirs += clutter_directions_in_base(clutter_b, np.asarray(blue_3d["center_xyz_mm"]), cam_b)
        if clutter_dirs:
            blue_3d["clutter_directions_base"] = clutter_dirs
        # 抬高后蓝块与粉框的二维投影可能错位，再在桌面 XY 内核对抓取归属。
        from kaola_vision.cube_pose import check_source_region
        check_source_region(blue_3d, pink_3d, task, table_z)
    return {
        "centers": {"pink": pink_center, "blue": blue_center, "orange": orange_center},
        "pink_frame_3d": pink_3d,
        "orange_frame_3d": orange_3d,
        "blue_cube_3d": blue_3d,
    }


@contextmanager
def camera_session(cfg):
    device, size = cfg["camera"], cfg["image_size"]
    if not isinstance(device, str) or not device or not isinstance(size, list) or len(size) != 2:
        raise ValueError("请填写 camera 和 image_size [宽, 高]")
    if any(type(n) is not int or n < 1 for n in size):
        raise ValueError("image_size 需要两个正整数")
    warmup = cfg.get("camera_warmup_frames", 5)
    if type(warmup) is not int or warmup < 0:
        raise ValueError("camera_warmup_frames 应为非负整数")
    if device.startswith("dshow:"):
        # WSL2 DirectShow 管道模式：用于绕过 usbipd-win 等时摄像头丢包问题。
        cam = _DShowPipeCamera(device.split(":", 1)[1], size[0], size[1])
        try:
            for _ in range(warmup):
                if not cam.grab():
                    raise RuntimeError("DirectShow 摄像头预热失败")
            yield cam
        finally:
            cam.release()
        return

    cam = cv2.VideoCapture(device, cv2.CAP_V4L2)
    try:
        if not cam.isOpened():
            raise RuntimeError(f"无法打开摄像头 {device}")
        fmt = cfg.get("camera_fourcc")
        if fmt is not None:
            if not isinstance(fmt, str) or len(fmt) != 4 or not fmt.isascii():
                raise ValueError("camera_fourcc 应为四个 ASCII 字符，例如 MJPG")
            if not cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt)):
                raise ValueError(f"相机不支持指定格式 {fmt}")
        cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cam.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        cam.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        for _ in range(warmup):
            if not cam.grab():
                raise RuntimeError("摄像头预热失败")
        yield cam
    finally:
        cam.release()


def stable_measurement(cfg, measure, jitter=3, cam=None, *, retry_on=ValueError, max_consecutive_failures=None):
    """每轮从新帧开始。任一目标丢失、歧义或连续五帧抖动超限时重新计数。"""
    if max_consecutive_failures is not None and (
            type(max_consecutive_failures) is not int or max_consecutive_failures < 1):
        raise ValueError("max_consecutive_failures 必须为正整数")
    if cam is None:
        with camera_session(cfg) as opened:
            return stable_measurement(cfg, measure, jitter, opened, retry_on=retry_on,
                                      max_consecutive_failures=max_consecutive_failures)
    # 丢弃运动期间可能积压的缓冲帧，保证用于决策的画面确实是停稳后拍到的最新帧。
    buffers = cam.get(cv2.CAP_PROP_BUFFERSIZE)
    flush = int(buffers) if isinstance(buffers, (int, float)) and 1 <= buffers <= 64 else 4
    for _ in range(flush):
        if not cam.grab():
            raise RuntimeError("摄像头刷新失败")
    history = []
    reason = SceneNotFound("目标不稳定")
    consecutive_failures = 0
    for _ in range(100):
        ok, frame = cam.read()
        if not ok:
            raise RuntimeError("摄像头读帧失败")
        if list(frame.shape[1::-1]) != cfg["image_size"]:
            raise ValueError(f"摄像头返回 {frame.shape[1::-1]}，与标定分辨率不同")
        try:
            values = np.asarray(measure(frame), dtype=float)
        except retry_on as error:
            history.clear()
            if isinstance(error, SceneNotFound):
                error.frame = frame
            reason = error
            consecutive_failures += 1
            if max_consecutive_failures is not None and consecutive_failures >= max_consecutive_failures:
                break
            continue
        consecutive_failures = 0
        history.append(values)
        history = history[-5:]
        if len(history) == 5:
            median = np.median(history, axis=0)
            if np.linalg.norm(history - median, axis=-1).max() <= jitter:
                return median, frame
            reason = SceneNotFound("连续五帧的视觉测量不一致")
    raise reason


def capture_scene(cfg, cam=None, colors=None, *, require_complete_frames=False, cube_camera=None, seg_model=None,
                  max_consecutive_failures=MAX_CONSECUTIVE_SCENE_FAILURES):
    colors = scene_colors(cfg) if colors is None else tuple(colors)

    def measure(frame):
        if cube_camera is None:
            centers = detect(frame, cfg.get("vision"), colors,
                             require_complete_frames=require_complete_frames, seg_model=seg_model)
            return [centers[color] for color in colors]
        results = analyze_frame(frame, cfg.get("vision"), colors=colors, seg_model=seg_model)[2]
        centers = {}
        for name in colors:
            if name == "blue":
                centers[name], _ = _observation_cube(frame, results, cfg, cube_camera, seg_model=seg_model)
            elif results[name].center is None:
                raise SceneNotFound(f"{name} 定位失败，{describe(results[name])}", color=name)
            else:
                centers[name] = results[name].center
        return [centers[color] for color in colors]

    median, frame = stable_measurement(cfg, measure, cam=cam, retry_on=SceneNotFound,
                                       max_consecutive_failures=max_consecutive_failures)
    return dict(zip(colors, median)), frame


def capture(cfg):
    centers, frame = capture_scene(cfg)
    return centers, list(frame.shape[1::-1])
