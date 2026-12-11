"""KAOLA SO-101 跨端桥接协议服务端（Kaola Arm Bridge Protocol v1.0）。

设计原则：
1. 零新增第三方依赖：仅使用 Python 标准库（ThreadingHTTPServer + SSE）即可启动；
2. 硬件安全权 100% 保留在服务端：上位机只能下发高层语义技能（observe / pick_place / reset / estop / park），
   绝不下发关节角或原始舵机刻度；
3. 支持两套后端：
   - RealKaolaBackend：常驻保活 SO-101 串口与腕部相机，复用 kaola_arm 全套安全限位、重力前馈、
     MuJoCo 碰撞预检、悬停精修与舵机健康监护；
   - MockKaolaBackend：无硬件离线仿真后端，用于 Windows/Linux 跨进程联调、协议单测与 GUI 预演。
"""

from __future__ import annotations

import base64
import io
import json
import logging
import math
import queue
import socket
import threading
import time
import uuid
from collections.abc import Callable
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

import numpy as np

_LOGGER = logging.getLogger(__name__)

PROTOCOL_VERSION = "1.0"

# 默认工位参考尺寸（与 config/local.json 对齐，可在配置中覆盖）
DEFAULT_FRAME_OUTER_MM = 120.0
DEFAULT_FRAME_INNER_MM = 100.0
DEFAULT_FRAME_HEIGHT_MM = 10.0
DEFAULT_CUBE_EDGE_MM = 40.0
DEFAULT_WORKSPACE_XY_MM = (
    (160.0, -220.0),
    (390.0, -220.0),
    (390.0, 220.0),
    (160.0, 220.0),
)


# ---------------------------------------------------------------------------
# 纯数学几何工具与标准化错误码映射（无硬件依赖，可直接单测）
# ---------------------------------------------------------------------------


def point_in_polygon(xy: tuple[float, float], polygon: list[list[float]] | tuple[tuple[float, float], ...]) -> bool:
    """射线法判断二维点是否位于多边形内部或边界上。"""
    x, y = float(xy[0]), float(xy[1])
    n = len(polygon)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = float(polygon[i][0]), float(polygon[i][1])
        xj, yj = float(polygon[j][0]), float(polygon[j][1])
        # 点落在边界线段上直接视为内部
        dx, dy = xj - xi, yj - yi
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq > 0:
            t = max(0.0, min(1.0, ((x - xi) * dx + (y - yi) * dy) / seg_len_sq))
            px, py = xi + t * dx, yi + t * dy
            if math.hypot(x - px, y - py) <= 1e-6:
                return True
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def _polygon_margin_mm(xy: tuple[float, float], polygon: list[list[float]] | tuple[tuple[float, float], ...]) -> float:
    """计算内部点到多边形最近边的最小距离（mm）；若在外部返回负值。"""
    x, y = float(xy[0]), float(xy[1])
    min_dist = float("inf")
    n = len(polygon)
    for i in range(n):
        xi, yi = float(polygon[i][0]), float(polygon[i][1])
        xj, yj = float(polygon[(i + 1) % n][0]), float(polygon[(i + 1) % n][1])
        dx, dy = xj - xi, yj - yi
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq <= 1e-12:
            dist = math.hypot(x - xi, y - yi)
        else:
            t = max(0.0, min(1.0, ((x - xi) * dx + (y - yi) * dy) / seg_len_sq))
            dist = math.hypot(x - (xi + t * dx), y - (yi + t * dy))
        min_dist = min(min_dist, dist)
    return min_dist if point_in_polygon(xy, polygon) else -min_dist


def compute_near_target_frame(
    target_frame_3d: dict[str, Any],
    workspace_xy_mm: list[list[float]] | tuple[tuple[float, float], ...] | None = None,
    *,
    frame_outer_mm: float = DEFAULT_FRAME_OUTER_MM,
    cube_edge_mm: float = DEFAULT_CUBE_EDGE_MM,
    clearance_mm: float = 28.0,
    avoid_centers_mm: list[tuple[float, float]] | None = None,
    min_avoid_dist_mm: float = 110.0,
) -> dict[str, Any]:
    """为 relation='near' 计算位于实测工作区内的安全侧向落点。

    优先选择距离工作区边界裕度最大、且不与原框/其他参考区域冲突的侧向候选点，
    返回值保持与 `orange_frame_3d` 一致的结构，可直接送入 `kaola_arm.grasp.plan_grasp`。
    """
    cx, cy = float(target_frame_3d["center_xy_mm"][0]), float(target_frame_3d["center_xy_mm"][1])
    angle_deg = float(target_frame_3d.get("angle_deg", 0.0))
    poly = workspace_xy_mm or DEFAULT_WORKSPACE_XY_MM
    offset = float(frame_outer_mm) / 2.0 + float(cube_edge_mm) / 2.0 + float(clearance_mm)
    avoid = [tuple(map(float, p)) for p in (avoid_centers_mm or [])]

    # 8 个候选方向（优先左右 ±Y，再前后 ±X，最后对角）
    directions = (
        (0.0, 1.0),
        (0.0, -1.0),
        (-1.0, 0.0),
        (1.0, 0.0),
        (-0.7071, 0.7071),
        (-0.7071, -0.7071),
        (0.7071, 0.7071),
        (0.7071, -0.7071),
    )

    best_score = -float("inf")
    best_xy: tuple[float, float] | None = None
    min_boundary_margin = float(cube_edge_mm) / 2.0 + 10.0

    for dx, dy in directions:
        cand = (cx + dx * offset, cy + dy * offset)
        margin = _polygon_margin_mm(cand, poly)
        if margin < min_boundary_margin:
            continue
        if any(math.hypot(cand[0] - ax, cand[1] - ay) < min_avoid_dist_mm for ax, ay in avoid):
            continue
        # 优先裕度充足且靠近工作区中心舒适区的候选点
        score = margin - 0.15 * abs(cand[1])
        if score > best_score:
            best_score = score
            best_xy = cand

    if best_xy is None:
        raise ValueError(
            f"目标区域 ({cx:.1f}, {cy:.1f}) mm 周围找不到位于实测工作区内的安全 near 放置点"
        )

    return {
        "center_xy_mm": [round(best_xy[0], 2), round(best_xy[1], 2)],
        "size_mm": [round(float(cube_edge_mm), 1), round(float(cube_edge_mm), 1)],
        "angle_deg": round(angle_deg, 2),
    }


def classify_hardware_error(exc: BaseException) -> tuple[str, bool, str]:
    """将 kaola-winter 内部异常映射为统一协议 (failure_code, retryable, detail)。

    安全策略：凡涉及舵机温度/负载/硬件故障/关节跟随超差/串口异常/急停的错误，
    一律标记 `retryable=False` 与 `failure_code='hardware_fault'`，强制上位机硬熔断！
    """
    cls_name = type(exc).__name__
    msg = str(exc).strip() or cls_name
    low = msg.lower()

    # 1. 急停与不可恢复硬件保护（最高优先级，严禁 LLM 自动重试）
    if cls_name == "MotionCanceledError" or "急停" in msg or "estop" in low or "canceled" in low:
        return ("hardware_fault", False, msg)

    fatal_keywords = (
        "温度过高",
        "负载过高",
        "硬件故障",
        "status=",
        "跟随误差超过",
        "力矩或位置模式不一致",
        "超出 eeprom",
        "校准文件不匹配",
        "串口",
        "摄像头停止输出",
        "摄像头读帧失败",
        "摄像头刷新失败",
        "无法打开摄像头",
        "到位超时",
        "disconnected",
    )
    if isinstance(exc, OSError) or any(kw in msg or kw in low for kw in fatal_keywords):
        return ("hardware_fault", False, msg)

    # 2. 夹爪抓空 / 半空滑脱（允许闭环回高位重拍并重抓）
    slip_keywords = ("持物开度异常", "抓空", "滑脱", "滑落", "slip", "空夹")
    if any(kw in msg or kw in low for kw in slip_keywords):
        return ("grasp_slip", True, msg)

    # 3. 悬停精修偏差过大（如人手推走物块）或放后复检不通过
    displaced_keywords = ("悬停精修偏差过大", "放置未通过", "越界", "压线", "displaced", "偏离")
    if any(kw in msg or kw in low for kw in displaced_keywords):
        return ("target_displaced", True, msg)

    # 4. 目标未检出 / 视觉丢失
    not_found_keywords = (
        "定位失败",
        "未找到",
        "not found",
        "未能在",
        "未能",
        "无法识别",
        "蓝块候选",
        "不在相机前方",
        "object_not_found",
        "不存在",
        "缺少",
    )
    if cls_name == "SceneNotFound" or any(kw in msg or kw in low for kw in not_found_keywords):
        return ("object_not_found", True, msg)

    # 5. 运动学不可达 / 碰撞 / 净空不足 / 超工作区
    ik_keywords = (
        "无可达",
        "ik",
        "软件限位",
        "桌面净空",
        "桌面区域外",
        "工作区内",
        "碰撞",
        "间距",
        "不可达",
        "unreachable",
    )
    if any(kw in msg or kw in low for kw in ik_keywords):
        return ("ik_unreachable", True, msg)

    # 6. 默认保守熔断：未知异常不让真机盲目重试
    return ("hardware_fault", False, msg)


def encode_rgb_to_jpeg(
    rgb: np.ndarray,
    quality: int = 85,
    *,
    max_width: int | None = None,
) -> bytes:
    """将 RGB uint8 图像编码为 JPEG 字节流（优先 PIL，回退 OpenCV，支持按需等比下采样）。"""
    arr = np.asarray(rgb, dtype=np.uint8)
    quality = max(20, min(98, int(quality)))
    try:
        from PIL import Image

        img = Image.fromarray(arr)
        if max_width is not None and max_width > 0 and img.width > max_width:
            new_h = max(1, round(img.height * (max_width / img.width)))
            img = img.resize((int(max_width), int(new_h)), Image.Resampling.BILINEAR)
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=quality)
        return buf.getvalue()
    except ImportError:
        import cv2

        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if max_width is not None and max_width > 0 and bgr.shape[1] > max_width:
            new_h = max(1, round(bgr.shape[0] * (max_width / bgr.shape[1])))
            bgr = cv2.resize(bgr, (int(max_width), int(new_h)), interpolation=cv2.INTER_AREA)
        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            raise RuntimeError("JPEG 编码失败")
        return bytes(enc.tobytes())


def encode_bgr_to_jpeg(
    bgr: np.ndarray,
    quality: int = 85,
    *,
    max_width: int | None = None,
) -> bytes:
    """将 OpenCV BGR 帧直接编码为 JPEG 字节流（OpenCV 优先，回退 PIL，支持等比下采样）。"""
    arr = np.asarray(bgr, dtype=np.uint8)
    quality = max(20, min(98, int(quality)))
    try:
        import cv2

        if max_width is not None and max_width > 0 and arr.shape[1] > max_width:
            new_h = max(1, round(arr.shape[0] * (max_width / arr.shape[1])))
            arr = cv2.resize(arr, (int(max_width), int(new_h)), interpolation=cv2.INTER_AREA)
        ok, enc = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            raise RuntimeError("JPEG 编码失败")
        return bytes(enc.tobytes())
    except ImportError:
        rgb = arr[:, :, ::-1]
        return encode_rgb_to_jpeg(rgb, quality=quality, max_width=max_width)


def _contour_bbox(contour: Any) -> list[int] | None:
    if contour is None:
        return None
    pts = np.asarray(contour).reshape(-1, 2)
    if len(pts) == 0:
        return None
    x1, y1 = int(np.min(pts[:, 0])), int(np.min(pts[:, 1]))
    x2, y2 = int(np.max(pts[:, 0])), int(np.max(pts[:, 1]))
    return [x1, y1, x2, y2]


# ---------------------------------------------------------------------------
# SSE 实时事件广播与任务状态管理
# ---------------------------------------------------------------------------


class EventBroker:
    """线程安全的 Server-Sent Events (SSE) 广播器，永不阻塞机械臂控制线程。"""

    def __init__(self, max_queue_size: int = 64) -> None:
        self._lock = threading.Lock()
        self._subscribers: set[queue.Queue[tuple[str, dict[str, Any]]]] = set()
        self._max_queue_size = max_queue_size

    def subscribe(self) -> queue.Queue[tuple[str, dict[str, Any]]]:
        q: queue.Queue[tuple[str, dict[str, Any]]] = queue.Queue(maxsize=self._max_queue_size)
        with self._lock:
            self._subscribers.add(q)
        return q

    def unsubscribe(self, q: queue.Queue[tuple[str, dict[str, Any]]]) -> None:
        with self._lock:
            self._subscribers.discard(q)

    def publish(self, event_name: str, payload: dict[str, Any]) -> None:
        with self._lock:
            subs = list(self._subscribers)
        for q in subs:
            try:
                q.put_nowait((event_name, payload))
            except queue.Full:
                try:
                    q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    q.put_nowait((event_name, payload))
                except queue.Full:
                    pass


@dataclass
class SkillTaskRecord:
    """异步技能执行任务记录（对应未来 ROS2 Action 状态）。"""

    task_id: str
    request: dict[str, Any]
    status: str = "queued"  # queued | running | succeeded | failed | canceled
    stage: str = "等待执行"
    progress: float = 0.0
    created_at: float = field(default_factory=time.time)
    started_at: float | None = None
    finished_at: float | None = None
    result: dict[str, Any] | None = None

    def to_dict(self) -> dict[str, Any]:
        now = time.time()
        elapsed = 0.0
        if self.started_at is not None:
            elapsed = (self.finished_at or now) - self.started_at
        return {
            "task_id": self.task_id,
            "status": self.status,
            "stage": self.stage,
            "progress": round(float(self.progress), 3),
            "elapsed_sec": round(float(elapsed), 4),
            "request": self.request,
            "result": self.result,
        }


# ---------------------------------------------------------------------------
# 后端 1：无硬件离线仿真后端（MockKaolaBackend，跨进程联调与单测利器）
# ---------------------------------------------------------------------------


class MockKaolaBackend:
    """模拟 SO-101 实机桌面（粉色框 + 橙色框 + 40 mm 蓝块），零硬件依赖。"""

    mode = "mock"

    def __init__(
        self,
        *,
        image_size: tuple[int, int] = (640, 480),
        step_delay_sec: float = 0.06,
    ) -> None:
        self.image_size = image_size
        self.step_delay_sec = float(step_delay_sec)
        self._lock = threading.RLock()
        self._estop_event = threading.Event()
        self._state = "idle"
        self._joints_deg = [-6.5, -53.62, 31.47, 85.84, -90.46]
        self._gripper_open_pct = 45.45
        self._held_object_id: str | None = None
        self._max_temp_c = 31.0
        self._max_load = 42.0
        self._last_error = ""
        self._stage_label = "就绪（高位观察位）"
        self._workspace_xy_mm = [list(p) for p in DEFAULT_WORKSPACE_XY_MM]

        self._regions_mm: dict[str, dict[str, Any]] = {}
        self._objects_mm: dict[str, dict[str, Any]] = {}
        self._latest_jpeg: bytes = b""
        self._reset_world(seed=100)

    def _reset_world(self, seed: int = 100) -> None:
        rng = np.random.default_rng(seed)
        dx_pink = float(rng.uniform(-12.0, 12.0))
        dy_pink = float(rng.uniform(-12.0, 12.0))
        dx_orange = float(rng.uniform(-12.0, 12.0))
        dy_orange = float(rng.uniform(-12.0, 12.0))

        pink_xy = [round(260.0 + dx_pink, 2), round(-95.0 + dy_pink, 2)]
        orange_xy = [round(270.0 + dx_orange, 2), round(95.0 + dy_orange, 2)]

        self._regions_mm = {
            "pink_frame": {
                "center_xy_mm": pink_xy,
                "size_mm": [DEFAULT_FRAME_OUTER_MM, DEFAULT_FRAME_OUTER_MM],
                "angle_deg": 0.0,
                "region_type": "bin",
            },
            "orange_frame": {
                "center_xy_mm": orange_xy,
                "size_mm": [DEFAULT_FRAME_OUTER_MM, DEFAULT_FRAME_OUTER_MM],
                "angle_deg": 0.0,
                "region_type": "bin",
            },
        }
        self._objects_mm = {
            "blue_cube_1": {
                "id": "blue_cube_1",
                "label": "block",
                "color": "blue",
                "fragile": False,
                "center_xyz_mm": [round(pink_xy[0] + 4.0, 2), round(pink_xy[1] - 3.0, 2), 17.6],
                "yaw_deg": round(float(rng.uniform(-20.0, 20.0)), 2),
                "state": "free",
                "confidence": 0.98,
            }
        }
        self._held_object_id = None
        self._joints_deg = [-6.5, -53.62, 31.47, 85.84, -90.46]
        self._gripper_open_pct = 45.45
        self._stage_label = "就绪（高位观察位）"
        self._render_latest_jpeg()

    def _xy_mm_to_px(self, x_mm: float, y_mm: float) -> tuple[int, int]:
        w, h = self.image_size
        # 映射桌面 X∈[130, 420] mm → 画面竖直方向，Y∈[-240, 240] mm → 画面水平方向
        u = int(np.clip((y_mm + 240.0) / 480.0 * w, 0, w - 1))
        v = int(np.clip((420.0 - x_mm) / 290.0 * h, 0, h - 1))
        return u, v

    def _bbox_for_rect_mm(self, cx_mm: float, cy_mm: float, half_mm: float) -> list[int]:
        u1, v1 = self._xy_mm_to_px(cx_mm + half_mm, cy_mm - half_mm)
        u2, v2 = self._xy_mm_to_px(cx_mm - half_mm, cy_mm + half_mm)
        return [min(u1, u2), min(v1, v2), max(u1, u2), max(v1, v2)]

    def _render_rgb(self) -> np.ndarray:
        w, h = self.image_size
        rgb = np.full((h, w, 3), (235, 232, 224), dtype=np.uint8)
        # 画桌面网格与参考框/物块（纯 NumPy 切片绘制，零图形库依赖！）
        rgb[::40, :, :] = (218, 215, 206)
        rgb[:, ::40, :] = (218, 215, 206)

        frame_colors = {
            "pink_frame": (235, 95, 165),
            "orange_frame": (240, 145, 45),
        }
        for rname, reg in self._regions_mm.items():
            x1, y1, x2, y2 = self._bbox_for_rect_mm(reg["center_xy_mm"][0], reg["center_xy_mm"][1], 60.0)
            col = frame_colors.get(rname, (80, 180, 220))
            thick = 8
            rgb[y1 : min(y1 + thick, h), x1:x2] = col
            rgb[max(y2 - thick, 0) : y2, x1:x2] = col
            rgb[y1:y2, x1 : min(x1 + thick, w)] = col
            rgb[y1:y2, max(x2 - thick, 0) : x2] = col

        obj_colors = {
            "blue": (48, 122, 230),
            "red": (220, 62, 62),
            "green": (58, 178, 92),
        }
        for obj in self._objects_mm.values():
            if obj["state"] == "lost":
                continue
            cx, cy, _ = obj["center_xyz_mm"]
            x1, y1, x2, y2 = self._bbox_for_rect_mm(cx, cy, 20.0)
            rgb[y1:y2, x1:x2] = obj_colors.get(obj["color"], (60, 140, 220))
            # 白色边框增强辨识度
            rgb[y1 : min(y1 + 2, h), x1:x2] = (255, 255, 255)
            rgb[max(y2 - 2, 0) : y2, x1:x2] = (255, 255, 255)
            rgb[y1:y2, x1 : min(x1 + 2, w)] = (255, 255, 255)
            rgb[y1:y2, max(x2 - 2, 0) : x2] = (255, 255, 255)

        return rgb

    def _render_latest_jpeg(self, quality: int = 85) -> bytes:
        rgb = self._render_rgb()
        self._latest_jpeg = encode_rgb_to_jpeg(rgb, quality=quality)
        return self._latest_jpeg

    def get_latest_jpeg(self, quality: int = 85, *, max_width: int | None = None) -> bytes:
        with self._lock:
            if max_width is not None or not self._latest_jpeg:
                rgb = self._render_rgb()
                jpeg = encode_rgb_to_jpeg(rgb, quality=quality, max_width=max_width)
                if max_width is None:
                    self._latest_jpeg = jpeg
                return jpeg
            return self._latest_jpeg

    def health(self, active_task_id: str | None = None) -> dict[str, Any]:
        with self._lock:
            return {
                "protocol_version": PROTOCOL_VERSION,
                "mode": self.mode,
                "state": self._state,
                "connected": True,
                "active_task_id": active_task_id,
                "joints_deg": [round(v, 2) for v in self._joints_deg],
                "gripper_open_pct": round(self._gripper_open_pct, 2),
                "max_temp_c": self._max_temp_c,
                "max_load": self._max_load,
                "stage": self._stage_label,
                "last_error": self._last_error,
                "timestamp": time.time(),
            }

    def estop(self, reason: str = "用户触发急停") -> dict[str, Any]:
        self._estop_event.set()
        with self._lock:
            self._state = "estopped"
            self._last_error = reason
            self._stage_label = f"已急停锁死: {reason}"
        return {"ok": True, "state": "estopped", "message": f"Mock SO-101 已立即锁停：{reason}"}

    def reset(
        self,
        *,
        seed: int = 100,
        clear_estop: bool = False,
        go_home: bool = True,
        search_if_needed: bool = False,
    ) -> dict[str, Any]:
        del go_home, search_if_needed
        with self._lock:
            if self._state == "estopped" and not clear_estop:
                raise RuntimeError("机械臂当前处于急停锁定状态，请确认现场安全后传 clear_estop=true 再复位")
            self._estop_event.clear()
            self._state = "idle"
            self._last_error = ""
            self._reset_world(seed=seed)
        obs = self.observe(include_rgb=True, ensure_home=True)
        return {"ok": True, "state": self._state, "observation": obs}

    def park(self, *, force: bool = False) -> dict[str, Any]:
        del force
        with self._lock:
            self._estop_event.clear()
            self._joints_deg = [-12.5, -108.0, 96.3, 77.5, -90.7]
            self._gripper_open_pct = 5.0
            self._state = "parked"
            self._stage_label = "已安全折叠并卸力"
            self._render_latest_jpeg()
        return {"ok": True, "state": "parked", "message": "Mock SO-101 已安全折叠至停靠位并卸力"}

    def displace_object_for_test(self, object_id: str, dx_mm: float, dy_mm: float) -> dict[str, Any]:
        """仅用于 Mock 联调测试：模拟现场人工把物块推偏。"""
        with self._lock:
            obj = self._objects_mm.get(object_id)
            if obj is None:
                raise ValueError(f"object_not_found: {object_id}")
            obj["center_xyz_mm"][0] = round(obj["center_xyz_mm"][0] + dx_mm, 2)
            obj["center_xyz_mm"][1] = round(obj["center_xyz_mm"][1] + dy_mm, 2)
            self._render_latest_jpeg()
            return dict(obj)

    def observe(
        self,
        *,
        include_rgb: bool = True,
        ensure_home: bool = True,
        single_view: bool = True,
        jpeg_quality: int = 85,
    ) -> dict[str, Any]:
        del ensure_home, single_view
        with self._lock:
            if self._state == "estopped":
                raise RuntimeError("机械臂处于急停状态，禁止观测运动")
            rgb_b64: str | None = None
            jpeg = self._render_latest_jpeg(quality=jpeg_quality)
            if include_rgb:
                rgb_b64 = base64.b64encode(jpeg).decode("ascii")

            objects_out: list[dict[str, Any]] = []
            for obj in self._objects_mm.values():
                cx, cy, cz = obj["center_xyz_mm"]
                bbox = self._bbox_for_rect_mm(cx, cy, DEFAULT_CUBE_EDGE_MM / 2.0)
                objects_out.append(
                    {
                        "id": obj["id"],
                        "label": obj["label"],
                        "color": obj["color"],
                        "fragile": bool(obj["fragile"]),
                        "pose": {
                            "x": round(cx / 1000.0, 4),
                            "y": round(cy / 1000.0, 4),
                            "z": round(cz / 1000.0, 4),
                            "roll": 0.0,
                            "pitch": 0.0,
                            "yaw": round(math.radians(float(obj["yaw_deg"])), 4),
                        },
                        "bbox_2d": bbox,
                        "top_bbox_2d": bbox,
                        "state": obj["state"],
                        "confidence": obj["confidence"],
                        "raw_kaola_meta": {
                            "center_xyz_mm": list(obj["center_xyz_mm"]),
                            "yaw_deg": obj["yaw_deg"],
                        },
                    }
                )

            regions_out: dict[str, dict[str, float]] = {}
            regions_meta: dict[str, dict[str, Any]] = {}
            for rname, reg in self._regions_mm.items():
                rx, ry = reg["center_xy_mm"]
                bbox = self._bbox_for_rect_mm(rx, ry, DEFAULT_FRAME_OUTER_MM / 2.0)
                regions_out[rname] = {
                    "x": round(rx / 1000.0, 4),
                    "y": round(ry / 1000.0, 4),
                    "z": round(DEFAULT_FRAME_HEIGHT_MM / 2000.0, 4),
                    "roll": 0.0,
                    "pitch": 0.0,
                    "yaw": round(math.radians(float(reg.get("angle_deg", 0.0))), 4),
                }
                regions_meta[rname] = {
                    "region_type": reg.get("region_type", "bin"),
                    "center": [round(rx / 1000.0, 4), round(ry / 1000.0, 4), round(DEFAULT_FRAME_HEIGHT_MM / 2000.0, 4)],
                    "half_size": [
                        DEFAULT_FRAME_INNER_MM / 2000.0,
                        DEFAULT_FRAME_INNER_MM / 2000.0,
                        DEFAULT_FRAME_HEIGHT_MM / 2000.0,
                    ],
                    "bbox_2d": bbox,
                    "raw_kaola_meta": dict(reg),
                }

            return {
                "timestamp": time.time(),
                "camera": "wrist_home_mock",
                "image_size": list(self.image_size),
                "image_jpeg_b64": rgb_b64,
                "arm_joints_deg": [round(v, 2) for v in self._joints_deg],
                "gripper_open_pct": round(self._gripper_open_pct, 2),
                "held_object_id": self._held_object_id,
                "objects": objects_out,
                "regions": regions_out,
                "regions_meta": regions_meta,
                "stale": False,
            }

    def execute_pick_place(
        self,
        req: dict[str, Any],
        on_stage: Callable[[str, float], None],
    ) -> dict[str, Any]:
        t0 = time.perf_counter()
        object_id = str(req.get("object_id") or "")
        target_region = str(req.get("target_region") or "")
        relation = str(req.get("relation") or "in").lower()
        inject_slip = bool(req.get("inject_slip_drop", False))
        inject_hw_fault = bool(req.get("inject_hardware_fault", False))

        with self._lock:
            if self._state == "estopped":
                return {
                    "success": False,
                    "failure_code": "hardware_fault",
                    "failure_detail": "机械臂处于急停锁定状态",
                    "elapsed_sec": 0.0,
                    "recovered": False,
                    "retryable": False,
                }
            if object_id not in self._objects_mm:
                return {
                    "success": False,
                    "failure_code": "object_not_found",
                    "failure_detail": f"场景中未找到物块 {object_id}",
                    "elapsed_sec": round(time.perf_counter() - t0, 4),
                    "recovered": False,
                    "retryable": True,
                }
            target_reg = self._regions_mm.get(target_region)
            target_pose = req.get("target_pose")
            if target_reg is None and target_pose is None:
                return {
                    "success": False,
                    "failure_code": "object_not_found",
                    "failure_detail": f"未找到目标区域 {target_region}",
                    "elapsed_sec": round(time.perf_counter() - t0, 4),
                    "recovered": False,
                    "retryable": True,
                }

            if target_pose is not None:
                dest_xy = [float(target_pose["x"]) * 1000.0, float(target_pose["y"]) * 1000.0]
            elif relation == "near":
                other_centers = [
                    tuple(r["center_xy_mm"])
                    for name, r in self._regions_mm.items()
                    if name != target_region
                ]
                try:
                    near_frame = compute_near_target_frame(
                        target_reg,
                        self._workspace_xy_mm,
                        avoid_centers_mm=other_centers,
                    )
                except ValueError as exc:
                    code, retryable, detail = classify_hardware_error(exc)
                    return {
                        "success": False,
                        "failure_code": code,
                        "failure_detail": detail,
                        "elapsed_sec": round(time.perf_counter() - t0, 4),
                        "recovered": False,
                        "retryable": retryable,
                    }
                dest_xy = list(near_frame["center_xy_mm"])
            else:
                dest_xy = list(target_reg["center_xy_mm"])

            if not point_in_polygon((dest_xy[0], dest_xy[1]), self._workspace_xy_mm):
                return {
                    "success": False,
                    "failure_code": "ik_unreachable",
                    "failure_detail": f"目标位置 ({dest_xy[0]:.1f}, {dest_xy[1]:.1f}) mm 超出工作区",
                    "elapsed_sec": round(time.perf_counter() - t0, 4),
                    "recovered": False,
                    "retryable": True,
                }

            self._state = "executing"

        stages = [
            ("起始张爪", 0.10, 45.45),
            ("目标上方悬停精修", 0.25, 45.45),
            ("下探抓取深度", 0.40, 45.45),
            ("闭爪夹紧物块", 0.55, 23.2),
            ("垂直抬升并搬运", 0.72, 23.2),
            ("下降并释放物块", 0.88, 45.45),
            ("返回高位观察位复检", 1.00, 45.45),
        ]

        try:
            for idx, (stage_name, progress, grip_pct) in enumerate(stages):
                if self._estop_event.is_set():
                    return {
                        "success": False,
                        "failure_code": "hardware_fault",
                        "failure_detail": "执行途中收到急停请求，已原地保持力矩",
                        "elapsed_sec": round(time.perf_counter() - t0, 4),
                        "recovered": False,
                        "retryable": False,
                    }
                with self._lock:
                    self._stage_label = stage_name
                    self._gripper_open_pct = grip_pct
                    self._max_load = 135.0 if idx in (3, 4) else 48.0
                on_stage(stage_name, progress)
                if self.step_delay_sec > 0:
                    deadline = time.monotonic() + self.step_delay_sec
                    while time.monotonic() < deadline:
                        if self._estop_event.is_set():
                            return {
                                "success": False,
                                "failure_code": "hardware_fault",
                                "failure_detail": "执行途中收到急停请求，已原地保持力矩",
                                "elapsed_sec": round(time.perf_counter() - t0, 4),
                                "recovered": False,
                                "retryable": False,
                            }
                        time.sleep(min(0.02, max(0.0, deadline - time.monotonic())))

                if inject_hw_fault and idx == 2:
                    with self._lock:
                        self._state = "fault"
                        self._max_temp_c = 58.0
                        self._last_error = "shoulder_lift 温度过高（58°C ≥ 55°C），已中止动作"
                    return {
                        "success": False,
                        "failure_code": "hardware_fault",
                        "failure_detail": self._last_error,
                        "elapsed_sec": round(time.perf_counter() - t0, 4),
                        "recovered": False,
                        "retryable": False,
                    }

                if inject_slip and idx == 4:
                    with self._lock:
                        # 模拟半空滑脱：物块掉落到半路桌面，返回高位观察位
                        orig = self._objects_mm[object_id]["center_xyz_mm"]
                        self._objects_mm[object_id]["center_xyz_mm"] = [
                            round((orig[0] + dest_xy[0]) / 2.0, 2),
                            round((orig[1] + dest_xy[1]) / 2.0, 2),
                            17.6,
                        ]
                        self._objects_mm[object_id]["state"] = "free"
                        self._held_object_id = None
                        self._gripper_open_pct = 45.45
                        self._state = "idle"
                        self._stage_label = "夹爪持物开度异常（模拟滑脱）"
                        self._render_latest_jpeg()
                    return {
                        "success": False,
                        "failure_code": "grasp_slip",
                        "failure_detail": "垂直抬升阶段 F6 持物开度异常（空夹滑脱），已退回观察位",
                        "elapsed_sec": round(time.perf_counter() - t0, 4),
                        "recovered": False,
                        "retryable": True,
                    }

                if idx == 5:
                    with self._lock:
                        self._objects_mm[object_id]["center_xyz_mm"] = [
                            round(dest_xy[0], 2),
                            round(dest_xy[1], 2),
                            17.6,
                        ]
                        self._objects_mm[object_id]["state"] = "placed"
                        self._held_object_id = None
                        self._render_latest_jpeg()

            with self._lock:
                self._state = "idle"
                self._stage_label = "就绪（高位观察位）"
                self._max_load = 42.0
                self._render_latest_jpeg()

            return {
                "success": True,
                "failure_code": "none",
                "failure_detail": "",
                "elapsed_sec": round(time.perf_counter() - t0, 4),
                "recovered": False,
                "retryable": True,
            }
        except Exception as exc:  # noqa: BLE001
            code, retryable, detail = classify_hardware_error(exc)
            with self._lock:
                self._state = "fault" if not retryable else "idle"
                self._last_error = detail
            return {
                "success": False,
                "failure_code": code,
                "failure_detail": detail,
                "elapsed_sec": round(time.perf_counter() - t0, 4),
                "recovered": False,
                "retryable": retryable,
            }

    def close(self) -> None:
        return None


# ---------------------------------------------------------------------------
# 后端 2：真实 SO-101 硬件后端（RealKaolaBackend，在 WSL2 .venv-arm 运行）
# ---------------------------------------------------------------------------


class _LockedCamera:
    """串行化底层摄像头 grab/read 调用，并向实时视频流提供零阻塞最新帧窥视。"""

    def __init__(self, cam: Any) -> None:
        self._cam = cam
        self._lock = threading.Lock()
        self._last_frame: np.ndarray | None = None
        self._last_frame_ts: float = 0.0

    def get(self, prop_id: int) -> float:
        with self._lock:
            return float(self._cam.get(prop_id))

    def grab(self) -> bool:
        with self._lock:
            return bool(self._cam.grab())

    def read(self) -> tuple[bool, Any]:
        with self._lock:
            ok, frame = self._cam.read()
            if ok and frame is not None:
                self._last_frame = frame
                self._last_frame_ts = time.monotonic()
            return ok, frame

    def peek_latest_frame(self) -> np.ndarray | None:
        """零阻塞获取最新 BGR 帧：优先直读 _DShowPipeCamera 后台最新缓冲，绝不等待下一帧或阻塞视觉测量。"""
        raw_latest = getattr(self._cam, "_latest", None)
        if raw_latest is not None and hasattr(self._cam, "height") and hasattr(self._cam, "width"):
            try:
                frame = np.frombuffer(raw_latest, np.uint8).reshape(
                    int(self._cam.height), int(self._cam.width), 3
                )
                self._last_frame = frame
                self._last_frame_ts = time.monotonic()
                return frame
            except Exception as exc:  # noqa: BLE001
                _LOGGER.debug("直读 DirectShow 最新帧失败，回退常规读取: %s", exc)

        # 若视觉测量刚在 50 ms 内读过帧，直接复用该新鲜帧，零争抢
        if self._last_frame is not None and (time.monotonic() - self._last_frame_ts) < 0.05:
            return self._last_frame

        if self._lock.acquire(blocking=False):
            try:
                ok, frame = self._cam.read()
                if ok and frame is not None:
                    self._last_frame = frame
                    self._last_frame_ts = time.monotonic()
                    return frame
            finally:
                self._lock.release()
        return self._last_frame

    def release(self) -> None:
        with self._lock:
            self._cam.release()


class RealKaolaBackend:
    """常驻保活 SO-101 串口与腕部摄像头，复用 kaola_arm 全套安全控制链路。"""

    mode = "real"

    def __init__(
        self,
        config_path: Path,
        *,
        seg_weights: Path | None = None,
        seg_device: str = "auto",
        no_seg: bool = False,
        default_single_view: bool = True,
    ) -> None:
        self.config_path = Path(config_path).resolve()
        self.cfg: dict[str, Any] = json.loads(self.config_path.read_text(encoding="utf-8"))
        self.default_single_view = bool(default_single_view)
        self._lock = threading.RLock()
        self._estop_event = threading.Event()
        self._state = "idle"
        self._stage_label = "初始化中"
        self._last_error = ""
        self._latest_jpeg: bytes = b""
        self._last_scene: dict[str, Any] | None = None
        self._last_obs_joints: np.ndarray | None = None
        self._cached_joints_deg: list[float] = list(self.cfg.get("home_deg") or [0.0] * 5)
        self._cached_gripper_pct: float = float(self.cfg.get("grip_open") or 45.0)
        self._cached_max_temp: float = 0.0
        self._cached_max_load: float = 0.0

        # 懒加载硬件/视觉模块，确保无 OpenCV 环境可导入本文件做单测
        from kaola_arm.follower import read_joint_bounds, session
        from kaola_arm.geometry import joint_bounds, load_camera
        from kaola_arm.perception import camera_session

        load_camera(self.cfg, self.config_path)

        self._seg_model = None
        if not no_seg:
            vision = self.cfg.get("vision") or {}
            weights = seg_weights
            if weights is None and vision.get("seg_weights"):
                configured = Path(vision["seg_weights"])
                if configured.is_absolute():
                    weights = configured
                else:
                    candidate = self.config_path.parent / configured
                    weights = candidate if candidate.exists() else (self.config_path.parents[1] / configured)
            if weights is not None and Path(weights).exists():
                from kaola_vision.segmentation import SegModel

                self._seg_model = SegModel(Path(weights), device=seg_device)

        self._cam_cm = camera_session(self.cfg)
        self._cam = _LockedCamera(self._cam_cm.__enter__())
        try:
            self._robot_cm = session(self.cfg)
            self._robot = self._robot_cm.__enter__()
        except Exception:
            self._cam_cm.__exit__(None, None, None)
            raise

        self._hardware_bounds = read_joint_bounds(self._robot)
        self._bounds = joint_bounds(self.cfg, self._hardware_bounds)
        self._refresh_telemetry_locked(read_health=True)
        self._stage_label = "真机已连接"

    def _refresh_telemetry_locked(self, *, read_health: bool = False) -> None:
        from kaola_arm.follower import load_magnitude, motor_snapshot
        from kaola_arm.planning import MOTORS

        pose, _ = motor_snapshot(self._robot, check_raw=False)
        self._cached_joints_deg = [round(float(v), 2) for v in pose[:5]]
        self._cached_gripper_pct = round(float(pose[5]), 2)
        if read_health:
            temps = []
            loads = []
            for motor in MOTORS:
                temps.append(float(self._robot.bus.read("Present_Temperature", motor, normalize=False)))
                loads.append(float(load_magnitude(self._robot.bus.read("Present_Load", motor, normalize=False))))
            self._cached_max_temp = max(temps) if temps else 0.0
            self._cached_max_load = max(loads) if loads else 0.0

    def get_latest_jpeg(self, quality: int = 75, *, max_width: int | None = None) -> bytes:
        try:
            frame = self._cam.peek_latest_frame()
            if frame is not None:
                jpeg = encode_bgr_to_jpeg(frame, quality=quality, max_width=max_width)
                if max_width is None:
                    self._latest_jpeg = jpeg
                return jpeg
        except Exception as exc:  # noqa: BLE001
            _LOGGER.debug("抓取实时预览帧跳过: %s", exc)
        return self._latest_jpeg

    def health(self, active_task_id: str | None = None) -> dict[str, Any]:
        if self._lock.acquire(blocking=False):
            try:
                self._refresh_telemetry_locked(read_health=True)
            except Exception as exc:  # noqa: BLE001
                self._last_error = str(exc)
            finally:
                self._lock.release()
        return {
            "protocol_version": PROTOCOL_VERSION,
            "mode": self.mode,
            "state": self._state,
            "connected": bool(self._robot.bus.is_connected),
            "active_task_id": active_task_id,
            "joints_deg": list(self._cached_joints_deg),
            "gripper_open_pct": self._cached_gripper_pct,
            "max_temp_c": self._cached_max_temp,
            "max_load": self._cached_max_load,
            "stage": self._stage_label,
            "last_error": self._last_error,
            "timestamp": time.time(),
        }

    def estop(self, reason: str = "上位机触发急停") -> dict[str, Any]:
        # 绝不等待 self._lock：立即置位事件，让 follower.move() 在 50 ms 内中断并原地锁停
        self._estop_event.set()
        self._state = "estopped"
        self._last_error = reason
        self._stage_label = f"已急停锁死: {reason}"
        return {"ok": True, "state": "estopped", "message": f"SO-101 急停已触发（50 ms 内原地保持力矩）：{reason}"}

    def reset(
        self,
        *,
        seed: int = 100,
        clear_estop: bool = False,
        go_home: bool = True,
        search_if_needed: bool = False,
    ) -> dict[str, Any]:
        del seed
        from kaola_arm.follower import (
            _release_gripper_only,
            cancellation_scope,
            check_servo_health,
            hold_on_motion_error,
            motor_snapshot,
            move,
            plan_startup_lift,
            search_observation,
            start_position_control,
        )
        from kaola_arm.planning import Step, vector

        with self._lock:
            if self._state == "estopped" and not clear_estop:
                raise RuntimeError("机械臂处于急停锁定状态，请确认现场安全后传 clear_estop=true 再复位")
            self._estop_event.clear()
            self._last_error = ""
            self._state = "observing"

            with cancellation_scope(self._estop_event.is_set):
                if search_if_needed and "observation_offsets_deg" in (self.cfg.get("stage1_task") or {}):
                    self._stage_label = "自动搜索高位观察位"
                    _, _, observed = search_observation(
                        self._robot,
                        self._cam,
                        self.cfg,
                        self._bounds,
                        self._hardware_bounds,
                        check_rim=False,
                        check_cube=False,
                        seg_model=self._seg_model,
                    )
                    self.cfg = dict(self.cfg, home_deg=observed[:5].tolist())
                elif go_home:
                    self._stage_label = "安全抬升并回归高位观察位"
                    pose, _ = motor_snapshot(self._robot)
                    current = pose[:5]
                    opening = float(pose[5])
                    home = vector(self.cfg["home_deg"], 5, "home_deg")
                    opened = float(self.cfg.get("grip_open", 45.45))
                    tol = float(self.cfg.get("view_tolerance_deg", 3.0))

                    # 兼容从折叠停靠位（如 park_deg，部分关节超出常规工作限位）直接一键启动抬升：
                    # 复用 follower.plan_startup_lift 做两段路径校验（先保持底座抬起腕部，再转入高位观察位）。
                    lift, lift_bounds = plan_startup_lift(
                        self.cfg, current, self._bounds, self._hardware_bounds
                    )
                    if float(np.max(np.abs(current - home))) > tol:
                        with hold_on_motion_error(self._robot, lift_bounds):
                            start_position_control(self._robot, current, self.cfg, bounds=lift_bounds)
                            if float(np.max(np.abs(current - lift))) > tol:
                                self._stage_label = "从折叠/低位安全抬升"
                                move(
                                    self._robot,
                                    Step("启动抬升", lift, opening),
                                    self.cfg,
                                    False,
                                    bounds=lift_bounds,
                                    monitor_health=True,
                                )
                                check_servo_health(self._robot)
                        with hold_on_motion_error(self._robot, self._bounds):
                            after_lift, _ = motor_snapshot(self._robot)
                            if (
                                float(np.max(np.abs(after_lift[:5] - home))) > tol
                                or abs(float(after_lift[5]) - opened) > 3.0
                            ):
                                self._stage_label = "转入高位观察位并张爪"
                                move(
                                    self._robot,
                                    Step("进入高位观察位", home, opened, direction=""),
                                    self.cfg,
                                    False,
                                    bounds=self._bounds,
                                    monitor_health=True,
                                )
                                check_servo_health(self._robot)
                            _release_gripper_only(self._robot)
                    else:
                        # 已在高位观察位附近时，确保五轴上电稳停且夹爪卸力
                        with hold_on_motion_error(self._robot, self._bounds):
                            start_position_control(self._robot, current, self.cfg, bounds=self._bounds)
                            _release_gripper_only(self._robot)
            self._state = "idle"
            self._stage_label = "就绪（高位观察位）"
            self._refresh_telemetry_locked(read_health=True)

        obs = self.observe(include_rgb=True, ensure_home=False)
        return {"ok": True, "state": self._state, "observation": obs}

    def park(self, *, force: bool = False) -> dict[str, Any]:
        import reset_so101 as rs

        from kaola_arm.follower import motor_snapshot
        from kaola_arm.geometry import park_bounds

        with self._lock:
            self._estop_event.clear()
            self._state = "executing"
            self._stage_label = "安全折叠归位并卸力"
            p_bounds = park_bounds(self._hardware_bounds)
            current, _ = motor_snapshot(self._robot)
            torque_flags = rs._read_torque_flags(self._robot)
            arm_torqued = any(torque_flags[m] == 1 for m in rs.JOINTS)
            if not force and not arm_torqued:
                self._state = "parked"
                return {"ok": True, "state": "parked", "message": "五轴已处于卸力状态，可直接安全断电"}

            target_joints, target_gripper = rs.park_target(self.cfg)
            waypoints = rs.build_park_waypoints(self.cfg, current, target_joints, target_gripper, p_bounds)
            try:
                rs._prepare_for_motion(self._robot, p_bounds, torque_flags)
                for name, q, g in waypoints:
                    self._stage_label = name
                    rs._move_smooth(self._robot, name, q, g, self.cfg, p_bounds)
                time.sleep(0.35)
                rs._soft_disable_torque(self._robot)
            except Exception:
                rs._hold_in_place_on_error(self._robot, p_bounds)
                self._state = "fault"
                raise
            self._state = "parked"
            self._stage_label = "已安全折叠并卸力"
            self._refresh_telemetry_locked(read_health=True)
            return {"ok": True, "state": "parked", "message": "安全归位完成：六轴已全部卸力"}

    def observe(
        self,
        *,
        include_rgb: bool = True,
        ensure_home: bool = True,
        single_view: bool = True,
        jpeg_quality: int = 85,
    ) -> dict[str, Any]:
        del single_view
        from kaola_vision.contour_localization import locate_color
        from kaola_vision.hsv_segmentation import color_exclusion_mask
        from kaola_vision.pipeline import analyze_frame, fit_cube_pose_3d

        from kaola_arm.follower import read_pose
        from kaola_arm.geometry import frame_pose_3d
        from kaola_arm.perception import stable_measurement
        from kaola_arm.wrist import camera_at, stationary

        with self._lock:
            if self._state == "estopped":
                raise RuntimeError("机械臂处于急停锁定状态")
            if ensure_home:
                cur_q = read_pose(self._robot)[:5]
                home_q = np.asarray(self.cfg["home_deg"], dtype=float)
                if float(np.max(np.abs(cur_q - home_q))) > float(self.cfg.get("view_tolerance_deg", 3.0)) + 2.0:
                    self.reset(clear_estop=False, go_home=True)

            before = read_pose(self._robot)
            _, frame = stable_measurement(self.cfg, lambda _f: [0.0], jitter=1, cam=self._cam)
            after = read_pose(self._robot)
            stationary(before[:5], after[:5], self.cfg)
            q = after[:5]
            self._last_obs_joints = q.copy()
            cam_obs = camera_at(self.cfg, q)
            self.cfg["geometry"]["camera"] = cam_obs

            jpeg = encode_bgr_to_jpeg(frame, quality=jpeg_quality)
            self._latest_jpeg = jpeg
            rgb_b64 = base64.b64encode(jpeg).decode("ascii") if include_rgb else None

            vision = self.cfg.get("vision") or {}
            task = self.cfg.get("stage1_task") or {}
            table_z = float(self.cfg["geometry"]["table_z_mm"])
            frame_outer = float(task.get("frame_outer_mm", DEFAULT_FRAME_OUTER_MM))
            frame_inner = float(task.get("frame_inner_mm", DEFAULT_FRAME_INNER_MM))
            frame_height = float(task.get("frame_height_mm", DEFAULT_FRAME_HEIGHT_MM))
            cube_edge = float(task.get("cube_edge_mm", DEFAULT_CUBE_EDGE_MM))

            # 同步分割 pink / orange / blue，并在粉框内找不到蓝块时兜底全局定位（支持放后闭环校验！）
            _, masks, results = analyze_frame(
                frame,
                vision,
                colors=("pink", "orange", "blue"),
                seg_model=self._seg_model,
            )

            regions_out: dict[str, dict[str, float]] = {}
            regions_meta: dict[str, dict[str, Any]] = {}
            scene_cache: dict[str, Any] = {"frame": frame, "camera": cam_obs, "joints_deg": q.tolist()}

            for color_name, region_id in (("pink", "pink_frame"), ("orange", "orange_frame")):
                res = results.get(color_name)
                if res is not None and res.contour is not None:
                    f3d = frame_pose_3d(res.contour, cam_obs, table_z + frame_height / 2.0, outer_mm=frame_outer)
                    scene_cache[f"{color_name}_frame_3d"] = f3d
                    rx, ry = f3d["center_xy_mm"]
                    bbox = _contour_bbox(res.contour)
                    regions_out[region_id] = {
                        "x": round(float(rx) / 1000.0, 4),
                        "y": round(float(ry) / 1000.0, 4),
                        "z": round((table_z + frame_height / 2.0) / 1000.0, 4),
                        "roll": 0.0,
                        "pitch": 0.0,
                        "yaw": round(math.radians(float(f3d.get("angle_deg", 0.0))), 4),
                    }
                    regions_meta[region_id] = {
                        "region_type": "bin",
                        "center": [
                            round(float(rx) / 1000.0, 4),
                            round(float(ry) / 1000.0, 4),
                            round((table_z + frame_height / 2.0) / 1000.0, 4),
                        ],
                        "half_size": [frame_inner / 2000.0, frame_inner / 2000.0, frame_height / 2000.0],
                        "bbox_2d": bbox,
                        "raw_kaola_meta": f3d,
                    }

            objects_out: list[dict[str, Any]] = []
            blue_res = results.get("blue")
            blue_mask = masks.get("blue")
            if blue_res is None or blue_res.contour is None:
                # 兜底：若蓝块已离开粉框（例如已被放入橙框或放至旁边/滑落桌面），在全局排除夹爪区域后重新定位
                _, raw_masks, _ = analyze_frame(frame, vision, colors=("blue",), seg_model=self._seg_model)
                global_blue = raw_masks.get("blue")
                if global_blue is not None:
                    excluded = color_exclusion_mask(global_blue.shape, vision.get("blue"))
                    if excluded is not None:
                        global_blue = global_blue.copy()
                        global_blue[excluded > 0] = 0
                    cand = locate_color(global_blue, "blue", vision)
                    if cand.contour is not None:
                        blue_res = cand
                        blue_mask = global_blue

            if blue_res is not None and blue_res.contour is not None and blue_mask is not None:
                blue_3d = fit_cube_pose_3d(blue_mask, cam_obs, table_z, cube_edge_mm=cube_edge)
                scene_cache["blue_cube_3d"] = blue_3d
                cx, cy = blue_3d["center_xy_mm"]
                cz = float(blue_3d.get("center_xyz_mm", [cx, cy, table_z + cube_edge / 2.0])[2])
                bbox = _contour_bbox(blue_res.contour)
                objects_out.append(
                    {
                        "id": "blue_cube_1",
                        "label": "block",
                        "color": "blue",
                        "fragile": False,
                        "pose": {
                            "x": round(float(cx) / 1000.0, 4),
                            "y": round(float(cy) / 1000.0, 4),
                            "z": round(float(cz) / 1000.0, 4),
                            "roll": 0.0,
                            "pitch": 0.0,
                            "yaw": round(math.radians(float(blue_3d.get("yaw_deg", 0.0))), 4),
                        },
                        "bbox_2d": bbox,
                        "top_bbox_2d": bbox,
                        "state": "free",
                        "confidence": round(float(blue_3d.get("iou", 0.95)), 3),
                        "raw_kaola_meta": blue_3d,
                    }
                )

            self._last_scene = scene_cache
            self._refresh_telemetry_locked(read_health=False)

            return {
                "timestamp": time.time(),
                "camera": "wrist_home",
                "image_size": list(self.cfg["image_size"]),
                "image_jpeg_b64": rgb_b64,
                "arm_joints_deg": list(self._cached_joints_deg),
                "gripper_open_pct": self._cached_gripper_pct,
                "held_object_id": None,
                "objects": objects_out,
                "regions": regions_out,
                "regions_meta": regions_meta,
                "stale": False,
            }

    def execute_pick_place(
        self,
        req: dict[str, Any],
        on_stage: Callable[[str, float], None],
    ) -> dict[str, Any]:
        t0 = time.perf_counter()
        from kaola_arm.follower import cancellation_scope, execute
        from kaola_arm.geometry import validate_path
        from kaola_arm.planning import make_plan

        object_id = str(req.get("object_id") or "")
        target_region = str(req.get("target_region") or "")
        relation = str(req.get("relation") or "in").lower()
        use_hover_feedback = bool(req.get("use_hover_feedback", True))
        single_view = bool(req.get("single_view", self.default_single_view))

        with self._lock:
            if self._state == "estopped":
                return {
                    "success": False,
                    "failure_code": "hardware_fault",
                    "failure_detail": "机械臂处于急停锁定状态",
                    "elapsed_sec": 0.0,
                    "recovered": False,
                    "retryable": False,
                }
            self._state = "executing"
            try:
                on_stage("采集最新观察位 3D 场景", 0.08)
                obs = self.observe(include_rgb=False, ensure_home=True, single_view=single_view)
                scene = self._last_scene or {}

                # 校验待抓物体存在（当前真机已标定 40 mm 蓝块）
                if not any(o["id"] == object_id for o in obs["objects"]):
                    raise ValueError(f"object_not_found: 当前腕部视野中未检测到物体 '{object_id}'")
                cube_3d = scene.get("blue_cube_3d")
                if cube_3d is None:
                    raise ValueError(f"object_not_found: 未能求解物体 '{object_id}' 的 3D 位姿")

                # 解析目标落点（支持 in / near / on 或显式 target_pose）
                target_pose = req.get("target_pose")
                pink_frame_3d = scene.get("pink_frame_3d")
                orange_frame_3d = scene.get("orange_frame_3d")
                region_key = target_region.replace("_frame", "") + "_frame_3d"
                target_frame_3d = scene.get(region_key)
                source_frame_3d = pink_frame_3d if target_region != "pink_frame" else orange_frame_3d

                # 判断蓝块当前是否位于粉色框内（仅在标准“粉框→橙框”路径上启用依赖粉框掩膜的 stage1 悬停精修与复检）
                cube_xy = cube_3d["center_xy_mm"]
                in_pink_frame = (
                    pink_frame_3d is not None
                    and math.hypot(
                        cube_xy[0] - pink_frame_3d["center_xy_mm"][0],
                        cube_xy[1] - pink_frame_3d["center_xy_mm"][1],
                    )
                    <= 65.0
                )

                if target_pose is not None:
                    place_target_3d = {
                        "center_xy_mm": [float(target_pose["x"]) * 1000.0, float(target_pose["y"]) * 1000.0],
                        "size_mm": [DEFAULT_CUBE_EDGE_MM, DEFAULT_CUBE_EDGE_MM],
                        "angle_deg": 0.0,
                    }
                    run_frame_verify = False
                elif target_frame_3d is None:
                    raise ValueError(f"object_not_found: 当前画面中未检测到目标区域 '{target_region}'")
                elif relation == "near":
                    task = self.cfg.get("stage1_task") or {}
                    ws_poly = (self.cfg.get("geometry") or {}).get("workspace_xy_mm") or DEFAULT_WORKSPACE_XY_MM
                    avoid = [
                        tuple(f["center_xy_mm"])
                        for f in (pink_frame_3d, orange_frame_3d)
                        if f is not None and f is not target_frame_3d
                    ]
                    place_target_3d = compute_near_target_frame(
                        target_frame_3d,
                        ws_poly,
                        frame_outer_mm=float(task.get("frame_outer_mm", DEFAULT_FRAME_OUTER_MM)),
                        cube_edge_mm=float(task.get("cube_edge_mm", DEFAULT_CUBE_EDGE_MM)),
                        avoid_centers_mm=avoid,
                    )
                    run_frame_verify = False
                else:
                    place_target_3d = target_frame_3d
                    run_frame_verify = use_hover_feedback and in_pink_frame and target_region == "orange_frame"

                # 碰撞场景必须始终按桌面上真实存在的粉/橙实体框建墙，绝不把 near 空桌面落点当成实体方框
                collision_frames = (
                    (pink_frame_3d, orange_frame_3d)
                    if (pink_frame_3d is not None and orange_frame_3d is not None)
                    else None
                )

                on_stage("规划无碰抓放轨迹（MuJoCo 校验）", 0.22)
                q_obs = np.asarray(scene["joints_deg"], dtype=float)
                steps = make_plan(
                    self.cfg,
                    centers={},
                    image_size=self.cfg["image_size"],
                    bounds=self._bounds,
                    cube_pose_3d=cube_3d,
                    target_frame_3d=place_target_3d,
                    source_frame_3d=source_frame_3d if collision_frames is None else None,
                    collision_frames=collision_frames,
                )
                validate_path(self.cfg, q_obs, steps[0].joints, label="观察位到起点", bounds=self._bounds)

                on_stage("执行 SO-101 物理抓放轨迹", 0.45)
                with cancellation_scope(self._estop_event.is_set):
                    execute(
                        self._robot,
                        steps,
                        self.cfg,
                        centers={},
                        reference=None,
                        cam=self._cam,
                        feedback=run_frame_verify,
                        observation_joints=q_obs,
                        bounds=self._bounds,
                        measured_cube=cube_3d,
                        source_frame=source_frame_3d,
                        target_frame=place_target_3d,
                        seg_model=self._seg_model,
                    )

                on_stage("完成并返回高位观察位", 1.0)
                self._state = "idle"
                self._stage_label = "就绪（高位观察位）"
                self._refresh_telemetry_locked(read_health=True)
                return {
                    "success": True,
                    "failure_code": "none",
                    "failure_detail": "",
                    "elapsed_sec": round(time.perf_counter() - t0, 4),
                    "recovered": False,
                    "retryable": True,
                }
            except Exception as exc:  # noqa: BLE001
                code, retryable, detail = classify_hardware_error(exc)
                self._last_error = detail
                if self._estop_event.is_set():
                    self._state = "estopped"
                elif not retryable:
                    self._state = "fault"
                else:
                    self._state = "idle"
                    if retryable and not self._estop_event.is_set():
                        try:
                            on_stage("异常安全退回高位观察位", 0.95)
                            self.reset(clear_estop=False, go_home=True)
                        except Exception as ret_exc:  # noqa: BLE001
                            _LOGGER.warning("异常后退回观察位失败: %s", ret_exc)
                self._stage_label = f"失败: {code}"
                return {
                    "success": False,
                    "failure_code": code,
                    "failure_detail": detail,
                    "elapsed_sec": round(time.perf_counter() - t0, 4),
                    "recovered": False,
                    "retryable": retryable,
                }

    def close(self) -> None:
        with self._lock:
            try:
                self._robot_cm.__exit__(None, None, None)
            finally:
                self._cam_cm.__exit__(None, None, None)


# ---------------------------------------------------------------------------
# HTTP REST + SSE 服务端封装（KaolaBridgeServer）
# ---------------------------------------------------------------------------


class KaolaBridgeServer:
    """线程化 HTTP/1.1 + SSE 桥接服务端，支持同机 WSL2 与双机局域网联调。"""

    def __init__(
        self,
        backend: MockKaolaBackend | RealKaolaBackend,
        *,
        host: str = "0.0.0.0",
        port: int = 8765,
        token: str = "",
    ) -> None:
        self.backend = backend
        self.host = host
        self.port = int(port)
        self.token = token.strip()
        self.broker = EventBroker()

        self._task_lock = threading.Lock()
        self._tasks: dict[str, SkillTaskRecord] = {}
        self._active_task_id: str | None = None
        self._httpd: ThreadingHTTPServer | None = None
        self._serve_thread: threading.Thread | None = None

    @property
    def address(self) -> tuple[str, int]:
        if self._httpd is None:
            return (self.host, self.port)
        addr = self._httpd.server_address
        return (str(addr[0]), int(addr[1]))

    def _submit_pick_place(self, payload: dict[str, Any]) -> tuple[int, dict[str, Any]]:
        health = self.backend.health(active_task_id=self._active_task_id)
        if health["state"] == "estopped":
            return (
                int(HTTPStatus.LOCKED),
                {"error": "机械臂处于急停锁定状态，请先调用 /session/reset (clear_estop=true)"},
            )

        with self._task_lock:
            if self._active_task_id is not None:
                return (
                    int(HTTPStatus.CONFLICT),
                    {"error": f"已有任务正在执行中: {self._active_task_id}"},
                )
            task_id = f"task_{uuid.uuid4().hex[:10]}"
            record = SkillTaskRecord(task_id=task_id, request=dict(payload), status="queued")
            self._tasks[task_id] = record
            self._active_task_id = task_id

        worker = threading.Thread(
            target=self._run_skill_task,
            args=(record,),
            daemon=True,
            name=f"kaola-skill-{task_id}",
        )
        worker.start()
        return (
            int(HTTPStatus.ACCEPTED),
            {"task_id": task_id, "status": "queued", "created_at": record.created_at},
        )

    def _run_skill_task(self, record: SkillTaskRecord) -> None:
        record.status = "running"
        record.started_at = time.time()
        self.broker.publish("task_started", {"task_id": record.task_id, "request": record.request})

        def _on_stage(stage: str, progress: float) -> None:
            record.stage = stage
            record.progress = progress
            self.broker.publish(
                "task_stage",
                {
                    "task_id": record.task_id,
                    "stage": stage,
                    "progress": round(progress, 3),
                    "timestamp": time.time(),
                },
            )

        result = self.backend.execute_pick_place(record.request, on_stage=_on_stage)
        record.finished_at = time.time()
        record.result = result
        if result.get("success"):
            record.status = "succeeded"
            record.progress = 1.0
        elif "急停" in str(result.get("failure_detail", "")):
            record.status = "canceled"
        else:
            record.status = "failed"

        with self._task_lock:
            if self._active_task_id == record.task_id:
                self._active_task_id = None

        self.broker.publish("task_done", record.to_dict())

    def _build_handler_cls(self) -> type[BaseHTTPRequestHandler]:
        bridge = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def setup(self) -> None:
                super().setup()
                try:
                    self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass

            def log_message(self, format: str, *args: Any) -> None:
                return

            def _check_auth(self) -> bool:
                if not bridge.token:
                    return True
                supplied = (self.headers.get("X-Bridge-Token") or "").strip()
                if supplied != bridge.token:
                    self._send_json(int(HTTPStatus.UNAUTHORIZED), {"error": "无效的 X-Bridge-Token"})
                    return False
                return True

            def _read_json(self) -> dict[str, Any]:
                length = int(self.headers.get("Content-Length") or "0")
                if length <= 0:
                    return {}
                raw = self.rfile.read(length)
                try:
                    data = json.loads(raw.decode("utf-8"))
                except json.JSONDecodeError as exc:
                    raise ValueError(f"请求体不是合法 JSON: {exc}") from exc
                if not isinstance(data, dict):
                    raise TypeError("请求体必须是 JSON 对象")
                return data

            def _send_json(self, status_code: int, body: dict[str, Any]) -> None:
                raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
                self.send_response(status_code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)

            def _send_bytes(self, status_code: int, content_type: str, data: bytes) -> None:
                self.send_response(status_code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self) -> None:
                if not self._check_auth():
                    return
                parsed = urlparse(self.path)
                path = parsed.path.rstrip("/") or "/"
                qs = parse_qs(parsed.query)

                if path == "/health":
                    with bridge._task_lock:
                        active_id = bridge._active_task_id
                    self._send_json(200, bridge.backend.health(active_task_id=active_id))
                    return

                if path == "/frame.jpg":
                    quality = int(qs.get("quality", ["75"])[0])
                    max_w_raw = qs.get("max_width", [None])[0]
                    max_width = int(max_w_raw) if max_w_raw else None
                    jpeg = bridge.backend.get_latest_jpeg(quality=quality, max_width=max_width)
                    if not jpeg:
                        self._send_json(503, {"error": "暂无可用相机帧"})
                        return
                    self._send_bytes(200, "image/jpeg", jpeg)
                    return

                if path == "/stream.mjpeg":
                    fps = max(1.0, min(30.0, float(qs.get("fps", ["15"])[0])))
                    quality = int(qs.get("quality", ["68"])[0])
                    max_w_raw = qs.get("max_width", ["640"])[0]
                    max_width = int(max_w_raw) if max_w_raw and int(max_w_raw) > 0 else None
                    self._handle_mjpeg(fps=fps, quality=quality, max_width=max_width)
                    return

                if path.startswith("/skills/"):
                    task_id = path.split("/", 2)[2]
                    with bridge._task_lock:
                        rec = bridge._tasks.get(task_id)
                    if rec is None:
                        self._send_json(404, {"error": f"任务不存在: {task_id}"})
                        return
                    self._send_json(200, rec.to_dict())
                    return

                if path == "/events":
                    self._handle_sse()
                    return

                self._send_json(404, {"error": f"未知端点: {path}"})

            def do_POST(self) -> None:
                if not self._check_auth():
                    return
                parsed = urlparse(self.path)
                path = parsed.path.rstrip("/") or "/"
                try:
                    payload = self._read_json()
                except (ValueError, TypeError) as exc:
                    self._send_json(400, {"error": str(exc)})
                    return

                try:
                    if path == "/estop":
                        with bridge._task_lock:
                            active_id = bridge._active_task_id
                        resp = bridge.backend.estop(reason=str(payload.get("reason") or "上位机触发急停"))
                        resp["canceled_task_id"] = active_id
                        bridge.broker.publish("estop", resp)
                        self._send_json(200, resp)
                        return

                    if path == "/session/reset":
                        resp = bridge.backend.reset(
                            seed=int(payload.get("seed", 100)),
                            clear_estop=bool(payload.get("clear_estop", False)),
                            go_home=bool(payload.get("go_home", True)),
                            search_if_needed=bool(payload.get("search_if_needed", False)),
                        )
                        bridge.broker.publish("session_reset", {"state": resp["state"], "timestamp": time.time()})
                        self._send_json(200, resp)
                        return

                    if path == "/observe":
                        obs = bridge.backend.observe(
                            include_rgb=bool(payload.get("include_rgb", True)),
                            ensure_home=bool(payload.get("ensure_home", True)),
                            single_view=bool(payload.get("single_view", True)),
                            jpeg_quality=int(payload.get("jpeg_quality", 85)),
                        )
                        self._send_json(200, obs)
                        return

                    if path == "/skills/pick_place":
                        code, resp = bridge._submit_pick_place(payload)
                        self._send_json(code, resp)
                        return

                    if path == "/park":
                        with bridge._task_lock:
                            if bridge._active_task_id is not None:
                                self._send_json(409, {"error": "机械臂正在执行任务，请先等待完成或急停"})
                                return
                        resp = bridge.backend.park(force=bool(payload.get("force", False)))
                        bridge.broker.publish("parked", resp)
                        self._send_json(200, resp)
                        return

                    if path == "/debug/displace" and isinstance(bridge.backend, MockKaolaBackend):
                        updated = bridge.backend.displace_object_for_test(
                            str(payload.get("object_id", "blue_cube_1")),
                            float(payload.get("dx_mm", 0.0)),
                            float(payload.get("dy_mm", 0.0)),
                        )
                        self._send_json(200, {"ok": True, "object": updated})
                        return

                    self._send_json(404, {"error": f"未知端点: {path}"})
                except Exception as exc:  # noqa: BLE001
                    code, retryable, detail = classify_hardware_error(exc)
                    self._send_json(
                        400 if retryable else 500,
                        {"error": detail, "failure_code": code, "retryable": retryable},
                    )

            def _handle_mjpeg(self, *, fps: float, quality: int, max_width: int | None) -> None:
                boundary = "kaolaframe"
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary}")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.send_header("Connection", "close")
                self.end_headers()

                interval = 1.0 / fps
                try:
                    while True:
                        t0 = time.monotonic()
                        jpeg = bridge.backend.get_latest_jpeg(quality=quality, max_width=max_width)
                        if jpeg:
                            header = (
                                f"--{boundary}\r\n"
                                f"Content-Type: image/jpeg\r\n"
                                f"Content-Length: {len(jpeg)}\r\n\r\n"
                            ).encode("ascii")
                            self.wfile.write(header)
                            self.wfile.write(jpeg)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                        sleep_s = interval - (time.monotonic() - t0)
                        if sleep_s > 0.002:
                            time.sleep(sleep_s)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    return

            def _handle_sse(self) -> None:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()

                sub = bridge.broker.subscribe()
                try:
                    # 建立连接后立刻推送一次当前健康快照
                    with bridge._task_lock:
                        active_id = bridge._active_task_id
                    init_payload = json.dumps(
                        bridge.backend.health(active_task_id=active_id),
                        ensure_ascii=False,
                    )
                    self.wfile.write(f"event: telemetry\ndata: {init_payload}\n\n".encode())
                    self.wfile.flush()

                    while True:
                        try:
                            event_name, payload = sub.get(timeout=5.0)
                            data_str = json.dumps(payload, ensure_ascii=False)
                            chunk = f"event: {event_name}\ndata: {data_str}\n\n".encode()
                        except queue.Empty:
                            chunk = b": keepalive\n\n"
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    return
                finally:
                    bridge.broker.unsubscribe(sub)

        return _Handler

    def start(self, *, background: bool = False) -> tuple[str, int]:
        if self._httpd is not None:
            return self.address
        self._httpd = ThreadingHTTPServer((self.host, self.port), self._build_handler_cls())
        self._httpd.daemon_threads = True
        if background:
            self._serve_thread = threading.Thread(
                target=self._httpd.serve_forever,
                kwargs={"poll_interval": 0.2},
                daemon=True,
                name="kaola-bridge-httpd",
            )
            self._serve_thread.start()
            return self.address
        self._httpd.serve_forever(poll_interval=0.2)
        return self.address

    def stop(self, *, wait_for_http: bool = True) -> None:
        """Close the listener and backend. Skip shutdown after a blocking start has exited."""
        if self._httpd is not None:
            if wait_for_http:
                self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._serve_thread is not None:
            self._serve_thread.join(timeout=2.0)
            self._serve_thread = None
        self.backend.close()
