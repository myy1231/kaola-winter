"""KAOLA SO-101 桥接服务端单元测试（零硬件依赖，可在 Windows/WSL2 直接运行）。"""

from __future__ import annotations

import base64
import json
import math
import time
from urllib import error as urlerror
from urllib import request as urlrequest

import pytest
from kaola_arm.bridge import (
    DEFAULT_WORKSPACE_XY_MM,
    PROTOCOL_VERSION,
    KaolaBridgeServer,
    MockKaolaBackend,
    classify_hardware_error,
    compute_near_target_frame,
    point_in_polygon,
)


def _http_json(url: str, method: str = "GET", payload: dict | None = None, headers: dict | None = None):
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    req_headers = {"Content-Type": "application/json"}
    if headers:
        req_headers.update(headers)
    req = urlrequest.Request(url, data=data, headers=req_headers, method=method)
    try:
        with urlrequest.urlopen(req, timeout=5.0) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urlerror.HTTPError as err:
        return err.code, json.loads(err.read().decode("utf-8"))


def _http_bytes(url: str, headers: dict | None = None):
    req = urlrequest.Request(url, headers=headers or {}, method="GET")
    with urlrequest.urlopen(req, timeout=5.0) as resp:
        return resp.status, resp.headers.get("Content-Type", ""), resp.read()


def test_compute_near_target_frame_stays_in_workspace_and_avoids_source():
    orange = {"center_xy_mm": [275.0, 95.0], "size_mm": [120.0, 120.0], "angle_deg": 5.0}
    pink = {"center_xy_mm": [265.0, -95.0], "size_mm": [120.0, 120.0], "angle_deg": 0.0}
    near = compute_near_target_frame(
        orange,
        DEFAULT_WORKSPACE_XY_MM,
        avoid_centers_mm=[tuple(pink["center_xy_mm"])],
    )
    nx, ny = near["center_xy_mm"]
    assert point_in_polygon((nx, ny), DEFAULT_WORKSPACE_XY_MM)
    dist_to_orange = math.hypot(nx - 275.0, ny - 95.0)
    assert 95.0 <= dist_to_orange <= 120.0
    dist_to_pink = math.hypot(nx - 265.0, ny + 95.0)
    assert dist_to_pink >= 110.0


def test_classify_hardware_error_mapping():
    assert classify_hardware_error(RuntimeError("shoulder_lift 温度过高（56°C ≥ 55°C）"))[:2] == (
        "hardware_fault",
        False,
    )
    assert classify_hardware_error(RuntimeError("肘关节负载过高（600 ≥ 550）"))[:2] == (
        "hardware_fault",
        False,
    )
    assert classify_hardware_error(RuntimeError("闭爪夹紧蓝块 持物开度异常"))[:2] == (
        "grasp_slip",
        True,
    )
    assert classify_hardware_error(ValueError("悬停精修偏差过大（32.1 mm > 25.0 mm）"))[:2] == (
        "target_displaced",
        True,
    )
    assert classify_hardware_error(ValueError("blue 定位失败，not found"))[:2] == (
        "object_not_found",
        True,
    )
    assert classify_hardware_error(ValueError("悬停精修时未能同时识别粉色框与框内蓝块"))[:2] == (
        "object_not_found",
        True,
    )
    assert classify_hardware_error(ValueError("当前蓝块无可达且有净空的抓放轨迹"))[:2] == (
        "ik_unreachable",
        True,
    )


@pytest.fixture()
def running_bridge():
    backend = MockKaolaBackend(step_delay_sec=0.03)
    server = KaolaBridgeServer(backend, host="127.0.0.1", port=0, token="secret123")
    host, port = server.start(background=True)
    base_url = f"http://{host}:{port}"
    try:
        yield base_url, {"X-Bridge-Token": "secret123"}
    finally:
        server.stop()


def _wait_task(base_url: str, task_id: str, headers: dict, timeout_sec: float = 5.0) -> dict:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        code, data = _http_json(f"{base_url}/skills/{task_id}", headers=headers)
        assert code == 200
        if data["status"] in ("succeeded", "failed", "canceled"):
            return data
        time.sleep(0.02)
    raise AssertionError(f"任务 {task_id} 等待超时")


def test_auth_and_health_and_observe(running_bridge):
    base_url, headers = running_bridge

    # 未携带 token 应返回 401
    code, _ = _http_json(f"{base_url}/health")
    assert code == 401

    code, health = _http_json(f"{base_url}/health", headers=headers)
    assert code == 200
    assert health["protocol_version"] == PROTOCOL_VERSION
    assert health["mode"] == "mock"
    assert health["state"] == "idle"

    code, obs = _http_json(f"{base_url}/observe", method="POST", payload={"include_rgb": True}, headers=headers)
    assert code == 200
    assert len(obs["objects"]) == 1
    assert obs["objects"][0]["id"] == "blue_cube_1"
    assert "pink_frame" in obs["regions"]
    assert "orange_frame" in obs["regions"]
    # 单位必须已转为米
    assert 0.10 <= obs["objects"][0]["pose"]["x"] <= 0.45
    assert obs["image_jpeg_b64"]
    raw_jpeg = base64.b64decode(obs["image_jpeg_b64"])
    assert raw_jpeg[:2] == b"\xff\xd8"

    status, ctype, frame_bytes = _http_bytes(f"{base_url}/frame.jpg", headers=headers)
    assert status == 200
    assert "image/jpeg" in ctype
    assert frame_bytes[:2] == b"\xff\xd8"


def test_pick_place_in_and_near_and_slip_recovery(running_bridge):
    base_url, headers = running_bridge

    # 1. 正常放入橙色框
    code, accepted = _http_json(
        f"{base_url}/skills/pick_place",
        method="POST",
        payload={"object_id": "blue_cube_1", "target_region": "orange_frame", "relation": "in"},
        headers=headers,
    )
    assert code == 202
    done = _wait_task(base_url, accepted["task_id"], headers)
    assert done["status"] == "succeeded"
    assert done["result"]["success"] is True

    _, obs = _http_json(f"{base_url}/observe", method="POST", payload={"include_rgb": False}, headers=headers)
    obj_pose = obs["objects"][0]["pose"]
    orange_pose = obs["regions"]["orange_frame"]
    assert math.hypot(obj_pose["x"] - orange_pose["x"], obj_pose["y"] - orange_pose["y"]) < 0.02

    # 2. relation='near' 放到粉色框旁边
    code, accepted2 = _http_json(
        f"{base_url}/skills/pick_place",
        method="POST",
        payload={"object_id": "blue_cube_1", "target_region": "pink_frame", "relation": "near"},
        headers=headers,
    )
    assert code == 202
    done2 = _wait_task(base_url, accepted2["task_id"], headers)
    assert done2["status"] == "succeeded"

    _, obs2 = _http_json(f"{base_url}/observe", method="POST", payload={"include_rgb": False}, headers=headers)
    obj_pose2 = obs2["objects"][0]["pose"]
    pink_pose = obs2["regions"]["pink_frame"]
    dist_m = math.hypot(obj_pose2["x"] - pink_pose["x"], obj_pose2["y"] - pink_pose["y"])
    assert 0.08 <= dist_m <= 0.14

    # 3. 模拟半空滑落（grasp_slip, retryable=True）
    code, accepted3 = _http_json(
        f"{base_url}/skills/pick_place",
        method="POST",
        payload={
            "object_id": "blue_cube_1",
            "target_region": "orange_frame",
            "relation": "in",
            "inject_slip_drop": True,
        },
        headers=headers,
    )
    assert code == 202
    done3 = _wait_task(base_url, accepted3["task_id"], headers)
    assert done3["status"] == "failed"
    assert done3["result"]["failure_code"] == "grasp_slip"
    assert done3["result"]["retryable"] is True


def test_estop_locks_and_requires_explicit_clear(running_bridge):
    base_url, headers = running_bridge

    # 触发急停
    code, estop_resp = _http_json(
        f"{base_url}/estop",
        method="POST",
        payload={"reason": "测试紧急停止"},
        headers=headers,
    )
    assert code == 200
    assert estop_resp["state"] == "estopped"

    # 急停锁定下禁止提交新动作（423 Locked）
    code, _ = _http_json(
        f"{base_url}/skills/pick_place",
        method="POST",
        payload={"object_id": "blue_cube_1", "target_region": "orange_frame", "relation": "in"},
        headers=headers,
    )
    assert code == 423

    # 未传 clear_estop=True 的 reset 必须拒绝
    code, _ = _http_json(f"{base_url}/session/reset", method="POST", payload={}, headers=headers)
    assert code >= 400

    # 显式 clear_estop=True 后恢复就绪
    code, reset_resp = _http_json(
        f"{base_url}/session/reset",
        method="POST",
        payload={"clear_estop": True, "seed": 101},
        headers=headers,
    )
    assert code == 200
    assert reset_resp["state"] == "idle"


def test_sse_event_stream_receives_telemetry_and_task_stage(running_bridge):
    base_url, headers = running_bridge
    req = urlrequest.Request(f"{base_url}/events", headers=headers, method="GET")
    with urlrequest.urlopen(req, timeout=5.0) as resp:
        assert resp.status == 200
        assert "text/event-stream" in resp.headers.get("Content-Type", "")
        first_event = resp.readline().decode("utf-8").strip()
        first_data = resp.readline().decode("utf-8").strip()
        assert first_event == "event: telemetry"
        assert first_data.startswith("data: ")
        payload = json.loads(first_data[len("data: ") :])
        assert payload["mode"] == "mock"


def test_mjpeg_stream_pushes_resized_frames(running_bridge):
    base_url, headers = running_bridge
    req = urlrequest.Request(
        f"{base_url}/stream.mjpeg?fps=20&max_width=320&quality=65",
        headers=headers,
        method="GET",
    )
    frames_read = 0
    with urlrequest.urlopen(req, timeout=5.0) as resp:
        assert resp.status == 200
        assert "multipart/x-mixed-replace" in resp.headers.get("Content-Type", "")
        while frames_read < 2:
            line = resp.readline()
            assert line
            if not line.startswith(b"--"):
                continue
            content_len = None
            while True:
                hdr = resp.readline().strip()
                if not hdr:
                    break
                if hdr.lower().startswith(b"content-length:"):
                    content_len = int(hdr.split(b":", 1)[1].strip())
            assert content_len and content_len > 100
            jpg = resp.read(content_len)
            assert jpg[:2] == b"\xff\xd8"
            frames_read += 1
    assert frames_read == 2
