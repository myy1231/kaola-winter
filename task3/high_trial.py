"""本工位高位空载试验。仅接管已上力矩的底座和夹爪，退出保持最后一个受限目标。"""

import argparse
import json
import time
from contextlib import contextmanager
from pathlib import Path
from threading import Thread

import cv2
import numpy as np

from .cameras import Gemini, PairBuffer
from .controls import controls
from .rehearsal import Rehearsal, RelativeStart, check_rehearsal_health, tones
from .station import HERE, MOTORS, calibrated_buses, settings

# isort: split
from kaola_arm.follower import (
    _check_raw_limits,
    _decode_ticks,
    check_home,
    checked_pose,
    motor_snapshot,
)
from kaola_arm.geometry import joint_bounds, load_camera, validate_path

PAN, GRIP = MOTORS[0], MOTORS[-1]
DURATION = 20
PERIOD = 1 / 15


def check_station(cfg):
    s = cfg["station"]
    if (
        s.get("simulation_only")
        or s["robot_id"] != "so101_follower"
        or cfg["leader_id"] != "so101_leader_5B90103214"
    ):
        raise ValueError("仅适用已核对的主从臂")
    for port, expected in (
        (s["port"], "5B90100526"),
        (cfg["leader_port"], "5B90103214"),
    ):
        tty = Path(port).resolve(strict=True).name
        if (
            Path("/sys/class/tty") / tty / "device/../serial"
        ).read_text().strip() != expected:
            raise ValueError("串口识别错误")
    load_camera(s, cfg["safety_file"])


def next_ticks(origin, last, actual, delta, span):
    """只生成两轴的整数指令。相对上一目标限速，相对反馈限制滞后。"""
    if not np.isfinite(delta).all() or abs(delta[0]) > 20:
        raise ValueError("灰臂移动过大")
    # 底座半速映射，夹爪从接管开度向外最多张开约 30，回程不越过起点。
    goal = {
        PAN: origin[PAN] + round(np.clip(delta[0] * 0.5 * 4095 / 360, -68, 68)),
        GRIP: origin[GRIP] + round(np.clip(delta[-1], 0, 30) * span / 100),
    }
    for name, step, lag in ((PAN, 4, 16), (GRIP, 18, 60)):
        if abs(actual[name] - last[name]) > lag:
            raise RuntimeError(f"{name} 跟随滞后")
        low = max(last[name] - step, actual[name] - lag)
        high = min(last[name] + step, actual[name] + lag)
        goal[name] = int(np.clip(goal[name], low, high))
    return goal


def preflight(leader, follower, s, bounds):
    check_rehearsal_health(leader, follower)
    bus = follower.bus
    modes = bus.sync_read("Operating_Mode", normalize=False)
    limits = bus.sync_read("Torque_Limit", normalize=False)
    if any(modes[m] != 0 for m in MOTORS) or not 0 < limits[GRIP] <= 220:
        raise RuntimeError("位置模式或夹爪力矩限制异常")
    if any(a != 45 for a in bus.sync_read("Acceleration", normalize=False).values()):
        raise RuntimeError("加速度与抬升后设置不一致")
    cal = bus.calibration[GRIP]
    if (cal.range_min, cal.range_max) != (1461, 2977):
        raise RuntimeError("请重新核对从臂夹爪行程")
    origin = bus.sync_read("Goal_Position", normalize=False)
    _check_raw_limits(bus, origin)
    goal = _decode_ticks(bus, origin)
    blue, ticks = motor_snapshot(follower)
    for pose in (goal, blue):
        check_home(pose, s["home_deg"], bounds)
        if not 4 <= pose[-1] <= 7:
            raise ValueError("从臂起始开度应为 4～7")
    next_ticks(origin, origin, ticks, np.zeros(6), cal.range_max - cal.range_min)
    for offset in (-6, 6):
        end = goal[:5].copy()
        end[0] += offset
        validate_path(s, blue[:5], end, bounds=bounds)
    return origin, blue, cal.range_max - cal.range_min


@contextmanager
def camera(cfg, path):
    buf = PairBuffer(cfg)
    with Gemini(cfg).stream() as cam:
        (path / "camera.json").write_text(json.dumps(cam.meta))
        thread = Thread(target=buf.capture, args=(0, cam.read))
        thread.start()
        try:
            with buf.cv:
                if not buf.cv.wait_for(lambda: buf.queues[0] or buf.error, timeout=3):
                    raise RuntimeError("Gemini 启动超时")
            yield buf
        finally:
            buf.closed = True
            thread.join()


def show(ui, frame, font, title, hint, gray, blue):
    from PIL import Image, ImageDraw, ImageTk

    im = Image.new("RGB", (848, 495), "#101D30")
    im.paste(Image.fromarray(cv2.resize(frame, (544, 340))[:, :, ::-1]), (152, 0))
    pen = ImageDraw.Draw(im)
    for i, (line, color) in enumerate(
        [
            (title, "#FFCA72"),
            (hint, "white"),
            (
                f"底座  灰 {gray[0]:.1f}°   蓝 {blue[0]:.1f}°       开度  灰 {gray[-1]:.1f}   蓝 {blue[-1]:.1f}",
                "#65DEBC",
            ),
            ("Enter 完成    Q / Esc 停止    离开窗口停止    现场急停优先", "#A7C7ED"),
        ]
    ):
        pen.text((24, 342 + i * 37), line, font=font, fill=color)
    ui.image = ImageTk.PhotoImage(im)
    ui.label.configure(image=ui.image)


def run(cfg, path):
    from PIL import ImageFont

    check_station(cfg)
    s = cfg["station"]
    font = ImageFont.truetype("/mnt/c/Windows/Fonts/msyh.ttc", 23)
    gate, ref = Rehearsal(), RelativeStart()
    with (
        (path / "frames.jsonl").open("x", buffering=1) as log,
        camera(cfg, path) as buf,
        calibrated_buses(cfg) as arms,
        controls(False) as ui,
        tones(ui.window) as beep,
    ):
        if ui.window is None:
            raise RuntimeError("需要 WSLg 窗口")
        ui.terminal = False
        ui.window.title("Task 3 | LIVE • PAN + GRIP")
        ui.window.bind(
            "<FocusOut>", lambda event: ui.keys.append("q") if confirmed else None
        )
        leader, _ = arms["leader"]
        follower, hw = arms["follower"]
        bounds = joint_bounds(s, hw)
        origin, start, span = preflight(leader, follower, s, bounds)
        last = origin.copy()
        confirmed = False
        begin = time.monotonic()
        health_at = display_at = snapshot_at = 0
        started = None
        print("READY", path, origin, flush=True)
        while True:
            before = time.monotonic()
            if before >= health_at:
                check_rehearsal_health(leader, follower)
                health_at = before + 0.45
            if follower.bus.sync_read("Goal_Position", normalize=False) != last:
                raise RuntimeError("从臂目标回读不符")
            blue, actual = motor_snapshot(follower)
            checked_pose(blue, bounds, "蓝臂反馈")
            if np.max(abs(blue[1:5] - start[1:5])) > 1 or abs(blue[0] - start[0]) > 8:
                raise RuntimeError("超出高位试验范围")
            gray, raw = motor_snapshot(leader, check_raw=False)
            outside = [
                m
                for m in MOTORS
                if not leader.calibration[m].range_min
                <= raw[m]
                <= leader.calibration[m].range_max
            ]
            key = ui.poll()
            now = time.monotonic()
            if key == "q" or key == "r" or key == "save" or now - begin >= 180:
                return key or "timeout"
            if confirmed and ui.window.focus_displayof() is None:
                return "focus lost"
            if key == "connect" and ui.window.focus_displayof() is not None:
                confirmed = True
            if buf.error:
                raise RuntimeError("相机中断") from buf.error
            frame, _, info = buf.queues[0][-1]
            previous = gate.phase, gate.countdown
            if not confirmed:
                key = None
            aligned = (
                not outside and max(abs(blue[:5] - gray[:5])) <= 20 and gray[-1] <= 12
            )
            if gate.phase != "running":
                if not aligned or gate.phase == "idle":
                    ref.anchor = None
                if aligned and (gate.phase != "idle" or key == "start"):
                    aligned = ref.steady(gray, [3, 3, 3, 3, 3, 5])
            result = gate.update(now, key, aligned, 0.2)
            if result:
                return result
            title = "实机空载  ·  人员离开蓝臂，急停就绪后按 C 确认"
            hint = "仅跟随底座和夹爪，肩、肘和手腕保持高位。"
            if confirmed:
                title = (
                    "按空格预备，再双手展开灰臂"
                    if gate.phase == "idle"
                    else "已预备，请大致展开灰臂"
                )
                names = ["底座", "肩", "肘", "腕俯仰", "腕旋转"]
                adjust = [
                    f"{names[i]}{'增大' if d > 0 else '减小'}"
                    for i, d in enumerate(blue[:5] - gray[:5])
                    if abs(d) > 20
                ]
                if gray[-1] > 12:
                    adjust.append("轻合夹爪至 12 以下")
                hint = "  ".join(adjust) or (
                    "请离开关节端点" if outside else "扶稳灰臂，等待倒计时"
                )
            if gate.phase in ("hold", "countdown"):
                title = f"即将真实跟随   {gate.countdown or '请稳住双手'}"
            if gate.phase == "running":
                if outside or max(abs(gray[1:5] - start[1:5])) > 35:
                    raise ValueError(f"灰臂偏离或越界 {outside}")
                if started is None:
                    if np.max(abs(blue - start)) > 0.5:
                        raise RuntimeError("起点漂移")
                    started = now
                    ref.origin = blue.copy(), gray.copy()
                if now - started >= DURATION:
                    return "time limit"
                delta = gray - ref.origin[1]
                goal = next_ticks(origin, last, actual, delta, span)
                candidate = {**last, **goal}
                _check_raw_limits(follower.bus, candidate)
                target = checked_pose(
                    _decode_ticks(follower.bus, candidate), bounds, "两轴目标"
                )
                validate_path(s, blue[:5], target[:5], bounds=bounds)
                title = f"蓝臂正在跟随   剩余 {DURATION - (now - started):.1f} 秒"
                hint = "慢慢张开，再轻合，底座小幅左右转回。结束前不要放下灰臂。"
                if ui.poll() is not None or ui.window.focus_displayof() is None:
                    return "stopped"
                stamp = time.monotonic()
                if stamp - before > 0.15 or stamp - info["front_s"] > 0.15:
                    raise RuntimeError("相机或关节反馈过期")
                if candidate != last:
                    follower.bus.sync_write("Goal_Position", goal, normalize=False)
                    last = candidate
            elif now - info["front_s"] > 0.15:
                raise RuntimeError("相机画面过期")
            row = dict(
                t=now,
                phase=gate.phase,
                key=key,
                gray=gray.tolist(),
                blue=blue.tolist(),
                actual=actual,
                goal=last,
                raw=raw,
                **info,
            )
            log.write(json.dumps(row) + "\n")
            if previous != (gate.phase, gate.countdown):
                print(round(now - begin, 2), title, flush=True)
                if gate.countdown or gate.phase == "running":
                    beep(1040 if gate.phase == "running" else 660)
            if now >= snapshot_at:
                if not cv2.imwrite(str(path / f"{info['front_id']}.jpg"), frame):
                    raise OSError("相机记录失败")
                snapshot_at = now + (0.15 if started else 2)
            if now >= display_at or previous != (gate.phase, gate.countdown):
                show(ui, frame, font, title, hint, gray, blue)
                display_at = now + 0.095
            time.sleep(max(0, before + PERIOD - time.monotonic()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", required=True)
    parser.parse_args()
    path = HERE / "runs" / "pilot" / "checks" / f"high-{time.time_ns()}"
    path.mkdir(parents=True)
    print("日志", path, flush=True)
    try:
        print("结束", run(settings(), path), flush=True)
    finally:
        print("已停止下发，未切换力矩，请现场核实从臂。", flush=True)
