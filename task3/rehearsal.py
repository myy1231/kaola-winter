"""双手对齐启动演练。只读主从臂反馈，独立于运动和训练数据入口。"""

import json
import math
import subprocess
import time
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .controls import controls
from .station import MOTORS, check_start, read_only_arms


@dataclass
class RelativeStart:
    """仅供只读演练。准备期间检查手是否稳住，启动帧才冻结两臂参考值。"""

    anchor: np.ndarray | None = None
    origin: tuple[np.ndarray, np.ndarray] | None = None
    pick_place: bool = False
    gripper_active: bool = False

    def steady(self, gray, tolerance):
        if self.anchor is None:
            self.anchor = gray.copy()
        if np.any(abs(gray - self.anchor) > tolerance):
            self.anchor = None
            return False
        return True

    def project(self, blue, gray):
        if self.origin is None:
            self.origin = blue.copy(), gray.copy()
        blue_start, gray_start = self.origin
        target = blue_start + (gray - gray_start)
        if self.pick_place:
            # 只在首次张开越过虚拟起点开度后接管，闭爪时不再叠加初始差。
            if gray[-1] >= blue_start[-1]:
                self.gripper_active = True
            target[-1] = gray[-1] if self.gripper_active else blue_start[-1]
        return target


def pick_place_start(blue, tolerance):
    """分开计算虚拟起点和灰臂握姿范围，保留真实反馈。"""
    virtual = blue.copy()
    virtual[3] = 55.0
    guide = virtual.copy()
    guide[3] = 65.0
    band = np.array([20.0, 20.0, 20.0, 10.0, 20.0, min(blue[-1], tolerance[-1]) / 2])
    guide[-1] -= band[-1]
    return virtual, guide, band


@dataclass
class Rehearsal:
    phase: str = "idle"
    since: float | None = None
    previous: float | None = None
    countdown: int = 0

    def update(self, now, key, aligned, max_gap):
        """先处理取消和采样中断，再按单调时钟计时。模拟开始后不再要求起点对齐。"""
        gap = self.previous is not None and not 0 < now - self.previous <= max_gap
        self.previous = now
        self.countdown = 0
        if key == "q":
            return "quit"
        if key == "r":
            if self.phase == "running":
                return "failed"
            self.phase, self.since = "idle", None
        if self.phase == "running":
            if gap:
                return "interrupted"
            return "success" if key == "save" else None
        if gap:
            self.phase, self.since = "idle", None
            return
        if self.phase == "idle":
            if key != "start":
                return
            self.phase = "align"
        if not aligned:
            self.phase, self.since = "align", None
            return
        if self.since is None:
            self.since = now
        elapsed = now - self.since
        if elapsed < 1:
            self.phase = "hold"
        elif elapsed < 4:
            self.phase = "countdown"
            self.countdown = math.ceil(4 - elapsed)
        else:
            self.phase = "running"


@contextmanager
def tones(window):
    """WSLg 下让 Windows 异步播放短音，无法启动时退回 Tk 响铃。"""
    exe = Path("/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe")
    command = "while ($null -ne ($n = [Console]::ReadLine())) { [Console]::Beep([int]$n, 100) }"
    try:
        process = subprocess.Popen(
            [str(exe), "-NoProfile", "-NonInteractive", "-Command", command], stdin=subprocess.PIPE
        )
    except OSError:
        yield lambda hz: window.bell()
        return

    def beep(hz):
        try:
            process.stdin.write(f"{hz}\n".encode())
            process.stdin.flush()
        except OSError:
            window.bell()

    with process:
        try:
            yield beep
        finally:
            process.stdin.close()


def render(ui, gate, blue, gray, tolerance, reason, fonts, relative, target, pick_place=False):
    from PIL import Image, ImageDraw, ImageTk

    im = Image.new("RGB", (840, 568), "#101D30")
    draw = ImageDraw.Draw(im)
    green, amber, light = "#60E2B4", "#FFCA72", "#A7C7ED"

    def text(x, y, value, color="white", size=23, anchor="lm"):
        draw.text((x, y), value, font=fonts[size], fill=color, anchor=anchor)

    running = gate.phase == "running"
    title = {
        "idle": "按空格预备",
        "align": "请大致展开灰臂" if relative else "已预备，请对齐",
        "hold": "已到位，稳住双手" if relative else "保持对齐 1 秒",
        "countdown": f"模拟启动倒计时   {gate.countdown}",
        "running": "模拟已启动",
    }[gate.phase]
    text(25, 38, ("相对起点" if relative else "只读演练") + "  /  蓝臂不跟随", size=28)
    text(812, 38, title, green if running else amber, 30, "rm")
    for x, label in zip(
        [25, 220, 375, 570],
        [
            "关节",
            "灰臂当前",
            "握姿参考" if pick_place else "蓝臂实测",
            "模拟目标" if running else "灰臂怎么调",
        ],
    ):
        text(x, 96, label, light)
    for i, name in enumerate(["底座旋转", "肩关节", "肘关节", "腕部俯仰", "腕部旋转", "夹爪开度"]):
        y = 151 + i * 57
        diff = blue[i] - gray[i]
        ok = not reason if running else abs(diff) <= tolerance[i]
        unit = "°" if i < 5 else ""
        hint = ("张开" if diff > 0 else "合拢") if i == 5 else ("增大" if diff > 0 else "减小")
        draw.rounded_rectangle((15, y - 25, 825, y + 25), 9, fill="#123B3C" if ok else "#1C2E48")
        text(27, y, name)
        text(326, y, f"{gray[i]:.1f}{unit}", anchor="rm")
        text(482, y, f"{blue[i]:.1f}{unit}", light, anchor="rm")
        if running:
            feedback = f"{target[i]:.2f}{unit}"
        elif ok:
            feedback = "不用调" if relative else f"已对齐  {diff:+.2f}{unit}"
        else:
            feedback = f"{hint}至约 {blue[i]:.0f}{unit}" if relative else f"{hint}  {abs(diff):.2f}{unit}"
        text(570, y, feedback, green if ok else amber)
    if running:
        action = (
            "先张开 → 接近下探 → 闭爪 → 提起横移 → 下放张开 → 撤离"
            if pick_place
            else "可单手模拟操作。只保存演练日志，不录制训练数据。"
        )
        text(24, 499, reason or action, amber if reason else green)
        text(24, 541, "Enter 完成    R 标记失败    Q / Esc 退出", light)
    else:
        text(
            24,
            499,
            reason or "全绿后稳住双手 1 秒，再倒数 3 秒。偏离后重新计时。",
            amber if reason else "white",
        )
        text(24, 541, "空格预备    R 取消预备    Q / Esc 退出", light)
    ui.image = ImageTk.PhotoImage(im)
    ui.label.configure(image=ui.image)


def check_rehearsal_health(leader, follower):
    """每项一次同步读六轴，避免逐台读取阻塞位置采样。"""
    from kaola_arm.follower import MAX_ARM_LOAD, MAX_SERVO_TEMP_C, load_magnitude
    from kaola_arm.planning import JOINTS

    for arm, expected, name in ((leader, 0, "主臂"), (follower, 1, "从臂")):
        torque = arm.bus.sync_read("Torque_Enable", normalize=False)
        if any(torque.get(m) != expected for m in MOTORS):
            raise RuntimeError(f"{name}力矩状态异常，请先检查")
    status = follower.bus.sync_read("Status", normalize=False)
    temperature = follower.bus.sync_read("Present_Temperature", normalize=False)
    load = follower.bus.sync_read("Present_Load", normalize=False)
    for m in MOTORS:
        if status[m] != 0 or temperature[m] >= MAX_SERVO_TEMP_C:
            raise RuntimeError(f"{m} 状态 {status[m]}，温度 {temperature[m]}°C，结束演练")
        if m in JOINTS and load_magnitude(load[m]) >= MAX_ARM_LOAD:
            raise RuntimeError(f"{m} 负载过高 {load[m]}，结束演练")


def rehearse(cfg, root, *, relative=False, pick_place=False):
    from PIL import ImageFont

    from kaola_arm.follower import checked_pose, motor_snapshot
    from kaola_arm.geometry import joint_bounds, load_camera, validate_path

    station = cfg["station"]
    load_camera(station, cfg["safety_file"])
    tolerance = np.array(cfg["start_tolerance"])
    # 20° 只用于寻找舒适握姿，不能传给正式运动的 check_start。
    relative = relative or pick_place
    band = np.array([20.0] * 5 + [tolerance[-1]]) if relative else tolerance
    reference = RelativeStart(pick_place=pick_place) if relative else None
    previous_target = None
    font = Path("/mnt/c/Windows/Fonts/msyh.ttc")
    fonts = {n: ImageFont.truetype(str(font), n) for n in (23, 28, 30)}
    path = root / "checks" / f"rehearsal-{time.time_ns()}.jsonl"
    path.parent.mkdir(exist_ok=True, parents=True)
    gate = Rehearsal()
    period = 1 / cfg["fps"]
    health_at = 0
    print("只读演练日志", path, flush=True)
    with read_only_arms(cfg) as arms, controls(False) as ui, path.open("x", buffering=1) as log:
        if not ui.window:
            raise RuntimeError("只读演练需要 WSLg 窗口")
        ui.window.title("Task 3  |  Read-only rehearsal")
        leader, _ = arms["leader"]
        follower, hardware = arms["follower"]
        bounds = joint_bounds(station, hardware)
        start = time.monotonic()
        with tones(ui.window) as beep:
            while True:
                before = time.monotonic()
                if before >= health_at:
                    check_rehearsal_health(leader, follower)
                    health_at = before + 4
                blue, _ = motor_snapshot(follower)
                checked_pose(blue, bounds, "从臂")
                gray, ticks = motor_snapshot(leader, check_raw=False)
                outside = [
                    m
                    for m in MOTORS
                    if not leader.calibration[m].range_min <= ticks[m] <= leader.calibration[m].range_max
                ]
                reason = "主臂超出标定行程，请离开端点" if outside else ""
                virtual = guide = blue
                if pick_place:
                    virtual, guide, band = pick_place_start(blue, tolerance)
                aligned = not outside and np.all(abs(guide - gray) <= band)
                if aligned and gate.phase != "running":
                    try:
                        candidate = virtual if relative else gray
                        checked_pose(candidate, bounds, "模拟起点")
                        validate_path(station, blue[:5], candidate[:5], bounds=bounds)
                    except ValueError as exc:
                        reason = str(exc)
                        aligned = False
                key = ui.poll()
                now = time.monotonic()
                previous = gate.phase, gate.countdown
                if reference and gate.phase != "running":
                    if not aligned or gate.phase == "idle":
                        reference.anchor = None
                    armed = gate.phase != "idle" or key == "start"
                    if armed and aligned and not reference.steady(gray, tolerance):
                        aligned = False
                        reason = "已在范围内，请稳住双手，无需再对准数字"
                result = gate.update(now, key, aligned, max(0.2, period * 2))
                target = None
                if gate.phase == "running":
                    target = reference.project(virtual, gray) if reference else gray
                    last = virtual if previous_target is None else previous_target
                    try:
                        if previous_target is None:
                            check_start(virtual, target, cfg)
                        checked_pose(target, bounds, "模拟目标")
                        validate_path(station, last[:5], target[:5], bounds=bounds)
                    except ValueError as exc:
                        reason = reason or str(exc)
                    if not reason:
                        previous_target = target
                if now - start >= 600:
                    result = "timeout"
                row = {
                    "seconds": now - start,
                    "phase": gate.phase,
                    "countdown": gate.countdown,
                    "key": key,
                    "result": result,
                    "blue": blue.tolist(),
                    "gray": gray.tolist(),
                    "relative": relative,
                    "pick_place": pick_place,
                    "gripper_active": reference.gripper_active if pick_place else None,
                    "gray_ticks": ticks,
                    "outside": outside,
                    "target": None if target is None else target.tolist(),
                    "reason": reason,
                }
                log.write(json.dumps(row, ensure_ascii=False) + "\n")
                if result:
                    print("演练结束", result, flush=True)
                    return
                if (gate.phase, gate.countdown) != previous:
                    print(round(now - start, 2), gate.phase, gate.countdown, flush=True)
                    if gate.countdown or gate.phase == "running":
                        beep(1040 if gate.phase == "running" else 660)
                    elif previous[0] == "countdown":
                        beep(330)
                render(ui, gate, guide, gray, band, reason, fonts, relative, target, pick_place)
                time.sleep(max(0, before + period - time.monotonic()))
