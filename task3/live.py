"""现场流程。采集线程持续读相机，只有显式实机模式和操作者启动后才发送目标。"""

import time
from contextlib import nullcontext

import numpy as np

from .cameras import check_timing, streams
from .controls import controls
from .episodes import Recorder, episode, write_json
from .station import (
    arms,
    check_ports,
    check_start,
    hold,
    read_leader,
    read_state,
    send,
    vector,
)


def paced_pair(pair_buffer, start):
    # 严重落后时丢弃积压的相机帧，不通过突发补发命令追赶。
    time.sleep(max(0, start - time.monotonic()))
    return pair_buffer.get()


def report(root, name, data):
    path = root / "checks" / f"{name}-{time.time_ns()}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    write_json(path, data)
    print(f"\n报告 {path}")


def probe(args, cfg):
    """仅开相机，按录制频率测主机接收时间差。图像不落盘。"""
    samples = []
    result = {"profile": cfg["front_profile"], "target_hz": cfg["fps"], "samples": samples}
    try:
        _probe(args, cfg, result)
    finally:
        result["completed"] = len(samples) == args.seconds * cfg["fps"]
        if samples:
            times = np.array([s["pair_s"] for s in samples])
            skew = [abs(s["front_s"] - s["wrist_s"]) * 1000 for s in samples]
            result["quality"] = {
                "frames": len(samples),
                "skew_ms_p50_p95": np.percentile(skew, [50, 95]).tolist(),
                "measured_hz": (len(samples) - 1) / float(times[-1] - times[0]) if len(samples) > 1 else None,
                "max_interval_ms": float(np.diff(times).max(initial=0) * 1000),
            }
            print("\n", result["quality"])
        report(args.root, "cameras", result)


def _probe(args, cfg, result):
    samples = result["samples"]
    with streams(cfg) as (buffer, camera), controls(args.no_preview) as ui:
        result["camera"] = camera
        period = 1 / cfg["fps"]
        next_frame = time.monotonic()
        for _ in range(args.seconds * cfg["fps"]):
            pair = paced_pair(buffer, next_frame)
            now = time.monotonic()
            next_frame = max(next_frame + period, now)
            samples.append({**pair[3], "pair_s": now})
            ui.show(pair, f"仅预览 {len(samples)} 帧 | Q 退出")
            if ui.poll() == "q":
                break


def replay_data(path, cfg):
    meta, rows = episode(path)
    if meta["kind"] != "demo" or meta["outcome"] != "success":
        raise ValueError("只回放成功的主臂示教")
    if meta["robot_id"] != cfg["station"]["robot_id"] or meta["fps"] != cfg["fps"]:
        raise ValueError("回放的从臂或帧率不一致")
    from kaola_arm.follower import checked_pose
    from kaola_arm.geometry import joint_bounds, load_camera, validate_path

    safety = cfg["station"]
    load_camera(safety, cfg["safety_file"])
    bounds = joint_bounds(safety)
    start = checked_pose(rows[0]["state"], bounds, "回放起点")
    last = start
    targets = []
    for row in rows:
        goal = checked_pose(row["sent"], bounds, "回放指令")
        validate_path(safety, last[:5], goal[:5], bounds=bounds)
        targets.append(goal)
        last = goal
    print("回放预检", meta["quality"], "所需起点", start.round(2))
    return start, targets


def wait_start(ui, buffer, follower, leader, cfg, reference):
    print("\n等待启动。确认主从姿态或回放起点，人员离开从臂运动范围。空格开始，Q 退出。")
    if leader:
        print("P 进入不录像的复位练习，Enter 结束练习并回到等待。")
    while True:
        pair = buffer.get()
        current = read_state(follower)
        goal = read_leader(leader) if leader else reference
        delta = np.round(goal - current, 1)
        ready = np.all(abs(goal - current) <= cfg["start_tolerance"])
        ui.show(pair, f"{'空格开始' if ready else '请先对齐'} | 目标减反馈 {delta} | Q 退出")
        event = ui.poll()
        if event == "q":
            return False
        if ready and (event == "start" or (event == "practice" and leader is not None)):
            return event


def run_once(args, cfg, ui, buffer, follower, leader, recorder, model, replay, reference):
    """每步保存一对观测、示教请求与限幅量化后目标。失败先停止运动，再等待写盘。"""
    period = 1 / (cfg["fps"] * args.speed)
    started = next_frame = time.monotonic()
    steps = len(replay) if replay is not None else int(cfg["max_seconds"] * cfg["fps"])
    if model:
        model.reset()
    label = args.command if recorder or replay is not None else "practice"
    print(f"\n{label} 开始。Enter 完成，R 失败，Q 停止会话。")
    try:
        for index in range(steps):
            if recorder:
                recorder.check()
            pair = paced_pair(buffer, next_frame)
            now = time.monotonic()
            next_frame = max(next_frame + period, now)
            if replay is None and now - started >= cfg["max_seconds"]:
                return "timeout"
            state = read_state(follower)
            observed = time.monotonic()
            if leader:
                target = read_leader(leader)
            elif replay is not None:
                target = replay[index]
            else:
                target = model.predict(pair, state)
            requested = time.monotonic()
            if index == 0:
                check_start(state, target if leader else reference, cfg)
            ui.show(pair, f"{label} {index + 1}/{steps} | Enter 完成 | R 失败 | Q 退出")
            key = ui.poll()
            if key == "q":
                return "interrupted"
            if key == "r":
                return "failed"
            if key == "save" and replay is None and index:
                return "success"
            # 推理、窗口刷新或写盘阻塞后不得下发过期观测的动作。
            check_timing(pair[3], cfg, time.monotonic())
            sent = send(follower, target)
            sent_at = time.monotonic()
            if recorder:
                # 编码器取整本身可造成不到一刻度的偏差。
                limited = bool(np.any(np.abs(target - sent) > 0.1))
                row = dict(
                    pair[3],
                    state_s=observed,
                    request_s=requested,
                    sent_s=sent_at,
                    state=state.tolist(),
                    action=target.tolist(),
                    sent=sent,
                    limited=limited,
                )
                recorder.append(pair, row)
        return "complete" if replay is not None else "timeout"
    finally:
        hold(follower)


def live(args, cfg):
    mode = args.command
    model = replay = reference = None
    if mode == "replay":
        reference, replay = replay_data(args.episode, cfg)
        if not args.execute:
            return
        if episode(args.episode)[0]["camera"].get("synthetic"):
            raise ValueError("合成回合只能离线验证")
    if not args.execute:
        raise ValueError("此命令涉及真实机械臂，现场准备完成后显式添加 --execute")
    teleop = mode in ("practice", "record")
    check_ports(cfg, teleop)
    if mode in ("record", "rollout") and not args.layout.strip():
        raise ValueError("请填写有效布局编号")
    if mode == "rollout":
        from .act import Predictor

        model = Predictor(args.checkpoint, args.device)
        if (
            model.meta["synthetic"]
            or not model.meta["weights"]
            or model.meta["robot_id"] != cfg["station"]["robot_id"]
        ):
            raise ValueError("拒绝测试权重或从臂 ID 不符")
        if (model.meta["fps"], model.meta["front_profile"], model.meta["wrist_size"]) != (
            cfg["fps"],
            cfg["front_profile"],
            cfg["station"]["image_size"],
        ):
            raise ValueError("策略与现场的帧率或相机档位不一致")
        reference = vector(model.meta["start"], 6, "训练起点")
    print("请核对物理标记，保持裸桌。校验通过后再摆放物块。")
    with streams(cfg) as (buffer, camera), controls(args.no_preview) as ui:
        if not ui.terminal and not ui.window:
            raise RuntimeError("需要可接收操作的终端或预览窗口")
        if model:
            model.predict(buffer.get(), reference)  # 运动前预热模型，启动时清空队列
        print("裸桌检查通过。请支撑从臂，连接初始化期间会切换力矩。")
        print("按 C 确认连接设备，Q 退出。")
        while True:
            pair = buffer.get()
            ui.show(pair, "支撑从臂，C 确认连接设备 | Q 退出")
            key = ui.poll()
            if key == "q":
                return
            if key == "connect":
                break
        with arms(cfg, teleop) as (follower, leader):
            completed = 0
            while completed < args.count:
                event = wait_start(ui, buffer, follower, leader, cfg, reference)
                if not event:
                    break
                if event == "practice":
                    result = run_once(args, cfg, ui, buffer, follower, leader, None, None, None, None)
                    if result == "interrupted":
                        break
                    continue
                context = nullcontext()
                if mode in ("rollout", "record"):
                    context = Recorder(
                        args.root,
                        cfg,
                        kind="policy" if model else "demo",
                        layout=args.layout,
                        colors=args.colors,
                        camera=camera,
                    )
                with context as recorder:
                    if model:
                        recorder.meta["checkpoint"] = str(model.path)
                    outcome = run_once(args, cfg, ui, buffer, follower, leader, recorder, model, replay, reference)
                    if recorder:
                        recorder.status = outcome
                if mode == "replay":
                    report(
                        args.root,
                        "replay",
                        {"episode": str(args.episode), "speed": args.speed, "result": outcome, "camera": camera},
                    )
                if mode != "record" or outcome == "interrupted":
                    break
                if outcome == "success":
                    completed += 1
                print(f"成功 {completed}/{args.count}。复位与摆放期间已暂停跟随。")
