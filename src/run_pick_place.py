"""单从臂视觉抓放入口。observe 和 pose 用于现场标定，measure 双视角测量，plan 预览，verify 核验，run 执行抓放。"""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path

import cv2

from kaola_arm.feedback import (
    checked_settings,
    empty_reference,
    fully_inside,
    target,
    verify_stage1_transfer,
)
from kaola_arm.follower import (
    capture_first_view, capture_second_view, execute, read_joint_bounds, read_pose, search_observation, session,
)
from kaola_arm.geometry import joint_bounds, load_camera, model_mapping, validate_path
from kaola_arm.perception import camera_session, capture_scene, detect, detect_stage1_scene, scene_colors
from kaola_arm.planning import JOINTS, make_plan, vector
from kaola_arm.run_recording import record_run
from kaola_arm.wrist import camera_at, stationary
from kaola_vision.pipeline import analyze_frame

ROOT = Path(__file__).resolve().parents[1]


def load_frame(path):
    frame = cv2.imread(str(path))
    if frame is None:
        raise ValueError(f"无法读取图片 {path}")
    return frame


def save_trajectory(path, cfg, steps, observed):
    """输出模型坐标系的关节路点，供 MuJoCo 按指令插值预演。"""
    sign, zero = model_mapping(cfg["geometry"])
    waypoints = [("抓前观察位", observed[:5], float(observed[5]) if len(observed) == 6 else None)]
    waypoints.extend((step.name, step.joints, step.opening) for step in steps)
    trajectory = {
        "joint_names": list(JOINTS),
        "waypoints": [
            {"name": name, "model_joints_deg": (joints * sign + zero).tolist(), "opening": opening}
            for name, joints, opening in waypoints
        ],
    }
    with path.open("x", encoding="utf-8") as file:
        json.dump(trajectory, file, ensure_ascii=False, indent=2, allow_nan=False)
        file.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "local.json")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("pose", help="只读取五个关节角度和夹爪开度")
    commands.add_parser("search", help="驱动从臂在最多四个观察位寻找双框，找到即停")
    measure = commands.add_parser("measure", help="移动到第二高位拍照并返回，输出蓝块三维测量")
    for name in ("observe", "plan"):
        sub = commands.add_parser(name)
        sub.add_argument("--image", type=Path, help="离线测试图片，默认从相机取图")
        if name == "plan":
            plan = sub
            sub.add_argument("--joints", nargs=5, type=float, help="腕部照片拍摄时的五个关节角")
            sub.add_argument("--second-image", type=Path, help="第二视角照片，用于双视角离线规划")
            sub.add_argument("--second-joints", nargs=5, type=float, help="拍摄第二张照片时的五轴实际角度")
            sub.add_argument("--trajectory-out", type=Path, help="新建 JSON 文件，供 MuJoCo 预演")
        if name == "observe":
            sub.add_argument("--target", choices=["blue", "pink", "orange", "red", "all", "both"], default="all")
    run = commands.add_parser("run", help="从相机动态识别两框与蓝块，然后驱动真实从臂")
    run.add_argument("--open-loop", action="store_true", help="仅本次跳过悬停精修和放后核验")
    run.add_argument("--record-dir", type=Path, metavar="目录", help="记录动作反馈、舵机状态和关键原图")
    for sub in (plan, measure, run):
        sub.add_argument("--height-reference", choices=["pink_frame", "kinematics"], help="本轮双视角测高参照，默认读取配置")
        sub.add_argument("--on-table", action="store_true", help="确认蓝块直接贴桌时，在桌面上联合拟合两幅轮廓")
    for sub in (measure, run):
        sub.add_argument("--save-pair", type=Path, metavar="新目录", help="保存双视角原图与实测关节角；闭环抓取也保存精修用的悬停图像和关节角")
    verify = commands.add_parser("verify", help="用抓前、撤臂后两张照片检查入框")
    verify.add_argument("--before-joints", required=True, type=float, nargs=5)
    verify.add_argument("--after-joints", required=True, type=float, nargs=5)
    verify.add_argument("before", type=Path)
    verify.add_argument("after", type=Path)
    args = parser.parse_args()
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        vision = cfg.get("vision")
        stage1 = bool(cfg.get("stage1_task"))

        if getattr(args, "height_reference", None):
            if not stage1:
                raise ValueError("--height-reference 需要第一阶段配置")
            cfg["stage1_task"]["height_reference"] = args.height_reference

        if args.command == "verify":
            frame = load_frame(args.after)
            if list(frame.shape[1::-1]) != cfg["image_size"]:
                raise ValueError("图片分辨率与配置不一致")
            stationary(args.before_joints, args.after_joints, cfg)
            load_camera(cfg, args.config)
            cam_after = camera_at(cfg, args.after_joints)
            if stage1:
                # 第一阶段复检：检查粉色框已清空，且蓝色物块完整落入动态识别到的橙色框内。
                verdict = verify_stage1_transfer(frame, cfg, cam_after)
                if not verdict["passed"]:
                    raise ValueError(f"放置未通过：{verdict}")
                print(f"放置通过：粉色框已清空（残余蓝像素 {verdict['blue_pixels_in_pink_frame']}），"
                      f"蓝块完整落入橙色框内（偏心 {verdict['placement_offset_mm']} mm）")
                return
            settings = cfg.get("visual_feedback") or {}
            ref = empty_reference(load_frame(args.before), vision)
            g = cfg["geometry"]
            footprint = (cam_after, g["pick"]["plane_z_mm"], g["place"]["plane_z_mm"])
            if not fully_inside(frame, ref, settings, vision, footprint=footprint):
                raise ValueError("放置未通过：蓝块越界、压线或余量不足")
            print("此照片中蓝块完整入框")
            return

        if args.command == "pose":
            with session(cfg) as robot:
                pose = read_pose(robot)
            print(list(JOINTS), pose[:5].round(3).tolist(), "gripper", round(pose[-1], 2))
            return

        second_view = None
        use_second_pose = stage1 and "second_view_pan_offset_deg" in cfg["stage1_task"]
        if args.command == "plan" and (args.second_image or args.second_joints is not None):
            if not (stage1 and args.image and args.joints and args.second_image and args.second_joints):
                raise ValueError("双视角 plan 需要第一阶段配置、两张图片及各自拍摄时的五轴角度")
        if args.command == "measure" and not use_second_pose:
            raise ValueError("measure 需要第一阶段 second_view_pan_offset_deg 配置")
        if (getattr(args, "on_table", False) or getattr(args, "height_reference", None)) and not (
            stage1 and (args.second_image if args.command == "plan" else use_second_pose)
        ):
            raise ValueError("指定桌面或测高参照需要第一阶段双视角输入")
        pair_dir = getattr(args, "save_pair", None)
        if pair_dir is not None:
            if not use_second_pose:
                raise ValueError("--save-pair 需要启用双视角取图")
            pair_dir.mkdir(parents=True, exist_ok=False)
        search_enabled = "observation_offsets_deg" in (cfg.get("stage1_task") or {})
        if args.command == "search" and not search_enabled:
            raise ValueError("请先配置 stage1_task.observation_offsets_deg")
        if args.command in ("run", "measure", "search") and cfg.get("simulation_only"):
            raise ValueError("模拟标定仅用于离线预览")

        colors = scene_colors(cfg)
        if args.command == "observe" and args.target not in ("all", "both"):
            colors = (args.target,)

        live = not getattr(args, "image", None)
        feedback = args.command == "run" and not args.open_loop
        if feedback:
            checked_settings(cfg)

        with ExitStack() as stack:
            record_dir = getattr(args, "record_dir", None)
            recording = stack.enter_context(record_run(record_dir)) if record_dir is not None else None
            cam = stack.enter_context(camera_session(cfg)) if live else None
            needs_pose = args.command in ("plan", "run", "measure", "search")
            robot = stack.enter_context(session(cfg)) if live and needs_pose else None
            if needs_pose:
                load_camera(cfg, args.config)
                hardware_bounds = read_joint_bounds(robot) if live else None
                bounds = joint_bounds(cfg, hardware_bounds)

            searching = search_enabled and args.command in ("search", "run", "measure")
            check_rim = (args.command in ("measure", "run") and use_second_pose
                         and cfg["stage1_task"].get("height_reference") == "pink_frame")
            if searching:
                centers, frame, observed = search_observation(robot, cam, cfg, bounds, hardware_bounds,
                                                             check_rim=check_rim)
                # 本轮的张爪、测高往返和放后复检均以拍到双框时的实测姿态为准。
                cfg = dict(cfg, home_deg=observed[:5].tolist())
            elif live and stage1 and args.command in ("run", "measure"):
                centers, frame, observed = capture_first_view(robot, cam, cfg, bounds, colors,
                                                              check_rim=check_rim)
                cfg = dict(cfg, home_deg=observed[:5].tolist())
            elif live:
                observed = read_pose(robot) if needs_pose else None
                centers, frame = capture_scene(cfg, cam, colors)
                if needs_pose:
                    stationary(observed[:5], read_pose(robot)[:5], cfg)
            else:
                observed = args.joints if needs_pose else None
                frame = load_frame(args.image)
                centers = detect(frame, vision, colors)
            if needs_pose:
                if observed is None:
                    raise ValueError("腕部照片规划需要提供拍照时的 --joints")
                q = vector(observed[:5], 5, "抓前观察位")
            if recording is not None:
                recording.frame("first-view", frame, q)

            for name, (u, v) in centers.items():
                print(f"{name} ({u:.1f}, {v:.1f})")

            if args.command == "search":
                return
            if args.command == "observe":
                if "blue" in colors:
                    _, masks, results = analyze_frame(frame, vision, colors=scene_colors(cfg) if stage1 else colors)
                    blue = results["blue"] if stage1 else target(masks["blue"], "blue", vision)
                    if blue.contour is not None:
                        print("蓝块外轮廓面积 (px²)", cv2.contourArea(blue.contour),
                              "外接矩形角度 (°)", round(blue.angle_deg, 2))
                return

            cam_obs = camera_at(cfg, q)
            cfg["geometry"]["camera"] = cam_obs

            if stage1:
                # 核心流程：从观察位画面动态解析粉色框、粉色框内蓝块 3D 位姿、橙色框中心与朝向，
                # 全程不写死两框位置、不依赖棋盘格。
                if args.command in ("run", "measure") and use_second_pose:
                    task = cfg["stage1_task"]
                    use_rim = task.get("height_reference") == "pink_frame"
                    if searching or use_rim:
                        _, _, results = analyze_frame(frame, vision, colors=("pink", "blue"))
                        target_uv = results["blue"].center or centers["pink"]
                    else:
                        target_uv = centers.get("blue", centers.get("pink"))
                    rim = None
                    if use_rim:
                        from kaola_arm.geometry import frame_pose_3d
                        from kaola_vision.pink_reference import rim_points
                        table_z = cfg["geometry"]["table_z_mm"]
                        pose = frame_pose_3d(results["pink"].contour, cam_obs, table_z + task["frame_height_mm"] / 2,
                                             outer_mm=task["frame_outer_mm"])
                        rim = rim_points(pose, task, table_z)
                    second_view = capture_second_view(robot, cam, cfg, q, bounds, target_uv=target_uv, rim=rim)
                    if pair_dir is not None:
                        images = (("first.png", frame), ("second.png", second_view[0]))
                        for name, image in images:
                            if not cv2.imwrite(str(pair_dir / name), image):
                                raise OSError(f"双视角原图保存失败 {pair_dir / name}")
                        poses = {"first": q.tolist(), "second": second_view[1]["observed_joints_deg"]}
                        (pair_dir / "joints.json").write_text(json.dumps(poses, indent=2) + "\n", encoding="utf-8")
                        print(f"双视角原图与关节角已保存到 {pair_dir}")
                elif args.command == "plan" and args.second_image:
                    second_view = load_frame(args.second_image), camera_at(cfg, args.second_joints)
                if second_view is None:
                    print("单帧桌面高度模式")
                scene = detect_stage1_scene(frame, cfg, cam_obs, second_view=second_view, on_table=args.on_table)
                print("粉色框 3D:", scene["pink_frame_3d"])
                print("蓝块 3D (粉色框内):", scene["blue_cube_3d"])
                if second_view is not None:
                    cube = scene["blue_cube_3d"]
                    table_z = cfg["geometry"]["table_z_mm"]
                    height = cube["top_z_mm"] - table_z
                    if args.on_table:
                        raw_height = cube["free_top_z_mm"] - table_z
                        print(f"双视角自由测高 {raw_height:.1f} mm，按已知贴桌条件定位，模型顶面离桌 {height:.1f} mm")
                    else:
                        print(f"双视角测得蓝块顶面离桌 {height:.1f} mm")
                print("橙色框 3D:", scene["orange_frame_3d"])
                if args.command == "measure":
                    return
                steps = make_plan(
                    cfg, scene["centers"], frame.shape[1::-1], bounds=bounds,
                    cube_pose_3d=scene["blue_cube_3d"], target_frame_3d=scene["orange_frame_3d"],
                )
            else:
                steps = make_plan(cfg, centers, frame.shape[1::-1], bounds=bounds)

            validate_path(cfg, q, steps[0].joints, label="观察位到起点", bounds=bounds)
            for step in steps:
                print(step.name, step.joints.round(2).tolist(), "夹爪", step.opening)
            if args.command == "plan" and args.trajectory_out:
                save_trajectory(args.trajectory_out, cfg, steps, observed)
            if args.command == "run":
                reference = None if stage1 else (empty_reference(frame, vision) if feedback else None)
                execute(robot, steps, cfg, centers, reference, cam=cam, feedback=feedback,
                        observation_joints=q, bounds=bounds, pair_dir=pair_dir,
                        measured_cube=scene["blue_cube_3d"] if second_view is not None else None)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, ImportError, cv2.error) as error:
        parser.exit(1, f"任务停止：{error}\n")


if __name__ == "__main__":
    main()
