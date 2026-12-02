"""运行颜色定位流程。支持照片输入，也支持 Ubuntu 中的 V4L2 摄像头。"""

import argparse
import json
from pathlib import Path

import cv2

from kaola_vision.pipeline import TARGET_STYLES, analyze_frame, describe

PROJECT_DIR = Path(__file__).resolve().parents[1]
SAMPLE_IMAGE = PROJECT_DIR / "samples" / "demo.png"


def run_on_image(image_path: Path, output_dir: Path, vision=None) -> None:
    frame = cv2.imread(str(image_path))
    if frame is None:
        raise RuntimeError(f"无法读取图片 {image_path}")

    annotated, masks, results = analyze_frame(frame, vision)
    output_dir.mkdir(parents=True, exist_ok=True)
    outputs = {"localized.png": annotated, **{f"{name}_mask.png": mask for name, mask in masks.items()}}
    for filename, image in outputs.items():
        destination = output_dir / filename
        if not cv2.imwrite(str(destination), image):
            raise RuntimeError(f"无法保存图片 {destination}")

    for name, result in results.items():
        print(f"{TARGET_STYLES.get(name, (name,))[0]}  {describe(result)}")
    print(f"输出目录 {output_dir.resolve()}")


def run_on_camera(device_path: str, vision=None) -> None:
    camera = cv2.VideoCapture(device_path, cv2.CAP_V4L2)
    window_name = "KAOLA - Color Localization"
    try:
        if not camera.isOpened():
            raise RuntimeError(f"无法打开摄像头 {device_path}，请检查 USB 转发和视频节点")

        while True:
            # read() 返回读帧是否成功，以及和照片模式相同格式的一帧 BGR 图像。
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError(f"未能从 {device_path} 读取图像帧")

            annotated, _, _ = analyze_frame(frame, vision)
            cv2.imshow(window_name, annotated)
            if cv2.waitKey(1) == 27 or cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        camera.release()
        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--image", type=Path, help="读取图片，默认使用附带样例")
    source.add_argument("--camera", help="摄像头设备节点，例如 /dev/video0")
    parser.add_argument("--output", type=Path, default=PROJECT_DIR / "outputs", help="照片结果目录")
    parser.add_argument("--config", type=Path, help="使用抓放配置中的 vision 参数")
    args = parser.parse_args()

    try:
        vision = json.loads(args.config.read_text(encoding="utf-8")).get("vision") if args.config else None
        if args.camera:
            run_on_camera(args.camera, vision)
        else:
            run_on_image(args.image or SAMPLE_IMAGE, args.output, vision)
    except (OSError, ValueError, RuntimeError, cv2.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
