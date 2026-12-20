"""用固定的已提交 P0 在隔离目录运行缓降对照。无需切换分支或安装额外包。"""

import argparse
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

P0 = "d23297f1e0bbaa25882dae55009f05d0d58e4503"
PACKAGE = "task2_visual_servoing"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, help="motion.jsonl，不指定时使用 30 Hz")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--scenario", action="append",
                        help="static/spike/miss/gap/long_gap/freeze/restamp/slow/push/far/duplicate/write_stall")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--jitter-px", type=float, default=0.)
    parser.add_argument("--latency-ms", type=float, default=56.)
    parser.add_argument("--compute-ms", type=float, default=5.)
    parser.add_argument("--mesh", action="store_true", help="增加机械臂网格遮挡对照")
    parser.add_argument("--solid", action="store_true", help="增加工作区内机械臂同色前景和光轴深度")
    parser.add_argument("--response", type=Path, help="fit_mujoco_response 输出，省略时使用原 38 ms 模型")
    parser.add_argument("--feedforward", action="store_true", help="复用归档 P0 的保持重力前馈与限幅")
    parser.add_argument("--quantize", action="store_true", help="编码器按 4096 tick 量化")
    args = parser.parse_args()
    if args.response is not None:
        args.response = json.loads(args.response.read_text(encoding="utf-8"))["model"]
    for name in ("log", "output"):
        value = getattr(args, name)
        if value is not None:
            setattr(args, name, str(value.resolve()))
    root = Path(__file__).resolve().parents[2]
    archive = subprocess.check_output(["git", "archive", "--format=zip", P0, PACKAGE], cwd=root)
    with tempfile.TemporaryDirectory(prefix="task2-p1-") as temp:
        with zipfile.ZipFile(io.BytesIO(archive)) as files:
            files.extractall(temp)
        (Path(temp)/PACKAGE/"sim").symlink_to(root/PACKAGE/"sim", target_is_directory=True)
        result = subprocess.run([sys.executable, "-B", "-E", "-m", PACKAGE+".sim.timing",
                                 json.dumps(dict(vars(args), revision=P0))], cwd=temp)
        return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
