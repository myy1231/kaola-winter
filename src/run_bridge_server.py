"""启动 KAOLA SO-101 跨端桥接服务（供 embodied-table-agent 远程调用）。

示例：
  # 1. WSL2 连接真实 SO-101 机械臂（零新增依赖）
  .venv-arm/bin/python src/run_bridge_server.py --config config/local.json --host 0.0.0.0 --port 8765

  # 2. 无硬件离线 Mock 模式（用于 Windows/WSL2 联调与 GUI 预演）
  python src/run_bridge_server.py --mock --host 127.0.0.1 --port 8765
"""

from __future__ import annotations

import argparse
import signal
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from kaola_arm.bridge import KaolaBridgeServer, MockKaolaBackend, RealKaolaBackend


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "local.json", help="工位配置文件路径")
    parser.add_argument("--host", default="0.0.0.0", help="监听地址（默认 0.0.0.0，支持 WSL2 与局域网访问）")
    parser.add_argument("--port", type=int, default=8765, help="监听端口（默认 8765）")
    parser.add_argument("--token", default="", help="可选鉴权令牌（客户端通过 X-Bridge-Token 传入）")
    parser.add_argument("--mock", action="store_true", help="启用无硬件离线仿真模式（不连接串口与摄像头）")
    parser.add_argument("--mock-delay", type=float, default=0.15, help="Mock 模式下每个执行阶段的模拟耗时（秒）")
    parser.add_argument("--single-view", action="store_true", default=True, help="默认使用单帧定高极速模式")
    parser.add_argument("--no-seg", action="store_true", help="忽略 YOLO-Seg 权重，强制使用纯 HSV 分割")
    parser.add_argument("--seg-weights", type=Path, default=None, help="可选 YOLO-Seg .pt 权重路径")
    parser.add_argument("--seg-device", default="auto", help="分割推理设备（auto / cuda:0 / cpu）")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.mock:
        backend = MockKaolaBackend(step_delay_sec=args.mock_delay)
    else:
        backend = RealKaolaBackend(
            args.config,
            seg_weights=args.seg_weights,
            seg_device=args.seg_device,
            no_seg=args.no_seg,
            default_single_view=args.single_view,
        )

    server = KaolaBridgeServer(backend, host=args.host, port=args.port, token=args.token)

    def _handle_sig(_signum, _frame):
        raise KeyboardInterrupt

    try:
        signal.signal(signal.SIGINT, _handle_sig)
        if hasattr(signal, "SIGTERM"):
            signal.signal(signal.SIGTERM, _handle_sig)

        print(
            f"[kaola-bridge] 启动成功 | mode={backend.mode} | listen=http://{args.host}:{args.port} "
            f"| auth={'enabled' if args.token else 'disabled'}",
            flush=True,
        )
        print(
            f"[kaola-bridge] 实时健康检查: http://127.0.0.1:{args.port}/health | "
            f"实时画面: http://127.0.0.1:{args.port}/frame.jpg",
            flush=True,
        )
        server.start(background=False)
    except KeyboardInterrupt:
        print("\n收到退出信号，正在安全关闭桥接服务...", flush=True)
    finally:
        server.stop(wait_for_http=False)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
