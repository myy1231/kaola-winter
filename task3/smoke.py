"""无设备的端到端检查。临时目录与真实数据完全隔离。"""

import time
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import torch

from .act import Predictor, offline, train
from .cameras import model_image
from .episodes import Recorder
from .live import replay_data


def smoke(cfg, args):
    with TemporaryDirectory(prefix="task3-") as tmp:
        root = Path(tmp)
        w, h, _ = cfg["front_profile"]
        depth = np.full((h, w), 3901, np.uint16)
        station = cfg["station"]
        start = np.array([*station["home_deg"], station["grip_open"]])
        for layout in ("A", "B"):
            with Recorder(root, cfg, kind="demo", layout=layout, colors="B", camera={"synthetic": True}) as rec:
                # 合成生产者也遵守现场采样节拍，避免瞬时灌入整回合造成虚假积压。
                start_time = time.monotonic()
                for i in range(24):
                    t = i / cfg["fps"]
                    time.sleep(max(0, start_time + t - time.monotonic()))
                    bgr = np.zeros((h, w, 3), np.uint8)
                    cv2.rectangle(bgr, (90 + i, 100), (130 + i, 140), (255, 0, 0), -1)
                    info = {
                        "front_s": t,
                        "wrist_s": t + 0.005,
                        "front_id": 2 * i,
                        "wrist_id": i,
                        "depth_id": 2 * i,
                        "depth_scale_mm": 0.1,
                    }
                    pair = model_image(bgr), model_image(cv2.flip(bgr, 1)), depth, info
                    state = start + np.sin(i / 10)
                    target = start + np.sin((i + 1) / 10)
                    row = dict(
                        info,
                        state_s=t + 0.01,
                        request_s=t + 0.011,
                        sent_s=t + 0.015,
                        state=state.tolist(),
                        action=target.tolist(),
                        sent=target.tolist(),
                        limited=False,
                    )
                    rec.append(pair, row)
                rec.status = "success"
        if cfg["save_depth"]:
            raw = cv2.imread(str(rec.path / "depth/000023.png"), cv2.IMREAD_UNCHANGED)
            np.testing.assert_array_equal(raw, depth)
        replay_data(rec.path, cfg)
        best = train(
            root,
            root / "model",
            ["B"],
            group=args.group,
            steps=2,
            batch_size=4,
            device=args.device,
            seed=42,
            val_every=2,
            pretrained=args.pretrained,
        )
        predictions = offline(best, rec.path, args.device)
        model = Predictor(best, args.device)
        model.reset()
        live = model.predict(pair, state)
        if predictions.shape != (24, 6) or not np.isfinite(live).all():
            raise RuntimeError("ACT 推理失败")
        print("合成回合检查通过", args.group, predictions.shape)
        if args.device == "cuda":
            print("PyTorch 显存分配峰值 MiB", round(torch.cuda.max_memory_allocated() / 2**20))
