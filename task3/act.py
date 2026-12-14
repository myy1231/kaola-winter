"""C 组。复用 LeRobot 0.4.4 的 ACTPolicy、损失和动作队列，统一训练与实机的归一化。"""

import json
from pathlib import Path

import numpy as np
import torch
from lerobot.configs.types import FeatureType, PolicyFeature
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy
from torch.utils.data import ConcatDataset, DataLoader

from .cameras import HEIGHT, WIDTH
from .episodes import FRONT, STATE, WRIST, dataset, episode, write_json
from .station import KEYS, vector

WEIGHTS = "ResNet50_Weights.IMAGENET1K_V2"
CHUNK = 20


def policy_config(device, pretrained):
    visual = PolicyFeature(FeatureType.VISUAL, (3, HEIGHT, WIDTH))
    return ACTConfig(
        input_features={FRONT: visual, WRIST: visual, STATE: PolicyFeature(FeatureType.STATE, (6,))},
        output_features={"action": PolicyFeature(FeatureType.ACTION, (6,))},
        vision_backbone="resnet50",
        pretrained_backbone_weights=WEIGHTS if pretrained else None,
        chunk_size=CHUNK,
        n_action_steps=4,
        device=device,
        push_to_hub=False,
    )


def statistics(rows):
    """只用训练布局的反馈与请求目标估计均值和标准差，验证布局不参与。"""
    stats = {}
    for feature, key in ((STATE, "state"), ("action", "action")):
        x = np.array([vector(row[key], 6, key) for row in rows])
        stats[feature] = {"mean": x.mean(0).tolist(), "std": x.std(0).clip(min=1e-4).tolist()}
    return stats


class Normalize:
    def __init__(self, stats, device):
        self.device = device
        self.rgb_mean = torch.tensor([0.485, 0.456, 0.406], device=device)[:, None, None]
        self.rgb_std = torch.tensor([0.229, 0.224, 0.225], device=device)[:, None, None]
        self.stats = {}
        for key in (STATE, "action"):
            mean, std = (vector(stats[key][k], 6, key) for k in ("mean", "std"))
            if (std <= 0).any():
                raise ValueError("归一化标准差应大于零")
            self.stats[key] = tuple(torch.tensor(x, device=device, dtype=torch.float32) for x in (mean, std))

    def __call__(self, raw):
        # LeRobotDataset 已将 uint8 HWC 转成 [0,1] CHW，实机走下方 live() 做同一转换。
        batch = {k: (raw[k].to(self.device) - self.rgb_mean) / self.rgb_std for k in (FRONT, WRIST)}
        for key, (mean, std) in self.stats.items():
            if key in raw:
                batch[key] = (raw[key].to(self.device) - mean) / std
        if "action_is_pad" in raw:
            batch["action_is_pad"] = raw["action_is_pad"].to(self.device)
        return batch

    def live(self, pair, state):
        raw = {
            k: torch.from_numpy(x).permute(2, 0, 1)[None].float() / 255
            for k, x in zip((FRONT, WRIST), pair[:2], strict=True)
        }
        raw[STATE] = torch.tensor(state, dtype=torch.float32)[None]
        return self(raw)

    def decode(self, action):
        mean, std = self.stats["action"]
        return (action * std + mean).cpu().numpy()


def split(root, val_layouts):
    """相同位置的换色和重复示教必须整组留出。按目录隔离预实验、正式批次与盲测。"""
    groups = {"train": [], "val": []}
    layouts = set()
    rows = []
    starts = []
    setup = None
    for path in sorted((root / "demos").glob("*/task3.json")):
        meta, frames = episode(path.parent)
        if meta["kind"] != "demo" or meta["outcome"] != "success":
            raise ValueError(f"训练目录混入非成功示教 {path}")
        current = {key: meta[key] for key in ("fps", "front_profile", "wrist_size", "robot_id")}
        current["synthetic"] = bool(meta["camera"].get("synthetic"))
        if setup is not None and setup != current:
            raise ValueError("示教的帧率、相机档位或从臂 ID 不一致")
        setup = current
        layout = meta["layout"]
        layouts.add(layout)
        is_val = layout in val_layouts
        groups["val" if is_val else "train"].append(path.parent)
        if not is_val:
            rows.extend(frames)
            starts.append(frames[0]["state"])
    if set(val_layouts) - layouts or not all(groups.values()):
        raise ValueError(f"请用 --val-layout 指定已有的独立验证布局，另留训练布局。现有 {sorted(layouts)}")
    setup.update(
        stats=statistics(rows),
        start=np.median(starts, axis=0).tolist(),
        joints=list(KEYS),
        val_layouts=sorted(set(val_layouts)),
    )
    return groups, setup


@torch.no_grad()
def evaluate(policy, norm, loader):
    """从当前观测预测整个动作块，统计有效动作的归一化 MAE。验证时 z=0。"""
    policy.eval()
    total, count = 0.0, 0
    for raw in loader:
        batch = norm(raw)
        predicted = policy.predict_action_chunk(batch)
        valid = ~batch["action_is_pad"]
        errors = (predicted - batch["action"]).abs()[valid]
        total += errors.sum().item()
        count += errors.numel()
    if not count or not np.isfinite(total):
        raise ValueError("验证集为空或预测值异常")
    return total / count


def train(root, output, val_layouts, *, group, steps, batch_size, device, seed, val_every, pretrained=True):
    if min(steps, batch_size, val_every) < 1 or group not in ("C1", "C2"):
        raise ValueError("请检查 C 组实验及训练参数")
    groups, setup = split(root, val_layouts)
    output.mkdir(exist_ok=False, parents=True)
    torch.manual_seed(seed)
    np.random.seed(seed)
    loaders = {}
    for key, paths in groups.items():
        parts = [dataset(path, setup["fps"], CHUNK) for path in paths]
        loaders[key] = DataLoader(ConcatDataset(parts), batch_size=batch_size, shuffle=key == "train")
    norm = Normalize(setup["stats"], device)
    config = policy_config(device, pretrained)
    policy = ACTPolicy(config).to(device)
    # 权重已在模型内，重载本地 checkpoint 时无需再次联网下载视觉骨干。
    policy.config.pretrained_backbone_weights = None
    policy.model.backbone.requires_grad_(group == "C2")
    optimizer = torch.optim.AdamW(
        policy.get_optim_params(), lr=config.optimizer_lr, weight_decay=config.optimizer_weight_decay
    )
    setup.update(
        group=group,
        weights=WEIGHTS if pretrained else None,
        seed=seed,
        steps=steps,
        batch_size=batch_size,
        lr=config.optimizer_lr,
        val_every=val_every,
        trainable=sum(p.numel() for p in policy.parameters() if p.requires_grad),
        episodes={key: [str(p.relative_to(root)) for p in paths] for key, paths in groups.items()},
    )
    write_json(output / "run.json", setup)
    print(f"{group} 可训练参数 {setup['trainable']:,}，训练/验证帧数", [len(v.dataset) for v in loaders.values()])
    best = float("inf")
    iterator = iter(loaders["train"])
    with (output / "metrics.jsonl").open("w") as log:
        for step in range(1, steps + 1):
            raw = next(iterator, None)
            if raw is None:
                iterator = iter(loaders["train"])
                raw = next(iterator)
            policy.train()
            if group == "C1":
                policy.model.backbone.eval()
            optimizer.zero_grad(set_to_none=True)
            loss, metrics = policy(norm(raw))
            if not torch.isfinite(loss):
                raise ValueError("训练损失非有限值")
            loss.backward()
            torch.nn.utils.clip_grad_norm_(policy.parameters(), 10, error_if_nonfinite=True)
            optimizer.step()
            metrics.update(step=step, loss=loss.item())
            if step % val_every == 0 or step == steps:
                val = evaluate(policy, norm, loaders["val"])
                metrics.update(val_mae=val)
                for label in ["best", "last"] if val < best else ["last"]:
                    policy.save_pretrained(output / label)
                    write_json(output / label / "task3.json", {**setup, "step": step, "val_mae": val})
                best = min(val, best)
            log.write(json.dumps(metrics) + "\n")
            if step == 1 or step % 100 == 0 or "val_mae" in metrics:
                print(metrics, flush=True)
                log.flush()
    return output / "best"


class Predictor:
    def __init__(self, checkpoint, device):
        self.path = Path(checkpoint).resolve(strict=True)
        self.meta = json.loads((self.path / "task3.json").read_text())
        if self.meta["joints"] != list(KEYS):
            raise ValueError("模型关节顺序不符")
        self.norm = Normalize(self.meta["stats"], device)
        self.policy = ACTPolicy.from_pretrained(
            self.path, config=policy_config(device, False), local_files_only=True, strict=True
        )

    def reset(self):
        self.policy.reset()

    def predict(self, pair, state):
        # select_action 每 4 步重算 20 步预测，回合开始前清空历史动作队列。
        action = self.policy.select_action(self.norm.live(pair, state))
        return vector(self.norm.decode(action)[0], 6, "策略输出")


def offline(checkpoint, path, device):
    model = Predictor(checkpoint, device)
    meta, _ = episode(path)
    if meta["fps"] != model.meta["fps"]:
        raise ValueError("录制和模型帧率不一致")
    data = dataset(path, meta["fps"], CHUNK)
    print("归一化动作块 MAE", evaluate(model.policy, model.norm, DataLoader(data, batch_size=4)))
    predicted = []
    for raw in DataLoader(data, batch_size=1):
        out = model.policy.select_action(model.norm(raw))
        predicted.append(model.norm.decode(out)[0])
    result = np.array(predicted)
    if not np.isfinite(result).all():
        raise ValueError("预测包含非有限值")
    print("各轴预测范围", result.min(0), result.max(0))
    print("各轴最大单步变化", np.abs(np.diff(result, axis=0)).max(0, initial=0))
    return result
