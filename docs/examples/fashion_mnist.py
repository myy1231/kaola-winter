"""观察一个小型 PyTorch 分类模型的输入、训练和验证。"""

import argparse
from pathlib import Path

import torch
from torch import nn
from torch.utils.data import DataLoader, Subset
from torchvision.datasets import FashionMNIST
from torchvision.transforms import ToTensor


DATA_DIR = Path(__file__).resolve().parents[2] / "outputs/yolo-pose/learning/datasets"


def make_loaders(batch_size):
    # 使用数据集作者的 HTTPS 镜像，Torchvision 校验下载文件。
    FashionMNIST.mirrors = ["https://raw.githubusercontent.com/zalandoresearch/fashion-mnist/master/data/fashion/"]
    dataset = FashionMNIST(DATA_DIR, train=True, download=True, transform=ToTensor())
    indices = torch.randperm(len(dataset), generator=torch.Generator().manual_seed(42)).tolist()
    training = Subset(dataset, indices[:6000])
    validation = Subset(dataset, indices[6000:7000])
    train_loader = DataLoader(
        training, batch_size=batch_size, shuffle=True, generator=torch.Generator().manual_seed(42)
    )
    val_loader = DataLoader(validation, batch_size=batch_size)
    return train_loader, val_loader


def train_epoch(model, loader, loss_fn, optimizer):
    model.train()
    total_loss = 0.0
    for images, labels in loader:
        optimizer.zero_grad()
        scores = model(images)
        loss = loss_fn(scores, labels)
        loss.backward()
        optimizer.step()
        total_loss += loss.item() * len(labels)
    return total_loss / len(loader.dataset)


@torch.no_grad()
def evaluate(model, loader, loss_fn):
    model.eval()
    total_loss = 0.0
    correct = 0
    for images, labels in loader:
        scores = model(images)
        total_loss += loss_fn(scores, labels).item() * len(labels)
        correct += (scores.argmax(dim=1) == labels).sum().item()
    count = len(loader.dataset)
    return total_loss / count, correct / count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch-size", type=int, default=64)
    parser.add_argument("--epochs", type=int, default=3, help="设为 0 时只检查张量形状")
    parser.add_argument("--lr", type=float, default=0.001, help="SGD 的学习率")
    args = parser.parse_args()
    if args.epochs < 0 or args.batch_size < 1 or args.lr <= 0:
        parser.error("轮数应非负，批量和学习率应为正数")

    torch.manual_seed(42)
    torch.set_num_threads(2)
    training, validation = make_loaders(args.batch_size)
    model = nn.Sequential(nn.Flatten(), nn.Linear(28 * 28, 64), nn.ReLU(), nn.Linear(64, 10))
    images, labels = next(iter(training))
    with torch.no_grad():
        scores = model(images)
    print(f"图片 {tuple(images.shape)}，标签 {tuple(labels.shape)}，模型输出 {tuple(scores.shape)}")

    loss_fn = nn.CrossEntropyLoss()
    optimizer = torch.optim.SGD(model.parameters(), lr=args.lr)
    for epoch in range(1, args.epochs + 1):
        train_loss = train_epoch(model, training, loss_fn, optimizer)
        val_loss, val_accuracy = evaluate(model, validation, loss_fn)
        print(
            f"第 {epoch} 轮 · 训练损失 {train_loss:.3f} · "
            f"验证损失 {val_loss:.3f} · 验证准确率 {val_accuracy:.1%}"
        )


if __name__ == "__main__":
    main()
