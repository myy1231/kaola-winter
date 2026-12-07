"""按相同摆放与试验编号，比较几何抓放与 ACT 的人工验收结果。"""

import argparse
import csv
from pathlib import Path


def compare(path):
    pairs = {}
    with path.open(newline="", encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            key = (row["layout"].strip(), row["trial"].strip())
            method = row["method"].strip()
            success = int(row["success"])
            if not all(key) or method not in ("geometry", "act") or success not in (0, 1):
                raise ValueError(f"无效试验记录 {row}")
            pair = pairs.setdefault(key, {})
            if method in pair:
                raise ValueError(f"重复试验 {key} {method}")
            pair[method] = success
    if not pairs or any(len(pair) != 2 for pair in pairs.values()):
        raise ValueError("每组 layout,trial 都需要 geometry 和 act 各一条记录")
    for method in ("geometry", "act"):
        count = sum(pair[method] for pair in pairs.values())
        print(f"{method}: {count}/{len(pairs)} ({count / len(pairs):.1%})")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    try:
        compare(parser.parse_args().csv)
    except (OSError, KeyError, ValueError) as error:
        parser.exit(1, f"{error}\n")
