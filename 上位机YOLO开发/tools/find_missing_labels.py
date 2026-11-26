"""find_missing_labels.py — 找出"可能有漏标"的图：模型检出的目标比标签还多

为什么要查：漏标（图里有圆柱但标签没框）比误标更隐蔽 —— 训练时 YOLO 会把那些**真目标
当背景**来压制，现场就可能漏检；同时指标里它们被算成误检，precision 被低估。

判据很朴素：**模型在 conf≥阈值时检出的框数 > 该图标签里的框数** → 多出来的那些很可能是漏标。
（模型是用同一批数据训出来的，所以它对"像不像圆柱"的判断大体可信；这里只做**候选排查**，
最终由人看图确认。）

用法（在 WSL 里跑）::

    python3 tools/find_missing_labels.py --weights runs/detect/cyl_v1/weights/best.pt \
        --data capture_data/障碍物标注数据集1_fixed/data_wsl.yaml --conf 0.5
"""

from __future__ import annotations

import argparse
import glob
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="找可能有漏标的图")
    parser.add_argument("--weights", required=True)
    parser.add_argument("--data", required=True, help="data_wsl.yaml")
    parser.add_argument("--conf", type=float, default=0.5, help="判定用的置信度阈值")
    parser.add_argument("--limit", type=int, default=25, help="最多列多少张")
    args = parser.parse_args()

    from ultralytics import YOLO

    root = None
    for line in Path(args.data).read_text(encoding="utf-8").splitlines():
        if line.strip().startswith("path:"):
            root = Path(line.split(":", 1)[1].strip())
    if root is None:
        print("data.yaml 里没有 path:")
        return 1

    images: list[str] = []
    for split in ("train", "val", "test"):
        images += sorted(glob.glob(str(root / "images" / split / "*.jpg")))
    print("待查图片 %d 张（阈值 conf>=%.2f）" % (len(images), args.conf))

    model = YOLO(args.weights)
    results = model.predict(images, conf=args.conf, verbose=False)

    suspects: list[tuple[str, int, int]] = []
    for result in results:
        path = Path(result.path)
        stem = path.stem
        label = None
        for split in ("train", "val", "test"):
            candidate = root / "labels" / split / (stem + ".txt")
            if candidate.exists():
                label = candidate
                break
        n_label = 0
        if label is not None:
            text = label.read_text(encoding="utf-8").strip()
            n_label = len([line for line in text.splitlines() if line.strip()])
        n_det = len(result.boxes) if result.boxes is not None else 0
        if n_det > n_label:
            suspects.append((path.name, n_label, n_det))

    print()
    print("=" * 72)
    if not suspects:
        print("没发现漏标候选 ✅")
        return 0
    print("可能有漏标的图：%d 张（检出 > 标签）" % len(suspects))
    print("%-46s %s" % ("文件", "标签框 / 检出框"))
    print("-" * 72)
    for name, n_label, n_det in suspects[: args.limit]:
        print("%-46s %d / %d" % (name, n_label, n_det))
    if len(suspects) > args.limit:
        print("… 还有 %d 张" % (len(suspects) - args.limit))
    print()
    print("这些图建议人工看一眼：多出来的框如果是真圆柱 → 补标；如果是它物 → 忽略。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
