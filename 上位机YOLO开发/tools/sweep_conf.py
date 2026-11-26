"""sweep_conf.py — 扫一遍置信度阈值：误检（背景图被框）与漏检（真目标没框）各多少

为什么要这个：ultralytics 报的 precision/recall 是**按最佳 F1 的置信度**算的，
不是部署时用的阈值。而在现场我们**必须自己定一个 conf**（太低会对着背景物乱框、
太高会漏掉远处的圆柱）。这张表就是选阈值的依据。

用法（在 WSL 里跑，模型与数据都在那儿）::

    python3 tools/sweep_conf.py --weights runs/detect/cyl_v1/weights/best.pt \
        --data capture_data/障碍物标注数据集1_fixed/data_wsl.yaml --split val
"""

from __future__ import annotations

import argparse
import glob
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="扫描置信度阈值对误检/漏检的影响")
    parser.add_argument("--weights", required=True)
    parser.add_argument("--data", required=True, help="data_wsl.yaml")
    parser.add_argument("--split", default="val", choices=("train", "val", "test"))
    parser.add_argument("--confs", default="0.25,0.35,0.45,0.55,0.65,0.75")
    args = parser.parse_args()

    from ultralytics import YOLO

    # 从 data.yaml 里取出数据集根目录（不依赖 yaml 解析库）
    root = None
    for line in Path(args.data).read_text(encoding="utf-8").splitlines():
        if line.strip().startswith("path:"):
            root = Path(line.split(":", 1)[1].strip())
    if root is None:
        print("data.yaml 里没有 path:")
        return 1

    image_dir = root / "images" / args.split
    label_dir = root / "labels" / args.split
    positives: list[str] = []
    negatives: list[str] = []
    for image in sorted(glob.glob(str(image_dir / "*.jpg"))):
        label = label_dir / (Path(image).stem + ".txt")
        has_box = label.exists() and label.read_text(encoding="utf-8").strip() != ""
        (positives if has_box else negatives).append(image)
    print("数据集 %s：正样本图 %d 张，背景图 %d 张" % (args.split, len(positives), len(negatives)))
    print()

    model = YOLO(args.weights)
    confs = [float(item) for item in args.confs.split(",")]
    print("%-6s %-22s %-24s" % ("conf", "背景图上的误检", "真目标漏检"))
    print("-" * 56)
    for conf in confs:
        boxes_on_bg = 0
        bg_with_box = 0
        if negatives:
            results = model.predict(negatives, conf=conf, verbose=False)
            for result in results:
                n = len(result.boxes) if result.boxes is not None else 0
                boxes_on_bg += n
                bg_with_box += 1 if n else 0
        missed = 0
        if positives:
            results = model.predict(positives, conf=conf, verbose=False)
            missed = sum(1 for result in results if result.boxes is None or len(result.boxes) == 0)
        print(
            "%-6.2f %-22s %-24s"
            % (
                conf,
                "%d 张有框 / 共 %d 个框" % (bg_with_box, boxes_on_bg),
                "%d / %d 张完全没检出" % (missed, len(positives)),
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
