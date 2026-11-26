"""check_dataset.py — 训练前验收：把导出的 YOLO 数据集逐项查一遍

体检内容（任何一条不通过都可能在训练时报错，或者训出一个"虚高"的模型）：

* **配对**：每张图都有同名标签、每个标签都有对应图（不多不少）
* **格式**：每行必须是 ``类别 cx cy w h`` 五个数、类别只能是 0、后四个值都在 0~1
* **划分泄漏**：同一张图不能在两个集合里；**同一组**（同场景同距离的连拍）不能跨集合
  —— 否则相邻近似帧同时进训练和验证，mAP 虚高
* **规模**：各集合张数、正样本/背景样本（空标签）各多少
* **框的合理性**：高宽比（圆柱真值 ≈ 2.0）、占图面积、贴边/贴顶、极小框
* **图片**：分辨率是否统一、能否正常读出

用法::

    .venv\\Scripts\\python.exe tools\\check_dataset.py --root "capture_data\\障碍物标注数据集1"
"""

from __future__ import annotations

import argparse
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

import img_io

SPLITS = ("train", "val", "test")
IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png", ".bmp")
#: 圆柱真值高宽比（100:50）；允许的合理区间
RATIO_OK = (1.2, 3.0)
#: 面积占比合理区间（相对整幅 1280x720）
AREA_OK = (0.001, 0.6)
#: 框中心离画面顶边多近就算"贴顶"（很可能是背景立柱，不是圆柱）
TOP_TOUCH_PX = 3.0


def parse_label(path: Path, width: int, height: int) -> dict[str, Any]:
    """解析一个 YOLO 标签文件，返回 ``{boxes, errors}``（像素框 + 问题清单）。"""
    errors: list[str] = []
    boxes: list[dict[str, Any]] = []
    text = path.read_text(encoding="utf-8")
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) != 5:
            errors.append("第 %d 行不是 5 个字段：%r" % (lineno, line[:40]))
            continue
        try:
            cls = int(float(parts[0]))
            cx, cy, bw, bh = (float(value) for value in parts[1:])
        except ValueError:
            errors.append("第 %d 行有非数字：%r" % (lineno, line[:40]))
            continue
        if cls != 0:
            errors.append("第 %d 行类别不是 0：%d" % (lineno, cls))
        if not (0.0 <= cx <= 1.0 and 0.0 <= cy <= 1.0):
            errors.append("第 %d 行中心越界：cx=%.3f cy=%.3f" % (lineno, cx, cy))
        if not (0.0 < bw <= 1.0 and 0.0 < bh <= 1.0):
            errors.append("第 %d 行宽高非法：w=%.3f h=%.3f" % (lineno, bw, bh))
        box_w, box_h = bw * width, bh * height
        boxes.append(
            {
                "cx": cx,
                "cy": cy,
                "w": box_w,
                "h": box_h,
                "x": cx * width - box_w / 2.0,
                "y": cy * height - box_h / 2.0,
                "ratio": box_h / max(box_w, 1e-6),
                "area": bw * bh,
            }
        )
    return {"boxes": boxes, "errors": errors}


def group_of(stem: str) -> str:
    """从文件名取"组"标识：去掉结尾的 ``_NNN`` 序号。"""
    head, _, tail = stem.rpartition("_")
    return head if head and tail.isdigit() else stem


def main() -> int:
    parser = argparse.ArgumentParser(description="YOLO 数据集验收")
    parser.add_argument("--root", required=True, help="数据集目录（含 images/labels/data.yaml）")
    parser.add_argument("--size", default="1280x720", help="期望分辨率，如 1280x720；不检查填 -")
    args = parser.parse_args()

    root = Path(args.root)
    if not root.is_dir():
        print("目录不存在：%s" % root)
        return 1
    expected_size: tuple[int, int] | None = None
    if args.size and args.size != "-":
        width_text, _, height_text = args.size.partition("x")
        expected_size = (int(width_text), int(height_text))

    print("=" * 74)
    print("数据集：%s" % root.resolve())
    print("=" * 74)

    problems: list[str] = []
    warnings: list[str] = []
    per_split: dict[str, dict[str, Any]] = {}
    group_split: dict[str, set[str]] = defaultdict(set)
    all_boxes: list[dict[str, Any]] = []
    sizes: Counter[str] = Counter()
    top_touch = 0
    odd_ratio = 0

    for split in SPLITS:
        image_dir = root / "images" / split
        label_dir = root / "labels" / split
        images = (
            sorted(p for p in image_dir.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES)
            if image_dir.is_dir()
            else []
        )
        labels = sorted(label_dir.glob("*.txt")) if label_dir.is_dir() else []
        image_stems = {p.stem for p in images}
        label_stems = {p.stem for p in labels}

        for missing in sorted(image_stems - label_stems):
            problems.append("[%s] 有图没标签：%s" % (split, missing))
        for orphan in sorted(label_stems - image_stems):
            problems.append("[%s] 有标签没图：%s" % (split, orphan))

        boxes_here = 0
        empty_here = 0
        for label in labels:
            parsed = parse_label(label, expected_size[0] if expected_size else 1280,
                                  expected_size[1] if expected_size else 720)
            for error in parsed["errors"]:
                problems.append("[%s] %s：%s" % (split, label.name, error))
            if not parsed["boxes"]:
                empty_here += 1
            for box in parsed["boxes"]:
                boxes_here += 1
                all_boxes.append(box)
                if not (RATIO_OK[0] <= box["ratio"] <= RATIO_OK[1]):
                    odd_ratio += 1
                if box["y"] <= TOP_TOUCH_PX:
                    top_touch += 1
            group_split[group_of(label.stem)].add(split)

        per_split[split] = {
            "images": len(images),
            "labels": len(labels),
            "boxes": boxes_here,
            "background": empty_here,
        }

    # ---- 图片分辨率抽查（全查 264 张也就几秒）----
    checked = 0
    unreadable = 0
    for split in SPLITS:
        image_dir = root / "images" / split
        if not image_dir.is_dir():
            continue
        for path in sorted(p for p in image_dir.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES):
            frame = img_io.imread(path)
            if frame is None:
                unreadable += 1
                problems.append("[%s] 图读不出来：%s" % (split, path.name))
                continue
            height, width = frame.shape[:2]
            sizes["%dx%d" % (width, height)] += 1
            if expected_size and (width, height) != expected_size:
                problems.append("[%s] 分辨率不是 %dx%d：%s" % (split, *expected_size, path.name))
            checked += 1

    # ---- 规模 ----
    print("\n【一】规模")
    total_images = sum(item["images"] for item in per_split.values())
    total_boxes = sum(item["boxes"] for item in per_split.values())
    total_bg = sum(item["background"] for item in per_split.values())
    for split in SPLITS:
        item = per_split[split]
        share = item["images"] * 100.0 / max(total_images, 1)
        print("  %-5s：图 %3d（%.0f%%）　框 %3d　背景样本（空标签）%3d" % (
            split, item["images"], share, item["boxes"], item["background"]
        ))
    print("  合计：图 %d　框 %d　背景样本 %d（%.0f%%）" % (
        total_images, total_boxes, total_bg, total_bg * 100.0 / max(total_images, 1)
    ))
    if abs(total_images * 0.7 - per_split["train"]["images"]) > total_images * 0.15:
        warnings.append("train 占比偏离 7:2:1 较多（实际 %d/%d/%d）" % (
            per_split["train"]["images"], per_split["val"]["images"], per_split["test"]["images"]
        ))

    # ---- 划分泄漏 ----
    print("\n【二】划分泄漏（最容易把指标做虚的地方）")
    leaks = {name: splits for name, splits in group_split.items() if len(splits) > 1}
    if leaks:
        for name, splits in list(leaks.items())[:10]:
            problems.append("同一组跨集合：%s → %s" % (name, "/".join(sorted(splits))))
        print("  ❌ %d 组跨集合（前 5 个：%s）" % (
            len(leaks), ", ".join(list(leaks)[:5])
        ))
    else:
        print("  ✓ 同一组的所有照片都在同一个集合里（没有相邻帧泄漏）")
    if total_images:
        print("  ✓ 文件名在集合之间也不重复（每组整体划分）" if not leaks else "")

    # ---- 图片 ----
    print("\n【三】图片")
    print("  检查 %d 张，读不出的 %d 张" % (checked, unreadable))
    for size, count in sizes.most_common():
        print("  分辨率 %s：%d 张" % (size, count))

    # ---- 框 ----
    print("\n【四】框")
    if all_boxes:
        ratios = [box["ratio"] for box in all_boxes]
        areas = [box["area"] for box in all_boxes]
        print("  高宽比 h/w：中位 %.2f（圆柱真值 2.0）　范围 %.2f~%.2f" % (
            statistics.median(ratios), min(ratios), max(ratios)
        ))
        print("  面积占比：中位 %.1f%%　范围 %.1f%%~%.1f%%" % (
            statistics.median(areas) * 100, min(areas) * 100, max(areas) * 100
        ))
        print("  比例超出合理区间 %s 的框：%d 个（%.1f%%）" % (
            RATIO_OK, odd_ratio, odd_ratio * 100.0 / len(all_boxes)
        ))
        print("  贴顶（可能是背景立柱残留）的框：%d 个" % top_touch)
        if odd_ratio > len(all_boxes) * 0.05:
            warnings.append("有 %d 个框的高宽比明显不像圆柱（%s 之外），建议回查" % (odd_ratio, RATIO_OK))
        if top_touch:
            warnings.append("有 %d 个框贴顶，确认是不是漏删的背景立柱" % top_touch)
        tiny = sum(1 for box in all_boxes if box["area"] < AREA_OK[0])
        if tiny:
            warnings.append("有 %d 个框极小（面积 < %.1f%%），可能是误标" % (tiny, AREA_OK[0] * 100))
    else:
        problems.append("整个数据集里一个框都没有")

    # ---- 负样本一致性：neg_ 开头的图**必须没有框** ----
    print("\n【五】负样本一致性（文件名 neg_ 开头的图不该有任何框）")
    neg_offenders: list[tuple[str, str, list[dict[str, Any]]]] = []
    for split in SPLITS:
        for label in sorted((root / "labels" / split).glob("neg_*.txt")):
            parsed = parse_label(
                label,
                expected_size[0] if expected_size else 1280,
                expected_size[1] if expected_size else 720,
            )
            if parsed["boxes"]:
                neg_offenders.append((split, label.stem, parsed["boxes"]))
    if neg_offenders:
        print("  × %d 张负样本被标了框 —— 模型会把这些**背景物**学成目标！" % len(neg_offenders))
        for split, stem, boxes in neg_offenders[:12]:
            desc = "；".join(
                "%.0fx%.0f@(%.0f,%.0f)" % (box["w"], box["h"], box["x"], box["y"]) for box in boxes
            )
            print("     %-5s %s  %d 个框：%s" % (split, stem, len(boxes), desc))
        problems.append(
            "有 %d 张负样本被标了框（应为空标签）—— 会让模型把背景物当目标" % len(neg_offenders)
        )
    else:
        print("  √ 所有负样本都是空标签")

    # ---- 结论 ----
    print("\n【六】结论")
    if problems:
        print("  ❌ 有 %d 个必须修的问题：" % len(problems))
        for text in problems[:15]:
            print("     - %s" % text)
        if len(problems) > 15:
            print("     … 还有 %d 条" % (len(problems) - 15))
    else:
        print("  ✅ 没有硬性错误（配对、格式、划分、分辨率都通过）")
    if warnings:
        print("  ⚠ 建议复核 %d 条：" % len(warnings))
        for text in warnings:
            print("     - %s" % text)
    if not problems:
        print("\n  可以开始训练：dataset 目录就是 Ultralytics 标准结构，data.yaml 直接可用。")
    return 0 if not problems else 2


if __name__ == "__main__":
    raise SystemExit(main())
