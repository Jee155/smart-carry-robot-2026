#!/usr/bin/env python3
"""infer_images_on_board.py — 在 RDK X5 上用**自训的 int8 模型**对图片做检测（板端功能验证）

为什么需要它：``tools/cam_bpu_demo.py`` 只吃相机（/dev/video0），而相机现在插在笔记本上。
本脚本复用官方 demo 的检测器（``ultralytics_yolo11.py`` 里的 ``YoloV11``：
pre_process / forward / post_process），把输入换成**图片文件**，
用来确认"量化后的 .bin 在板上真的能把黑柱框出来、且对负样本不乱框"。

用法（在板上执行）::

    python3 infer_images_on_board.py \
        --model /root/VisualBot3/models/black_cylinder_bayese_640x640_nv12.bin \
        --labels /root/VisualBot3/models/black_cylinder.names \
        --images /tmp/cyl_test/tr_0250mm_C_1t_s1_a0_g1_001.jpg /tmp/cyl_test/tr_1300mm_C_1t_s1_a0_g1_001.jpg \
        --save-dir /tmp/cyl_out
"""

from __future__ import annotations

import argparse
import importlib.util
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cv2

DEMO_DIR = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11"


def load_demo_module() -> Any:
    """按路径加载官方 demo 模块（它的 main() 有 __main__ 保护，import 不会执行推理）。"""
    sys.path.insert(0, "/app/pydev_demo")
    sys.path.insert(0, DEMO_DIR)
    spec = importlib.util.spec_from_file_location("official_yolo11", DEMO_DIR + "/ultralytics_yolo11.py")
    if spec is None or spec.loader is None:
        raise RuntimeError("加载官方 demo 模块失败：%s" % DEMO_DIR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_labels(path: str) -> list[str]:
    """读类别名文件（每行一个）。"""
    with open(path, encoding="utf-8") as handle:
        return [line.strip() for line in handle if line.strip()]


def main() -> int:
    parser = argparse.ArgumentParser(description="在板上用自训模型对图片做检测")
    parser.add_argument("--model", required=True, help="量化后的 .bin")
    parser.add_argument("--labels", required=True, help="类别名文件（一行一个）")
    parser.add_argument("--images", nargs="+", required=True, help="一张或多张图片")
    parser.add_argument("--save-dir", default="/tmp/cyl_out", help="标注结果保存目录")
    parser.add_argument("--score-thres", type=float, default=0.25)
    parser.add_argument("--repeat", type=int, default=5, help="每张重复推理几次取平均耗时")
    args = parser.parse_args()

    labels = load_labels(args.labels)
    print("=" * 74)
    print("板上推理（图片输入）")
    print("  模型  : %s" % args.model)
    print("  类别  : %s" % labels)
    print("  阈值  : %.2f" % args.score_thres)
    print("=" * 74)

    demo = load_demo_module()
    start = time.perf_counter()
    detector = demo.YoloV11(SimpleNamespace(model_path=args.model, score_thres=args.score_thres))
    try:
        detector.set_scheduling_params(priority=0, bpu_cores=[0])
    except Exception as error:  # 调度参数设置失败不影响推理
        print("  [warn] set_scheduling_params: %s" % error)
    print("模型加载耗时 %.2f s，输入 %dx%d" % (time.perf_counter() - start, detector.input_W, detector.input_H))

    out_dir = Path(args.save_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    total_detections = 0

    for index, path in enumerate(args.images):
        frame = cv2.imread(path)
        if frame is None:
            print("\n[%d] 读不出图片：%s" % (index + 1, path))
            continue
        height, width = frame.shape[:2]
        print("\n[%d] %s  (%dx%d)" % (index + 1, Path(path).name, width, height))

        timings = []
        boxes: Any = None
        class_ids: Any = None
        scores: Any = None
        for _ in range(max(1, args.repeat)):
            t0 = time.perf_counter()
            tensor = detector.pre_process(frame)
            outputs = detector.forward(tensor)
            boxes, class_ids, scores = detector.post_process(outputs, width, height)
            timings.append((time.perf_counter() - t0) * 1000.0)

        average = sum(timings) / len(timings)
        print("     推理 %.2f ms/帧（%d 次平均）→ 理论上限 %.1f FPS" % (
            average, len(timings), 1000.0 / average if average > 0 else 0.0
        ))
        print("     检出 %d 个目标" % len(boxes))
        for box, class_id, score in zip(boxes, class_ids, scores, strict=True):
            x1, y1, x2, y2 = [float(v) for v in box]
            name = labels[int(class_id)] if int(class_id) < len(labels) else str(int(class_id))
            print("       %-16s conf=%.3f  框=(%.0f,%.0f)-(%.0f,%.0f)  %.0fx%.0f px  高宽比 %.2f" % (
                name, float(score), x1, y1, x2, y2, x2 - x1, y2 - y1,
                (y2 - y1) / max(x2 - x1, 1.0),
            ))
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            cv2.putText(frame, "%s %.2f" % (name, float(score)), (int(x1), max(int(y1) - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        total_detections += len(boxes)
        target = out_dir / ("pred_" + Path(path).name)
        cv2.imwrite(str(target), frame)
        print("     标注图：%s" % target)

    print("\n" + "=" * 74)
    print("合计检出 %d 个目标；标注图在 %s" % (total_detections, out_dir))
    print("=" * 74)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
