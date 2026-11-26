#!/usr/bin/env python3
"""BPU performance probe on RDK X5 (read-only, uses the official pydev demo).

Measures, for the stock yolo11n 640x640 int8 model shipped on the board:
  * pure BPU forward latency
  * end-to-end latency (preprocess + forward + postprocess)
This tells us whether ">=15 FPS end to end" is realistic.

Run on the board:  python3 /tmp/probe_bpu_perf.py
"""

from __future__ import annotations

import importlib.util
import sys
import time
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np

DEMO_DIR = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11"
MODEL = DEMO_DIR + "/yolo11n_detect_bayese_640x640_nv12.bin"
IMG = DEMO_DIR + "/kite.jpg"
LOOPS = 50
WARMUP = 5

sys.path.insert(0, "/app/pydev_demo")
sys.path.insert(0, DEMO_DIR)


def load_demo_module() -> Any:
    """Import the official demo script as a module (its main() is __main__-guarded)."""
    spec = importlib.util.spec_from_file_location(
        "official_yolo11", DEMO_DIR + "/ultralytics_yolo11.py"
    )
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot load demo module")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def describe_runtime() -> None:
    """Report which runtime module is actually used."""
    try:
        import hbm_runtime

        print("hbm_runtime      :", getattr(hbm_runtime, "__file__", "?"))
    except Exception as error:
        print("hbm_runtime      : NOT IMPORTABLE (%s)" % error)
    try:
        import hobot_dnn

        print("hobot_dnn        :", getattr(hobot_dnn, "__file__", "?"))
    except Exception as error:
        print("hobot_dnn        : NOT IMPORTABLE (%s)" % error)
    print("python           :", sys.version.split()[0])
    print("opencv           :", cv2.__version__)


def report(name: str, samples: list[float]) -> float:
    """Print mean/min/max latency and the equivalent FPS."""
    array = np.asarray(samples, dtype=np.float64) * 1000.0
    mean_ms = float(array.mean())
    print(
        "%-24s mean=%7.2f ms  min=%7.2f ms  max=%7.2f ms  -> %6.1f FPS"
        % (name, mean_ms, float(array.min()), float(array.max()), 1000.0 / mean_ms)
    )
    return mean_ms


def main() -> int:
    """Entry point."""
    print("=" * 72)
    print("BPU perf probe - %s" % MODEL.split("/")[-1])
    print("=" * 72)
    describe_runtime()

    demo = load_demo_module()
    options = SimpleNamespace(model_path=MODEL, score_thres=0.25)
    detector = demo.YoloV11(options)
    try:
        detector.set_scheduling_params(priority=0, bpu_cores=[0])
    except Exception as error:
        print("set_scheduling_params failed:", error)

    image = cv2.imread(IMG)
    if image is None:
        print("cannot read test image:", IMG)
        return 2
    height, width = image.shape[:2]
    print("model input      : %dx%d" % (detector.input_W, detector.input_H))
    print("test image       : %dx%d" % (width, height))
    print("loops            : %d (warmup %d)" % (LOOPS, WARMUP))

    for _ in range(WARMUP):
        detector.forward(detector.pre_process(image))

    forward_times: list[float] = []
    full_times: list[float] = []
    for _ in range(LOOPS):
        start = time.perf_counter()
        tensor = detector.pre_process(image)
        mid = time.perf_counter()
        outputs = detector.forward(tensor)
        after_forward = time.perf_counter()
        detector.post_process(outputs, width, height)
        end = time.perf_counter()
        forward_times.append(after_forward - mid)
        full_times.append(end - start)

    print("-" * 72)
    forward_ms = report("BPU forward only", forward_times)
    full_ms = report("pre + forward + post", full_times)
    print("-" * 72)
    print("pre+post overhead: %.2f ms" % (full_ms - forward_ms))
    print(
        "verdict          : %s" % ("OK for >=15 FPS" if full_ms <= 66.0 else "TOO SLOW for 15 FPS")
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
