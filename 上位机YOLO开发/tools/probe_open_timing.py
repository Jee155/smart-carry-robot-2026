"""probe_open_timing.py — 量"打开相机"到底要多久、哪个后端能开

用途：判断相机是不是处于**卡住**状态（例如上一次程序被强杀、或两个进程抢设备的后果）。

每个后端都在**独立线程里限时**尝试（默认 12 秒），超时就放弃并继续下一个 ——
因为 Windows 上 MSMF 打开一个不响应/被占用的设备**可能无限期阻塞**，
而 OpenCV 没有提供打开超时。这样即使某个后端挂死，也能拿到其余后端的结论。

用法::

    .venv\\Scripts\\python.exe tools\\probe_open_timing.py --device 1
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path
from typing import Any

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_core import opencv_logging

BACKENDS = (
    ("MSMF", cv2.CAP_MSMF),
    ("DSHOW", cv2.CAP_DSHOW),
    ("ANY", cv2.CAP_ANY),
)


def try_backend(source: int, name: str, flag: int, timeout: float, size: tuple[int, int]) -> dict[str, Any]:
    """在一个独立线程里限时"打开 + 读一帧"，返回耗时与结果。"""
    box: dict[str, Any] = {"done": False}

    def work() -> None:
        try:
            start = time.perf_counter()
            cap = cv2.VideoCapture(source, flag)
            box["open_ms"] = (time.perf_counter() - start) * 1000
            box["opened"] = bool(cap.isOpened())
            if box["opened"]:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(size[0]))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(size[1]))
                start = time.perf_counter()
                ok, frame = cap.read()
                box["read_ms"] = (time.perf_counter() - start) * 1000
                box["frame"] = bool(ok and frame is not None)
                box["shape"] = tuple(frame.shape) if frame is not None else None
            cap.release()
        except Exception as error:  # 驱动层异常也要报出来，不能吞
            box["error"] = str(error)
        box["done"] = True

    worker = threading.Thread(target=work, daemon=True)
    worker.start()
    worker.join(timeout)
    box["timeout"] = not box["done"]
    return box


def main() -> int:
    parser = argparse.ArgumentParser(description="测打开相机的耗时（逐后端限时）")
    parser.add_argument("--device", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=12.0, help="每个后端的限时（秒）")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    args = parser.parse_args()

    _getter, setter = opencv_logging()
    if setter is not None:
        setter(0)

    print("测试设备 %d（每个后端限时 %.0f 秒）" % (args.device, args.timeout), flush=True)
    for name, flag in BACKENDS:
        box = try_backend(args.device, name, flag, args.timeout, (args.width, args.height))
        if box["timeout"]:
            print("%-6s → **超时 %.0f 秒仍未返回**（驱动层卡住）" % (name, args.timeout), flush=True)
            continue
        if "error" in box:
            print("%-6s → 异常：%s" % (name, box["error"]), flush=True)
            continue
        if not box.get("opened"):
            print("%-6s → 打不开（耗时 %.0f ms）" % (name, box.get("open_ms", -1)), flush=True)
            continue
        print(
            "%-6s → 打开成功（%.0f ms）｜读一帧 %s（%.0f ms）%s"
            % (
                name,
                box.get("open_ms", -1),
                "成功" if box.get("frame") else "失败",
                box.get("read_ms", -1),
                box.get("shape", ""),
            ),
            flush=True,
        )
    print("\n判读：", flush=True)
    print("  * 全都超时/打不开 → 相机处于卡住状态，**拔下来重插**（或换 USB 口）即可恢复；", flush=True)
    print("  * 只有 MSMF 卡、DSHOW 能开 → 以后打开相机要限时并回退到 DSHOW；", flush=True)
    print("  * 都能开 → 相机本身没问题，卡死是程序里两个地方同时抢设备导致的。", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
