#!/usr/bin/env python3
"""probe_capture_cv2.py - why is OpenCV capture slower than the driver?

The driver (v4l2-ctl --stream-mmap) delivers 28.4 FPS for 1280x720 MJPG on this board,
but cv2.VideoCapture().read() only reached ~15 FPS. This script isolates the cause:
  * CAP_PROP_BUFFERSIZE (1 = no pipelining, the setting the existing robot project uses)
  * pixel format (MJPG = CPU jpeg decode vs YUYV = raw copy)
  * whether this OpenCV build has GStreamer / hardware path available

Run on the board:  python3 /tmp/probe_capture_cv2.py
"""

from __future__ import annotations

import time

import cv2
import numpy as np

DEVICE = "/dev/video0"


def fourcc_value(text: str) -> int:
    """Encode 'MJPG' the way cv2 expects it (version independent)."""
    value = 0
    for index, char in enumerate(text[:4].ljust(4)):
        value |= ord(char) << (8 * index)
    return value


def bench(
    width: int, height: int, fourcc: str, buffersize: int, frames: int = 80
) -> tuple[float, int, int]:
    """Measure capture FPS for one configuration; returns (fps, actual_w, actual_h)."""
    capture = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
    if not capture.isOpened():
        return 0.0, 0, 0
    if fourcc:
        capture.set(cv2.CAP_PROP_FOURCC, fourcc_value(fourcc))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    capture.set(cv2.CAP_PROP_FPS, 30.0)
    if buffersize > 0:
        capture.set(cv2.CAP_PROP_BUFFERSIZE, float(buffersize))
    for _ in range(10):
        capture.read()
    samples: list[float] = []
    for _ in range(frames):
        start = time.perf_counter()
        ok, _frame = capture.read()
        end = time.perf_counter()
        if not ok:
            break
        samples.append(end - start)
    actual_w = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    capture.release()
    if not samples:
        return 0.0, actual_w, actual_h
    return 1.0 / float(np.mean(samples)), actual_w, actual_h


def main() -> int:
    """Entry point."""
    info = cv2.getBuildInformation()
    print("=" * 78)
    print("OpenCV build backends")
    print("=" * 78)
    for line in info.splitlines():
        stripped = line.strip()
        if stripped.startswith(
            ("GStreamer", "v4l", "V4L", "FFMPEG", "JPEG", "Parallel framework", "OpenCL")
        ):
            print("  " + stripped)
    print("  cv2.__version__ =", cv2.__version__)

    print("=" * 78)
    print("capture benchmark (80 frames each, after 10 warmup frames)")
    print("=" * 78)
    cases = [
        (1280, 720, "MJPG", 1),
        (1280, 720, "MJPG", 4),
        (1280, 720, "MJPG", 0),
        (640, 480, "MJPG", 1),
        (640, 480, "MJPG", 4),
        (640, 480, "YUYV", 1),
        (640, 480, "YUYV", 4),
        (1280, 720, "YUYV", 4),
    ]
    for width, height, fourcc, buffersize in cases:
        fps, actual_w, actual_h = bench(width, height, fourcc, buffersize)
        print(
            "  %4dx%-4d %-5s buffersize=%-2d -> actual %4dx%-4d  %6.1f FPS"
            % (width, height, fourcc, buffersize, actual_w, actual_h, fps)
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
