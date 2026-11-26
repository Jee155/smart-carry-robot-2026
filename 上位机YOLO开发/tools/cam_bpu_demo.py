#!/usr/bin/env python3
"""cam_bpu_demo.py - "USB camera -> BPU -> output" prototype on RDK X5.

Purpose (documented in doc/bpu_env_report.md, step V-1):
  measure the REAL end-to-end frame rate of "V4L2 capture + BPU YOLO inference"
  on the board, and save one annotated frame so a human can eyeball the result.

It reuses the official pydev demo for pre/post processing and the stock model:
  /app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/  (YoloV11 class)
  yolo11n_detect_bayese_640x640_nv12.bin                      (int8, 640x640)

Nothing in the existing robot project is touched; the script is standalone.

Run on the board:
  python3 /tmp/cam_bpu_demo.py --device 0 --frames 120
  python3 /tmp/cam_bpu_demo.py --device 0 --frames 120 --detect-every 3
  python3 /tmp/cam_bpu_demo.py --device 0 --frames 120 --lock-exposure 157
"""

from __future__ import annotations

import argparse
import importlib.util
import subprocess
import sys
import time
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np

DEMO_DIR = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11"
DEFAULT_MODEL = DEMO_DIR + "/yolo11n_detect_bayese_640x640_nv12.bin"
DEFAULT_LABELS = DEMO_DIR + "/coco_classes.names"


def fourcc_value(text: str) -> int:
    """Encode 'MJPG' into the 32-bit value cv2 expects (works on cv2 4.x and 5.x)."""
    value = 0
    for index, char in enumerate(text[:4].ljust(4)):
        value |= ord(char) << (8 * index)
    return value


def fourcc_text(value: float) -> str:
    """Decode a cv2 FOURCC value back to text."""
    code = int(value)
    text = "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))
    return text if all(32 <= ord(c) < 127 for c in text) else "<%d>" % code


def load_demo_module() -> Any:
    """Import the official demo script as a module (its main() is __main__-guarded)."""
    sys.path.insert(0, "/app/pydev_demo")
    sys.path.insert(0, DEMO_DIR)
    spec = importlib.util.spec_from_file_location(
        "official_yolo11", DEMO_DIR + "/ultralytics_yolo11.py"
    )
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot load official demo module")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_labels(path: str) -> list[str]:
    """Read the COCO class names file (one name per line)."""
    try:
        with open(path, encoding="utf-8") as handle:
            return [line.strip() for line in handle if line.strip()]
    except OSError:
        return []


def run_ctl(args: list[str]) -> str:
    """Run a v4l2-ctl command and return its output (never raises)."""
    try:
        done = subprocess.run(args, capture_output=True, text=True, timeout=6)
        return (done.stdout or done.stderr).strip()
    except Exception as error:
        return "error: %s" % error


def lock_camera(device: str, exposure: int, gain: int) -> None:
    """Lock manual exposure + fixed white balance (required for stable ranging).

    Also disables ``exposure_dynamic_framerate``: with it enabled the camera lowers
    its frame rate to stretch the exposure time, which is what pinned this camera at
    ~15 FPS regardless of resolution (measured 2026-09-20).
    """
    print("locking camera controls (manual exposure %d, gain %d):" % (exposure, gain))
    for args in (
        ["v4l2-ctl", "-d", device, "-c", "auto_exposure=1"],
        ["v4l2-ctl", "-d", device, "-c", "exposure_dynamic_framerate=0"],
        ["v4l2-ctl", "-d", device, "-c", "exposure_time_absolute=%d" % exposure],
        ["v4l2-ctl", "-d", device, "-c", "white_balance_automatic=0"],
        ["v4l2-ctl", "-d", device, "-c", "gain=%d" % gain],
    ):
        output = run_ctl(args)
        print("  %-58s %s" % (" ".join(args[3:]), output.replace("\n", " ")))


def open_camera(
    device: str,
    width: int,
    height: int,
    fourcc: str,
    fps: int,
    buffersize: int = 4,
) -> cv2.VideoCapture | None:
    """Open the UVC camera through V4L2.

    ``buffersize`` matters a lot: with 1 (what the existing robot project sets) the
    driver cannot pipeline and the capture rate is cut to ~15 FPS; with 4 (or leaving
    the default) the same camera delivers a full 30 FPS at 1280x720 MJPG.
    """
    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not capture.isOpened():
        return None
    if fourcc:
        capture.set(cv2.CAP_PROP_FOURCC, fourcc_value(fourcc))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    if fps:
        capture.set(cv2.CAP_PROP_FPS, float(fps))
    if buffersize > 0:
        capture.set(cv2.CAP_PROP_BUFFERSIZE, float(buffersize))
    return capture


def describe_camera(cap: cv2.VideoCapture) -> None:
    """Print the settings that actually took effect."""
    print(
        "camera in use   : %dx%d  fourcc=%s  reported_fps=%.1f"
        % (
            int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            fourcc_text(cap.get(cv2.CAP_PROP_FOURCC)),
            cap.get(cv2.CAP_PROP_FPS),
        )
    )


def loadavg() -> str:
    """Current system load (1/5/15 min)."""
    try:
        with open("/proc/loadavg", encoding="utf-8") as handle:
            parts = handle.read().split()
        return " ".join(parts[0:3]) if parts else "?"
    except OSError:
        return "?"


def stats(name: str, samples: list[float]) -> float:
    """Print mean / median / max for a list of seconds, plus the equivalent FPS."""
    if not samples:
        print("%-26s (no samples)" % name)
        return 0.0
    array = np.asarray(samples, dtype=np.float64) * 1000.0
    mean_ms = float(array.mean())
    print(
        "%-26s mean=%7.2f ms  median=%7.2f ms  max=%7.2f ms  -> %6.1f FPS"
        % (name, mean_ms, float(np.median(array)), float(array.max()), 1000.0 / mean_ms)
    )
    return mean_ms


def draw_detections(
    frame: np.ndarray,
    boxes: np.ndarray,
    class_ids: np.ndarray,
    scores: np.ndarray,
    labels: list[str],
) -> np.ndarray:
    """Draw boxes with class names on a copy of the frame."""
    canvas = frame.copy()
    for index in range(len(boxes)):
        x1, y1, x2, y2 = [int(v) for v in boxes[index][:4]]
        class_id = int(class_ids[index])
        label = labels[class_id] if 0 <= class_id < len(labels) else str(class_id)
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
        caption = "%s %.2f" % (label, float(scores[index]))
        cv2.putText(
            canvas, caption, (x1, max(18, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
        )
    return canvas


def stage_capture(cap: cv2.VideoCapture, frames: int) -> tuple[list[float], np.ndarray | None]:
    """Stage A: pure capture throughput (no inference at all)."""
    samples: list[float] = []
    last: np.ndarray | None = None
    for _ in range(frames):
        start = time.perf_counter()
        ok, frame = cap.read()
        end = time.perf_counter()
        if not ok:
            break
        samples.append(end - start)
        last = frame
    return samples, last


def stage_pipeline(
    cap: cv2.VideoCapture,
    detector: Any,
    frames: int,
    detect_every: int,
    labels: list[str],
) -> tuple[list[float], list[float], list[float], int, np.ndarray | None]:
    """Stage B/C: capture + gated BPU inference.

    Returns (capture_times, infer_times, frame_times, detection_count, annotated_frame).
    """
    capture_times: list[float] = []
    infer_times: list[float] = []
    frame_times: list[float] = []
    detection_count = 0
    annotated: np.ndarray | None = None

    for index in range(frames):
        frame_start = time.perf_counter()
        ok, frame = cap.read()
        if not ok:
            break
        capture_end = time.perf_counter()

        if detect_every <= 1 or index % detect_every == 0:
            infer_start = time.perf_counter()
            tensor = detector.pre_process(frame)
            outputs = detector.forward(tensor)
            boxes, class_ids, scores = detector.post_process(
                outputs, frame.shape[1], frame.shape[0]
            )
            infer_end = time.perf_counter()
            infer_times.append(infer_end - infer_start)
            detection_count += len(boxes)
            annotated = draw_detections(frame, boxes, class_ids, scores, labels)
            inference_note = "  detections=%d" % len(boxes)
        else:
            inference_note = "  (gated: no inference)"

        frame_end = time.perf_counter()
        capture_times.append(capture_end - frame_start)
        frame_times.append(frame_end - frame_start)
        if index % 30 == 0:
            print(
                "  frame %4d  total=%6.1f ms%s"
                % (index, (frame_end - frame_start) * 1000.0, inference_note)
            )

    return capture_times, infer_times, frame_times, detection_count, annotated


def parse_args() -> argparse.Namespace:
    """Command line options."""
    parser = argparse.ArgumentParser(description="camera -> BPU -> output prototype (RDK X5)")
    parser.add_argument("--device", default="/dev/video0", help="camera device node")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fourcc", default="MJPG")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--model-path", default=DEFAULT_MODEL)
    parser.add_argument("--label-file", default=DEFAULT_LABELS)
    parser.add_argument("--frames", type=int, default=120, help="frames per stage")
    parser.add_argument(
        "--detect-every", type=int, default=3, help="gate: run inference every N frames"
    )
    parser.add_argument(
        "--lock-exposure", type=int, default=None, help="lock manual exposure (1..5000)"
    )
    parser.add_argument("--gain", type=int, default=0)
    parser.add_argument("--save", default="/tmp/cam_bpu_result.jpg")
    parser.add_argument(
        "--capture-only",
        action="store_true",
        help="only measure capture throughput, skip BPU stages",
    )
    parser.add_argument(
        "--buffersize",
        type=int,
        default=4,
        help="V4L2 driver queue depth (1 caps capture at ~15 FPS)",
    )
    return parser.parse_args()


def main() -> int:
    """Entry point."""
    args = parse_args()
    print("=" * 78)
    print(
        "camera -> BPU prototype   device=%s  %dx%d %s"
        % (args.device, args.width, args.height, args.fourcc)
    )
    print("=" * 78)

    if args.lock_exposure is not None:
        lock_camera(args.device, args.lock_exposure, args.gain)
        print(
            "  auto_exposure now       : %s"
            % run_ctl(["v4l2-ctl", "-d", args.device, "-c", "auto_exposure"])
        )
        print(
            "  exposure_time_absolute  : %s"
            % run_ctl(["v4l2-ctl", "-d", args.device, "-c", "exposure_time_absolute"])
        )
        print(
            "  white_balance_automatic : %s"
            % run_ctl(["v4l2-ctl", "-d", args.device, "-c", "white_balance_automatic"])
        )

    cap = open_camera(args.device, args.width, args.height, args.fourcc, args.fps, args.buffersize)
    if cap is None:
        print("cannot open camera %s" % args.device)
        return 2
    describe_camera(cap)
    print("buffersize      : %d" % args.buffersize)
    print("loadavg before  : %s" % loadavg())

    for _ in range(10):  # let auto-exposure settle / drain the queue
        cap.read()

    print("-" * 78)
    print("stage A: pure capture (%d frames)" % args.frames)
    capture_only, last_frame = stage_capture(cap, args.frames)
    stats("capture only", capture_only)

    if args.capture_only:
        cap.release()
        fps = 1.0 / float(np.mean(capture_only)) if capture_only else 0.0
        print("=" * 78)
        print("capture-only: %dx%d %s -> %.1f FPS" % (args.width, args.height, args.fourcc, fps))
        return 0

    print("-" * 78)
    print("loading BPU model: %s" % args.model_path.split("/")[-1])
    load_start = time.perf_counter()
    demo = load_demo_module()
    detector = demo.YoloV11(SimpleNamespace(model_path=args.model_path, score_thres=0.25))
    try:
        detector.set_scheduling_params(priority=0, bpu_cores=[0])
    except Exception as error:
        print("  [warn] set_scheduling_params: %s" % error)
    print(
        "model loaded in %.2f s, input %dx%d"
        % (time.perf_counter() - load_start, detector.input_W, detector.input_H)
    )
    labels = load_labels(args.label_file)

    print("-" * 78)
    print("stage B: every frame (%d frames)" % args.frames)
    cap_b, inf_b, tot_b, det_b, annotated = stage_pipeline(cap, detector, args.frames, 1, labels)
    stats("capture part (per frame)", cap_b)
    stats("inference part (per frame)", inf_b)
    stats("frame total (end to end)", tot_b)
    print("  detections in stage B: %d" % det_b)

    print("-" * 78)
    print("stage C: gated 1/%d (%d frames)" % (args.detect_every, args.frames))
    cap_c, inf_c, tot_c, det_c, annotated_c = stage_pipeline(
        cap, detector, args.frames, args.detect_every, labels
    )
    stats("capture part (per frame)", cap_c)
    stats("inference part (detect frames)", inf_c)
    stats("frame total (end to end)", tot_c)
    print("  detections in stage C: %d over %d inferenced frames" % (det_c, len(inf_c)))

    print("-" * 78)
    print("loadavg after   : %s" % loadavg())
    saved = annotated_c if annotated_c is not None else annotated
    if saved is None:
        saved = last_frame
    if saved is not None:
        cv2.imwrite(args.save, saved)
        print("annotated frame saved to %s" % args.save)
    cap.release()
    print("=" * 78)
    print("SUMMARY")
    print("  camera                : %dx%d %s" % (args.width, args.height, args.fourcc))
    if capture_only:
        print("  A pure capture        : %6.1f FPS" % (1.0 / float(np.mean(capture_only))))
    if tot_b:
        print("  B capture+infer every : %6.1f FPS" % (1.0 / float(np.mean(tot_b))))
    if tot_c:
        print(
            "  C capture+infer 1/%d   : %6.1f FPS"
            % (args.detect_every, 1.0 / float(np.mean(tot_c)))
        )
    print("=" * 78)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
