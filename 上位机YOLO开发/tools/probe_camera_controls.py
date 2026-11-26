#!/usr/bin/env python3
"""probe_camera_controls.py — 实测相机可调控件与后端性能（Windows / Linux 通用）

为什么要这个脚本：不同平台、不同后端、不同相机对「曝光/增益/亮度/对比度/色温」的
支持程度**完全不一样**，而且 OpenCV 在 Windows 上拿到的是另一套单位（DSHOW 的曝光是
-13~-1 的对数刻度，Linux V4L2 是 1~5000 的绝对时间）。凭猜写 UI 必然做成"滑条没用"。

本脚本对每个后端 × 每个设备：
  1. 测实际帧率；
  2. 逐个控件：读当前值 → 试设几个候选值 → 读回 → **并抓帧比较画面亮度是否真的变化**；
  3. 输出 JSON，用来决定 UI 里滑块的范围与是否可用。

用法：
    python tools/probe_camera_controls.py --devices 0 1 --backends dshow msmf
    python tools/probe_camera_controls.py --devices 0 --backends default --frames 40
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from pathlib import Path
from typing import Any

import cv2


def fourcc_value(text: str) -> int:
    """把 'MJPG' 编成 cv2 需要的 32 位整数。"""
    value = 0
    for index, char in enumerate(text[:4].ljust(4)):
        value |= ord(char) << (8 * index)
    return value


BACKENDS: dict[str, int] = {
    "dshow": cv2.CAP_DSHOW,
    "msmf": cv2.CAP_MSMF,
    "v4l2": cv2.CAP_V4L2,
    "any": cv2.CAP_ANY,
}

#: 探测控件时用的候选值（按平台给，因为单位不同）
CANDIDATES_WINDOWS: dict[str, list[float]] = {
    "AUTO_EXPOSURE": [0.25, 0.75],
    "EXPOSURE": [-13.0, -7.0, -1.0],
    "GAIN": [0.0, 60.0, 128.0],
    "BRIGHTNESS": [0.0, 128.0, 255.0],
    "CONTRAST": [0.0, 128.0, 255.0],
    "SATURATION": [0.0, 128.0, 255.0],
    "WB_TEMPERATURE": [2800.0, 4600.0, 6500.0],
    "AUTO_WB": [0.0, 1.0],
    "SHARPNESS": [0.0, 128.0, 255.0],
}
CANDIDATES_LINUX: dict[str, list[float]] = {
    "AUTO_EXPOSURE": [1.0, 3.0],
    "EXPOSURE": [50.0, 200.0, 800.0],
    "GAIN": [0.0, 50.0, 100.0],
    "BRIGHTNESS": [-64.0, 0.0, 64.0],
    "CONTRAST": [0.0, 32.0, 64.0],
    "SATURATION": [0.0, 64.0, 128.0],
    "WB_TEMPERATURE": [2800.0, 4600.0, 6500.0],
    "AUTO_WB": [0.0, 1.0],
}


def luma(cap: cv2.VideoCapture, frames: int = 5) -> float:
    """连读几帧求平均亮度（用来判断某个控件是否真的影响画面）。"""
    values: list[float] = []
    for _ in range(frames):
        ok, frame = cap.read()
        if ok and frame is not None:
            values.append(float(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).mean()))
    return round(sum(values) / len(values), 2) if values else -1.0


def measure_fps(cap: cv2.VideoCapture, frames: int) -> float:
    """实测帧率。"""
    for _ in range(5):
        cap.read()
    stamps: list[float] = []
    for _ in range(frames):
        ok, _frame = cap.read()
        if not ok:
            break
        stamps.append(time.perf_counter())
    if len(stamps) < 3:
        return 0.0
    intervals = [b - a for a, b in itertools.pairwise(stamps)]
    mean = sum(intervals) / len(intervals)
    return round(1.0 / mean, 1) if mean > 0 else 0.0


def open_camera(index: int, backend: int, width: int, height: int) -> cv2.VideoCapture | None:
    """按指定后端打开相机。"""
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, fourcc_value("MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    return cap


def probe_controls(cap: cv2.VideoCapture, candidates: dict[str, list[float]]) -> dict[str, Any]:
    """逐个控件试探：能不能设、设了画面亮度变不变。"""
    report: dict[str, Any] = {}
    for name, values in candidates.items():
        prop = getattr(cv2, "CAP_PROP_" + name, None)
        if prop is None:
            continue
        before = float(cap.get(prop))
        trials: list[dict[str, Any]] = []
        for value in values:
            accepted = bool(cap.set(prop, value))
            time.sleep(0.2)
            readback = float(cap.get(prop))
            trials.append(
                {
                    "set_to": value,
                    "set_accepted": accepted,
                    "readback": round(readback, 3),
                    "changed": abs(readback - before) > 1e-6,
                    "luma_after": luma(cap, 3),
                }
            )
        cap.set(prop, before)
        time.sleep(0.1)
        report[name] = {"before": round(before, 3), "trials": trials}
    return report


def probe(index: int, backend_name: str, width: int, height: int, frames: int) -> dict[str, Any]:
    """探测单个「设备 × 后端」组合。"""
    backend = BACKENDS[backend_name]
    result: dict[str, Any] = {"device": index, "backend": backend_name, "opened": False}
    cap = open_camera(index, backend, width, height)
    if cap is None:
        result["error"] = "打不开"
        return result
    result["opened"] = True
    result["actual"] = "%dx%d" % (
        int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
        int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
    )
    result["reported_fps"] = round(float(cap.get(cv2.CAP_PROP_FPS)), 1)
    result["fps"] = measure_fps(cap, frames)
    result["luma_default"] = luma(cap, 5)

    # 再测一次：切手动曝光 + 短曝光。
    # 自动曝光在偏暗环境会自己拉长曝光时间 → 帧率下滑（Linux 上实测 30→16，Windows 同理）。
    auto_prop = getattr(cv2, "CAP_PROP_AUTO_EXPOSURE", None)
    exp_prop = getattr(cv2, "CAP_PROP_EXPOSURE", None)
    if auto_prop is not None and exp_prop is not None:
        manual_value = 0.25 if sys.platform.startswith("win") else 1.0
        cap.set(auto_prop, manual_value)
        cap.set(exp_prop, -6.0 if sys.platform.startswith("win") else 150.0)
        time.sleep(0.4)
        result["fps_locked"] = measure_fps(cap, frames)
        result["luma_locked"] = luma(cap, 5)

    candidates = CANDIDATES_WINDOWS if sys.platform.startswith("win") else CANDIDATES_LINUX
    result["controls"] = probe_controls(cap, candidates)
    cap.release()
    return result


def main() -> int:
    """入口。"""
    parser = argparse.ArgumentParser(description="实测相机控件与后端性能")
    parser.add_argument("--devices", nargs="+", type=int, default=[0])
    parser.add_argument("--backends", nargs="+", default=["dshow", "msmf"], choices=list(BACKENDS))
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--frames", type=int, default=30, help="测帧率用的帧数")
    parser.add_argument("--out", default="", help="把 JSON 报告写到该路径")
    args = parser.parse_args()
    for stream in (sys.stdout, sys.stderr):  # Windows 控制台默认 GBK，中文会直接崩
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is not None:
            reconfigure(encoding="utf-8", errors="replace")

    previous = None
    setter = getattr(getattr(cv2, "utils", None), "logging", None)
    setter = getattr(setter, "setLogLevel", None) if setter is not None else None
    if setter is not None:
        setter(0)
    else:
        previous = None

    reports: list[dict[str, Any]] = []
    for index in args.devices:
        for backend_name in args.backends:
            print("=" * 72)
            print("设备 %d × 后端 %s" % (index, backend_name))
            print("=" * 72)
            entry = probe(index, backend_name, args.width, args.height, args.frames)
            reports.append(entry)
            if not entry.get("opened"):
                print("  打不开（%s）" % entry.get("error", "?"))
                continue
            print(
                "  实际输出 : %s   标称 %.1f fps   实测 %.1f fps"
                % (entry["actual"], entry["reported_fps"], entry["fps"])
            )
            if "fps_locked" in entry:
                print(
                    "  锁定手动曝光后 : 实测 %.1f fps   亮度 %s   <<< 自动→手动 的差别"
                    % (entry["fps_locked"], entry.get("luma_locked"))
                )
            print("  默认亮度 : %s" % entry["luma_default"])
            for name, data in entry["controls"].items():
                trials = data["trials"]
                luma_values = [t["luma_after"] for t in trials if t["luma_after"] >= 0]
                spread = (max(luma_values) - min(luma_values)) if luma_values else 0.0
                if spread >= 8:
                    verdict = "[OK] 影响画面"
                elif any(t["changed"] for t in trials):
                    verdict = "[~~] 只改读数，不影响画面"
                else:
                    verdict = "[NO] 完全无效"
                detail = "  ".join(
                    "set %-8s → 读回 %-9s 亮度 %s" % (t["set_to"], t["readback"], t["luma_after"])
                    for t in trials
                )
                print(
                    "    %-16s 初始 %-9s %s   [亮度跨度 %.1f]"
                    % (name, data["before"], verdict, spread)
                )
                print("        %s" % detail)
    print()
    print("=" * 72)
    if args.out:
        Path(args.out).write_text(
            json.dumps(reports, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print("报告已写入：%s" % args.out)
    _ = previous
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
