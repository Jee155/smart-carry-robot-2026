"""诊断画面偏色：在**不改任何相机控件**的前提下，逐「后端 × 像素格式」抓帧比较颜色。

背景（2026-09-20 需求方反馈）：
  * 「我这个 USB 摄像头的默认参数很好用」→ 启动时**不得**改动相机任何控件；
  * 「画面默认颜色偏绿」→ 需要定位是相机本身的默认白平衡如此，
    还是我们代码里的某个动作（强制 MJPG / 后端 / 分辨率）造成的。

本脚本只做两件事：
  1) 打开相机（仅在需要时设置分辨率与像素格式，**绝不写曝光/增益/亮度/对比度/饱和度/白平衡**）；
  2) 抓帧统计颜色，并把每个组合的样张存到 ``doc/colour_probe/``，供人眼核对。

用法::

    .venv\\Scripts\\python.exe tools\\probe_colour.py --device 1
    .venv\\Scripts\\python.exe tools\\probe_colour.py --device 1 --width 640 --height 480
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_core import fourcc_text, fourcc_value, opencv_logging

#: 只读取、绝不写入的控件（用于判断"相机默认参数"当前是什么）
READONLY_CONTROLS = (
    "AUTO_EXPOSURE",
    "EXPOSURE",
    "GAIN",
    "BRIGHTNESS",
    "CONTRAST",
    "SATURATION",
    "HUE",
    "SHARPNESS",
    "GAMMA",
    "WB_TEMPERATURE",
    "AUTO_WB",
    "POWER_LINE_FREQUENCY",
    "BACKLIGHT",
    "WHITE_BALANCE_BLUE_U",
    "WHITE_BALANCE_RED_V",
)

BACKENDS = (("MSMF", cv2.CAP_MSMF), ("DSHOW", cv2.CAP_DSHOW))
FORMATS = ("", "MJPG", "YUY2")


def read_controls(cap: cv2.VideoCapture) -> dict[str, float]:
    """读一遍控件当前值（只 get，不 set）。"""
    values: dict[str, float] = {}
    for name in READONLY_CONTROLS:
        prop = getattr(cv2, "CAP_PROP_" + name, None)
        if prop is None:
            continue
        try:
            values[name.lower()] = round(float(cap.get(prop)), 2)
        except Exception:
            continue
    return values


def colour_stats(frame: np.ndarray) -> dict[str, Any]:
    """颜色统计：通道均值 + 偏色比 + 灰度世界所需增益。"""
    small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA)
    b, g, r = (float(small[:, :, i].mean()) for i in range(3))
    eps = 1e-6
    gray = (b + g + r) / 3.0
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    return {
        "mean_b": round(b, 1),
        "mean_g": round(g, 1),
        "mean_r": round(r, 1),
        "chroma": round(float(hsv[:, :, 1].mean()), 1),
        # >1 表示该通道偏多（画面偏这个颜色）
        "g_over_r": round(g / (r + eps), 3),
        "g_over_b": round(g / (b + eps), 3),
        "r_over_b": round(r / (b + eps), 3),
        # 灰度世界假设下，把画面拉回中性需要给各通道乘的系数
        "fix_b": round(gray / (b + eps), 3),
        "fix_g": round(gray / (g + eps), 3),
        "fix_r": round(gray / (r + eps), 3),
    }


def try_combo(
    device: int, backend_name: str, flag: int, fourcc: str, width: int, height: int, outdir: Path
) -> dict[str, Any]:
    """打开一个「后端 × 格式」组合，抓帧统计并存样张。"""
    result: dict[str, Any] = {
        "backend": backend_name,
        "fourcc_requested": fourcc or "native",
    }
    cap = cv2.VideoCapture(device, flag)
    if not cap.isOpened():
        cap.release()
        result["error"] = "打不开"
        return result
    try:
        if fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, fourcc_value(fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
        cap.set(cv2.CAP_PROP_FPS, 30.0)

        frames: list[np.ndarray] = []
        for _ in range(30):  # 预热（自动曝光/自动白平衡收敛）
            ok, frame = cap.read()
            if not ok:
                break
        for _ in range(8):
            ok, frame = cap.read()
            if not ok:
                break
            frames.append(frame)
        if not frames:
            result["error"] = "抓不到帧"
            return result

        first = frames[0]
        result["actual_fourcc"] = fourcc_text(cap.get(cv2.CAP_PROP_FOURCC))
        result["actual_size"] = "%dx%d" % (first.shape[1], first.shape[0])
        result["controls"] = read_controls(cap)

        stats = [colour_stats(f) for f in frames]
        result["colour"] = {
            key: round(float(np.mean([s[key] for s in stats])), 1 if key.startswith("mean") else 3)
            for key in stats[0]
        }
        tag = "%s_%s_%dx%d" % (
            backend_name.lower(),
            (fourcc or "native").lower(),
            first.shape[1],
            first.shape[0],
        )
        outdir.mkdir(parents=True, exist_ok=True)
        path = outdir / (tag + ".png")
        cv2.imwrite(str(path), frames[-1])
        result["sample"] = path.as_posix()
    finally:
        cap.release()
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description="诊断画面偏色（不改任何相机控件）")
    parser.add_argument("--device", type=int, default=1, help="相机序号（0=笔记本内置，1=USB）")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--outdir", default="doc/colour_probe")
    parser.add_argument("--json", default="doc/colour_probe.json")
    args = parser.parse_args()

    _getter, setter = opencv_logging()
    if setter is not None:
        setter(0)  # 只留致命错误，别被后端的噪声日志淹没
    outdir = Path(args.outdir)
    reports = []
    for backend_name, flag in BACKENDS:
        for fourcc in FORMATS:
            report = try_combo(
                args.device, backend_name, flag, fourcc, args.width, args.height, outdir
            )
            reports.append(report)
            if "error" in report:
                print("%-6s %-7s → %s" % (backend_name, fourcc or "native", report["error"]))
                continue
            c = report["colour"]
            print(
                "%-6s %-7s → %-9s %-10s B=%5.1f G=%5.1f R=%5.1f | G/R=%.3f G/B=%.3f | 偏色修正 ×(%.3f, %.3f, %.3f)"
                % (
                    backend_name,
                    fourcc or "native",
                    report["actual_fourcc"],
                    report["actual_size"],
                    c["mean_b"],
                    c["mean_g"],
                    c["mean_r"],
                    c["g_over_r"],
                    c["g_over_b"],
                    c["fix_b"],
                    c["fix_g"],
                    c["fix_r"],
                )
            )

    out = Path(args.json)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n原始数据：%s\n样张目录：%s" % (out, outdir))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
