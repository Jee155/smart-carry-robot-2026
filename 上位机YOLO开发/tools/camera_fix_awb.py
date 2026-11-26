"""把相机的自动白平衡恢复为「开」（= 相机原本的默认），并验证画面颜色。

背景（2026-09-20）：需求方反馈「画面默认颜色偏绿」。实测定位到根因 ——
相机的 **自动白平衡被关掉了**、白平衡固定在 6500K：

    auto_wb = 0, wb_temperature = 6500  → B=36  G=143  R=98   G/R=1.46（偏绿）
    auto_wb = 1（打开）                → B=139 G=143 R=148  G/R=0.96（中性）

而把它关掉的是**我们自己的控件探测**（探测时在 MSMF 后端读到无效值 −1，
恢复阶段又把 −1 写了回去）。本脚本用来修复，并可作为日后的救援工具
（相机重新插拔后 UVC 控件会回到出厂值，需要时重跑一次即可）。

用法::

    .venv\\Scripts\\python.exe tools\\camera_fix_awb.py            # 打开自动白平衡（默认）
    .venv\\Scripts\\python.exe tools\\camera_fix_awb.py --off      # 反向：关掉（只用于对比实验）
    .venv\\Scripts\\python.exe tools\\camera_fix_awb.py --device 1
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_core import opencv_logging
from probe_colour import colour_stats


def measure(
    device: int, flag: int, label: str, write_auto_wb: int | None = None
) -> dict[str, float] | None:
    """打开相机 →（可选）写一次 auto_wb → 抓帧统计颜色。"""
    cap = cv2.VideoCapture(device, flag)
    if not cap.isOpened():
        print("%-22s 打不开（被占用？）" % label)
        cap.release()
        return None
    try:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280.0)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720.0)
        cap.set(cv2.CAP_PROP_FPS, 30.0)
        before = cap.get(cv2.CAP_PROP_AUTO_WB)
        wb_before = cap.get(cv2.CAP_PROP_WB_TEMPERATURE)
        if write_auto_wb is not None:
            cap.set(cv2.CAP_PROP_AUTO_WB, float(write_auto_wb))
        after = cap.get(cv2.CAP_PROP_AUTO_WB)
        wb_after = cap.get(cv2.CAP_PROP_WB_TEMPERATURE)
        for _ in range(50):  # 自动白平衡要几帧才收敛
            cap.read()
        frames = []
        for _ in range(8):
            ok, frame = cap.read()
            if ok and frame is not None:
                frames.append(frame)
        if not frames:
            print("%-22s 抓不到帧" % label)
            return None
        stats = [colour_stats(f) for f in frames]
        colour = {k: float(np.mean([s[k] for s in stats])) for k in stats[0]}
        print(
            "%-22s auto_wb %g→%g  wb_temp %g→%g | B=%5.1f G=%5.1f R=%5.1f | G/R=%.3f %s"
            % (
                label,
                before,
                after,
                wb_before,
                wb_after,
                colour["mean_b"],
                colour["mean_g"],
                colour["mean_r"],
                colour["g_over_r"],
                "中性" if 0.9 <= colour["g_over_r"] <= 1.12 else "偏色",
            )
        )
        return colour
    finally:
        cap.release()


def main() -> int:
    parser = argparse.ArgumentParser(description="恢复相机自动白平衡（默认打开）")
    parser.add_argument("--device", type=int, default=1)
    parser.add_argument("--off", action="store_true", help="反向操作：关掉自动白平衡")
    args = parser.parse_args()

    _getter, setter = opencv_logging()
    if setter is not None:
        setter(0)

    target = 0 if args.off else 1
    print("目标：auto_wb = %d（%s）" % (target, "关" if args.off else "开 = 相机原本的默认"))
    # DSHOW 才能正确读写白平衡控件（MSMF 读到的 auto_wb 是无效值 −1）
    measure(args.device, cv2.CAP_DSHOW, "DSHOW 写入前/后", write_auto_wb=target)
    # 再换 MSMF（程序主用后端）确认设置是否**留在相机里**
    measure(args.device, cv2.CAP_MSMF, "MSMF 复核")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
