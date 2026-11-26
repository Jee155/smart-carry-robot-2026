"""白平衡对比实验：定位「画面偏绿」到底是不是相机白平衡造成的。

⚠️ 本脚本会**临时**写相机的白平衡控件（``auto_wb`` / ``wb_temperature``），
但**开始前先快照全部控件、结束后原样恢复并回读验证**（需求方 2026-09-20 授权）。

对照组：
  1. 基线（不写任何东西）
  2. ``auto_wb = 1``（把相机自动白平衡**打开**）
  3. ``auto_wb = 0`` + 色温 2800 / 4600 / 6500
  4. 恢复原值后的验证帧
另外额外存一张「软件自动白平衡（灰度世界）修正后」的样张，供需求方对比效果。

用法::

    .venv\\Scripts\\python.exe tools\\probe_colour_wb.py --device 1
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

from capture_core import (
    control_snapshot,
    fourcc_value,
    opencv_logging,
    restore_controls,
)
from probe_colour import colour_stats


def grab(cap: cv2.VideoCapture, warmup: int = 45, count: int = 8) -> list[np.ndarray]:
    """预热若干帧后连读 count 帧（像机自动白平衡需要时间收敛）。"""
    for _ in range(warmup):
        cap.read()
    frames: list[np.ndarray] = []
    for _ in range(count):
        ok, frame = cap.read()
        if ok and frame is not None:
            frames.append(frame)
    return frames


def summarize(frames: list[np.ndarray]) -> dict[str, Any]:
    """多帧平均的颜色统计。"""
    stats = [colour_stats(f) for f in frames]
    return {
        key: round(float(np.mean([s[key] for s in stats])), 1 if key.startswith("mean") else 3)
        for key in stats[0]
    }


def gray_world(frame: np.ndarray) -> np.ndarray:
    """软件自动白平衡（灰度世界假设），保持整体亮度：偏色修正的参考实现。"""
    image = frame.astype(np.float32)
    means = image.reshape(-1, 3).mean(axis=0)
    target = float(means.mean())
    gains = target / np.maximum(means, 1e-6)
    return np.clip(image * gains, 0, 255).astype(np.uint8)


def set_and_read(cap: cv2.VideoCapture, prop_name: str, value: float) -> float:
    """写一个控件并回读它（用来确认相机真的接受了这个值）。"""
    prop = getattr(cv2, "CAP_PROP_" + prop_name, None)
    if prop is None:
        return float("nan")
    cap.set(prop, value)
    return round(float(cap.get(prop)), 2)


class _ControlHolder:
    """给 ``capture_core`` 的快照/恢复函数用的最小适配器（只暴露 cap 与 set_control）。

    （2026-09-20：上次这里用了个空壳对象，恢复阶段直接 AttributeError 崩掉，
    相机差点留在测试状态 —— 所以适配器也要写完整并单独修好。）
    """

    def __init__(self, cap: cv2.VideoCapture) -> None:
        self.cap = cap

    def set_control(self, name: str, value: float) -> bool:
        """按控件名写值（与 ``capture_core.Camera.set_control`` 行为一致）。"""
        prop = getattr(cv2, "CAP_PROP_" + name.upper(), None)
        if prop is None:
            return False
        return bool(self.cap.set(prop, float(value)))


def main() -> int:
    parser = argparse.ArgumentParser(description="白平衡对比实验（测完自动恢复）")
    parser.add_argument("--device", type=int, default=1)
    parser.add_argument("--backend", default="dshow", choices=("dshow", "msmf"))
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--outdir", default="doc/colour_probe_wb")
    parser.add_argument("--json", default="doc/colour_probe_wb.json")
    args = parser.parse_args()

    _getter, setter = opencv_logging()
    if setter is not None:
        setter(0)

    flag = cv2.CAP_DSHOW if args.backend == "dshow" else cv2.CAP_MSMF
    cap = cv2.VideoCapture(args.device, flag)
    if not cap.isOpened():
        print("打不开相机 %d（被占用？）" % args.device)
        return 1
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    reports: list[dict[str, Any]] = []

    # ---- 快照（测完必须恢复）----
    holder = _ControlHolder(cap)
    snapshot = control_snapshot(holder)
    print("快照：%s" % json.dumps(snapshot, ensure_ascii=False))
    cap.set(cv2.CAP_PROP_FOURCC, fourcc_value("MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(args.width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(args.height))

    def run(tag: str, note: str) -> None:
        frames = grab(cap)
        if not frames:
            print("%-28s 抓不到帧" % tag)
            return
        colour = summarize(frames)
        cv2.imwrite(str(outdir / (tag + ".png")), frames[-1])
        reports.append({"tag": tag, "note": note, "colour": colour})
        print(
            "%-28s B=%5.1f G=%5.1f R=%5.1f | G/R=%.3f G/B=%.3f | 灰度世界修正 ×(%.3f, %.3f, %.3f)  %s"
            % (
                tag,
                colour["mean_b"],
                colour["mean_g"],
                colour["mean_r"],
                colour["g_over_r"],
                colour["g_over_b"],
                colour["fix_b"],
                colour["fix_g"],
                colour["fix_r"],
                note,
            )
        )

    try:
        run("1_baseline", "原样，不写任何控件")
        # ---- 软件白平衡参考效果 ----
        base = cv2.imread(str(outdir / "1_baseline.png"))
        if base is not None:
            cv2.imwrite(str(outdir / "1_baseline_soft_awb.png"), gray_world(base))

        cap.set(cv2.CAP_PROP_AUTO_WB, 1)
        run("2_auto_wb_on", "auto_wb=1 自动白平衡打开（回读 %g）" % cap.get(cv2.CAP_PROP_AUTO_WB))

        cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        for temp in (2800, 4600, 6500):
            readback = set_and_read(cap, "WB_TEMPERATURE", float(temp))
            run("3_wb_%d" % temp, "auto_wb=0 wb_temperature=%d（回读 %g）" % (temp, readback))
    finally:
        restore_controls(holder, snapshot)
        frames = grab(cap, warmup=20, count=4)
        after = summarize(frames) if frames else {}
        if frames:
            cv2.imwrite(str(outdir / "4_restored.png"), frames[-1])
        reports.append({"tag": "4_restored", "note": "恢复原值后", "colour": after})
        if after:
            print(
                "%-28s B=%5.1f G=%5.1f R=%5.1f | G/R=%.3f（应与基线接近）"
                % ("4_restored", after["mean_b"], after["mean_g"], after["mean_r"], after["g_over_r"])
            )
        print(
            "恢复后回读：auto_wb=%g wb_temperature=%g"
            % (cap.get(cv2.CAP_PROP_AUTO_WB), cap.get(cv2.CAP_PROP_WB_TEMPERATURE))
        )
        cap.release()

    out = Path(args.json)
    out.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n原始数据：%s\n样张目录：%s" % (out, outdir))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
