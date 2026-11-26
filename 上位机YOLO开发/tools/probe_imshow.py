"""板端本地窗口（cv2.imshow）基准：本地显示一帧到底要多少钱。

用法（板上）：
    export DISPLAY=:0
    export XAUTHORITY=/var/run/lightdm/root/:0
    python3 probe_imshow.py [送显宽度]

只读显示，不碰相机、不改任何设备状态。
"""

from __future__ import annotations

import os
import sys
import time

import cv2
import numpy as np

NAME = "cyl_local_bench"


def build_frame(width: int, height: int) -> np.ndarray:
    """造一张有代表性的测试图（大色块 + 文字，接近真实叠加画面）。"""
    frame = np.full((height, width, 3), 180, dtype=np.uint8)
    cv2.rectangle(frame, (200, 200), (600, 700), (40, 40, 45), -1)
    cv2.putText(
        frame, "imshow bench", (40, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255, 255, 255), 3
    )
    return frame


def main() -> int:
    """跑基准并打印结果。"""
    print("DISPLAY = %s" % (os.environ.get("DISPLAY") or "(空！需要 export DISPLAY=:0)"))
    print("XAUTHORITY = %s" % (os.environ.get("XAUTHORITY") or "(空)"))
    info = cv2.getBuildInformation()
    gui = "?"
    for line in info.splitlines():
        if line.strip().startswith("GUI:"):
            gui = line.split(":", 1)[1].strip()
    print("OpenCV %s，GUI 后端 = %s" % (cv2.__version__, gui))

    frame = build_frame(1280, 720)
    target = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    if target and target < frame.shape[1]:
        scale = target / float(frame.shape[1])
        frame = cv2.resize(
            frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR
        )
    print("送显尺寸 = %d x %d" % (frame.shape[1], frame.shape[0]))

    cv2.namedWindow(NAME, cv2.WINDOW_NORMAL)  # 有窗口管理器时全屏必须先 NORMAL
    cv2.setWindowProperty(NAME, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    for _ in range(5):  # 预热（首帧要建窗口，很慢）
        cv2.imshow(NAME, frame)
        cv2.waitKey(1)

    count = 60
    times: list[float] = []
    for _ in range(count):
        start = time.perf_counter()
        cv2.imshow(NAME, frame)
        cv2.waitKey(1)
        times.append((time.perf_counter() - start) * 1000.0)

    ordered = sorted(times)
    mean = sum(times) / len(times)
    print(
        "imshow+waitKey：平均 %.2f ms｜中位 %.2f ms｜最好 %.2f ms｜最差 %.2f ms → %.1f FPS"
        % (mean, ordered[len(ordered) // 2], ordered[0], ordered[-1], 1000.0 / mean)
    )

    start = time.perf_counter()
    for _ in range(count):
        cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 65])
    print("对照：JPEG 编码 %.2f ms/帧（同样尺寸）" % ((time.perf_counter() - start) / count * 1000.0))

    start = time.perf_counter()
    for _ in range(count):
        cv2.resize(frame, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_LINEAR)
    print("对照：resize(×0.75) %.2f ms/帧" % ((time.perf_counter() - start) / count * 1000.0))

    cv2.destroyAllWindows()
    cv2.waitKey(1)
    print("完成")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
