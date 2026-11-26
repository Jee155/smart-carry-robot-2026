"""对比板端三种取流/解码方式：谁能跑满 30 FPS。

① OpenCV + V4L2 后端（=`cv2.imdecode` 软解，现在 demo 用的）
② OpenCV + FFMPEG 后端（libavcodec 的 MJPEG 解码，可能多线程）
③ GStreamer（`jpegdec`，libjpeg-turbo + NEON）

板上跑，**独占相机**，跑之前先停掉 demo。用法：
    python3 probe_decode.py [帧数]
"""

from __future__ import annotations

import time

import cv2
import numpy as np

DEV = "/dev/video0"
WIDTH, HEIGHT, FPS = 1280, 720, 30
MJPG = 0x47504A4D  # 'MJPG'
FRAMES = 100


def summarize(name: str, times: list[float]) -> None:
    """打印一种方式的耗时分布。"""
    if not times:
        print("%-26s 失败（没读到帧）" % name)
        return
    ordered = sorted(times)
    mean = sum(times) / len(times)
    p90 = ordered[int(len(ordered) * 0.9)]
    print(
        "%-26s %3d 帧｜平均 %6.2f ms｜中位 %6.2f ms｜p90 %6.2f ms｜→ %5.1f FPS"
        % (name, len(times), mean, ordered[len(ordered) // 2], p90, 1000.0 / mean)
    )


def bench_v4l2(count: int) -> list[float]:
    """OpenCV 的 V4L2 后端（内部 imdecode）。"""
    cap = cv2.VideoCapture(DEV, cv2.CAP_V4L2)
    if not cap.isOpened():
        return []
    cap.set(cv2.CAP_PROP_FOURCC, float(MJPG))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(WIDTH))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(HEIGHT))
    cap.set(cv2.CAP_PROP_FPS, float(FPS))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 4.0)
    times: list[float] = []
    for _ in range(10):
        cap.read()
    for _ in range(count):
        start = time.perf_counter()
        ok, frame = cap.read()
        times.append((time.perf_counter() - start) * 1000.0)
        if not ok or frame is None:
            break
    cap.release()
    return times


def bench_ffmpeg(count: int, url: str) -> list[float]:
    """OpenCV 的 FFMPEG 后端（libavcodec 解 MJPEG）。"""
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        return []
    times: list[float] = []
    for _ in range(10):
        cap.read()
    for _ in range(count):
        start = time.perf_counter()
        ok, frame = cap.read()
        times.append((time.perf_counter() - start) * 1000.0)
        if not ok or frame is None:
            break
    cap.release()
    return times


def bench_gst(count: int) -> list[float]:
    """GStreamer：v4l2src → jpegdec → videoconvert → appsink(BGR)。"""
    try:
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst
    except Exception as error:  # 探测脚本，缺依赖就跳过
        print("GStreamer 绑定不可用：%s" % error)
        return []
    Gst.init(None)
    desc = (
        "v4l2src device=%s io-mode=2 ! image/jpeg,width=%d,height=%d,framerate=%d/1 "
        "! jpegdec ! videoconvert ! video/x-raw,format=BGR "
        "! appsink name=sink max-buffers=2 drop=true sync=false"
    ) % (DEV, WIDTH, HEIGHT, FPS)
    pipeline = Gst.parse_launch(desc)
    sink = pipeline.get_by_name("sink")
    pipeline.set_state(Gst.State.PLAYING)
    times: list[float] = []
    shape = (HEIGHT, WIDTH, 3)
    for _ in range(count + 10):
        sample = sink.emit("pull-sample")
        if sample is None:
            continue
        start = time.perf_counter()
        buffer = sample.get_buffer()
        ok, info = buffer.map(Gst.MapFlags.READ)
        if ok:
            frame = np.frombuffer(info.data, np.uint8).reshape(shape)
            frame = frame.copy()  # 真要用的画必须拷出来（下面 unmap 会失效）
            buffer.unmap(info)
        times.append((time.perf_counter() - start) * 1000.0)
    pipeline.set_state(Gst.State.NULL)
    return times[10:]


def main() -> int:
    """跑三种方式并打印对比。"""
    import sys

    count = int(sys.argv[1]) if len(sys.argv) > 1 else FRAMES
    print("=" * 96)
    print("取流/解码对比：%d 帧，%dx%d MJPG @%d" % (count, WIDTH, HEIGHT, FPS))
    print("=" * 96)

    summarize("① OpenCV + V4L2", bench_v4l2(count))
    summarize(
        "② OpenCV + FFMPEG(裸)",
        bench_ffmpeg(count, DEV),
    )
    summarize(
        "② OpenCV + FFMPEG(mjpeg)",
        bench_ffmpeg(count, "%s?input_format=mjpeg&video_size=%dx%d&framerate=%d"
                     % (DEV, WIDTH, HEIGHT, FPS)),
    )
    summarize("③ GStreamer jpegdec", bench_gst(count))
    print("=" * 96)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
