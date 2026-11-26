"""probe_scan_freeze.py — 复现并量化「点扫描相机 → 界面卡死」

复现方式（尽量贴近采集台的真实状态）：

1. 像采集台一样**先打开设备 1 并持续读帧**（后台线程，记录每帧时间戳）；
2. 然后在主线程按顺序做采集台会做的事：
   * ``camera.info()``（采集台每 120ms 调一次，内部是 10 次 ``cap.get()``）
   * 逐个索引 ``probe_camera(i)``（= 点「扫描/刷新」时后台线程干的事）
3. 报告：
   * 扫描每个索引的耗时（看是不是某个索引特别慢）
   * **读帧线程的最长停顿**（画面是不是被扫描顶住了）
   * ``info()`` 的最长耗时（主线程会不会被卡住 —— 这就是"啥都动不了"的直接原因）
   * 扫描后采集还能不能正常出帧

另外有一个看门狗：如果主线程被卡住超过 ``--watchdog`` 秒，
它会把已经测到的数据落盘并强制退出（退出码 2），所以**卡死本身也是可观测的结果**。

用法::

    .venv\\Scripts\\python.exe tools\\probe_scan_freeze.py --device 1
    .venv\\Scripts\\python.exe tools\\probe_scan_freeze.py --device 1 --scan-max 4
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_core import Camera, list_cameras, opencv_logging, probe_camera

LOG: list[str] = []
LOCK = threading.Lock()


def say(message: str) -> None:
    """同时打到屏幕和日志缓冲（卡死时日志也不会丢）。"""
    with LOCK:
        LOG.append(message)
    print(message, flush=True)


def flush_log(path: Path) -> None:
    """把当前进度落盘（看门狗/异常退出前也调用）。"""
    path.write_text("\n".join(LOG) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="复现「扫描相机导致卡死」并量化耗时")
    parser.add_argument("--device", default="1", help="采集台正在用的设备号（默认 1）")
    parser.add_argument("--scan-max", type=int, default=8, help="扫描多少个索引（默认 8，与界面一致）")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--watchdog", type=float, default=60.0, help="主线程卡住多少秒后强制退出")
    parser.add_argument("--log", default="doc/scan_freeze_probe.txt")
    args = parser.parse_args()

    log_path = Path(args.log)
    _getter, setter = opencv_logging()
    if setter is not None:
        setter(0)

    def watchdog() -> None:
        """看门狗：主线程卡住就落盘并强杀（卡死也是结果）。"""
        time.sleep(args.watchdog)
        say("!! 看门狗触发：主线程被卡住超过 %.0fs —— 这本身就是「卡死」的证据" % args.watchdog)
        flush_log(log_path)
        os._exit(2)

    threading.Thread(target=watchdog, daemon=True).start()

    say("=== 扫描卡死复现实验 ===")
    say("参数：device=%s scan_max=%d %dx%d" % (args.device, args.scan_max, args.width, args.height))

    # ---- 1) 像采集台一样先占用设备并持续读帧 ----
    started = time.perf_counter()
    camera = Camera(args.device, args.width, args.height)
    open_ms = (time.perf_counter() - started) * 1000
    say("打开设备 %s：%s（耗时 %.0f ms，后端 %s）" % (
        args.device, "成功" if camera.info().get("open") else "失败：" + camera.error, open_ms, camera.backend_used
    ))
    if not camera.info().get("open"):
        say("设备打不开（被别的程序占用？请先关掉采集台再跑本脚本）")
        flush_log(log_path)
        return 1

    state: dict[str, Any] = {"stop": False, "frames": 0, "max_gap": 0.0, "last": time.perf_counter(), "gaps": []}
    gaps_lock = threading.Lock()

    def reader() -> None:
        """模拟采集线程：不停读帧并记录帧间隔。"""
        while not state["stop"]:
            frame = camera.read()
            now = time.perf_counter()
            gap = now - state["last"]
            state["last"] = now
            if frame is not None:
                state["frames"] += 1
                with gaps_lock:
                    state["gaps"].append(gap)
                    state["max_gap"] = max(state["max_gap"], gap)

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    time.sleep(2.0)
    base_frames = state["frames"]
    say("基线：2 秒读帧 %d 帧（≈%.1f fps），最长帧间隔 %.0f ms" % (
        base_frames, base_frames / 2.0, state["max_gap"] * 1000
    ))

    # ---- 2) 主线程调 camera.info()（界面上每 120ms 一次）----
    worst_info = 0.0
    for _ in range(5):
        t0 = time.perf_counter()
        camera.info()
        worst_info = max(worst_info, (time.perf_counter() - t0) * 1000)
    say("camera.info() 最慢一次：%.1f ms（空闲基线；注意采集台上是每 120ms 调一次）" % worst_info)

    # ---- 3) 逐个索引扫描（= 点「扫描/刷新」）----
    say("\n-- 开始逐个索引扫描（与界面「扫描/刷新」同一套调用）--")
    total = 0.0
    for index in range(max(1, args.scan_max)):
        scan_gap_before = state["max_gap"]
        t0 = time.perf_counter()
        entry = probe_camera(index, args.width, args.height)
        cost = (time.perf_counter() - t0) * 1000
        total += cost
        stall = (state["max_gap"] - scan_gap_before) * 1000
        say("  索引 %d：%7.0f ms  openable=%-5s %s  读到画面=%s  扫描期间读帧最长停顿 %.0f ms" % (
            index, cost, bool(entry["openable"]), entry["error"] or "ok",
            "%dx%d" % (entry["width"], entry["height"]) if entry["width"] else "-", max(stall, 0)
        ))
        flush_log(log_path)
    say("扫描总耗时：%.0f ms（界面里这段是在后台线程跑的）" % total)

    # ---- 4) 扫描后采集还正常吗 ----
    before = state["frames"]
    time.sleep(2.0)
    after = state["frames"]
    say("\n扫描后 2 秒读帧：%d 帧（≈%.1f fps），全程最长帧间隔 %.0f ms" % (
        after - before, (after - before) / 2.0, state["max_gap"] * 1000
    ))

    # ---- 5) 主线程再测一次 info()（扫描刚结束、设备可能已被搞乱）----
    worst_after = 0.0
    for _ in range(5):
        t0 = time.perf_counter()
        camera.info()
        worst_after = max(worst_after, (time.perf_counter() - t0) * 1000)
    say("camera.info() 最慢一次（扫描后）：%.1f ms　←← 这一项若变成秒级，就是「界面卡死」的直接原因" % worst_after)

    # ---- 6) 对照：整体调用一次 list_cameras ----
    t0 = time.perf_counter()
    found = list_cameras(args.scan_max, args.width, args.height)
    say("\nlist_cameras 整体耗时：%.0f ms，找到 %d 台" % ((time.perf_counter() - t0) * 1000, len(found)))

    state["stop"] = True
    thread.join(timeout=2.0)
    camera.close()
    flush_log(log_path)
    say("\n结论要点：扫描耗时 %.1f s；读帧最长停顿 %.0f ms；info() 最慢 %.1f ms" % (
        total / 1000.0, state["max_gap"] * 1000, max(worst_info, worst_after)
    ))
    say("原始日志：%s" % log_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
