"""probe_open_matrix.py — 干净地测「哪个索引/哪个后端能打开相机」

为什么需要它：``probe_open_timing.py`` 在同**一个进程**里依次试三个后端，
一旦某个后端的打开调用卡在驱动里，那个线程**不会退出**，还会继续和后面的测试抢设备 ——
于是"三个后端全超时"这种结论是不可信的（我上一轮就踩了这个坑）。

本脚本改成**每个「索引 × 后端」组合开一个独立子进程**，超时就**硬杀**：
子进程一死，它占的句柄一定释放，下一个组合才是干净的环境。

用法::

    .venv\\Scripts\\python.exe tools\\probe_open_matrix.py --indices 0,1,2,3 --timeout 6
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

#: 子进程里跑的最小代码：打开 → 读一帧 → 一行 JSON
CHILD = r"""
import json, sys, time, cv2
cv2.utils.logging.setLogLevel(0) if hasattr(cv2, "utils") else None
index, flag_name, timeout = int(sys.argv[1]), sys.argv[2], float(sys.argv[3])
flags = {"msmf": cv2.CAP_MSMF, "dshow": cv2.CAP_DSHOW, "any": cv2.CAP_ANY}
out = {"index": index, "backend": flag_name}
t0 = time.perf_counter()
cap = cv2.VideoCapture(index, flags[flag_name])
out["open_ms"] = round((time.perf_counter() - t0) * 1000)
out["opened"] = bool(cap.isOpened())
if out["opened"]:
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280.0)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720.0)
    t1 = time.perf_counter()
    ok, frame = cap.read()
    out["read_ms"] = round((time.perf_counter() - t1) * 1000)
    out["frame"] = bool(ok and frame is not None)
    out["shape"] = list(frame.shape) if frame is not None else None
cap.release()
print(json.dumps(out))
"""


def run_child(python: str, index: int, backend: str, timeout: float) -> str:
    """跑一个子进程，超时就硬杀；返回一行结果文本。"""
    try:
        done = subprocess.run(
            [python, "-c", CHILD, str(index), backend, str(timeout)],
            capture_output=True,
            text=True,
            timeout=timeout,
            encoding="utf-8",
            errors="replace",
        )
    except subprocess.TimeoutExpired:
        return "索引 %d %-5s → **卡住：%.0f 秒未返回（已硬杀子进程）**" % (index, backend, timeout)
    except Exception as error:  # 子进程起不来也要报
        return "索引 %d %-5s → 子进程异常：%s" % (index, backend, error)
    line = (done.stdout or "").strip().splitlines()
    if not line:
        return "索引 %d %-5s → 无输出（stderr: %s）" % (index, backend, (done.stderr or "")[-120:])
    import json

    try:
        data = json.loads(line[-1])
    except json.JSONDecodeError:
        return "索引 %d %-5s → 输出无法解析：%s" % (index, backend, line[-1][:120])
    if not data["opened"]:
        return "索引 %d %-5s → 打不开（%.0f ms）" % (index, backend, data["open_ms"])
    return "索引 %d %-5s → 打开 %.0f ms｜读帧 %s（%.0f ms）%s" % (
        index,
        backend,
        data["open_ms"],
        "成功" if data.get("frame") else "**失败**",
        data.get("read_ms", -1),
        data.get("shape") or "",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="逐「索引 × 后端」独立进程测相机能不能打开")
    parser.add_argument("--indices", default="0,1,2,3", help="要测的设备索引，逗号分隔")
    parser.add_argument("--backends", default="msmf,dshow", help="要测的后端")
    parser.add_argument("--timeout", type=float, default=6.0, help="每个组合的硬超时（秒）")
    parser.add_argument("--python", default=str(Path(sys.executable)), help="子进程用的解释器")
    args = parser.parse_args()

    indices = [int(item) for item in args.indices.split(",") if item.strip()]
    backends = [item.strip() for item in args.backends.split(",") if item.strip()]
    print("逐组合独立进程测试（硬超时 %.0f 秒）：" % args.timeout, flush=True)
    for index in indices:
        for backend in backends:
            print(run_child(args.python, index, backend, args.timeout), flush=True)
    print(
        "\n判读：能打开且能读帧的那个索引就是能用的相机；"
        "全部卡住 = 驱动/设备状态问题（拔插、换 USB 口、或重启这台电脑）；"
        "只有内置相机（索引 0）能开 = USB 相机没被系统识别到。",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
