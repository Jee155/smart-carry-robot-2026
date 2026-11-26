#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gyro_drift.py —— 陀螺闭环自旋 20 圈，每圈停 0.5 秒
===============================================================================
就干一件事：

'    for i in range(20):
        # spin_closed 的 target = wrap180(y0+deg)，所以 360° 会被绕回 0°！
        # 必须拆成 3×120° 分段，每段单独闭环，累加才是整圈。
        for s in (+120, +120, +120):
            car.spin_closed_cw(s)
        time.sleep(0.5)           # 停 0.5 秒'

每圈打印一次陀螺读数，最后打印起始/结束 yaw 和差值（天然就是累计误差）。

★为什么整圈必须用闭环
    car.spin(deg) 的载荷是 int8，最大 ±127°，转不了 360°。
    spin_closed_cw(deg) 走 0x25（int32），内部自动分多次逼近，支持任意角度。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2
    python3 -u gyro_drift.py                  # 20 圈，每圈停 0.5s
    python3 -u gyro_drift.py --turns 5 --pause 1
    python3 -u gyro_drift.py --deg -360       # 反向转
    python3 -u gyro_drift.py --turns 40 --deg 180   # 半圈×40
===============================================================================
"""
from __future__ import annotations

import argparse
import sys
import time

from route_car import RouteCar


def norm180(a):
    a = (a + 180.0) % 360.0
    return (a - 180.0) if a >= 0 else (a + 180.0)


def wait_yaw(car, timeout=2.5):
    """★等第一帧到达。

    open_imu() 只是起后台读线程，**第一帧要几十~几百毫秒才到**。
    立刻调用 imu_yaw() 很可能拿到 None —— 之前的"读不到"就是这个原因，
    而不是硬件坏了（原始字节检查明明有 600 字节）。
    """
    t0 = time.time()
    while time.time() - t0 < timeout:
        y = car.imu_yaw()
        if y is not None:
            return y
        time.sleep(0.05)
    return None


def spin_by_chunks(car, total_deg, chunk=120.0, log=print):
    """★把任意角度拆成 |chunk| 以内的多段，逐段闭环自旋。

    为什么必须拆
    ------------
    route_car.spin_closed() 里算的是 `target = wrap180(y0 + deg)`，
    所以 **deg = 360° 会被绕回 0°** → 误差判为 0 → 一步都不转，
    只会看到 _probe_cdeg 那个 1° 探针在来回摆。

    拆成 3~4 段（比如 120°×3 或 90°×4）后，每段的 target 都在 ±180 内，
    闭环能正常逼近；分段累加就等于整圈。

    参数
    ----
    total_deg : 总角度（正 = 顺时针，因为调的是 spin_closed_cw）
    chunk     : 每段最大角度（默认 120°，90~120 都安全；**不要 ≥180**）

    返回 True = 所有分段都收敛
    """
    chunk = abs(float(chunk))
    if chunk >= 180.0 or chunk <= 0.5:
        chunk = 120.0
    remain = float(total_deg)
    steps = []
    while abs(remain) > 1e-6:
        s = max(-chunk, min(chunk, remain))
        steps.append(round(s, 3))
        remain -= s

    ok = True
    for k, s in enumerate(steps, 1):
        log("     分段 %d/%d：%+.1f°" % (k, len(steps), s))
        r = car.spin_closed_cw(s)
        ok = bool(r) and ok
    return ok


def explain_open_failure(car, port="/dev/ttyS1"):
    """区分"串口打不开"和"打开了但没帧"，给出对应的下一步"""
    print("")
    if getattr(car, "imu", None) is None:
        print("  ❌ 串口打开失败（car.imu is None）—— 不是没数据，是打不开")
        print("     最常见：端口被别的进程占着。执行：")
        print("       sudo fuser -v %s" % port)
        print("       pkill -f 'dd if=/dev/ttyS1'")
        print("       pkill -f 'while true'")
        print("       sudo systemctl stop serial-getty@ttyS1")
    else:
        print("  ❌ 串口打开了，但没解析到有效帧（good=0）")
        print("     先确认线上真的有数据：")
        print("       sudo stty -F %s 9600 raw -echo" % port)
        print("       sudo timeout 2 dd if=%s bs=1 count=600 2>/dev/null | od -An -tx1 | head -3"
              % port)
        print("     如果有 55 53 / 55 52 → 是解析或波特率问题")
        print("     如果一个字节都没有  → 重新插拔模块的 4 根线")
    print("")


def main():
    ap = argparse.ArgumentParser(description="陀螺闭环自旋 N 圈，每圈停 pause 秒")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--turns", type=int, default=20, help="转几圈（默认 20）")
    ap.add_argument("--deg", type=float, default=360.0, help="每圈多少度（默认 360）")
    ap.add_argument("--pause", type=float, default=0.5, help="每圈停多少秒（默认 0.5）")
    ap.add_argument("--chunk", type=float, default=120.0,
                    help="每段最大角度（默认120；不要>=180）")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    car = RouteCar(port=a.port, baud=a.baud)

    print("=" * 70)
    print(" 陀螺闭环自旋   %d 圈 × %g°   每圈停 %.2fs"
          % (a.turns, a.deg, a.pause))
    print("=" * 70)
    print(" ★车会原地转 %d 圈，确认周围没人、线不会被卷" % a.turns)
    print("")

    car.open_imu()
    y0 = wait_yaw(car)          # ★等第一帧，别立刻读
    if y0 is None:
        explain_open_failure(car, "/dev/ttyS1")
        car.close_imu()
        car.close()
        return 2
    print(" [IMU] 起始 yaw = %.2f°" % y0)
    print("")

    try:
        input(" 准备好按回车开始（Ctrl+C 取消）: ")
    except EOFError:
        pass

    t_all = time.time()
    y = y0
    try:
        for i in range(1, a.turns + 1):
            t0 = time.time()
            # ★必须分段：spin_closed 的误差是 mod 360，直接给 360 会被绕成 0
            spin_by_chunks(car, a.deg, a.chunk, log=print)
            time.sleep(a.pause)                # 停 0.5 秒
            y = wait_yaw(car, 1.0) or car.imu_yaw()
            print(" 第 %2d/%d 圈   yaw = %8.2f°   相对起始 %+8.2f°   %4.1fs"
                  % (i, a.turns,
                     y if y is not None else float("nan"),
                     norm180((y if y is not None else y0) - y0),
                     time.time() - t0))
    except KeyboardInterrupt:
        print("\n ★已中止")

    print("")
    print("=" * 70)
    print(" 结束")
    print("=" * 70)
    print("  起始 yaw   : %+8.2f°" % y0)
    print("  结束 yaw   : %+8.2f°" % (y if y is not None else float("nan")))
    if y is not None:
        print("  差值       : %+8.2f°   ← 这就是 %d 圈后的累计误差"
              % (norm180(y - y0), a.turns))
    print("  总耗时     : %8.1f s" % (time.time() - t_all))
    print("=" * 70)

    car.stop()
    car.close_imu()
    car.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
