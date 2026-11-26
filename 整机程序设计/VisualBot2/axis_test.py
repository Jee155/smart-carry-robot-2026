#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
axis_test.py —— 单轴诊断（一次只动一个轴，只打印，不猜）
===============================================================================
目的：把"前后反了""顺时针转 20 度却转了一大圈"这类问题**拆成互不干扰的单步**，
      每步只发一个最原始的命令，然后把陀螺读数原样打出来。

★它不用 route_exec 的逻辑，直接调最底层的 car.fwd / car.right / car.spin，
  因此可以排除"纠偏逻辑""闭环增益"这些中间层的干扰。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2
    python3 -u axis_test.py                 # 全部跑一遍
    python3 -u axis_test.py --only fwd      # 只测前后
    python3 -u axis_test.py --only gyro     # 只测陀螺方向
    python3 -u axis_test.py --only spin_cw  # 只测开环顺时针
    python3 -u axis_test.py --only closed   # 只测闭环顺时针 20°

每步都会先打印"要发什么"，等你按回车才发。
===============================================================================
"""
from __future__ import annotations

import argparse
import sys

from route_car import RouteCar


def norm180(a):
    a = (a + 180.0) % 360.0
    return (a - 180.0) if a >= 0 else (a + 180.0)


def ask(msg):
    try:
        input("   %s  [回车执行 / 输入 q 回车跳过] " % msg)
        return True
    except EOFError:
        return False


def yaw(car, tag=""):
    y = car.imu_yaw()
    if y is None:
        print("   [陀螺] 读不到  %s" % tag)
    else:
        print("   [陀螺] %+8.2f°  %s" % (y, tag))
    return y


def main():
    ap = argparse.ArgumentParser(description="单轴诊断")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--only", default="", help="fwd/right/gyro/spin_cw/spin_ccw/closed")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    car = RouteCar(port=a.port, baud=a.baud)
    print("=" * 70)
    print(" 单轴诊断")
    print("=" * 70)
    print(" 约定：车头 = car.fwd(+) 让车走的方向；顺时针 = car.spin(ccw=False)")
    print("")

    car.open_imu()
    y = yaw(car, "← 基准")
    todo = [a.only] if a.only else ["fwd", "right", "gyro", "spin_cw", "closed"]

    try:
        # ---------- ① 前后 ----------
        if "fwd" in todo:
            print("\n【① 前后】car.fwd(+8.0)  —— 发送的是 CMD_MOVE_X_CM，载荷 +8")
            if ask("准备？"):
                car.fwd(8.0)
            else:
                print("   跳过")
            car.log("     车往哪走了？记下来。（下一步回来）")
            if ask("按回车让它走 -8 回来？"):
                car.fwd(-8.0)

        # ---------- ② 左右 ----------
        if "right" in todo:
            print("\n【② 左右】car.right(+8.0)  —— CMD_MOVE_Y_CM，载荷 +8")
            if ask("准备？"):
                car.right(8.0)
            print("     车往车头的左手边还是右手边走？")
            if ask("按回车走 -8 回来？"):
                car.right(-8.0)

        # ---------- ③ 陀螺方向（关键）----------
        if "gyro" in todo:
            print("\n【③ 陀螺方向】开环顺时针转 15°，看陀螺是变大还是变小")
            print("   正常约定：顺时针 → 陀螺读数【变小】")
            y1 = yaw(car, "转前")
            if ask("准备？"):
                car.spin(15.0, ccw=False)
                import time
                time.sleep(0.6)
            y2 = yaw(car, "转后")
            if y1 is not None and y2 is not None:
                d = norm180(y2 - y1)
                print("   Δ = %+.2f°" % d)
                if d < 0:
                    print("   ✅ 顺时针 → 读数变小，陀螺方向正常（IMU_SIGN = +1）")
                else:
                    print("   ❌ 顺时针 → 读数变大，陀螺方向反了！")
                    print("      ⇒ 用 --imu-sign -1，或把 route_exec.py 的")
                    print("         IMU_SIGN 改成 -1")
                print("   实际车头是顺时针转的吗？如果不是，说明转向符号反了")
                print("   （SPIN_SIGN 需要 -1）")
            if ask("按回车逆时针转 15° 回正？"):
                car.spin(15.0, ccw=True)

        # ---------- ④ 开环顺时针 ----------
        if "spin_cw" in todo:
            print("\n【④ 开环顺时针 30°】car.spin(30, ccw=False)")
            if ask("准备？"):
                car.spin(30.0, ccw=False)
                print("   看到的是顺时针 30° 吗？")
            if ask("按回车逆时针 30° 回正？"):
                car.spin(30.0, ccw=True)

        # ---------- ⑤ 闭环顺时针 20° ----------
        if "closed" in todo:
            print("\n【⑤ 闭环顺时针 20°】car.spin_closed_cw(20)")
            print("   ★这一步最容易暴露问题：如果先小幅逆时针晃一下、再猛转一大圈，")
            print("     就是陀螺方向反了（增益被算成异常值）")
            y1 = yaw(car, "转前")
            if ask("准备？"):
                car.spin_closed_cw(20.0)
                import time
                time.sleep(0.5)
            y2 = yaw(car, "转后")
            if y1 is not None and y2 is not None:
                d = norm180(y2 - y1)
                print("   Δ = %+.2f°  （期望 ≈ -20°）" % d)
                if abs(d + 20.0) <= 2.0:
                    print("   ✅ 闭环正常")
                else:
                    print("   ❌ 闭环异常：转了 %.1f°，期望 -20°" % d)
                    print("      ⇒ 先试 --imu-sign -1；仍不对就 --open-loop-spin")
        print("\n" + "=" * 70)
        print(" 诊断结束。把每一步的实际现象发我：")
        print("   fwd(+8)  → 往前 / 往后")
        print("   right(+8)→ 右 / 左")
        print("   陀螺 Δ   → 正 / 负")
        print("   闭环 Δ   → 多少度")
        print("=" * 70)
    except KeyboardInterrupt:
        print("\n已中止")
    finally:
        car.stop()
        car.close_imu()
        car.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
