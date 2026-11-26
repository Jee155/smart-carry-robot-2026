#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
dir_test.py —— 方向和符号自测（一次把全车的"正负"对上）
===============================================================================
★这个脚本要回答的唯一问题：**我代码里的 +Y / 正转角，车实际往哪走？**

规则约定（route_plan.py 里用的）
--------------------------------------------------------------------------
    场地 +Y  =  正对【原料区】（转盘那一侧，场地图上边）
    场地 +X  =  站在场地里朝 +Y 看时，你的【右手边】
    朝向 0°  =  车头指向 +Y
    转角正   =  逆时针（从上方俯视，向左转）

车体到"场地"的对应，全靠**摆车**：车头正对原料区 ⇒ 车的 +Y 就是场地的 +Y。

--------------------------------------------------------------------------
它会做什么
--------------------------------------------------------------------------
    ① 读陀螺，记起始朝向
    ② 前进 +10cm → 停下，告诉你"应该往哪走"，你看着对不对
    ③ 回到起点附近（前进 -10cm）
    ④ 顺时针转 +30°（spin_closed_cw(+30)）→ 告诉你陀螺读数应该**变小**
    ⑤ 逆时针转 +30°（spin_closed_cw(-30)）→ 陀螺读数应该**变大**
    ⑥ 横移 +10cm → 告诉你"应该往右手边走"
    ⑦ 汇总打印符号表，你直接对照 route_plan 的假设

每步之间会等你按回车 —— 量好距离再决定要不要继续。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2
    python3 -u dir_test.py                 # 用 /dev/ttyUSB0
    python3 -u dir_test.py --port /dev/ttyUSB0
    python3 -u dir_test.py --dist 8        # 每步只走 8cm（空间小时用）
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
        input("    ↳ %s  [回车继续 / Ctrl+C 中止] " % msg)
    except EOFError:
        pass


def show_imu(car, tag=""):
    y = car.imu_yaw()
    if y is None:
        car.log("    [IMU] 读不到（陀螺没接？后续转向会退回开环）")
    else:
        car.log("    [IMU] 当前朝向 %+.2f°  %s" % (y, tag))
    return y


def main():
    ap = argparse.ArgumentParser(description="方向和符号自测")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--dist", type=float, default=10.0, help="每步走多少 cm")
    ap.add_argument("--spin", type=float, default=30.0, help="转多少度")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    car = RouteCar(port=a.port, baud=a.baud)
    car.log("=" * 70)
    car.log(" 方向和符号自测")
    car.log("=" * 70)
    car.log(" 约定: 场地 +Y = 原料区方向    +X = 朝 +Y 时的右手边")
    car.log("       朝向 0° = 车头指向 +Y    转角正 = 逆时针/左转")
    car.log("")
    car.log(" ★先把车摆好：车头正对【原料区转盘】，四周留 50cm 空间")
    car.log("")
    ask("摆车完成了吗？")
    car.log("")

    car.open_imu()
    y0 = show_imu(car, "← 这是基准")
    results = []
    try:
        # ---------------- ① 前进 ----------------
        car.log("")
        car.log("【① 前进 +%.0f cm】" % a.dist)
        car.log("     预期：车头方向（正对原料区）走 %.0f cm" % a.dist)
        ask("准备好看车怎么动了吗？")
        car.fwd(a.dist)
        car.log("     走完了。量一下：往车头方向走了吗？走了多少 cm？")
        ask("记录下实际距离，然后继续（下一步走回来）")
        car.fwd(-a.dist)
        show_imu(car, "（回来之后）")

        # ---------------- ② 顺时针 ----------------
        car.log("")
        car.log("【② spin_closed_cw(+%.0f) → 顺时针/向右转】" % a.spin)
        ys = car.imu_yaw()
        car.log("     预期：车头向右转 %.0f°，陀螺读数应该**变小** %.0f°"
                % (a.spin, a.spin))
        ask("准备好看转向了吗？")
        car.spin_closed_cw(a.spin)
        ye = car.imu_yaw()
        if ys is not None and ye is not None:
            d = norm180(ye - ys)
            car.log("     实际陀螺变化 %+.2f°" % d)
            if d < 0:
                car.log("     ✅ 顺时针 → 读数变小，符合约定")
                results.append(("顺时针 = 读数变小", True))
            else:
                car.log("     ❌ 顺时针 → 读数变大，和约定相反！陀螺方向要取反")
                results.append(("顺时针 = 读数变小", False))
        car.spin_closed_cw(-a.spin)          # 转回来

        # ---------------- ③ 逆时针 ----------------
        car.log("")
        car.log("【③ spin_closed_cw(-%.0f) → 逆时针/向左转】" % a.spin)
        ys = car.imu_yaw()
        car.log("     预期：车头向左转 %.0f°，陀螺读数应该**变大** %.0f°"
                % (a.spin, a.spin))
        ask("开始？")
        car.spin_closed_cw(-a.spin)
        ye = car.imu_yaw()
        if ys is not None and ye is not None:
            d = norm180(ye - ys)
            car.log("     实际陀螺变化 %+.2f°" % d)
            if d > 0:
                car.log("     ✅ 逆时针 → 读数变大，符合约定")
                results.append(("逆时针 = 读数变大", True))
            else:
                car.log("     ❌ 逆时针 → 读数变小，和约定相反！")
                results.append(("逆时针 = 读数变大", False))
        car.spin_closed_cw(a.spin)           # 转回来

        # ---------------- ④ 横移 ----------------
        car.log("")
        car.log("【④ 横移 right(+%.0f cm)】" % a.dist)
        car.log("     预期：车往**车头方向的右手边**平移 %.0f cm（车头方向不变）"
                % a.dist)
        ask("开始？")
        car.right(a.dist)
        car.log("     走完了。往右手边平移了吗？车头方向有没有歪？")
        ask("记录完继续（下一步移回来）")
        car.right(-a.dist)
        show_imu(car)

        # ---------------- ⑤ 对比规划假设 ----------------
        car.log("")
        car.log("【⑤ 回到起始朝向】")
        y = car.imu_yaw()
        if y is not None and y0 is not None:
            d = norm180(y0 - y)
            if abs(d) > 2.0:
                car.log("     和基准差 %+.2f°，用闭环转回来" % d)
                car.spin_closed_cw(-d)
            show_imu(car, "（应收敛到基准）")

    except KeyboardInterrupt:
        car.log("\n已中止")
    finally:
        car.stop()
        car.close_imu()
        car.close()

    # ---------------- 汇总 ----------------
    car.log("")
    car.log("=" * 70)
    car.log(" 符号对照表（route_plan 的假设）")
    car.log("=" * 70)
    car.log("  场地 +Y            → 车头方向（正对原料区）")
    car.log("  场地 +X            → 车头方向的右手边")
    car.log("  fwd(+d)            → 沿 +Y 走 d")
    car.log("  right(+d)          → 沿 +X 走 d")
    car.log("  转角正（逆时针）    → 车头向左转")
    car.log("  spin_closed_cw(+)  → 顺时针（车头右转）")
    car.log("")
    if results:
        for name, ok in results:
            car.log("  %s  %s" % ("✅" if ok else "❌", name))
    car.log("")
    car.log(" ★如果上面有 ❌：")
    car.log("   · 陀螺方向反了 → 在 route_car.py 里把 imu_yaw 取反（或改 spin_dir）")
    car.log("   · 前进/横移方向换了 → 固件里 MOTOR 的接线或方向宏需要调整")
    car.log("   · 走的距离和设定差很多 → 改 car_config.h 的 STEPS_PER_CM，重新烧录")
    car.log("=" * 70)
    return 0


if __name__ == "__main__":
    sys.exit(main())
