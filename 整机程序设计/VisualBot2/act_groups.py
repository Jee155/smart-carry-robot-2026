#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
act_groups.py —— 按 car.py 的 API 写的「全轴动作组自检」
===============================================================================
目的：把 car.py 里能动的每一个轴**逐个走一遍**，一边走一边告诉你"期望是什么"，
      并把陀螺读数一起打出来 —— **转向方向可以自动判定对错**。

为什么要这个：
    昨天"前进变后退"折腾了很久，根因是**多个执行器方向不一致**。
    一次把所有轴跑一遍、逐条记录，比一条一条试快得多，也不会漏。

--------------------------------------------------------------------------
覆盖的轴（全部来自 car.py，不新造接口）
--------------------------------------------------------------------------
   底盘   fwd(cm)  back(cm)  left(cm)  right(cm)  spin(deg, ccw=)
   底座   base_cw(pulses)  base_ccw(pulses)
   龙门   lift_up(pulses)  lift_down(pulses)
   伸缩   arm_out(pulses)  arm_in(pulses)
   夹爪   grip_open(angle)  grip_close(angle)

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2

    # 全部跑一遍（底盘 + 机械臂），每步之间停 2.5 秒
    python3 -u act_groups.py

    # 只测底盘六向（最快，1 分钟）
    python3 -u act_groups.py --only chassis

    # 只测机械臂 + 夹爪
    python3 -u act_groups.py --only arm

    # 每步停 4 秒（看得更清楚）
    python3 -u act_groups.py --pause 4

    # 只看会调什么、不动车
    python3 -u act_groups.py --dry

    # 步长调小（空间小时用）
    python3 -u act_groups.py --cm 6 --deg 30 --pulses 2000

--------------------------------------------------------------------------
★安全
--------------------------------------------------------------------------
   · 底盘会走 cm 距离、转 deg 度 —— 地上周围留 1 米
   · 机械臂会抬/降/伸/缩 —— 上方和前方留空，**手离开**
   · 每一步之间会停 --pause 秒，按 Ctrl+C 可随时中止
===============================================================================
"""
from __future__ import annotations

import argparse
import sys
import time

from route_car import RouteCar       # 继承 car.py 的 Car，多了陀螺


def norm180(a):
    a = (a + 180.0) % 360.0
    return (a - 180.0) if a >= 0 else (a + 180.0)


# ===========================================================================
# 一、动作组定义 —— (名称, 调用, 期望看到什么, karma类型)
#   karma: "dist"=平移 / "spin"=转向(用陀螺判定) / "arm"=机械臂(只能目测)
# ===========================================================================
def build_chassis(cm, deg):
    return [
        ("① 前进",   lambda c: c.fwd(cm),            "往【车头】方向走 %gcm" % cm,   "dist"),
        ("② 后退",   lambda c: c.back(cm),           "往【车尾】方向走 %gcm" % cm,   "dist"),
        ("③ 左移",   lambda c: c.left(cm),           "往【车头左手边】走 %gcm" % cm, "dist"),
        ("④ 右移",   lambda c: c.right(cm),          "往【车头右手边】走 %gcm" % cm, "dist"),
        ("⑤ 顺时针", lambda c: c.spin(deg, ccw=False),
         "俯视【顺时针】转 %g°" % deg,   "spin"),
        ("⑥ 逆时针", lambda c: c.spin(deg, ccw=True),
         "俯视【逆时针】转 %g°" % deg,   "spin"),
    ]


def build_arm(pulses, tilt_pulses=None):
    tp = pulses if tilt_pulses is None else tilt_pulses
    return [
        ("ⓐ base 顺",  lambda c: c.base_cw(tp),   "底座俯视【顺时针】转 90°", "arm"),
        ("ⓑ base 逆",  lambda c: c.base_ccw(tp),  "底座俯视【逆时针】转 90°", "arm"),
        ("ⓒ 抬升",     lambda c: c.lift_up(pulses),  "龙门架往【上】", "arm"),
        ("ⓓ 下放",     lambda c: c.lift_down(pulses), "龙门架往【下】", "arm"),
        ("ⓔ 前伸",     lambda c: c.arm_out(pulses),   "伸缩臂往【前】伸出", "arm"),
        ("ⓕ 收回",     lambda c: c.arm_in(pulses),    "伸缩臂往【回】缩回", "arm"),
        ("ⓖ 张开",     lambda c: c.grip_open(),       "夹爪【张开】", "arm"),
        ("ⓗ 闭合",     lambda c: c.grip_close(),      "夹爪【夹紧】", "arm"),
    ]


# ===========================================================================
# 二、执行
# ===========================================================================
def run_group(car, group, pause, dry, results):
    for name, fn, expect, kind in group:
        car.log("")
        car.log("-" * 66)
        car.log("  %s" % name)
        car.log("  期望：%s" % expect)
        if dry:
            car.log("  [dry] 跳过")
            results.append((name, expect, "dry", None))
            continue

        y1 = car.imu_yaw() if kind == "spin" else None
        t0 = time.time()
        try:
            fn(car)
        except Exception as e:                             # noqa: BLE001
            car.log("  !! 执行异常：%r" % (e,))
            results.append((name, expect, "异常", None))
            continue
        dt = time.time() - t0

        if kind == "spin":
            time.sleep(0.3)
            y2 = car.imu_yaw()
            if y1 is not None and y2 is not None:
                d = norm180(y2 - y1)
                # 顺时针 → 陀螺应减小
                want_neg = ("顺时针" in expect)
                ok = (d < 0) if want_neg else (d > 0)
                verdict = ("✅ 方向对" if ok else "❌ 方向反")
                car.log("  陀螺 Δ = %+.2f°   （期望 %s）  → %s"
                        % (d, "负" if want_neg else "正", verdict))
                results.append((name, expect, verdict, d))
            else:
                car.log("  陀螺读不到，只能目测")
                results.append((name, expect, "目测", None))
        else:
            car.log("  耗时 %.1fs" % dt)
            results.append((name, expect, "目测", None))

        if pause > 0 and not dry:
            car.log("  停 %.1fs 观察…（Ctrl+C 中止）" % pause)
            try:
                time.sleep(pause)
            except KeyboardInterrupt:
                raise


# ===========================================================================
# 三、汇总
# ===========================================================================
def summary(results, only):
    print()
    print("=" * 74)
    print(" 汇总 —— 把【实际现象】列填上回我")
    print("=" * 74)
    print("  %-12s %-26s %-12s %s" % ("动作", "期望", "陀螺判定", "实际现象"))
    print("  " + "-" * 70)
    for name, expect, verdict, d in results:
        print("  %-12s %-26s %-12s %s" % (name, expect, verdict, "______"))
    print("  " + "-" * 70)
    print("""
 判读指南
 ────────
 【底盘】【① ②】反了          → 固件 DIR_FORWARD/DIR_BACKWARD 整行互换
 【① ~ ⑥ 全反】               → 固件 DIR_INVERT = 1（一处改全部）
 【③④】左右反、【⑤⑥】顺逆反   → 同样 DIR_INVERT = 1
 【ⓐⓑ】base 顺逆反            → route_car.base_cw/ccw 互换，或固件 TTL 方向
 【ⓖⓗ】夹爪张开闭合反         → route_car.grip_open/grip_close 的 angle 互换
 【ⓒⓓ】上下反、【ⓔⓕ】伸缩反   → 同上，改对应 pulses 的符号或固件方向

 陀螺判定那列如果出现 ❌，说明【转向符号】或【陀螺符号】有一个要取反：
    · 顺时针时陀螺变大 → 加 --imu-sign -1
    · 车实际转的方向和"顺时针"相反 → 改 SPIN_SIGN（或固件 DIR_CCW/DIR_CW）
""")


# ===========================================================================
def main():
    ap = argparse.ArgumentParser(description="全轴动作组自检（按 car.py 的 API）")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--only", default="all", choices=("all", "chassis", "arm"))
    ap.add_argument("--cm", type=float, default=10.0, help="平移距离 cm")
    ap.add_argument("--deg", type=float, default=30.0, help="自旋角度 °")
    ap.add_argument("--pulses", type=int, default=3000, help="机械臂脉冲数")
    ap.add_argument("--pause", type=float, default=2.5, help="每步观察时间 s")
    ap.add_argument("--dry", action="store_true", help="只打印不动作")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    # --dry 用 MockLower（不需要 pyserial，也不碰串口）
    car = RouteCar(port=a.port, baud=a.baud, dry_run=a.dry)
    car.log("=" * 74)
    car.log(" 全轴动作组自检（按 car.py 的 API）")
    car.log("=" * 74)
    car.log("  范围 %s   平移 %gcm   自旋 %g°   机械臂 %d 脉冲   每步停 %.1fs"
            % (a.only, a.cm, a.deg, a.pulses, a.pause))
    car.log("")
    car.log("  ★安全：地上留 1 米，机械臂上方/前方留空，手离开")
    car.log("  ★Ctrl+C 可随时中止")
    car.log("")

    if not a.dry:
        car.open_imu()
        y = car.imu_yaw()
        if y is None:
            car.log("  !! 陀螺读不到 —— 转向方向只能目测")
        else:
            car.log("  [IMU] 起始 %.2f°" % y)
        try:
            input("  准备好了按回车开始（Ctrl+C 取消）: ")
        except EOFError:
            pass

    groups = []
    if a.only in ("all", "chassis"):
        groups.append(("底盘六向", build_chassis(a.cm, a.deg)))
    if a.only in ("all", "arm"):
        groups.append(("机械臂 + 夹爪", build_arm(a.pulses)))

    results = []
    try:
        for title, g in groups:
            car.log("")
            car.log("=" * 74)
            car.log(" %s（%d 步）" % (title, len(g)))
            car.log("=" * 74)
            run_group(car, g, a.pause, a.dry, results)
    except KeyboardInterrupt:
        car.log("\n已中止")
    finally:
        car.stop()
        car.close_imu()
        car.close()

    summary(results, a.only)
    return 0


if __name__ == "__main__":
    sys.exit(main())
