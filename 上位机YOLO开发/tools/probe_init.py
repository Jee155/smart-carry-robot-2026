#!/usr/bin/env python3
"""probe_init.py —— 初始化动作组卡住时的**分步诊断**

背景（2026-10-11）：主程序 `avoid_main.py` 跑初始化动作组时，日志停在
    `[lower] 动作组已下发 gid=7（3 步）：...`
然后就不动了、机械臂也没动。而 `--skip-init` 一切正常 —— 说明串口/固件/上位机
都好，**问题只在这 3 步动作**。

这个脚本把问题**二分**开：

  方式 A `--mode single`：**绕开**固件的动作组解释器（`motion.c`），直接用 TTL
                          单轴命令（0x10/0x11/0x12）驱动每一根轴，一条一条发、
                          每条之间停下来让你观察 —— 验证**电机本身能不能动**。
  方式 B `--mode group` ：按原路径整组下发（0x21×N + 0x24），**复现主程序行为**。

判读：

| A（单轴直发） | B（整组） | 结论 |
| --- | --- | --- |
| 能动 | 卡住 | **动作组解释器 / 下发内容**的问题（`motion.c`、步骤格式、gid） |
| 不动 | 卡住 | **电机 / 驱动 / 供电 / 机械**的问题（顶死限位、驱动器没上电、线松） |
| 能动 | 能动 | 那主程序那次是**偶发**（最可能：当时机械臂不在"上电摆放位"，顶死过） |

用法::

    cd /root/VisualBot3
    python3 tools/probe_init.py --list               # 只看将要做什么，不动电机
    python3 tools/probe_init.py --mode single        # ★方式 A（先跑这个）
    python3 tools/probe_init.py --mode single --axis 4   # 只测 base 轴
    python3 tools/probe_init.py --mode group         # 方式 B（复现主程序）

⚠️ 会让机械臂真的运动。先确认周围清空，**并且机械臂处于"上电摆放位"**
（伸缩收回、龙门放低、base 朝正前）—— 初始化是**相对行程**，臂已经在起始位
再跑一遍会顶死限位（`route_car.py` 的注释专门警告过）。
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "avoid_main.py").exists() else HERE
for _p in ("/root/VisualBot", "/root/VisualBot2", str(ROOT), str(HERE)):
    if not _p or not os.path.isdir(_p):
        continue
    while _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)

#: 与 avoid_main.py / route_main.py 一致的初始化动作组
INIT_STEPS: list[tuple[Any, ...]] = [
    ("axis", 1, 0, 2000, 250),   # 伸缩前伸到机械零点
    ("axis", 2, 1, 5000, 80),    # 龙门抬升到机械零点
    ("axis", 4, 1, 4800, 200),   # base 右转回正
]

AXIS_NAME = {1: "轴1 伸缩滑台", 2: "轴2 龙门（id2）", 3: "轴3 龙门（id3）", 4: "轴4 base"}

CHASSIS_VEL, CHASSIS_ACC, CHASSIS_DEC = 7, 6, 3
BASE_90, TTL_VEL = 4800, 80


def show_steps() -> None:
    """打印将要执行的动作。"""
    print("初始化动作组（%d 步）：" % len(INIT_STEPS))
    for index, step in enumerate(INIT_STEPS, 1):
        if str(step[0]).lower() == "axis":
            _kind, axis, direction, pulses, vel = step
            print("  %d. %s：方向 %s，%d 脉冲 @ %d RPM"
                  % (index, AXIS_NAME.get(int(axis), "轴%s" % axis),
                     "正" if int(direction) == 0 else "反", int(pulses), int(vel)))
        else:
            print("  %d. %s" % (index, step))


def build(port: str, dry_run: bool) -> Any:
    """连车 + 下发底盘参数（与主程序同一套值）。"""
    if dry_run:
        print("[dry-run] 不连车")
        return None
    from route_car import RouteCar

    car: Any = RouteCar(port=port, baud=115200, dry_run=False, log=print)
    car.setup(chassis_vel=CHASSIS_VEL, chassis_acc=CHASSIS_ACC,
              chassis_dec=CHASSIS_DEC, base90=BASE_90, ttl_vel=TTL_VEL)
    return car


def mode_single(car: Any, args: argparse.Namespace) -> int:
    """★方式 A：绕开动作组解释器，逐轴直发 TTL 命令（每条之间停下来观察）。"""
    print("=" * 70)
    print("方式 A：**单轴直发**（绕开固件的动作组解释器 motion.c）")
    print("  · 走的是 0x10 / 0x11 / 0x12（TTLctrl 单轴命令，固件里是**非阻塞**的）")
    print("  · 每发一条都会停下来，请**盯着机械臂**看那一根轴动没动")
    print("  · 目的：判断'电机本身能不能动'，与'动作组'无关")
    print("=" * 70)
    for index, step in enumerate(INIT_STEPS, 1):
        if str(step[0]).lower() != "axis":
            continue
        _kind, axis, direction, pulses, vel = step
        axis = int(axis)
        if args.axis and axis != args.axis:
            continue
        name = AXIS_NAME.get(axis, "轴%d" % axis)
        print("\n--- 第 %d 条：%s　方向%s　%d 脉冲 @%d RPM ---"
              % (index, name, "正" if int(direction) == 0 else "反", int(pulses), int(vel)))
        input("    准备好后按回车发送（Ctrl-C 中止）…")
        if car is None:
            print("    （dry-run：只打印，不发）")
            continue
        started = time.time()
        try:
            ok = car.lower.ttl(axis, int(direction), int(vel), int(pulses))
        except Exception as error:
            print("    !! 发送异常：%r" % error)
            continue
        print("    已发（回执 %s，耗时 %.2fs）。★请回答：这根轴动了吗？"
              % ("OK" if ok else "超时/失败", time.time() - started))
        time.sleep(2.5)                                 # 留时间观察机械臂
    print("\n" + "=" * 70)
    print("方式 A 结束。判读：")
    print("  · 都动了        → 电机/驱动/供电都好，问题在**动作组那条路**（跑 --mode group 再看）")
    print("  · 某个轴不动    → 就是**那根轴**的问题（驱动/线/机械顶死）")
    print("  · 全都不动      → 电机侧没通电/驱动没使能/线松（先查硬件，别再看代码）")
    print("=" * 70)
    return 0


def mode_group(car: Any, args: argparse.Namespace) -> int:
    """方式 B：按原路径整组下发（复现主程序的卡住现象）。"""
    print("=" * 70)
    print("方式 B：**整组下发**（0x21×N + 0x24，与主程序完全同路径）")
    print("  超时设为 %.0fs；卡住的话会在这里等满超时再报错" % args.timeout)
    print("=" * 70)
    input("确认机械臂在【上电摆放位】、周围清空后按回车…")
    if car is None:
        print("（dry-run：只打印，不发）")
        return 0
    started = time.time()
    ok = car.init_axes(INIT_STEPS)
    print("\n结果：%s（耗时 %.1fs）"
          % ("✓ 下位机回执整组完成" if ok else "✗ 超时/失败 —— 动作没走完或没回执",
             time.time() - started))
    if not ok:
        print("  说明：`Motion_Run()` 卡住不返回（固件里它是**阻塞到整组完成**的）。")
        print("  结合方式 A 的结果判断：A 能动 → 动作组解释器/下发内容的问题；")
        print("                          A 也不动 → 电机/机械的问题。")
    return 0 if ok else 1


def main() -> int:
    """入口。"""
    parser = argparse.ArgumentParser(description="初始化动作组分步诊断")
    parser.add_argument("--port", default="/dev/stm32")
    parser.add_argument("--mode", default="single", choices=("single", "group"),
                        help="single=单轴直发（默认，先跑这个）；group=整组下发（复现主程序）")
    parser.add_argument("--axis", type=int, default=0, help="只测某一根轴（1/2/3/4）")
    parser.add_argument("--timeout", type=float, default=30.0, help="group 模式的等待超时")
    parser.add_argument("--list", action="store_true", help="只打印动作，不连车")
    parser.add_argument("--dry-run", action="store_true", help="不连车")
    args = parser.parse_args()

    show_steps()
    if args.list:
        return 0

    print()
    car = build(args.port, args.dry_run)
    try:
        if args.mode == "single":
            return mode_single(car, args)
        return mode_group(car, args)
    except KeyboardInterrupt:
        print("\n中止")
        return 130
    finally:
        if car is not None:
            car.close()


if __name__ == "__main__":
    sys.exit(main())
