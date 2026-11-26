#!/usr/bin/env python3
"""gyro_calib.py —— 陀螺仪「零位标定 / 方向符号确认 / 转向闭环验证」三件套

为什么单独做这个工具：`gyro.py` 里有三件事**必须现场量一次**才能定死，
而且都跟"魔术贴随便贴"这个前提有关：

  ① **零点**：每次贴的位置/上电时机都不同，绝对 Yaw 没意义 ⇒ 每次发车前要标一次；
  ② **方向符号 `SPIN_SIGN`**：维特模块按右手定则（Z 轴朝上时逆时针为正），
     但**装到车底后 Z 轴可能朝下**，符号就反了。这个只能用"让车转一次、看读数
     往哪边走"来定 —— 就是 `--check-sign`；
  ③ **闭环效果**：残差补转到底能不能把误差压到 ±1°，用 `--spin` 实测。

用法::

    cd /root/VisualBot3
    sudo python3 tools/gyro_calib.py --zero              # ① 零位标定（车静止、车头摆正）
    sudo python3 tools/gyro_calib.py --check-sign        # ② ★测方向符号（车会转 90°！）
    sudo python3 tools/gyro_calib.py --spin 90           # ③ 闭环转 90°（车会动！）
    sudo python3 tools/gyro_calib.py --spin -90          #    反方向
    sudo python3 tools/gyro_calib.py --watch             # 只看角度，不动车

⚠️ `--check-sign` 与 `--spin` 都会**让车真的转动**，先确认周围清空、车在开阔处。
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "gyro.py").exists() else HERE
for _p in ("/root/VisualBot", "/root/VisualBot2", str(ROOT), str(HERE)):
    if not _p or not os.path.isdir(_p):
        continue
    while _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)

os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

from gyro import SPIN_SIGN, Gyro  # noqa: E402


def build_car(port: str, dry_run: bool) -> Any:
    """连车并下发底盘参数（照 grab_demo 那套现场值）。"""
    from car import Car

    vehicle: Any = Car(port=port, baud=115200, dry_run=dry_run)
    if dry_run:
        print("  dry-run：不连车")
        return vehicle
    try:
        import grab_demo as gd

        vehicle.setup(chassis_vel=gd.CHASSIS_VEL, chassis_acc=gd.CHASSIS_ACC,
                      chassis_dec=gd.CHASSIS_DEC, base90=gd.BASE_90, ttl_vel=gd.TTL_VEL)
    except Exception as error:
        print("  （下发底盘参数失败：%r，用默认值继续）" % error)
    return vehicle


def do_watch(gyro: Gyro, seconds: float) -> None:
    """只读角度，不动车。"""
    print("─" * 66)
    print("只读模式：手动转动模块/车，看角度跟不跟（%.0fs）" % seconds)
    end = time.time() + seconds
    while time.time() < end:
        time.sleep(0.25)                 # 数据由 gyro 的后台轮询线程持续喂进来
        raw = gyro.raw_yaw()
        print("  相对 %+8.2f°   角速度 %+8.2f°/s   绝对 %s"
              % (gyro.relative(), gyro.rate(),
                 ("%+8.2f°" % raw) if raw is not None else "   —   "))


def do_check_sign(gyro: Gyro, args: argparse.Namespace) -> int:
    """★让车原地逆时针转一次，看陀螺仪读数的正负 → 定 SPIN_SIGN。"""
    # ★必须用 `--stm32`（下位机串口），**不是** `--port`（陀螺仪串口）！
    #   2026-09-29 现场踩过：误传成陀螺仪的口 → 下位机也去开 /dev/ttyS1 → 两个对象抢同一路
    #   串口 → 下位机 ACK 全部超时（一路串口不能被两个打开者共享）。
    car = build_car(args.stm32, args.dry_run)
    try:
        if args.dry_run:
            print("dry-run：跳过实际转动，只打印步骤")
            return 0
        print("=" * 66)
        print("方向符号确认：接下来车会**原地逆时针(ccw=True)转 %d°**" % args.deg)
        print("  · 如果陀螺仪读数变成**正**的 ⇒ 角度增大 = 逆时针 ⇒ SPIN_SIGN = +1")
        print("  · 如果陀螺仪读数变成**负**的 ⇒ 角度增大 = 顺时针 ⇒ SPIN_SIGN = -1")
        print("  （模块装在车底、Z 轴朝向不同，两者都可能，必须实测）")
        print("=" * 66)
        input("确认周围清空后按回车开始…")
        before = gyro.raw_accum()
        car.spin(abs(args.deg), ccw=True)
        time.sleep(1.2)                      # 等车停稳（后台轮询一直在读，不会丢角度）
        delta = gyro.raw_accum() - before
        print()
        print("  车转了 ccw %d°，陀螺仪原始累积变化 = %+.2f°" % (args.deg, delta))
        if abs(delta) < 10.0:
            print("  ⚠️ 读数几乎没动 —— 检查：① 模块是否贴牢（没跟着转？）"
                  "② 波特率/接线 ③ 是不是把模块贴在了不随车转的位置")
            return 2
        sign = 1 if delta > 0 else -1
        print("  ⇒ 结论：**SPIN_SIGN = %+d**" % sign)
        print("     请把 gyro.py 参数区的 `SPIN_SIGN` 改成 %+d" % sign)
        print("     （当前文件里是 %+d）" % SPIN_SIGN)
        return 0
    finally:
        if not args.dry_run:
            car.close()


def do_spin(gyro: Gyro, args: argparse.Namespace) -> int:
    """闭环转向验证。"""
    car = build_car(args.stm32, args.dry_run)       # ★同上：用下位机串口
    try:
        print("=" * 66)
        print("闭环转向验证：目标 %+.1f°（残差容差 ±%.1f°，最多 %d 轮）"
              % (args.deg, args.tol, args.rounds))
        print("=" * 66)
        if not args.dry_run:
            input("确认周围清空后按回车开始…")
        ok, remain = gyro.spin_relative(car, args.deg, tol=args.tol,
                                        max_rounds=args.rounds)
        print()
        print("%s 结果：目标 %+.2f°，残差 %+.2f°" % ("✓ 达标" if ok else "✗ 未达标",
                                                     args.deg, remain))
        if not ok:
            print("   排查：① SPIN_SIGN 对不对（先跑 --check-sign）"
                  "② 放大 --rounds ③ 车是否打滑/被挡住")
        return 0 if ok else 1
    finally:
        if not args.dry_run:
            car.close()


def main() -> int:
    """入口：标定 / 测符号 / 闭环验证。"""
    parser = argparse.ArgumentParser(description="陀螺仪标定与验证")
    parser.add_argument("--port", default="/dev/ttyS1", help="陀螺仪串口")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--stm32", default="/dev/stm32", help="下位机串口（转向用）")
    parser.add_argument("--zero", action="store_true", help="只做零位标定")
    parser.add_argument("--check-sign", action="store_true", help="★测 SPIN_SIGN（车会转！）")
    parser.add_argument("--spin", type=float, default=None, metavar="DEG",
                        help="闭环转多少度（车会动！）")
    parser.add_argument("--watch", action="store_true", help="只读角度，不动车")
    parser.add_argument("--seconds", type=float, default=20.0, help="--watch 跑多久")
    parser.add_argument("--deg", type=float, default=90.0, help="--check-sign 转多少度")
    parser.add_argument("--tol", type=float, default=1.0, help="闭环残差容差（度）")
    parser.add_argument("--rounds", type=int, default=3, help="闭环最多补转几轮")
    parser.add_argument("--dry-run", action="store_true", help="不连车/不动车")
    args = parser.parse_args()

    # ★防呆：陀螺仪（40PIN UART1 = /dev/ttyS1）和下位机（USB 串口 = /dev/stm32）必须分开。
    #   一路串口不能被两个打开者共享 —— 撞在一起时下位机 ACK 会全部超时（现场踩过）。
    if args.stm32 == args.port:
        print("!! --stm32 与 --port 指向同一个串口（%s）—— 下位机和陀螺仪不能共用一路串口！"
              % args.port)
        print("   陀螺仪接 40PIN 的 UART1（/dev/ttyS1）；下位机走 USB 串口（/dev/stm32 或 /dev/ttyUSB0）")
        return 2

    gyro = Gyro(args.port, args.baud)
    if not gyro.open():
        return 1
    try:
        if not gyro.calibrate():
            return 1
        if args.zero and not (args.check_sign or args.spin is not None or args.watch):
            print("零位标定完成（用 --watch 看角度、--check-sign 测方向）")
            return 0
        if args.watch:
            do_watch(gyro, args.seconds)
        if args.check_sign:
            # 测符号时把 SPIN_SIGN 当 1 处理（用 raw_accum 读，不受影响）
            return do_check_sign(gyro, args)
        if args.spin is not None:
            args.deg = args.spin
            return do_spin(gyro, args)
        if not (args.zero or args.watch):
            parser.print_help()
        return 0
    except KeyboardInterrupt:
        print("\n中止")
        return 130
    finally:
        gyro.close()


if __name__ == "__main__":
    sys.exit(main())
