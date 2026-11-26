#!/usr/bin/env python3
"""spin_calib.py —— 自旋角度标定（量出单次 90° 的真实偏差，给出修正值）

为什么要它：固件 `Chassis_Rotate_deg()` 就是一行 `steps = deg × STEPS_PER_DEGREE(36)`，
    一个常数决定所有转向。若它偏了，**每次转向都往同一方向偏一点点**，
    一条避障路线十几二十次转向下来，车头能歪出十几度 —— 靠手感"修一点"很难收敛，
    得先把**单次偏差量出来**。

原理：同向连转 N 次 90°（N 取 4 的倍数），理论上正好转整数圈、车头回到原朝向；
    量出最终车头偏离参考线的角度 Δ，则
        单次偏差 = Δ / N
        修正系数 = 90 / (90 + 单次偏差)

用法::

    cd /root/VisualBot3
    python3 -u tools/spin_calib.py                   # 逆时针 4 次 × 90°（正好一圈）
    python3 -u tools/spin_calib.py --rounds 8        # 8 次（误差放大一倍，更好量）
    python3 -u tools/spin_calib.py --cw --rounds 4   # 顺时针
    python3 -u tools/spin_calib.py --dry-run         # 不连车，只看流程
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "avoid_main.py").exists() else HERE
for _p in (str(ROOT), str(HERE)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from avoid_runner import (  # noqa: E402
    BASE_90,
    CHASSIS_ACC,
    CHASSIS_DEC,
    CHASSIS_VEL,
    TTL_VEL,
    find_serial,
)

#: 固件里当前的每度步数（改固件时对照用）
FIRMWARE_STEPS_PER_DEGREE = 36


def main() -> int:
    """交互：连转 N 次 → 量偏差 → 算出修正值。"""
    parser = argparse.ArgumentParser(description="自旋角度标定")
    parser.add_argument("--port", default="", help="串口（默认自动找）")
    parser.add_argument("--rounds", type=int, default=4, help="同向转几次（默认 4 = 正好一圈）")
    parser.add_argument("--deg", type=float, default=90.0, help="每次转多少度")
    parser.add_argument("--cw", action="store_true", help="顺时针（默认逆时针）")
    parser.add_argument("--pause", type=float, default=1.0, help="每次之间停几秒")
    parser.add_argument("--gain", type=float, default=1.0,
                        help="给每次角度乘的系数（★免烧固件试系数：想试 1.0033 就填它）")
    parser.add_argument("--dry-run", action="store_true", help="不连车，只看流程")
    args = parser.parse_args()

    port = args.port or find_serial()
    total = args.deg * args.rounds
    print("=" * 74)
    print("自旋角度标定：%s 转 %d 次 × %.0f° = %.0f°（%.2f 圈）"
          % ("顺时针" if args.cw else "逆时针", args.rounds, args.deg, total, total / 360.0))
    print("  做法：车摆正（车头对准地面参考线/胶带）→ 回车开始 →")
    print("        转完量「车头最终偏离参考线多少度」→ 回填系数")
    print("=" * 74)

    if not args.dry_run and not port:
        print("!! 找不到串口（/dev/stm32 / ttyUSB / ttyACM 都没有）—— 先用 --dry-run 看流程")
        return 1

    car = None
    if not args.dry_run:
        from route_car import RouteCar  # 复用现成的底盘接口

        car = RouteCar(port=port, baud=115200, dry_run=False, log=print)
        car.setup(chassis_vel=CHASSIS_VEL, chassis_acc=CHASSIS_ACC,
                  chassis_dec=CHASSIS_DEC, base90=BASE_90, ttl_vel=TTL_VEL)

    try:
        input("摆好车、地面做好参考标记后按回车开始（Ctrl-C 中止）…")
    except EOFError:
        print("（不是交互终端，直接开始）")

    carry = 0.0
    try:
        for index in range(1, args.rounds + 1):
            want = args.deg * args.gain + carry      # 误差扩散：取整余数摊到下一次
            value = float(round(want))
            carry = want - value
            print("[%d/%d] %s 目标 %.0f° → 下发 %.0f°（系数 %.4f）"
                  % (index, args.rounds, "顺时针" if args.cw else "逆时针",
                     args.deg, value, args.gain), flush=True)
            if car is not None:
                car.spin(value, ccw=not args.cw)
            time.sleep(args.pause if car is not None else 0.2)
    except KeyboardInterrupt:
        print("\n中止")
        if car is not None:
            car.close()
        return 130

    if car is not None:
        car.close()

    print()
    print("现在车头**应该**和开始时朝向一致。")
    try:
        raw = input("量一下最终车头偏离参考线多少度？"
                    "（顺时针偏为正、逆时针偏为负；回车=0）: ").strip()
    except EOFError:
        print("\n读不到输入（不是交互终端）—— 这个标定必须在终端里手动跑")
        return 2
    try:
        delta = float(raw) if raw else 0.0
    except ValueError:
        print("没读懂这个数：%r" % raw)
        return 2

    per_round = delta / args.rounds
    gain = args.deg / (args.deg + per_round) if (args.deg + per_round) else 1.0
    print()
    print("=" * 74)
    print("总偏差 %+.2f°　→　单次（每次 %.0f°）偏差 %+.2f°（%s）"
          % (delta, args.deg, per_round, "多转" if per_round > 0 else "少转"))
    print("修正系数 SPIN_GAIN = %.4f" % gain)
    print("-" * 74)
    print("① 上位机（免重烧，立刻可用）：")
    print("     改 avoid_runner.py：  SPIN_GAIN = %.4f" % gain)
    print("② 固件（一劳永逸，但要 Rebuild + 重烧）：")
    target = FIRMWARE_STEPS_PER_DEGREE * gain
    if abs(target - FIRMWARE_STEPS_PER_DEGREE) < 0.5:
        print("     现在这点偏差用**整数** STEPS_PER_DEGREE 修不动"
              "（只差 %.2f 步/度，四舍五入还是 %d）"
              % (target - FIRMWARE_STEPS_PER_DEGREE, FIRMWARE_STEPS_PER_DEGREE))
        print("     → 想根治就把固件改成千分之一度精度（一行）：")
        print("        #define STEPS_PER_DEGREE_X10  %d" % max(1, round(target * 10)))
        print("        int32_t steps = (deg >= 0 ? deg : -deg) * STEPS_PER_DEGREE_X10 / 10;")
    else:
        print("     改 26091601TEST/CLEAN/car_config.h：")
        print("       #define STEPS_PER_DEGREE  %d   →   %d"
              % (FIRMWARE_STEPS_PER_DEGREE, max(1, round(target))))
    print("     （改完必须 Rebuild + 重新烧录，见 drive_calib.py 的同一套流程）")
    print("=" * 74)
    return 0


if __name__ == "__main__":
    sys.exit(main())
