#!/usr/bin/env python3
"""probe_mm.py —— 验证下位机**毫米级平移**命令（协议 0x05 / 0x06）

为什么要单独验一下：毫米命令在**固件里早就实现了**
（`protocol_and_main.c` 的 `case CMD_MOVE_X_MM: Chassis_MoveX_mm(...)`，命令码 0x05/0x06），
但上位机一直没用过、你手上烧的固件也未必是那一版 —— 所以**先确认它真的能动**，
再拿它做视觉对中（对中要精确到 0.5cm，靠的就是这条通道）。

测法：各方向发一小段毫米位移，量实际走了多少；顺手对比 cm 版的"小位移被截断"现象。

用法::

    cd /root/VisualBot3
    python3 -u tools/probe_mm.py                 # 只发 mm 命令（默认每个方向 30mm）
    python3 -u tools/probe_mm.py --mm 50         # 改位移量
    python3 -u tools/probe_mm.py --dir fwd       # 只测一个方向
    python3 -u tools/probe_mm.py --compare       # 顺便对比：发 0.5cm（cm 版）看车动不动
    python3 -u tools/probe_mm.py --dry-run       # 不连车，只看会发什么帧

⚠️ 会让车真的移动，先确认周围清空、车在开阔处。
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "lower_api.py").exists() else HERE
for _p in ("/root/VisualBot", "/root/VisualBot2", str(ROOT), str(HERE)):
    if not _p or not os.path.isdir(_p):
        continue
    while _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)

os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

DIRS = ("fwd", "back", "left", "right")


def main() -> int:
    """按方向逐个发 mm 命令，打印帧与耗时，让你量实际位移。"""
    parser = argparse.ArgumentParser(description="验证毫米级平移命令（0x05/0x06）")
    parser.add_argument("--port", default="/dev/stm32")
    parser.add_argument("--mm", type=int, default=30, help="每次移动多少毫米（默认 30）")
    parser.add_argument("--dir", default="", help="只测一个方向：fwd/back/left/right")
    parser.add_argument("--pause", type=float, default=1.2, help="每次之间停几秒")
    parser.add_argument("--compare", action="store_true",
                        help="顺便对比 cm 版：发 0.5cm 看车动不动（验证截断问题）")
    parser.add_argument("--dry-run", action="store_true", help="不连车，只打印帧")
    args = parser.parse_args()

    from lower_api import pack_move_x_mm, pack_move_y_mm

    print("=" * 74)
    print("毫米级平移验证（协议 0x05 前后 / 0x06 左右，固件 chassis.c 的 Chassis_MoveX_mm）")
    print("  帧格式：%s" % pack_move_x_mm(0).hex(" "))
    print("  毫米版前后 +%dmm 的帧：%s" % (args.mm, pack_move_x_mm(args.mm).hex(" ")))
    print("  毫米版左右 +%dmm 的帧：%s" % (args.mm, pack_move_y_mm(args.mm).hex(" ")))
    print("=" * 74)

    if args.dry_run:
        print("dry-run：只看帧，不连车")
        return 0

    from car import Car

    car = Car(port=args.port, baud=115200, dry_run=False, log=print)
    car.setup(chassis_vel=7, chassis_acc=6, chassis_dec=3)
    targets = (args.dir,) if args.dir in DIRS else DIRS
    try:
        input("确认周围清空后按回车开始（Ctrl-C 中止）…")
        for name in targets:
            print("\n--- %s %dmm（毫米级）---" % (name, args.mm))
            t0 = time.time()
            {"fwd": car.fwd_mm, "back": car.back_mm,
             "left": car.left_mm, "right": car.right_mm}[name](args.mm)
            print("    耗时 %.2fs" % (time.time() - t0))
            time.sleep(args.pause)

        if args.compare:
            print("\n--- 对比：cm 版发 0.5cm（应当**不动**，因为 int(0.5)=0）---")
            for name in ("fwd", "left"):
                print("  %s 0.5cm …" % name)
                {"fwd": car.fwd, "left": car.left}[name](0.5)
                time.sleep(args.pause)
            print("  注：cm 版底层是 abs(int(cm))，0.5 → 0，所以这两下发下去车不会动；"
                  "毫米版才修得动。")
    except KeyboardInterrupt:
        print("\n中止")
    finally:
        car.close()
        print("\n收工。请量一下每次实际走了多少 mm，和 %d 比一下："
              "差得多就说明 STEPS_PER_MM（固件 car_config.h 里 = 10）要重标。" % args.mm)
    return 0


if __name__ == "__main__":
    sys.exit(main())
