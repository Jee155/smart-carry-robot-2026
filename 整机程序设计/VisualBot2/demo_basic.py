#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
demo_basic.py —— 底盘最小自检：前进 1 m -> 后退 1 m -> 自旋 90°
===============================================================================
目的只有一个：**确认「上位机 -> 串口 -> 固件 -> 四个轮子」这条链路是通的，
而且方向符号是对的**。跑通它，才谈得上跑图。

★ 它只用到固件**本来就支持**的三条老命令：
      0x01 前后(cm)   0x02 左右(cm)   0x03 自旋(deg)
  所以：
      · 不需要陀螺仪
      · 不需要读 Emm 编码器
      · 不需要 Emm 地址 / Response / 单位标定
      · 不需要视觉、不需要改固件
  -> **明天把 VisualBot2 拷进 RDK 就能直接跑。**

与 route_main.py 的关系：route_main 是"跑比赛"，本文件是"先证明车能动"。
建议顺序：demo_basic.py 跑通 -> route_debug.py 标定 -> route_main.py 跑图。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2

    # 先不连车，验证脚本和环境（不串口、不动电机）
    python3 -u demo_basic.py --dry-run

    # ★真跑（每步之间等你按回车；默认就是这个模式）
    python3 -u demo_basic.py --port /dev/stm32

    # 一口气跑完（跳过所有回车确认）
    python3 -u demo_basic.py --port /dev/stm32 --auto

    # 自定义距离/角度/方向
    python3 -u demo_basic.py --port /dev/stm32 --forward 50 --back 50 --deg 45 --ccw

    # 只测前进
    python3 -u demo_basic.py --port /dev/stm32 --skip-back --skip-spin

--------------------------------------------------------------------------
安全提醒（务必看）
--------------------------------------------------------------------------
    · 第一次跑请**架空车轮**，确认方向对了再落地
    · 前进 1 m 在场地里要清空 1.5 m 空间
    · 随时 Ctrl-C：脚本会捕获并**主动发停车命令**
    · 如果车走反了或不动，**先别改这份脚本** —— 那是
      固件底盘方向表(lower_api._RIGHT_SIGN / chassis.c DIR_*)的问题
===============================================================================
"""
from __future__ import annotations

import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in ("/root/VisualBot", "/root/VisualBot2", HERE):
    if _p and os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import lower_api as LA                                          # noqa: E402


BAR = "=" * 70

# 中文 Windows 控制台是 GBK，遇到 emoji 会抛 UnicodeEncodeError。
# 这里统一切 UTF-8 且 errors='replace'：即使终端显示乱码，程序也不会崩。
try:
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
except Exception:
    pass


def log(msg=""):
    print(msg, flush=True)


def wait_enter(prompt, auto):
    """auto 模式直接过；否则等回车。EOF/q 返回 False 表示中止。"""
    if auto:
        return True
    try:
        s = input(prompt).strip().lower()
    except EOFError:
        return False
    return s != "q"


def run_step(name, cmd_value, fn, lower):
    """执行一步：打印指令 -> 发命令 -> 计时。返回耗时秒。"""
    log("  > %-22s 指令: %s" % (name, cmd_value))
    t0 = time.time()
    ok = fn()
    dt = time.time() - t0
    log("    %s  耗时 %.2f s" % ("[OK] 完成" if ok else "[!] 无 ACK（可能超时）", dt))
    return dt


def main():
    ap = argparse.ArgumentParser(
        description="底盘最小自检：前进1m / 后退1m / 自旋90°",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/stm32",
                    help="串口设备（udev 固定名；没有的话用 /dev/ttyUSB0）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--dry-run", action="store_true",
                    help="不连车、不动电机，只验证脚本流程")
    ap.add_argument("--auto", action="store_true",
                    help="跳过所有回车确认，一口气跑完")
    ap.add_argument("--forward", type=float, default=100.0, help="前进 cm（默认 100）")
    ap.add_argument("--back", type=float, default=100.0, help="后退 cm（默认 100）")
    ap.add_argument("--deg", type=float, default=90.0, help="自旋角度（默认 90）")
    ap.add_argument("--ccw", action="store_true", help="逆时针转（默认顺时针）")
    ap.add_argument("--pause", type=float, default=1.0, help="每步之间停几秒")
    ap.add_argument("--skip-back", action="store_true", help="跳过后退")
    ap.add_argument("--skip-spin", action="store_true", help="跳过自旋")
    a = ap.parse_args()

    if a.forward > 120 or a.back > 120:
        log("!! 超过 120cm：固件 0x01/0x02 的载荷是 int8（±127），请拆成两段")
        return 2

    log(BAR)
    log(" 底盘最小自检 demo")
    log(BAR)

    # ---- 环境自检（★这一步能省掉一半的排查时间）------------------------
    log("[环境]")
    log("  python      : %s" % sys.version.split()[0])
    log("  cwd         : %s" % os.getcwd())
    log("  lower_api   : %s" % LA.__file__)
    log("  main 脚本   : %s" % __file__)
    if "校赛" in os.path.abspath(LA.__file__) or "VisualBot/校赛" in LA.__file__:
        log("  !! lower_api 命中的是**老工程**的副本，请检查 sys.path 顺序")
    log("")

    # ---- 连车 -----------------------------------------------------------
    if a.dry_run:
        log("[连接] --dry-run：用 MockLower（不碰串口、不动电机）")
        lower = LA.MockLower(verbose=False)
    else:
        log("[连接] %s @ %d" % (a.port, a.baud))
        try:
            lower = LA.SerialLower(a.port, a.baud)
        except Exception as exc:                                  # noqa: BLE001
            log("!! 串口打不开：%r" % exc)
            log("   ① ls /dev/stm32 /dev/ttyUSB*   看设备在不在")
            log("   ② pgrep -af python3            看是不是被别的程序占着")
            log("   ③ 换成 --port /dev/ttyUSB0 再试")
            return 2
        log("  [OK] 串口已打开")

    steps_done = []
    spin_dir = "ccw" if a.ccw else "cw"
    spin_txt = "逆时针" if a.ccw else "顺时针"

    try:
        # ---- 0. 发一次 0 距离，确认链路（不带任何位移，最安全）----------
        log("")
        log(BAR)
        log("[0] 链路自检：发「前后 0 cm」（不会动，只验证串口通）")
        log(BAR)
        if not wait_enter("  按回车发送（q 退出）> ", a.auto):
            log("  已取消"); return 0
        ok = lower.move("fwd", 0)
        log("  %s" % ("[OK] 固件回了 ACK，链路通" if ok else "[!] 没收到 ACK，但先继续试"))

        # ---- 1. 前进 ----------------------------------------------------
        if a.forward > 0:
            log("")
            log(BAR)
            log("[1] 前进 %.0f cm" % a.forward)
            log("    ★请确认前方 %.1f m 内清空、有人盯着" % (a.forward / 100.0 + 0.5))
            log(BAR)
            if not wait_enter("  按回车发车（q 退出）> ", a.auto):
                log("  已取消"); return 0
            dt = run_step("前进 %.0f cm" % a.forward, "+%.0f cm" % a.forward,
                          lambda: lower.move("fwd", a.forward), lower)
            steps_done.append(("前进", a.forward, dt))
            time.sleep(a.pause)

        # ---- 2. 后退 ----------------------------------------------------
        if not a.skip_back and a.back > 0:
            log("")
            log(BAR)
            log("[2] 后退 %.0f cm（应当**回到起点附近**）" % a.back)
            log(BAR)
            if not wait_enter("  按回车后退（q 退出）> ", a.auto):
                log("  已取消"); return 0
            dt = run_step("后退 %.0f cm" % a.back, "-%.0f cm" % a.back,
                          lambda: lower.move("back", a.back), lower)
            steps_done.append(("后退", a.back, dt))
            time.sleep(a.pause)
            log("")
            log("  ★现在量一下：车**回到起点**了吗？")
            log("    · 回到原位 ±2cm  -> 前后方向都对 [OK]")
            log("    · 往前走却往回退  -> lower_api._RIGHT_SIGN 无关，查 chassis.c 的 DIR_FORWARD/BACKWARD")
            log("    · 走了但差很多    -> 里程标定问题，用 route_debug.py 的 m 键重标")

        # ---- 3. 自旋 ----------------------------------------------------
        if not a.skip_spin and a.deg > 0:
            log("")
            log(BAR)
            log("[3] 原地%s %.0f°" % (spin_txt, a.deg))
            log("    ★在车身贴一条参照物（对着场地边缘），转完看歪了多少")
            log(BAR)
            if not wait_enter("  按回车自旋（q 退出）> ", a.auto):
                log("  已取消"); return 0
            dt = run_step("%s %.0f°" % (spin_txt, a.deg), "%.0f deg" % a.deg,
                          lambda: lower.spin(spin_dir, a.deg), lower)
            steps_done.append((spin_txt + "自旋", a.deg, dt))
            log("")
            log("  ★量一下实际转过的角度：")
            log("    · 就是 %.0f°（±3°内）  -> 方向对，精度问题后面用陀螺仪闭环解决" % a.deg)
            log("    · 转反了             -> lower_api._SPIN_SIGN 或 chassis.c 的 DIR_CCW/CW")
            log("    · 转的角度差很多      -> route_debug.py 的 s 键重标 SPIN_DEG")

        # ---- 收尾 -------------------------------------------------------
        log("")
        log(BAR)
        log("[收尾] 停车")
        lower.stop()
        log("  [OK] 已停车")

    except KeyboardInterrupt:
        log("")
        log("!! 人工中断 -> 主动停车")
        try:
            lower.stop()
        except Exception:                                         # noqa: BLE001
            pass
        return 130
    finally:
        try:
            lower.close()
        except Exception:                                         # noqa: BLE001
            pass

    # ---- 汇总 -----------------------------------------------------------
    log("")
    log(BAR)
    log(" 汇总")
    log(BAR)
    for name, val, dt in steps_done:
        log("  %-14s %8.1f   耗时 %5.2f s" % (name, val, dt))
    log("")
    log(" 全部跑通的话，下一步：")
    log("   ① route_debug.py  —— 用 m / s / b 三个键把里程、自旋、base 角度标准")
    log("   ② route_main.py --route-only  —— 只走位跑一遍 7 段（不做取放）")
    log("   ③ route_main.py            —— 完整比赛流程（含取料/放置）")
    log(BAR)
    return 0


if __name__ == "__main__":
    sys.exit(main())
