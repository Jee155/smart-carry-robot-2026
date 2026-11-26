#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
route_exec.py —— 路线执行器（把 route_plan 生成的动作序列真正跑到车上）
===============================================================================
解决现场实测到的三个问题：

  ① **前进后退反了**
     → 符号做成常量 FWD_SIGN / RIGHT_SIGN / SPIN_SIGN，改一行就能翻；
       也可以用 `--probe` 让程序自动问一遍。

  ② **平移过程中车头会歪**
     → 长距离移动**切成 ≤CHUNK_MM 的小段**，每段走完用陀螺读朝向，
       偏了就用 0x25 闭环扭回来，再走下一段。
       （只靠"出发前转一次"是不够的：1000mm 走下来累积歪 5~10° 很常见）

  ③ **距离走不准（实测 10cm 走成 13cm）**
     → `--scale` 一个乘数直接修正，不用改固件重烧。
       例如 10cm 走成 13cm ⇒ --scale 0.769（=10/13）。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    # 直接跑（会先打印依据、等你按回车）
    python3 -u route_exec.py --file route_gen.py

    # 已经确认过，跳过回车
    python3 -u route_exec.py --file route_gen.py --auto

    # 现场标符号：每个方向只走 8cm，问你"往前还是往后"
    python3 -u route_exec.py --probe

    # 距离修正（10cm 走成 13cm 的例子）
    python3 -u route_exec.py --file route_gen.py --scale 0.769

    # 只想看会下什么指令，不动车
    python3 -u route_exec.py --file route_gen.py --dry
===============================================================================
"""
from __future__ import annotations

import argparse
import importlib.util
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# ---------------------------------------------------------------------------
# 一、★符号常量（现场标出来，改这里）
# ---------------------------------------------------------------------------
#: 前进符号：+1 = car.fwd(+) 真的往前走；-1 = 反了（电机接反/车头朝反）
FWD_SIGN = 1
#: 横移符号：+1 = car.right(+) 真的往车头右手边
RIGHT_SIGN = 1
#: 转向符号：+1 = spin_closed_cw(+) 真的顺时针
#: （route_plan 的转角正=逆时针，所以执行时会传 -deg*SPIN_SIGN）
SPIN_SIGN = 1
#: ★陀螺符号：+1 = imu_yaw 读数随【顺时针】减小（正常）；-1 = 反了（取反）
#:   症状：spin_closed_cw(20) 却转了一大圈 / 越纠越偏 → 把这个改成 -1
IMU_SIGN = 1
#: 转向是否走开环（0x03，int8 度）。闭环一旦乱跑，先开这个兜底
OPEN_LOOP_SPIN = False
#: 距离修正乘数：实测 10cm 走成 13cm ⇒ 0.769（= 要求/实际）
DIST_SCALE = 1.0

#: 长距离切成小段，每段走完纠一次朝向
CHUNK_MM = 500.0
#: 朝向容差（度）：超过就纠
HEADING_TOL_DEG = 1.5
#: 每次转向后等车稳定（秒）
SETTLE_S = 0.45


def norm180(a):
    a = (a + 180.0) % 360.0
    return (a - 180.0) if a >= 0 else (a + 180.0)


# ---------------------------------------------------------------------------
def load_actions(path):
    """从 route_gen.py 里读出 ACTIONS / BASIS（不执行它的 main）"""
    spec = importlib.util.spec_from_file_location("_gen", path)
    mod = importlib.util.module_from_spec(spec)
    # 先把它当成普通模块导入；它只有 __main__ 保护，不会自己跑
    spec.loader.exec_module(mod)
    acts = getattr(mod, "ACTIONS", None)
    if acts is None:
        raise SystemExit("%s 里没有 ACTIONS" % path)
    basis = getattr(mod, "BASIS", "（未标注）")
    return list(acts), basis


# ---------------------------------------------------------------------------
class Runner:
    def __init__(self, car, dry=False, scale=None, chunk=None):
        self.car = car
        self.dry = dry
        self.scale = DIST_SCALE if scale is None else float(scale)
        self.chunk = CHUNK_MM if chunk is None else float(chunk)
        self.y0 = None
        self.n_fix = 0

    # ---------------- 朝向 ----------------
    def read_yaw(self):
        y = self.car.imu_yaw()
        return None if y is None else y * IMU_SIGN

    def fix_heading(self, why=""):
        """读陀螺，偏差超容差就闭环扭回来。返回纠完的偏差"""
        if self.dry:
            return 0.0
        y = self.read_yaw()
        if y is None or self.y0 is None:
            return None
        drift = norm180(y - self.y0)
        if abs(drift) <= HEADING_TOL_DEG:
            return drift
        self.car.log("     [纠偏]%s 偏差 %+.2f° → 闭环扭回" % (
            (" " + why) if why else "", drift))
        self.car.spin_closed_cw(-drift * SPIN_SIGN)
        self.n_fix += 1
        y2 = self.read_yaw()
        if y2 is not None:
            after = norm180(y2 - self.y0)
            self.car.log("     [纠偏] 完成后偏差 %+.2f°" % after)
            return after
        return None

    # ---------------- 单步 ----------------
    def do_spin(self, deg, settle=SETTLE_S):
        if self.dry:
            if OPEN_LOOP_SPIN:
                self.car.log("     [dry] car.py: spin(%.2f, ccw=%s)   ← 开环转 %+.1f°"
                             % (abs(deg), not ((deg < 0) ^ (SPIN_SIGN < 0)), deg))
            else:
                segs = self._split_spin(deg, 120.0)
                calls = ", ".join("spin_closed_cw(%+.1f)" % (-s * SPIN_SIGN)
                                  for s in segs)
                self.car.log("     [dry] route_car.py: %s   ← 闭环转 %+.1f°（拆 %d 段）"
                             % (calls, deg, len(segs)))
            return
        # route_plan 的 deg 正=逆时针；car.spin(ccw=False) 是顺时针
        cw = (deg < 0) ^ (SPIN_SIGN < 0)
        if OPEN_LOOP_SPIN:
            self.car.log("     开环旋转 %.1f°（%s）"
                         % (abs(deg), "顺时针" if cw else "逆时针"))
            self.car.spin(abs(deg), ccw=not cw)
        else:
            self.car.log("     闭环旋转 %+.1f°" % deg)
            # ★必须分段：spin_closed 内部 target = wrap180(y0+deg)
            #   ⇒ |deg| >= 180 时误差会绕回，180° 正好落在边界（方向随机），
            #     360° 更是直接绕成 0（等于不转）。
            #   拆成 <=120° 的分段后每段都无歧义。
            for s in self._split_spin(deg, 120.0):
                self.car.spin_closed_cw(-s * SPIN_SIGN)
        if settle:
            time.sleep(settle)
        # 转完以后朝向基准就变了，之后的纠偏按新的实际朝向算
        y = self.read_yaw()
        if y is not None:
            self.y0 = y

    @staticmethod
    def _split_spin(deg, chunk):
        """把 deg 拆成 |chunk| 以内的多段（deg 正=逆时针，原样返回同号）"""
        chunk = abs(float(chunk))
        remain = float(deg)
        out = []
        while abs(remain) > 1e-6:
            s = max(-chunk, min(chunk, remain))
            out.append(round(s, 3))
            remain -= s
        return out or [0.0]

    def do_fwd(self, mm):
        """长距离切段走，每段之间纠一次朝向"""
        mm = mm * self.scale
        n = max(1, int(math.ceil(abs(mm) / self.chunk)))
        per = mm / n
        if self.dry:
            self.car.log("     [dry] car.py: fwd(%+.2f)   ← 前进 %+.0f mm（分 %d 段，每段 %.0f）"
                         % (FWD_SIGN * per / 10.0, mm, n, per))
            return
        for k in range(n):
            self.car.log("     前进 %+.0f mm%s"
                         % (per, ("（%d/%d）" % (k + 1, n)) if n > 1 else ""))
            self.car.fwd(FWD_SIGN * per / 10.0)
            if n > 1:
                self.fix_heading("分段间")

    def do_right(self, mm):
        mm = mm * self.scale
        if self.dry:
            self.car.log("     [dry] car.py: right(%+.2f)  ← 横移 %+.0f mm"
                         % (RIGHT_SIGN * mm / 10.0, mm))
            return
        self.car.log("     横移 %+.0f mm" % mm)
        self.car.right(RIGHT_SIGN * mm / 10.0)

    # ---------------- 整条 ----------------
    def run(self, actions, basis=""):
        car = self.car
        car.log("=" * 62)
        car.log(" 路线执行")
        car.log("  依据: %s" % basis)
        car.log("  动作: %d 个" % len(actions))
        car.log("  符号: FWD %+d  RIGHT %+d  SPIN %+d  IMU %+d   ×%.3f  %s"
                % (FWD_SIGN, RIGHT_SIGN, SPIN_SIGN, IMU_SIGN, self.scale,
                   "开环转向" if OPEN_LOOP_SPIN else "闭环转向"))
        car.log("  分段: 每 ≤%.0f mm 纠一次朝向（容差 %.1f°）"
                % (self.chunk, HEADING_TOL_DEG))
        car.log("=" * 62)

        if not self.dry:
            car.open_imu()
        # ★等第一帧：open_imu 只是起后台读线程，立刻读很可能拿到 None
        y = None
        t_w = time.time()
        while time.time() - t_w < 2.5:
            y = self.read_yaw()
            if y is not None:
                break
            time.sleep(0.05)
        self.y0 = y
        if y is not None:
            car.log("[IMU] 起始朝向 %.2f°（作为本次的基准）" % y)
        elif not self.dry:
            car.log("!! 陀螺读不到 —— 全程无朝向纠偏，只能靠机械直线性")

        t0 = time.time()
        for i, item in enumerate(actions, 1):
            kind = item[0]
            val = float(item[1])
            settle = float(item[2]) if len(item) > 2 else SETTLE_S
            car.log("%2d/%d  %s %+.0f" % (i, len(actions), kind, val))
            if kind == "spin_closed":
                self.do_spin(val, settle)
            elif kind == "fwd":
                self.do_fwd(val)
            elif kind == "right":
                self.do_right(val)
            elif kind == "heading_fix":
                self.fix_heading("段边界")
            else:
                car.log("     !! 未知动作 %r，跳过" % (kind,))

        car.log("=" * 62)
        car.log(" 路线结束：%.1fs，补纠朝向 %d 次" % (time.time() - t0, self.n_fix))
        y = self.read_yaw()
        if y is not None and self.y0 is not None:
            car.log(" 最终朝向偏差 %+.2f°" % norm180(y - self.y0))
        car.log("=" * 62)


# ---------------------------------------------------------------------------
def probe(car):
    """现场标符号 + 标距离：每个方向走一小段，问用户看到了什么"""
    import field2026 as F  # noqa: F401
    car.log("=" * 62)
    car.log(" 现场标定：符号 + 距离")
    car.log("=" * 62)
    car.log(" 会依次让车走 8cm / 转 20°，每步停下来等你回答。")
    car.log(" 请把车放在空旷处，四周留 60cm。")
    car.open_imu()
    y0 = car.imu_yaw()
    car.log("[IMU] 初始 %.2f°" % y0 if y0 is not None else "[IMU] 读不到")
    car.log("")

    d = 8.0
    ask = "  [回车执行] "
    input(ask + "准备：前进命令 fwd(+%.0fcm)" % d)
    car.fwd(d)
    a = input("  车实际往哪走了？[f=往前 / b=往后 / 没动=n] ").strip().lower()
    sign_f = -1 if a == "b" else 1
    car.log("  → FWD_SIGN = %+d" % sign_f)
    # 走回来（用同一符号）
    car.fwd(sign_f * -d)

    input(ask + "准备：横移命令 right(+%.0fcm)" % d)
    car.right(d)
    a = input("  车实际往哪走了？[r=右手边 / l=左手边 / 没动=n] ").strip().lower()
    sign_r = -1 if a == "l" else 1
    car.log("  → RIGHT_SIGN = %+d" % sign_r)
    car.right(sign_r * -d)

    y1 = car.imu_yaw()
    input(ask + "准备：顺时针转 20°（spin_closed_cw(+20)）")
    car.spin_closed_cw(20)
    y2 = car.imu_yaw()
    sign_s = 1
    if y1 is not None and y2 is not None:
        delta = norm180(y2 - y1)
        car.log("  陀螺变化 %+.2f°" % delta)
        sign_s = 1 if delta < 0 else -1   # 顺时针应当让读数变小
        car.log("  → SPIN_SIGN = %+d" % sign_s)
        car.spin_closed_cw(-20)
    else:
        a = input("  陀螺不可用。车头是顺时针转的吗？[y/n] ").strip().lower()
        sign_s = 1 if a != "n" else -1
        car.log("  → SPIN_SIGN = %+d（目测）" % sign_s)

    print()
    print("=" * 62)
    print(" 请把下面这些填进 route_exec.py 顶部：")
    print("=" * 62)
    print("  FWD_SIGN   = %+d" % sign_f)
    print("  RIGHT_SIGN = %+d" % sign_r)
    print("  SPIN_SIGN  = %+d" % sign_s)
    print("=" * 62)
    print(" 距离标定：命令走 30cm，量实际走了多少，然后")
    print("   DIST_SCALE = 30 / 实际cm     （10cm 走成 13cm ⇒ 0.769）")
    print("=" * 62)

    car.stop()
    car.close_imu()
    car.close()
    return 0


def calib_dist(car, sign=None):
    """距离标定：在 20cm / 50cm 两个距离各走一次，判断误差是"比例"还是"加减速"。

    ★为什么要两个距离：
        · 若 20cm 和 50cm 的"实际/命令"比例**相同** → 纯比例误差（STEPS_PER_CM 不准）
          ⇒ 用 DIST_SCALE 修正即可，全距离都准
        · 若短距离比例明显更大 → 误差来自**加减速斜坡**（起步/刹车多走了固定距离）
          ⇒ 单纯乘 scale 治不好，得同时改固件的 ACCEL/DECEL
    """
    car.log("=" * 66)
    car.log(" 距离标定 —— 会在 20cm 和 50cm 各走一次，请用尺子量")
    car.log("=" * 66)
    car.log(" ★车放在空旷处，前方留 1.2 米；每段走完会停下来等你量")
    car.log("")
    s = FWD_SIGN if sign is None else sign
    out = {}
    for cmd in (20.0, 50.0):
        car.log("")
        car.log("【命令前进 %.0f cm】" % cmd)
        try:
            input("   按回车让它走… ")
        except EOFError:
            pass
        car.fwd(s * cmd)
        try:
            txt = input("   实际走了多少 cm？ ")
            actual = float(txt.strip())
        except (ValueError, EOFError):
            car.log("   没输入有效数字，跳过这个距离")
            continue
        if actual <= 0:
            car.log("   实际距离 <= 0，跳过")
            continue
        ratio = actual / cmd
        out[cmd] = (actual, ratio)
        car.log("   命令 %.0f 实际 %.1f  →  实际/命令 = %.3f"
                % (cmd, actual, ratio))
        car.log("   按这个修正 DIST_SCALE 应取 %.3f" % (1.0 / ratio))
        # 走回来（用修正后的量，避免越来越远）
        try:
            car.fwd(-s * actual)
        except Exception:                                  # noqa: BLE001
            pass
        time.sleep(0.3)

    print()
    print("=" * 66)
    print(" 标定结论")
    print("=" * 66)
    if len(out) < 2:
        print("  样本不足（需要两个距离都成功）")
        return 1
    r20 = out[20.0][1]
    r50 = out[50.0][1]
    print("  20cm: 实际/命令 = %.3f" % r20)
    print("  50cm: 实际/命令 = %.3f" % r50)
    print("  两档差 %.1f%%" % (abs(r20 - r50) / max(r20, r50) * 100))
    print()
    if abs(r20 - r50) / max(r20, r50) < 0.05:
        print("  ⇒ 【纯比例误差】（两档比例基本一致）")
        print("     DIST_SCALE = %.3f   ← 填进 route_exec.py 顶部即可，全距离都准"
              % (1.0 / r50))
        print("     想彻底修：固件里 STEPS_PER_CM × %.2f" % r50)
    else:
        print("  ⇒ 【加减速斜坡误差】（短距离偏得更多）")
        print("     只看 50cm 的比例：DIST_SCALE = %.3f" % (1.0 / r50))
        print("     ★但短距离仍会偏 —— 根本原因是固件的 ACCEL/DECEL 让起步多走了一段。")
        print("     建议：把 car_config.h 里 PROFILE_CHASSIS_* 的 accel/decel 调小，")
        print("           或者把分段长度 CHUNK_MM 调小（默认 500），让每段更短。")
        print("     现场临时对策：把 DIST_SCALE 按 50cm 的值设，短距离接受几 cm 误差。")
    print()
    print("  把上面 DIST_SCALE 的值填进 route_exec.py 顶部，或命令行带 --scale。")
    print("=" * 66)
    return 0


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="路线执行器")
    ap.add_argument("--file", default=os.path.join(HERE, "route_gen.py"),
                    help="route_plan --emit 生成的脚本")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--auto", action="store_true", help="跳过回车确认")
    ap.add_argument("--dry", action="store_true", help="只打印不下指令")
    ap.add_argument("--probe", action="store_true", help="现场标符号")
    ap.add_argument("--calib-dist", action="store_true",
                    help="距离标定：走 20/50cm 各一次，判断是比例还是斜坡误差")
    ap.add_argument("--scale", type=float, default=None,
                    help="距离修正乘数（10cm 走成13cm ⇒ 0.769）")
    ap.add_argument("--fwd-sign", type=int, choices=(-1, 1), default=None)
    ap.add_argument("--right-sign", type=int, choices=(-1, 1), default=None)
    ap.add_argument("--spin-sign", type=int, choices=(-1, 1), default=None)
    ap.add_argument("--imu-sign", type=int, choices=(-1, 1), default=None,
                    help="陀螺符号：闭环转反了/越纠越偏 → 试 -1")
    ap.add_argument("--open-loop-spin", action="store_true",
                    help="转向走开环（0x03），闭环乱跑时先开这个")
    ap.add_argument("--chunk", type=float, default=None, help="分段长度 mm")
    ap.add_argument("--tol", type=float, default=None, help="朝向容差度")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    # ★命令行覆盖模块级符号（这些是 global，必须在函数里声明）
    global HEADING_TOL_DEG, FWD_SIGN, RIGHT_SIGN, SPIN_SIGN, IMU_SIGN
    global OPEN_LOOP_SPIN
    if a.tol is not None:
        HEADING_TOL_DEG = float(a.tol)
    if a.fwd_sign is not None:
        FWD_SIGN = int(a.fwd_sign)
    if a.right_sign is not None:
        RIGHT_SIGN = int(a.right_sign)
    if a.spin_sign is not None:
        SPIN_SIGN = int(a.spin_sign)
    if a.imu_sign is not None:
        IMU_SIGN = int(a.imu_sign)
    if a.open_loop_spin:
        OPEN_LOOP_SPIN = True

    from route_car import RouteCar
    # --dry 时用 MockLower（不需要 pyserial，也不碰串口）
    car = RouteCar(port=a.port, baud=a.baud, dry_run=a.dry)

    if a.probe:
        return probe(car)
    if a.calib_dist:
        return calib_dist(car)

    if not os.path.exists(a.file):
        return print("!! 找不到 %s（先 python3 route_plan.py --emit %s）"
                     % (a.file, a.file)) or 2

    acts, basis = load_actions(a.file)
    r = Runner(car, dry=a.dry, scale=a.scale, chunk=a.chunk)
    if not a.dry and not a.auto:
        car.log("=" * 62)
        car.log("  依据: %s" % basis)
        car.log("  这是【人工指定的障碍位置】，车不会自己识别。")
        car.log("  如果和场地不符 → Ctrl+C 中止，重新生成。")
        car.log("=" * 62)
        try:
            input("  确认后按回车开始（Ctrl+C 取消）: ")
        except EOFError:
            pass
    try:
        r.run(acts, basis)
    finally:
        car.stop()
        car.close_imu()
        car.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
