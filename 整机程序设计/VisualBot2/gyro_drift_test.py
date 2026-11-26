#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gyro_drift_test.py —— 静态漂移标定：测"漂移速率"和"线性度"
===============================================================================
为什么需要它
------------
  跑图累计误差 ≈ 1°，其中 **0.85° 来自陀螺自身的 yaw 漂移**（闭环只能做到 0.1°）。
  要补掉这 0.85°，必须知道漂移的两个性质：

    ① **速率**（°/秒）  —— 补多少
    ② **线性度**（R²）  —— **能不能补**

      漂移是"常值零偏"（线性的）→ `rate × t` 外推就能抵消，收益大
      漂移是"随机游走"（不线性）→ 外推只会越补越错，不能补

  判定标准（本工具自动给结论）：
      R² ≥ 0.90  且  |漂移| ≥ 0.2°  → ✅ 可以补偿
      R² < 0.80                      → ❌ 随机游走，别补
      0.80 ~ 0.90                    → ⚠️ 勉强，补了也可能帮倒忙

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot3
    ★车必须【完全静止】、手离开、别碰线

    python3 -u tools/gyro_drift_test.py                 # 默认 60 秒
    python3 -u tools/gyro_drift_test.py --seconds 120   # 更长更准
    python3 -u tools/gyro_drift_test.py --seconds 30    # 快速看
===============================================================================
"""
from __future__ import annotations

import argparse
import os
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _p in (ROOT, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from gyro import BAUD, PORT, Gyro                      # noqa: E402


def wrap180(a: float) -> float:
    a = (a + 180.0) % 360.0
    return (a - 180.0) if a >= 0 else (a + 180.0)


def linfit(xs, ys):
    """最小二乘 y = k·x + b，返回 (k, b, R²)"""
    n = len(xs)
    if n < 3:
        return 0.0, 0.0, 0.0
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    if sxx <= 1e-12:
        return 0.0, my, 0.0
    k = sxy / sxx
    b = my - k * mx
    ss_tot = sum((y - my) ** 2 for y in ys)
    ss_res = sum((y - (k * x + b)) ** 2 for x, y in zip(xs, ys))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
    return k, b, r2


def main() -> int:
    ap = argparse.ArgumentParser(description="静态漂移标定（速率 + 线性度）")
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--hz", type=float, default=5.0, help="采样率")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    g = Gyro(a.port, a.baud, verbose=False)
    print("=" * 74)
    print(" 静态漂移标定   %s @%d   时长 %.0fs" % (a.port, a.baud, a.seconds))
    print("=" * 74)
    if not g.open():
        print(" ❌ 打不开串口 —— 先确认：pkill -f avoid ; sudo fuser -v %s" % a.port)
        return 2
    if not g.arm():
        print(" ❌ arm 失败：读不到角度（接线/波特率）")
        g.close()
        return 2

    y0 = g.raw_yaw()
    print(" 起始 yaw = %s" % (("%.3f°" % y0) if y0 is not None else "—"))
    print("")
    print(" ★车必须完全静止！手离开车、别碰桌面/线。3 秒后开始采样…")
    for i in range(3, 0, -1):
        print("   %d…" % i, end="", flush=True)
        time.sleep(1.0)
    print(" 开始")

    ts, ys = [], []
    t0 = time.time()
    dt = 1.0 / max(a.hz, 0.5)
    last_upd = 0.0
    try:
        while True:
            t = time.time() - t0
            if t >= a.seconds:
                break
            y = g.raw_yaw()
            if y is not None:
                ts.append(t)
                ys.append(wrap180(y - (y0 if y0 is not None else y)))
            if t - last_upd >= 5.0:
                last_upd = t
                if ys:
                    print("   t=%5.1fs  相对起始 %+7.3f°" % (t, ys[-1]))
            time.sleep(dt)
    except KeyboardInterrupt:
        print("\n 已中止（用已有样本继续算）")

    if len(ts) < 10:
        print(" ❌ 样本太少（%d），无法拟合" % len(ts))
        g.close()
        return 1

    k, b, r2 = linfit(ts, ys)
    total = ys[-1] - ys[0]
    span = ts[-1] - ts[0]
    resid = [y - (k * t + b) for t, y in zip(ts, ys)]
    scatter = statistics.pstdev(resid) if len(resid) > 1 else 0.0

    print("")
    print("=" * 74)
    print(" 结果（%d 个样本，%.1f 秒）" % (len(ts), span))
    print("=" * 74)
    print("  总漂移        : %+8.3f°" % total)
    print("  线性拟合速率   : %+8.4f °/s   （= %+.2f °/分钟）" % (k, k * 60.0))
    print("  线性度 R²     : %8.3f   %s"
          % (r2, "（很线性）" if r2 >= 0.90 else ("（一般）" if r2 >= 0.80 else "（随机性强）")))
    print("  拟合残差 σ    : %8.3f°   （越小说明越像常值零偏）" % scatter)
    print()
    print("  ── 判定 ──")
    if abs(total) < 0.2:
        print("  ✅ 漂移极小（%.2f°/%.0fs）—— **不用补**，现在的精度已经够" % (total, span))
        verdict = "none"
    elif r2 >= 0.90:
        print("  ✅ **可以补偿**：漂移很线性（R²=%.2f）" % r2)
        print("     → 把下面两行填进 VisualBot3/gyro.py 顶部：")
        print("         DRIFT_RATE_DPS   = %+.5f" % k)
        print("         DRIFT_COMP_ENABLE = True")
        print("     预估收益：%.0f 秒的跑图能补掉约 %.2f° 的漂移（现在约 %.2f°）"
              % (143, abs(k) * 143.0 * 0.8, 0.85))
        verdict = "comp"
    elif r2 >= 0.80:
        print("  ⚠️ 线性度一般（R²=%.2f），补了可能帮倒忙" % r2)
        print("     建议：先不补，靠缩短跑图时间来压漂移")
        verdict = "maybe"
    else:
        print("  ❌ **不能补偿**：漂移是随机游走（R²=%.2f），外推会越补越错" % r2)
        print("     对策只有两条：① 缩短跑图总时长 ② 换更低漂移的模块")
        verdict = "no"

    print()
    print("  ★重复测 2~3 次看速率是否稳定：稳定 ⇒ 常值零偏（能补）；")
    print("    每次差别很大 ⇒ 随机游走（不能补）。")
    print("=" * 74)
    g.close()
    return 0 if verdict != "no" else 1


if __name__ == "__main__":
    sys.exit(main())
