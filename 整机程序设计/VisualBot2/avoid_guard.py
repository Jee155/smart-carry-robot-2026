#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
avoid_guard.py —— 避障看门狗：读 cyl_stream_ui 的检测结果，判断"该不该停车"
===============================================================================
定位：**两层避障里的第二层（兜底看门狗）**

    第一层（主）：UI 上选好 2 个障碍槽位 → 路线规划直接绕开（根本不走那条路）
    第二层（兜底）：本模块。行驶中实时看前方，真有东西挡路就停车报警

它**不碰相机、不跑模型**，只做 HTTP 客户端去问 `cyl_stream_ui.py` 要结果：

    ┌──────────────────────┐          ┌─────────────────────────┐
    │ cyl_stream_ui.py     │          │ avoid_guard.py          │
    │  --daemon            │◄─────────│  每 poll_interval 秒     │
    │  :8094/api/state     │  HTTP    │  GET /api/state          │
    └──────────────────────┘          └─────────────────────────┘
                                              │
                                              ├─ route_main.py：if guard.should_stop(): 停车
                                              └─ 终端 --watch：实时看

--------------------------------------------------------------------------
为什么这么分层
--------------------------------------------------------------------------
· 视觉进程崩了/模型挂了 → 只丢"兜底"这一层，跑图照常（规划层还在）
· 不用 import 它的模块 → 不会因为它的全局状态/线程拖死主程序

--------------------------------------------------------------------------
★依赖 cyl_stream_ui.py 的一个补丁
--------------------------------------------------------------------------
原版 `/api/state` 的 `detections[]` 只有 score/h_px/distance_cm，**没有横向位置**
→ 无法判断"障碍是不是挡在正前方"。我在 `state()` 里补了 `cx` / `x_norm` / `box`
（x_norm: 0=最左, 0.5=正前, 1=最右）。本模块会自动检测补丁在不在。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    # ① 起视觉（后台）
    cd /root/VisualBot2
    python3 cyl_stream_ui.py --cam 0 --daemon

    # ② 实时看避障判断（会打印距离/横向/是否该停）
    python3 avoid_guard.py --watch

    # ③ 标定 f_px：把黑柱放在正前方 40cm 处，静止不动，然后
    python3 avoid_guard.py --calib 40        # 自动读 h_px 算出该填的 f_px

    # ④ 标定"正前方"对应的 x_norm：把黑柱放在车头正前方 40cm
    python3 avoid_guard.py --watch          # 看 x_norm 稳定在多少，就是 x_lo~x_hi 的中心

    # ⑤ 单次查询（脚本里用）
    python3 avoid_guard.py --once

    # ⑥ 停机
    python3 cyl_stream_ui.py --stop
===============================================================================
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request

DEFAULT_URL = "http://127.0.0.1:8093/api/state"

#: 相机镜头中心离地高度（mm）。★实测值 2026-11-17：325mm
#: cyl_stream_ui 报的 distance_cm 是【斜距 Z】（相机→黑柱直线），
#: 必须用勾股去掉这个高度才是【地面距离 d】：d = √(Z² − h²)
#: h=325 时：地面 300mm 对应斜距 442mm（差 47%）—— 不修正等于避障失效
DEFAULT_H_CAM_MM = 325.0


# ===========================================================================
class AvoidGuard:
    """读取 cyl_stream_ui 的 /api/state，判断前方是否有挡路障碍。

    参数
    ----
    url          : 视觉服务的 /api/state 地址
    d_stop_cm    : 小于这个距离算"危险"（默认 30cm）
    x_lo, x_hi   : 横向危险带（x_norm，默认 0.35~0.65 = 画面中间 30%）
    min_score    : 置信度门限（默认 0.45，和视觉端 --threshold 默认值一致）
    confirm      : 连续 N 次判危险才认定（默认 3，防单帧误报）
    timeout      : HTTP 超时（默认 0.8s）
    """

    def __init__(self, url=DEFAULT_URL, d_stop_cm=30.0,
                 x_lo=0.35, x_hi=0.65, min_score=0.45,
                 confirm=3, timeout=0.8, h_cam_mm=DEFAULT_H_CAM_MM):
        self.url = url
        self.d_stop_cm = float(d_stop_cm)
        self.h_cam_mm = float(h_cam_mm)
        self.x_lo, self.x_hi = float(x_lo), float(x_hi)
        self.min_score = float(min_score)
        self.confirm = max(1, int(confirm))
        self.timeout = float(timeout)

        self._streak = 0            # 连续危险次数
        self._last_ok = 0.0         # 上次成功通信的时间
        self._has_xy = None         # 补丁在不在（None=未知）
        self._last = {}

    # ------------------------------------------------------------ 取数据
    def _fetch(self):
        try:
            with urllib.request.urlopen(self.url, timeout=self.timeout) as r:
                return json.loads(r.read().decode("utf-8"))
        except (urllib.error.URLError, OSError, ValueError, TimeoutError):
            return None

    # ------------------------------------------------------------ 核心判断
    def check(self, force=False):
        """查一次。返回 dict：
            blocked   : True = 该停车
            distance_cm / x_norm : 最危险那个障碍的位置（没有则 None）
            n_det     : 本轮检测到的黑柱数量
            alive     : 视觉服务是否活着
            has_xy    : 视觉端是否打了 cx/x_norm 补丁
            reason    : 人类可读
        """
        st = self._fetch()
        if st is None:
            self._streak = 0
            self._last = dict(blocked=False, distance_cm=None, x_norm=None,
                              n_det=0, alive=False, has_xy=self._has_xy,
                              nearest_cm=None, nearest_x=None,
                              reason="视觉服务无响应（跑图可继续，但无避障兜底）")
            return self._last

        self._last_ok = time.time()
        dets = st.get("detections") or []
        if dets and "x_norm" in dets[0]:
            self._has_xy = True
        elif dets:
            self._has_xy = False

        # ① 先把每条检测的"斜距"换算成"地面距离"
        #    cyl_stream_ui 报的是斜距 Z（相机→黑柱直线）
        #    地面距离 d = √(Z² − h_cam²)，h_cam = 相机离地高度
        #    ★不做这一步，d_stop=30cm 会实际要贴到 4cm 才触发 → 避障等于失效
        norm = []
        for d in dets:
            if float(d.get("score", 0)) < self.min_score:
                continue
            z_cm = d.get("distance_cm")
            if z_cm is None:
                continue
            z_mm = float(z_cm) * 10.0
            h_mm = self.h_cam_mm
            g_mm = (z_mm ** 2 - h_mm ** 2) ** 0.5 if z_mm > h_mm else 0.0
            norm.append(dict(
                score=float(d.get("score", 0)),
                slant_cm=round(z_mm / 10.0, 1),
                ground_cm=round(g_mm / 10.0, 1),
                x_norm=(float(d["x_norm"]) if d.get("x_norm") is not None else None),
                raw=d,
            ))

        # ② 信息性：不管危不危险的最近一个（--watch 能看到"远处有东西"）
        near = min(norm, key=lambda t: t["ground_cm"]) if norm else None
        info = dict(
            nearest_cm=(near["ground_cm"] if near else None),
            nearest_slant_cm=(near["slant_cm"] if near else None),
            nearest_x=(near["x_norm"] if near else None),
        )

        # ③ 挑"最危险"的：**在横向危险带内**、地面距离最近、且近于停车距离
        worst = None
        for t in norm:
            if t["x_norm"] is None:
                # 没打补丁：只能退回"只要有近距离就算危险"（会误报，不建议）
                if t["ground_cm"] <= self.d_stop_cm:
                    if worst is None or t["ground_cm"] < worst["ground_cm"]:
                        worst = t
                continue
            if self.x_lo <= t["x_norm"] <= self.x_hi and t["ground_cm"] <= self.d_stop_cm:
                if worst is None or t["ground_cm"] < worst["ground_cm"]:
                    worst = t

        if worst is None:
            self._streak = 0
            self._last = dict(blocked=False, distance_cm=None, slant_cm=None,
                              x_norm=None,
                              n_det=len(dets), alive=True, has_xy=self._has_xy,
                              reason=("前方无挡路障碍"
                                      + ("（最近地面 %.0fcm / 斜距 %.0fcm）"
                                         % (info["nearest_cm"], info["nearest_slant_cm"])
                                         if info["nearest_cm"] is not None else "")),
                              **info)
            return self._last

        self._streak += 1
        blocked = self._streak >= self.confirm
        self._last = dict(
            blocked=blocked,
            distance_cm=worst["ground_cm"],       # ★对外统一是【地面距离】
            slant_cm=worst["slant_cm"],
            x_norm=worst["x_norm"],
            n_det=len(dets), alive=True, has_xy=self._has_xy,
            reason=("前方地面 %.0fcm（斜距 %.0fcm）有黑柱，横向 %.2f，连续 %d 次 → 停车"
                    % (worst["ground_cm"], worst["slant_cm"],
                       worst["x_norm"] or 0, self._streak))
            if blocked else
            ("前方地面 %.0fcm（斜距 %.0fcm）有黑柱，横向 %.2f，确认中 %d/%d"
             % (worst["ground_cm"], worst["slant_cm"],
                worst["x_norm"] or 0, self._streak, self.confirm)),
            **info)
        return self._last

    # ------------------------------------------------------------ 便捷
    def should_stop(self):
        return bool(self.check().get("blocked"))

    def reset(self):
        self._streak = 0

    @property
    def last(self):
        return self._last


# ===========================================================================
def _fmt(d):
    if d.get("blocked"):
        mark, col = "STOP", "\033[91m"
    elif d.get("distance_cm") is not None:
        mark, col = "warn", "\033[93m"
    elif not d.get("alive"):
        mark, col = "DEAD", "\033[91m"
    else:
        mark, col = " ok ", "\033[92m"
    end = "\033[0m"
    xy = ("%.2f" % d["x_norm"]) if d.get("x_norm") is not None else "  - "
    dist = ("%5.1f" % d["distance_cm"]) if d.get("distance_cm") is not None else "   - "
    near = ("%5.1f" % d["nearest_cm"]) if d.get("nearest_cm") is not None else "   - "
    ns = ("%5.1f" % d["nearest_slant_cm"]) if d.get("nearest_slant_cm") is not None else "   - "
    nxy = ("%.2f" % d["nearest_x"]) if d.get("nearest_x") is not None else "  - "
    return ("%s[%s]%s 危险:%scm@%s  最近:地面%scm(斜%scm)@%s  n=%d  %s%s"
            % (col, mark, end, dist, xy, near, ns, nxy, d.get("n_det", 0),
               "" if d.get("has_xy") else "（★视觉端未打补丁，横向判断不可用）",
               d.get("reason", "")))


def mode_watch(g, sec=0.0):
    print("=" * 78)
    print(" 避障看门狗 · 实时监视（Ctrl+C 退出）")
    print("=" * 78)
    print(" 视觉服务 : %s" % g.url)
    print(" 相机离地 : %.0f mm（斜距→地面距离勾股修正）" % g.h_cam_mm)
    print(" 停车距离 : 地面 ≤ %.0f cm   横向危险带 : %.2f ~ %.2f"
          % (g.d_stop_cm, g.x_lo, g.x_hi))
    print(" 置信度>= %.2f   连续 %d 次判定" % (g.min_score, g.confirm))
    print("-" * 78)
    t0 = time.time()
    dead_once = False
    try:
        while True:
            d = g.check()
            if not d["alive"] and not dead_once:
                dead_once = True
                print("!! 连不上视觉服务。先起：")
                print("   python3 cyl_stream_ui.py --cam 0 --daemon")
                print("   python3 cyl_stream_ui.py --status")
            if d["alive"] and dead_once:
                dead_once = False
                print("++ 视觉服务恢复了")
            print(_fmt(d), flush=True)
            if sec and time.time() - t0 >= sec:
                break
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nbye")
    return 0


def mode_once(g):
    d = g.check()
    print(json.dumps(d, ensure_ascii=False, indent=2))
    return 0


def mode_calib(g, dist_cm, n=20):
    """黑柱放在 dist_cm 处，读 h_px 反算 f_px 并给出建议值。"""
    print("=" * 78)
    print(" f_px 标定：把黑柱放在正前方 **%.0f cm** 处，静止不动" % dist_cm)
    print("=" * 78)
    print(" 公式:  f_px = Z(mm) × 100mm ÷ 框高(px)")
    print("       其中 Z(mm) = %.0f × 10 = %.0f mm" % (dist_cm, dist_cm * 10))
    print("-" * 78)
    samples = []
    for i in range(n):
        try:
            with urllib.request.urlopen(g.url, timeout=1.0) as r:
                st = json.loads(r.read().decode("utf-8"))
        except Exception:
            print("  !! 连不上 %s" % g.url)
            return 2
        dets = [d for d in (st.get("detections") or [])
                if float(d.get("score", 0)) >= g.min_score]
        if not dets:
            print("  [%2d/%d] 没检测到黑柱（检查：黑柱在画面里吗？置信度够吗？）"
                  % (i + 1, n))
        else:
            d = max(dets, key=lambda x: float(x.get("score", 0)))
            h = float(d.get("h_px") or 0)
            if h > 1:
                fp = dist_cm * 10.0 * h / 100.0
                samples.append(fp)
                print("  [%2d/%d] h_px=%-4.0f score=%.2f  → f_px=%.1f  当前值=%.0f"
                      % (i + 1, n, h, float(d.get("score", 0)), fp,
                         float(st.get("f_px") or 0)))
        time.sleep(0.1)

    print("-" * 78)
    if samples:
        samples.sort()
        med = samples[len(samples) // 2]
        print(" 建议 f_px = %.0f   （中位数，%d 个有效样本）" % (med, len(samples)))
        print(" ★填法：页面『焦距 f_px』输入框里填 %d，或重启时加 --f-px %d"
              % (round(med), round(med)))
        print(" ★验证：换到 %.0fcm 处再跑一次 --watch，看报的距离准不准"
              % (dist_cm * 2))
    else:
        print(" 没采到有效样本。先确认 --status 活着、黑柱在画面里。")
    return 0


# ===========================================================================
def main():
    ap = argparse.ArgumentParser(description="避障看门狗（读 cyl_stream_ui /api/state）")
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--d-stop-cm", type=float, default=30.0,
                    help="停车【地面】距离（默认 30cm）")
    ap.add_argument("--h-cam-mm", type=float, default=DEFAULT_H_CAM_MM,
                    help="相机离地高度 mm（实测 325），勾股修正用")
    ap.add_argument("--x-lo", type=float, default=0.35, help="横向危险带左界（x_norm）")
    ap.add_argument("--x-hi", type=float, default=0.65, help="横向危险带右界")
    ap.add_argument("--min-score", type=float, default=0.45, help="置信度门限（和视觉端 --threshold 一致）")
    ap.add_argument("--confirm", type=int, default=3)
    ap.add_argument("--watch", action="store_true", help="实时监视")
    ap.add_argument("--once", action="store_true", help="查一次并打印 JSON")
    ap.add_argument("--calib", type=float, default=None,
                    metavar="CM", help="标定 f_px：黑柱放在多少 cm 处")
    ap.add_argument("--seconds", type=float, default=0.0)
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                          # noqa: BLE001
        pass

    g = AvoidGuard(a.url, a.d_stop_cm, a.x_lo, a.x_hi,
                   a.min_score, a.confirm, h_cam_mm=a.h_cam_mm)

    if a.calib is not None:
        return mode_calib(g, a.calib)
    if a.watch:
        return mode_watch(g, a.seconds)
    # --once 是"看一眼现在到底挡不挡"，用瞬时判定（confirm=1），
    # 否则单次查询永远凑不够 confirm 次数、永远报 False。
    g.confirm = 1
    return mode_once(g)


if __name__ == "__main__":
    sys.exit(main())
