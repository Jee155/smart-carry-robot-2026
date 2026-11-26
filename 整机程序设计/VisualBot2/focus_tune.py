#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
focus_tune.py —— 相机对焦/清晰度调优工具（专治"画面太糊")
===============================================================================
把"看起来糊"变成**可量化的数字**，并支持自动扫描找到最佳对焦位置。

清晰度指标：**拉普拉斯方差**（Laplacian variance）
    · 越小越糊，越大越清晰
    · 经验范围（720p 常见场景）：
          <  50   很糊（基本没法解码二维码）
         50~150   偏糊
        150~400   可用（能解码，但不稳）
        400~1200   清晰
        > 1200    很锐利
    ★这个数**只对同一台相机、同一场景横向比较有意义**，不能跨相机比。

--------------------------------------------------------------------------
为什么先查"软件对焦"
--------------------------------------------------------------------------
USB 相机有两种：
    A. **固定焦距**（不可调）→ 只能物理拧镜头 / 改距离 / 加镜片
    B. **有 focus_absolute 控件**（可调）→ 能直接在软件里扫出最佳位置 ★
先跑 `--probe` 看属于哪种。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2
    ★先停监控台：pkill -f monitor_ui ; sleep 1

    # ① 先探测：这台相机支不支持软件调焦？当前清晰度多少？
    python3 -u focus_tune.py --cam 0 --probe

    # ② 自动扫描对焦（会一张张试，每档测清晰度）
    python3 -u focus_tune.py --cam 0 --sweep

    # ③ 扫完觉得好，把最佳值写死到相机（掉电可能丢，需每次启动时设）
    python3 -u focus_tune.py --cam 0 --sweep --apply

    # ④ 手动设某个值试试
    python3 -u focus_tune.py --cam 0 --set 32

    # ⑤ 只是持续打印清晰度（一边手动拧镜头一边看数字）
    python3 -u focus_tune.py --cam 0 --watch

    # ⑥ 顺带把每档的图存下来，方便肉眼对比
    python3 -u focus_tune.py --cam 0 --sweep --save-dir /root/focus_shots
===============================================================================
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import time

try:
    import cv2
except ImportError:
    sys.exit("缺少 cv2：sudo apt install -y python3-opencv")


def log(s=""):
    print(s, flush=True)


def open_cam(idx):
    cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
    how = "按编号"
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture("/dev/video%d" % idx, cv2.CAP_V4L2)
        how = "按路径"
    return (cap, how) if cap.isOpened() else (None, "打不开")


def sharpness(frame):
    """拉普拉斯方差：越大越清晰"""
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def grab(cap, n=6):
    """连读 n 帧（丢掉开头几张），返回最后一张和平均清晰度/亮度"""
    fr, ss, bb = None, [], []
    for _ in range(n):
        ok, f = cap.read()
        if not ok or f is None:
            continue
        fr = f
        ss.append(sharpness(f))
        bb.append(float(f.mean()))
    if fr is None or not ss:
        return None, 0.0, 0.0
    # 用后半段更稳
    ss = ss[len(ss) // 2:] or ss
    bb = bb[len(bb) // 2:] or bb
    return fr, sum(ss) / len(ss), sum(bb) / len(bb)


# ---------------------------------------------------------------------------
def v4l2_ctrls(dev):
    """用 v4l2-ctl 列出控件，返回 dict；没有 v4l2-ctl 时返回 None"""
    try:
        out = subprocess.run(["v4l2-ctl", "-d", dev, "--list-ctrls"],
                             capture_output=True, text=True, timeout=5).stdout
    except (FileNotFoundError, subprocess.SubprocessError):
        return None
    ctrls = {}
    for line in out.splitlines():
        m = re.match(r"\s*([a-z_]+)\s+0x[0-9a-f]+\s+\((\w+)\)\s*:\s*(.*)", line)
        if not m:
            continue
        name, kind, rest = m.group(1), m.group(2), m.group(3)
        mn = re.search(r"min=(-?\d+)", rest)
        mx = re.search(r"max=(-?\d+)", rest)
        st = re.search(r"step=(\d+)", rest)
        df = re.search(r"default=(-?\d+)", rest)
        ctrls[name] = dict(kind=kind,
                           min=int(mn.group(1)) if mn else None,
                           max=int(mx.group(1)) if mx else None,
                           step=int(st.group(1)) if st else 1,
                           default=int(df.group(1)) if df else None,
                           raw=rest.strip())
    return ctrls


def v4l2_set(dev, name, val):
    try:
        r = subprocess.run(["v4l2-ctl", "-d", dev, "--set-ctrl=%s=%d" % (name, val)],
                           capture_output=True, text=True, timeout=5)
        return r.returncode == 0, (r.stderr or r.stdout).strip()
    except (FileNotFoundError, subprocess.SubprocessError) as e:
        return False, repr(e)


# ---------------------------------------------------------------------------
def do_probe(cap, dev, cam):
    log(BAR := "=" * 74)
    log(" ① 相机基本信息")
    log(BAR)
    log("  设备        : %s" % dev)
    log("  实际分辨率  : %dx%d" % (int(cap.get(3)), int(cap.get(4))))
    log("  FOURCC      : %s" % ("MJPG" if cap.get(cv2.CAP_PROP_FOURCC) else "?"))
    fr, sh, br = grab(cap)
    if fr is None:
        log("  !! 读不到帧")
        return None
    log("  当前清晰度  : %.1f   （<50 很糊 / 150+ 可用 / 400+ 清晰）" % sh)
    log("  当前亮度    : %.1f   （40~180 正常；<10 全黑；>230 过曝）" % br)

    log("")
    log(BAR)
    log(" ② 可调控件（决定能不能用软件对焦）")
    log(BAR)
    c = v4l2_ctrls(dev)
    if c is None:
        log("  !! 没装 v4l2-ctl → sudo apt install -y v4l-utils")
        log("     （下面改用 OpenCV 的 CAP_PROP_FOCUS 试）")
        f = cap.get(cv2.CAP_PROP_FOCUS)
        fa = cap.get(cv2.CAP_PROP_AUTOFOCUS)
        log("     CAP_PROP_FOCUS = %r  CAP_PROP_AUTOFOCUS = %r" % (f, fa))
        return None

    focus = [k for k in c if "focus" in k]
    if not focus:
        log("  → 这台相机**没有任何 focus 控件** = 固定焦距")
        log("     只能物理解决：拧镜头 / 改距离 / 加近摄镜片（见下面提示）")
    else:
        for k in focus:
            v = c[k]
            log("  %-18s %-8s min=%-6s max=%-6s step=%-4s default=%s"
                % (k, v["kind"], v["min"], v["max"], v["step"], v["default"]))
        if "focus_absolute" in c and c["focus_absolute"]["min"] is not None:
            log("")
            log("  ✅ 支持软件对焦 → 可以跑 --sweep 自动找最佳位置")

    other = [k for k in c if k in
             ("brightness", "contrast", "saturation", "gamma", "gain",
              "exposure_absolute", "exposure_dynamic_framerate",
              "auto_exposure", "white_balance_automatic")]
    if other:
        log("")
        log("  其它相关控件：")
        for k in other:
            log("  %-26s %s" % (k, c[k]["raw"]))
    return c


def do_set(cap, dev, val):
    ok, msg = v4l2_set(dev, "focus_auto", 0)
    log("  focus_auto=0 : %s %s" % ("OK" if ok else "失败", msg if not ok else ""))
    ok, msg = v4l2_set(dev, "focus_absolute", val)
    log("  focus_absolute=%d : %s %s" % (val, "OK" if ok else "失败", msg if not ok else ""))
    time.sleep(0.5)
    fr, sh, br = grab(cap, 10)
    if fr is not None:
        log("  → 现在清晰度 %.1f  亮度 %.1f" % (sh, br))
    return ok


def do_sweep(cap, dev, ctrls, apply_best, save_dir):
    fa = (ctrls or {}).get("focus_absolute")
    if not fa or fa.get("min") is None or fa.get("max") is None:
        log("  !! 没有 focus_absolute 控件，无法扫描。见 --probe 的提示。")
        return 2
    lo, hi = fa["min"], fa["max"]
    step = max(int(fa.get("step") or 1), 1)
    # 最多采样 25 个点
    n = 25
    span = hi - lo
    inc = max(step, span // max(n - 1, 1))
    vals = list(range(lo, hi + 1, inc))
    if vals and vals[-1] != hi:
        vals.append(hi)

    log("=" * 74)
    log(" ③ 自动扫描对焦： focus_absolute  %d ~ %d  step=%d，共 %d 档"
        % (lo, hi, step, len(vals)))
    log("=" * 74)
    log("   ★请把**二维码放在实际扫码距离上**，并且保持不动")
    log("")

    v4l2_set(dev, "focus_auto", 0)
    if save_dir:
        os.makedirs(save_dir, exist_ok=True)

    rows = []
    log("   %-8s %-10s %-8s" % ("focus", "清晰度", "亮度"))
    log("   " + "-" * 30)
    for v in vals:
        ok, msg = v4l2_set(dev, "focus_absolute", v)
        if not ok:
            log("   %-8d 设置失败：%s" % (v, msg))
            continue
        time.sleep(0.25)                     # 等镜头/驱动稳定
        fr, sh, br = grab(cap, 8)
        if fr is None:
            continue
        mark = ""
        rows.append((sh, v, br))
        log("   %-8d %-10.1f %-8.1f" % (v, sh, br))
        if save_dir:
            cv2.imwrite(os.path.join(save_dir, "focus_%04d_sharp%05.0f.jpg"
                                     % (v, sh)), fr)

    if not rows:
        log("  !! 一档都没测到")
        return 2

    rows.sort(reverse=True)
    best_sh, best_v, best_br = rows[0]
    log("")
    log("=" * 74)
    log(" 最佳对焦： focus_absolute = %d   清晰度 = %.1f   亮度 = %.1f"
        % (best_v, best_sh, best_br))
    if len(rows) >= 2:
        log(" 次佳    ： focus_absolute = %d   清晰度 = %.1f" % (rows[1][1], rows[1][0]))
    log("")
    if best_sh < 50:
        log(" ⚠️ 最佳档也只有 %.0f —— 这台相机在当前距离下**对不出来**：" % best_sh)
        log("    · 距离不在镜头的对焦范围（多数 USB 相机最近只有 20~30cm）")
        log("    · 镜头是固定焦距（没有 focus 控件）")
        log("    · 保护膜没撕 / 镜头脏")
        log("    → 先改物理条件（距离/拧镜头/擦镜头），再回来扫一遍")
    elif best_sh < 150:
        log(" ⚠️ 勉强可用（%.0f）。二维码能解但不稳，建议再优化物理条件。" % best_sh)
    else:
        log(" ✅ 清晰度 %.0f，足够稳定解码二维码。" % best_sh)

    if apply_best:
        log("")
        log(" 正在应用最佳值…")
        do_set(cap, dev, best_v)
        log("")
        log(" ★注意：这个设置**重启/拔插后可能丢失**。")
        log("   跑程序时要在打开相机后补一句：")
        log("     v4l2-ctl -d %s --set-ctrl=focus_auto=0" % dev)
        log("     v4l2-ctl -d %s --set-ctrl=focus_absolute=%d" % (dev, best_v))
    else:
        log("")
        log(" 想直接应用最佳值： 重新跑一次并加 --apply")
    return 0


def do_watch(cap):
    log("=" * 74)
    log(" 持续监测清晰度 —— 一边**手动拧镜头 / 移动相机**，一边看数字变")
    log(" 目标：把这个数调到越大越好（400+ 很清晰）；Ctrl+C 退出")
    log("=" * 74)
    last = 0.0
    best = 0.0
    try:
        while True:
            fr, sh, br = grab(cap, 4)
            if fr is None:
                time.sleep(0.2)
                continue
            now = time.time()
            if now - last >= 0.4:
                last = now
                best = max(best, sh)
                bar = "#" * min(int(sh / 40), 40)
                log("  清晰度 %7.1f  亮度 %5.1f  历史最佳 %7.1f  %s"
                    % (sh, br, best, bar))
            time.sleep(0.02)
    except KeyboardInterrupt:
        log("\nbye   本次历史最佳清晰度 = %.1f" % best)
    return 0


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="相机对焦/清晰度调优")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--probe", action="store_true", help="探测能力+当前清晰度")
    ap.add_argument("--sweep", action="store_true", help="自动扫描对焦范围")
    ap.add_argument("--apply", action="store_true", help="扫描后应用最佳值")
    ap.add_argument("--set", type=int, default=None, help="手动设 focus_absolute")
    ap.add_argument("--watch", action="store_true", help="持续打印清晰度")
    ap.add_argument("--save-dir", default=None, help="把每档的图存下来")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                          # noqa: BLE001
        pass

    if not (a.probe or a.sweep or a.watch or a.set is not None):
        ap.print_help()
        return 0

    dev = "/dev/video%d" % a.cam
    log("=" * 74)
    log(" 相机对焦调优   cam=%d  (%s)" % (a.cam, dev))
    log("=" * 74)
    log(" 提醒：先停监控台，否则打不开 ——  pkill -f monitor_ui ; sleep 1")
    log("")

    cap, how = open_cam(a.cam)
    if cap is None:
        log("!! %s 打不开（%s）。先跑： pkill -f monitor_ui ; sudo fuser -v %s"
            % (dev, how, dev))
        return 2
    log("[cam] 已打开 %s（%s）" % (dev, how))
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    time.sleep(0.3)

    try:
        ctrls = v4l2_ctrls(dev)
        if a.probe:
            do_probe(cap, dev, a.cam)
        if a.set is not None:
            do_set(cap, dev, a.set)
        if a.sweep:
            return do_sweep(cap, dev, ctrls, a.apply, a.save_dir)
        if a.watch:
            return do_watch(cap)
    finally:
        cap.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
