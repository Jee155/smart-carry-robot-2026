#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cam_detect.py —— 相机编号彻底排查（在 RDK 上跑）
===============================================================================
解决三个常见麻烦：
  1. 不知道 /dev/videoN 里哪几个是**真相机**、哪几个是**元数据节点**
  2. `cv2.VideoCapture(N)` 报 "can't open camera by index"（OpenCV 的 obsensor
     后端会拦住按编号打开）→ 本脚本还会**按设备路径** `/dev/videoN` 再试一次
  3. 打开成功但画面全黑（有些 UVC 相机前几帧是黑的，或曝光为 0）
     → 连续读 10 帧，并计算**平均亮度**来识别全黑

★使用前：**必须先停掉监控台**，否则相机被独占，全部会显示"打不开"：
       pkill -f monitor_ui ; sleep 1

用法
----
    cd /root/VisualBot2
    python3 -u cam_detect.py            # 检测 0~7
    python3 -u cam_detect.py --max 4    # 只测 0~3

输出
----
    第 1 段：sysfs 列表（index=0 是采集节点，index>=1 是元数据）
    第 2 段：逐个打开结果（含分辨率和平均亮度）
    第 3 段：结论 —— 哪两个是真相机，建议的 CAM_INDEX / MONITOR_SCAN_CAM 怎么填
    并把能出图的帧存成 /root/cam{N}.jpg，拉下电脑看内容判断哪台是哪台
===============================================================================
"""
from __future__ import annotations

import argparse
import glob
import os
import sys

try:
    import cv2
except ImportError:
    sys.exit("缺少 cv2：sudo apt install -y python3-opencv")
try:
    import numpy as np
except ImportError:
    np = None

BAR = "=" * 74
SUB = "-" * 74


def log(s=""):
    print(s, flush=True)


def read_sys(path, default="?"):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


# ---------------------------------------------------------------------------
def step1_sysfs():
    log(BAR)
    log(" 第 1 段：sysfs 里的视频设备")
    log(BAR)
    log("   （index=0 = 采集节点（真相机）；index>=1 = 元数据节点（打不开））")
    log("")
    nodes = sorted(glob.glob("/sys/class/video4linux/video*"),
                   key=lambda p: int(os.path.basename(p)[5:] or 0))
    if not nodes:
        log("  !! /sys/class/video4linux 是空的 —— 没有任何视频设备被内核识别")
        log("     → 检查 USB 线 / 换 USB 口 / dmesg | tail -20")
        return []
    info = []
    log("   %-14s %-7s %-9s %s" % ("设备", "index", "采集节点?", "名称"))
    log("   " + SUB[3:])
    for d in nodes:
        base = os.path.basename(d)
        dev = "/dev/" + base
        idx = read_sys(os.path.join(d, "index"))
        name = read_sys(os.path.join(d, "name"))
        is_cap = (idx == "0")
        info.append(dict(dev=dev, idx=idx, name=name, cap=is_cap,
                         exists=os.path.exists(dev)))
        log("   %-14s %-7s %-9s %s"
            % (dev, idx, "是" if is_cap else "否", name))
    log("")
    log("   => 总共 %d 个节点，其中 %d 个是采集节点（= 真相机）"
        % (len(info), sum(1 for x in info if x["cap"])))
    return info


# ---------------------------------------------------------------------------
def try_open_once(idx, mode):
    """mode: 'index' 按编号开 / 'path' 按设备路径开。返回 (frame, err)"""
    try:
        if mode == "index":
            cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        else:
            cap = cv2.VideoCapture("/dev/video%d" % idx, cv2.CAP_V4L2)
    except Exception as exc:                                   # noqa: BLE001
        return None, "异常: %r" % (exc,)

    if not cap.isOpened():
        cap.release()
        return None, "打不开"

    # 有些 UVC 相机前几帧是空的/全黑，多读几次
    fr = None
    for _ in range(10):
        ok, f = cap.read()
        if ok and f is not None and getattr(f, "size", 0):
            fr = f
            if np is None or float(f.mean()) > 5.0:            # 已经够亮就不用再读
                break
    cap.release()
    if fr is None:
        return None, "打开成功但读不到帧"
    return fr, None


def step2_probe(max_idx):
    log("")
    log(BAR)
    log(" 第 2 段：逐个尝试打开（每种方式都试，按编号失败就按路径再试）")
    log(BAR)
    found = []
    for idx in range(max_idx + 1):
        dev = "/dev/video%d" % idx
        if not os.path.exists(dev):
            log("   %-14s 设备不存在" % dev)
            continue

        fr, err_i = try_open_once(idx, "index")
        how = "按编号"
        if fr is None:
            fr, err_p = try_open_once(idx, "path")
            how = "按路径"
            if fr is None:
                log("   %-14s 打不开（按编号: %s / 按路径: %s）"
                    % (dev, err_i, err_p))
                continue

        mean = float(fr.mean()) if np is not None else -1.0
        fn = "/root/cam%d.jpg" % idx
        cv2.imwrite(fn, fr)
        kb = os.path.getsize(fn) / 1024.0 if os.path.exists(fn) else 0
        tag = "OK" if mean > 5.0 else "★全黑"
        log("   %-14s %-6s (%s)  %dx%d  亮度=%5.1f  -> %s (%.0f KB)"
            % (dev, tag, how, fr.shape[1], fr.shape[0], mean, fn, kb))
        found.append(dict(idx=idx, w=fr.shape[1], h=fr.shape[0],
                          mean=mean, jpg=fn))
    return found


# ---------------------------------------------------------------------------
def step3_report(info, found):
    log("")
    log(BAR)
    log(" 第 3 段：结论")
    log(BAR)

    if not found:
        log("  !! 一台都打不开。按顺序排查：")
        if info:
            log("     ① ★相机被别的进程占着（最常见）：")
            log("          pkill -f monitor_ui ; pkill -f route_main ; sleep 1")
            log("          sudo fuser -v /dev/video0 /dev/video1 /dev/video2 2>&1")
            log("     ② 用 v4l2-ctl 绕过 OpenCV 测硬件：")
            log("          sudo apt install -y v4l-utils")
            log("          v4l2-ctl --list-devices")
            log("          v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=1 "
                "--stream-to=/root/v0.raw && ls -l /root/v0.raw")
        else:
            log("     内核完全没认出视频设备 → 拔插 USB / 换口 / dmesg | tail -20")
        return 1

    log("  能出图的设备：")
    for f in found:
        log("     /dev/video%-2d  %dx%d  亮度 %.1f  -> %s"
            % (f["idx"], f["w"], f["h"], f["mean"], f["jpg"]))
    log("")

    if len(found) == 1:
        log("  只有 1 台相机出图。如果车上确实装了 2 台：")
        log("     → 另一台没被识别 / USB 没插好 / 供电不足（去掉 hub 直连）")
        log("")
    elif len(found) >= 2:
        a, b = found[0]["idx"], found[1]["idx"]
        log("  发现 2 台相机：/dev/video%d 和 /dev/video%d" % (a, b))
        log("")
        log("  下一步：把图片拉到电脑上，看哪张是二维码、哪张是夹爪/物块：")
        for f in found[:2]:
            log("     scp root@<板子IP>:%s ." % f["jpg"])
        log("")
        log("  然后填进 route_main.py（第 133 / 149 行）：")
        log("     CAM_INDEX        = <能看到夹爪/物块的那台编号>")
        log("     MONITOR_SCAN_CAM = <能看到二维码的那台编号>")
        log("")
        log("  按你的描述（0 能看、1 不行、所以第二台是 2），大概率是：")
        log("     CAM_INDEX        = %d       # 作业相机" % b)
        log("     MONITOR_SCAN_CAM = %d       # 扫码相机" % a)
        log("")
        log("  ⚠️ CAM_INDEX 还决定【瞄准用哪台相机】"
            "（route_main.py:595 car.use_camera），填错会让取料/放置看错画面。")

    log("")
    log("  验证完记得：改成正确编号后，用同样的编号起监控台确认一次：")
    log("     python3 -u monitor_ui.py --port 8092 --work-cam <作业> --scan-cam <扫码>")
    log("     浏览器开 http://<板子IP>:8092/ ，右半屏应能看到二维码且有 code=xxx")
    return 0


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="相机编号彻底排查")
    ap.add_argument("--max", type=int, default=7, help="最多测到 videoN（默认 7）")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                          # noqa: BLE001
        pass

    log(BAR)
    log(" 相机编号彻底排查")
    log(" python=%s  cv2=%s" % (sys.version.split()[0], cv2.__version__))
    log(BAR)
    log(" 提醒：如果监控台还开着，下面会全部显示'打不开'。先执行：")
    log("    pkill -f monitor_ui ; sleep 1")
    log("")

    info = step1_sysfs()
    found = step2_probe(a.max)
    return step3_report(info, found)


if __name__ == "__main__":
    sys.exit(main())
