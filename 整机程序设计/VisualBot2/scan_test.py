#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scan_test.py —— 单独测「侧装扫码相机」，不开浏览器
===============================================================================
用途：把"扫码能不能读出来"从整条跑图流程里**单独拎出来**验证。
      终端实时打印：帧率 / 画面亮度 / 解出来的码；并按间隔存图，
      你可以把图拉到电脑上看相机到底对着哪儿。

★和 monitor_ui.py **不能同时跑**（一台相机只能被一个进程打开）。
  跑之前先：pkill -f monitor_ui ; sleep 1

解码器：cv2.QRCodeDetector()（和 monitor_ui.py 里用的完全一样，所以结果可比）

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2

    # 默认：cam0，每 5 秒存一张图到 /root/scan_test/
    python3 -u scan_test.py

    # 指定相机 / 改存图间隔 / 只跑 30 秒
    python3 -u scan_test.py --cam 0 --snap-every 2 --seconds 30

    # 只打印，不存图
    python3 -u scan_test.py --snap-every 0

输出示例
--------------------------------------------------------------------------
    t=  1.0s  fps= 9.8  亮度=104.2  code=(无)
    t=  2.0s  fps= 9.9  亮度=105.1  code=(无)
    t=  3.0s  fps= 9.8  亮度=103.8  code=123+321   ★连续1次
    t=  3.4s  ✅ 稳定任务码 = 123+321  （连续3次一致）
             已存图 -> /root/scan_test/ok_123+321_153422.jpg
===============================================================================
"""
from __future__ import annotations

import argparse
import os
import re
import sys
import time

try:
    import cv2
except ImportError:
    sys.exit("缺少 cv2：sudo apt install -y python3-opencv")


def log(s=""):
    print(s, flush=True)


def open_cam(idx):
    """按编号打开，失败再按设备路径打开（RDK X5 的 OpenCV 有时会拦按编号打开）。"""
    cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
    how = "按编号"
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture("/dev/video%d" % idx, cv2.CAP_V4L2)
        how = "按路径"
    if not cap.isOpened():
        return None, "打不开"
    return cap, how


def safe_name(code):
    return re.sub(r"[^0-9A-Za-z_.+-]", "_", code or "code")


def main():
    ap = argparse.ArgumentParser(description="单独测扫码相机")
    ap.add_argument("--cam", type=int, default=0, help="相机编号（默认 0 = 扫码）")
    ap.add_argument("--snap-every", type=float, default=5.0,
                    help="每隔几秒存一张图（0 = 不存）")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="跑多少秒后自动退出（0 = 一直跑）")
    ap.add_argument("--out", default="/root/scan_test", help="存图目录")
    a = ap.parse_args()

    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                          # noqa: BLE001
        pass

    log("=" * 72)
    log(" 扫码相机单独测试   cam=%d   存图间隔=%.1fs" % (a.cam, a.snap_every))
    log("=" * 72)
    log(" ★如果下面报'打不开'，先执行： pkill -f monitor_ui ; sleep 1")
    log("")

    cap, how = open_cam(a.cam)
    if cap is None:
        log("!! /dev/video%d %s —— 按顺序排查：" % (a.cam, how))
        log("   ① 有别的进程占着：pkill -f monitor_ui ; sudo fuser -v /dev/video%d" % a.cam)
        log("   ② 设备不存在：ls -l /dev/video*")
        log("   ③ 用 cam_detect.py 看看这台到底是不是真相机")
        return 2

    log("[cam] 已打开 /dev/video%d（%s）" % (a.cam, how))
    # 尽量用 MJPG + 1280x720（和 monitor_ui 一致，扫码解码经验值）
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    log("[cam] 实际分辨率 %dx%d" % (int(cap.get(3)), int(cap.get(4))))

    if a.snap_every > 0 and not os.path.isdir(a.out):
        os.makedirs(a.out, exist_ok=True)
        log("[snap] 存图目录：%s" % a.out)

    qr = cv2.QRCodeDetector()
    t0 = time.time()
    last_print = t0
    last_snap = t0
    frames = 0
    good = 0
    last_code = None
    same = 0
    done_saved = False

    try:
        while True:
            ok, fr = cap.read()
            if not ok or fr is None:
                log("!! 读不到帧（相机掉了或被占用）")
                time.sleep(0.3)
                continue
            frames += 1
            now = time.time()
            if a.seconds and (now - t0) >= a.seconds:
                break

            # 解码（每帧都解；QRCodeDetector 在 720p 上大约 20~40ms）
            code = None
            try:
                data, _pts, _ = qr.detectAndDecode(fr)
                code = (data or "").strip() or None
            except Exception:                                  # noqa: BLE001
                code = None
            if code:
                good += 1

            # 连续一致计数
            if code:
                if code == last_code:
                    same += 1
                else:
                    last_code, same = code, 1
            else:
                same = 0

            # 每 0.5 秒打印一次
            if now - last_print >= 0.5:
                el = now - t0
                fps = frames / el if el > 0 else 0
                bright = float(fr.mean())
                log("t=%5.1fs  fps=%4.1f  亮度=%5.1f  code=%-14s%s"
                    % (el, fps, bright,
                       code if code else "(无)",
                       ("  ★连续%d次" % same) if same else ""))
                last_print = now
                frames = 0
                t0 = now

            # 解码稳定 → 保存一张"成功图"
            if same >= 3 and not done_saved:
                fn = os.path.join(a.out, "ok_%s_%s.jpg"
                                  % (safe_name(last_code), time.strftime("%H%M%S")))
                cv2.imwrite(fn, fr)
                log("")
                log("  ✅ 稳定任务码 = %s（连续 %d 次一致）" % (last_code, same))
                log("     已存图 -> %s" % fn)
                log("     ★这个结果和 monitor_ui / scan_from_monitor 用的是同一个解码器，"
                    "所以跑图里也应该能读到")
                log("")
                done_saved = True

            # 定时存图（供回看相机对着哪儿）
            if a.snap_every > 0 and (now - last_snap) >= a.snap_every:
                fn = os.path.join(a.out, "snap_%s.jpg" % time.strftime("%H%M%S"))
                cv2.imwrite(fn, fr)
                log("  [snap] %s   亮度=%.1f" % (fn, float(fr.mean())))
                last_snap = now

            time.sleep(0.01)

    except KeyboardInterrupt:
        log("\nbye")
    finally:
        cap.release()

    log("")
    log("=" * 72)
    log(" 结束：解出码的帧数 = %d" % good)
    if a.snap_every > 0:
        log(" 图片在 %s ，拉到电脑上看：" % a.out)
        log("    scp -r root@<板子IP>:%s ." % a.out)
    log("=" * 72)
    return 0


if __name__ == "__main__":
    sys.exit(main())
