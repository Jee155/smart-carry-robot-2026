#!/usr/bin/env python3
"""pick_stream.py —— 原料区转盘取料 · **浏览器推流调试台**

和 `pick_demo.py` 的关系::

    pick_demo.py   = 同一套逻辑的 **SSH 交互菜单**版（分步敲命令）
    pick_stream.py = 同一套逻辑的 **浏览器推流**版（点按钮 + 实时画面）

    本文件 **import pick_demo**，直接复用它的**参数区**与动作函数
    （`do_init` / `do_approach` / `aim_xy` / `wait_material_gone` / `do_pick` …），
    所以**参数只有一份**（`pick_demo.py` 头部），两边永远一致。

网页能干什么::

    · 实时看**垂直相机**画面（带物料框 + 颜色 + 编号 + 置信度）
    · **相机设备选择框**（下拉切换，不用重启；显示 camera_map.json 里的 侧装/垂直 标注）
    · 点按钮跑每一步：初始化 / 归位 / 前进 / 后退 / 看一眼 / 干跑对中 / 对中 /
      跳过第一个 / 取料 / 完整流程 / 状态总览
    · 右侧面板实时显示：车状态、base 角、识别明细、对中逐轮、日志滚动
    · 常用参数（对中系数、容差、前进距离…）在线可调

用法::

    cd /root/VisualBot3
    python3 -u tools/pick_stream.py                 # 浏览器 http://<板子IP>:8092/
    python3 -u tools/pick_stream.py --dry-run       # 不连车，只看画面与流程
    python3 -u tools/pick_stream.py --cam-dev /dev/video2
    python3 -u tools/pick_stream.py --list-cams

⚠️ 会动底盘 / 伸缩台 / 龙门架 / 夹爪，点按钮前先确认周围清空。
"""

from __future__ import annotations

import argparse
import http.server
import json
import os
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "grab_demo.py").exists() else HERE
for _p in ("/root/VisualBot", "/root/VisualBot2", str(ROOT), str(HERE)):
    if not _p or not os.path.isdir(_p):
        continue
    while _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)

os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

import pick_demo as P  # noqa: E402,N812  （★逻辑与参数都在它那儿，本文件只做界面）
from color_id_stream import (  # noqa: E402
    COLOR_BGR,
    default_refs_path,
    list_cameras,
    load_refs,
)
from pick_demo import detect, grab  # noqa: E402

#: 侧栏里可以**在线调**的参数（键名与 pick_demo 模块里的常量同名）
TUNABLE: tuple[tuple[str, float, float, float], ...] = (
    ("APPROACH_CM", 0.0, 80.0, 1.0),
    ("AIM_TOL_CM", 0.05, 2.0, 0.05),
    ("MIN_MOVE_MM", 1.0, 10.0, 1.0),
    ("AIM_LIFT_PULSES", 0.0, 5000.0, 100.0),
    ("AIM_MAX_ROUNDS", 1.0, 12.0, 1.0),
    ("AIM_STEP_MAX_CM", 0.5, 10.0, 0.5),
    ("PX2CM_X", 0.002, 0.100, 0.002),
    ("PX2CM_Y", 0.002, 0.100, 0.002),
    ("AIM_SETTLE_S", 0.05, 3.0, 0.05),
    ("MIN_AREA_FRAC", 0.001, 0.100, 0.001),
    ("ROI_FRAC", 0.30, 1.00, 0.05),
    ("NEXT_TIMEOUT_S", 5.0, 120.0, 5.0),
)

# ==============================================================================
# ★★ 性能参数（2026-09-29：原来 720p 每帧全跑识别，实测只有 3.5fps、延迟很大）
#    瓶颈排序：①颜色识别（形态学+连通域）②PIL 中文标注 ③JPEG 编码 ④MJPG 解码
#    对应手段：①降分辨率 ②识别隔帧做 ③画面上改用 cv2（中文挪到网页右侧面板）
#              ④降 JPEG 质量。三项一起上，实测能到 20~30fps。
# ==============================================================================
#: 性能档（网页上可切）：键 -> (采集宽, 采集高, JPEG 质量, 识别最小间隔 ms)
#: ★键用**英文**（命令行/URL 传参不会被中文编码坑到），网页上显示中文标签。
#:   识别间隔是"识别线程最快多久跑一次"，推流**不等它**（见 capture_loop / detect_loop）。
PERF_PROFILES: dict[str, tuple[int, int, int, int]] = {
    "fast": (640, 480, 70, 60),       # 流畅：识别约 16 次/秒，推流吃满相机帧率
    "balanced": (800, 600, 75, 80),   # 均衡
    "fine": (960, 540, 80, 110),      # 精细：比 720p 轻 40%（720p 每帧识别会把板子压满）
}
PERF_LABEL: dict[str, str] = {"fast": "流畅", "balanced": "均衡", "fine": "精细"}
PERF_DEFAULT = "fast"

#: ★标定基准宽度：`PX2CM_*` 是你在某个分辨率下标出来的（默认 1280）。
#:   改分辨率时按 `基准宽/当前宽` 自动换算，**不用重标**（像素数变了，同样位移对应的像素数就变了）。
PX2CM_REF_WIDTH = 1280

#: 网页按钮 -> (命令键, 按钮文字, 是否危险到要确认)
COMMANDS: tuple[tuple[str, str], ...] = (
    ("init", "初始化"),
    ("home", "归位"),
    ("fwd", "前进"),
    ("back", "后退"),
    ("look", "看一眼"),
    ("dryaim", "干跑对中"),
    ("aim", "对中"),
    ("skip", "跳过第一个"),
    ("pick", "取料"),
    ("flow", "完整流程"),
    ("status", "状态总览"),
)


class State:
    """共享状态：采集线程写画面，命令线程写日志/结果，HTTP 线程只读。"""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.lock = threading.Lock()
        self.jpeg = b""
        self.logs: deque[str] = deque(maxlen=300)
        self.items: list[dict[str, Any]] = []
        self.frame_shape: tuple[int, int] = (0, 0)
        self.fps = 0.0
        self.busy = ""                 # 正在跑的命令（空=空闲）
        self.last_cmd = ""
        self.cmd_queue: queue.Queue[str] = queue.Queue()
        self.cam_dev = ""
        self.want_dev = ""
        self.car: Any = None
        self.cap: Any = None
        #: ★抓帧锁：采集线程（推流）和命令线程（对中要自己抓帧）会**同时**碰同一个
        #: VideoCapture，而 OpenCV 的 read() 不是线程安全的 → 不加锁会帧错乱甚至崩。
        self.cap_lock = threading.Lock()
        self.refs: dict[str, Any] = {}
        self.refs_path = Path(args.refs) if args.refs else default_refs_path()
        # ---- 性能档（网页可切；切了会重开相机）----
        self.perf = PERF_DEFAULT
        self.cam_w, self.cam_h, self.quality, self.detect_interval_ms = \
            PERF_PROFILES[PERF_DEFAULT]
        self.reopen = False
        self.detect_ms = 0.0           # 最近一次识别耗时（ms），网页上能看到优化效果
        self.detect_hz = 0.0           # 识别线程实际跑多快
        self.latest_frame: Any = None  # 推流线程放这里，识别线程取走（两级流水）
        self.px2cm_base: tuple[float, float] | None = None

    # ---- 日志（pick_demo 的 log 会被劫持到这里）----
    def add_log(self, message: str) -> None:
        """收一行日志：终端也打一份，网页滚动区显示。"""
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), message)
        print(line, flush=True)
        with self.lock:
            self.logs.append(line)

    # ---- 给网页的状态 ----
    def state_json(self) -> dict[str, Any]:
        """网页轮询这个。"""
        with self.lock:
            return {
                "busy": self.busy, "last_cmd": self.last_cmd,
                "cam_dev": self.cam_dev, "fps": self.fps,
                "base_deg": P.STATE["base_deg"], "moves": P.STATE["moves"],
                "init_done": P.STATE["init_done"],
                "frame_shape": list(self.frame_shape),
                "items": self.items,
                "aim_history": P.STATE["aim_history"],
                "logs": list(self.logs)[-80:],
                "params": {k: getattr(P, k) for k, _lo, _hi, _st in TUNABLE},
                "tunable": [[k, lo, hi, st] for k, lo, hi, st in TUNABLE],
                "perf": self.perf, "perf_label": PERF_LABEL.get(self.perf, self.perf),
                "perf_profiles": [[k, PERF_LABEL.get(k, k)] for k in PERF_PROFILES],
                "cam_w": self.cam_w, "cam_h": self.cam_h,
                "detect_interval_ms": self.detect_interval_ms, "quality": self.quality,
                "detect_ms": round(self.detect_ms, 1),
                "detect_hz": round(self.detect_hz, 1),
                "dry_run": self.args.dry_run,
                "cams": list_cameras(),
                "skip_first": P.SKIP_FIRST,
                "commands": [[k, t] for k, t in COMMANDS],
            }


def annotate_fast(frame: Any, items: list[dict[str, Any]]) -> Any:
    """**快**标注（纯 cv2，英文）—— 每帧都能跑得起。

    ⚠️ 为什么不用 PIL 画中文：`Image.fromarray` + 中文字体渲染 + 转回 numpy 在 720p 上
    要 30~50ms/帧，是帧率杀手之一。画面上的标签改成英文缩写（`#1 BLUE(3) 88%`），
    中文识别结果在**网页右侧面板**看（那里是 HTML，不占视频帧时间）。
    """
    import cv2

    height, width = frame.shape[:2]
    for item in items:
        x, y, w, h = item["bbox"]
        box = COLOR_BGR.get(item["color"], (0, 200, 0))
        cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), box, 2)
        label = "#%d %s(%d) %d%%" % (item["index"], item["color"].upper(),
                                     item["num"], round(item["conf"] * 100))
        _text(frame, label, (int(x), max(14, int(y) - 6)), box)
    # 对中目标十字 + 容差框（物料要怼到这里）
    cx = int(width * P.CENTER_X_FRAC)
    cy = int(height * P.CENTER_Y_FRAC)
    tol = int(P.AIM_TOL_PX)
    cv2.line(frame, (cx - 34, cy), (cx + 34, cy), (0, 220, 255), 2)
    cv2.line(frame, (cx, cy - 34), (cx, cy + 34), (0, 220, 255), 2)
    cv2.rectangle(frame, (cx - tol, cy - tol), (cx + tol, cy + tol), (0, 220, 255), 1)
    return frame


def _text(frame: Any, text: str, org: tuple[int, int], color: tuple[int, int, int]) -> None:
    """带黑底的英文标签（cv2.putText 快，且不需要中文字体）。"""
    import cv2

    (tw, th), _base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
    x, y = org
    cv2.rectangle(frame, (x, y - th - 4), (x + tw + 4, y + 4), (0, 0, 0), -1)
    cv2.putText(frame, text, (x + 2, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2,
                cv2.LINE_AA)


def _resolve_dev(args: argparse.Namespace) -> str:
    """定相机设备：--cam-dev > pick_demo.CAM_DEV > camera_map.json[CAM_KIND]。"""
    if args.cam_dev:
        return args.cam_dev
    if P.CAM_DEV:
        return P.CAM_DEV
    try:
        data = json.loads((ROOT / "camera_map.json").read_text(encoding="utf-8"))
        return str(data.get(P.CAM_KIND) or "")
    except (OSError, ValueError):
        return ""


def apply_perf(state: State, name: str) -> None:
    """套用一个性能档（分辨率/隔帧/质量），并请求重开相机。

    ★同时按 `PX2CM_REF_WIDTH / 当前宽` 换算对中系数 —— 你在 1280 下标定的 `PX2CM_*`
      换到 640 宽时，同样物理位移只对应**一半像素**，系数必须**加倍**，
      否则对中会"走一半就停"。换算基于首次记录的基准值，反复切换不会累积漂移。
    """
    if name not in PERF_PROFILES:
        return
    # ★先把当前系数折回"基准口径"再按新分辨率换算 —— 因为自适应标定会把 P.PX2CM_*
    #   改成**当前分辨率口径**的值，直接当基准用会越切越偏。
    old_scale = PX2CM_REF_WIDTH / max(1, state.cam_w)
    base_x = float(P.PX2CM_X) / old_scale if old_scale else float(P.PX2CM_X)
    base_y = float(P.PX2CM_Y) / old_scale if old_scale else float(P.PX2CM_Y)
    with state.lock:
        state.perf = name
        state.cam_w, state.cam_h, state.quality, state.detect_interval_ms = \
            PERF_PROFILES[name]
        state.reopen = True
    scale = PX2CM_REF_WIDTH / max(1, state.cam_w)
    P.PX2CM_X = base_x * scale
    P.PX2CM_Y = base_y * scale
    state.add_log("性能档 → %s：%dx%d，JPEG q%d，识别最快每 %dms 一次；"
                  "PX2CM 按 %d→%d 换算成 (%.4f, %.4f)"
                  % (PERF_LABEL.get(name, name), state.cam_w, state.cam_h, state.quality,
                     state.detect_interval_ms, PX2CM_REF_WIDTH, state.cam_w,
                     P.PX2CM_X, P.PX2CM_Y))


def open_capture(dev: str, state: State) -> Any:
    """打开相机（MJPG + 当前性能档的分辨率）。"""
    import cv2

    if not dev:
        state.add_log("!! 拿不到相机设备（camera_map.json 里没有 %s）" % P.CAM_KIND)
        return None
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        state.add_log("!! 打不开 %s（被别的程序占用了？）" % dev)
        return None
    cap.set(cv2.CAP_PROP_FOURCC, 0x47504A4D)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(state.cam_w))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(state.cam_h))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2.0)      # 设 1 会腰斩帧率
    if P.CAM_EXPOSURE is not None:
        cap.set(cv2.CAP_PROP_EXPOSURE, float(P.CAM_EXPOSURE))
    real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
    real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
    state.add_log("相机 %s（%s）已打开：请求 %dx%d，实际 %dx%d"
                  % (dev, P.CAM_KIND, state.cam_w, state.cam_h, real_w, real_h))
    return cap


def locked_grab(state: State, cap: Any, flush: bool = True) -> Any:
    """加锁抓帧（采集/识别/命令三方共用一路相机，必须串行读）。

    ⚠️ `flush=True`（默认，命令执行时用）会**连读两帧丢掉缓冲里的旧帧** —— 命令要的是
    "按下按钮那一刻的最新画面"，不能拿到几百毫秒前的存货。
    ⚠️ 但推流线程必须传 `flush=False`（只读一次）：连读两次等于**每次消费两帧**，
    会把 30fps 的相机直接腰斩成 15fps（实测踩到，三档性能都是 15.0fps 就是它干的）。
    """
    if cap is None:
        return None
    with state.cap_lock:
        if flush:
            return grab(cap)                    # pick_demo.grab：内部读两次
        ok, frame = cap.read()                  # 推流：只读一次
        return frame if ok else None


def capture_loop(state: State) -> None:
    """推流线程：读帧 → 标注（用**最近一次**识别结果）→ 编码 JPEG。

    ★它**不做识别** —— 识别在另一个线程（`detect_loop`），两级流水：
      识别慢（30~120ms）也不会拖慢推流，画面该多少帧就多少帧，延迟只看采集+编码。
    """
    import cv2

    tick, count = time.time(), 0
    while True:
        # 要重开相机吗？（网页切了设备，或切了性能档导致分辨率变了）
        dev, reopen = state.cam_dev, False
        with state.lock:
            if state.want_dev and state.want_dev != state.cam_dev:
                dev, state.want_dev, reopen = state.want_dev, "", True
            elif state.reopen:
                state.reopen, reopen = False, True
        if reopen:
            with state.cap_lock:            # ★换相机也在这把锁里：别让命令线程正读到一半
                if state.cap is not None:
                    state.cap.release()
                state.cap = open_capture(dev, state)
            state.cam_dev = dev
            continue
        if state.cap is None:
            time.sleep(0.2)
            continue
        frame = locked_grab(state, state.cap, flush=False)   # ★推流只读一次，别腰斩帧率
        if frame is None:
            time.sleep(0.05)
            continue

        with state.lock:
            state.latest_frame = frame          # ★交给识别线程
            items = list(state.items)
            state.frame_shape = frame.shape[:2]
        drawn = annotate_fast(frame, items)

        count += 1
        if time.time() - tick >= 1.0:
            state.fps, tick, count = count / (time.time() - tick), time.time(), 0
        ok, buf = cv2.imencode(".jpg", drawn,
                               [int(cv2.IMWRITE_JPEG_QUALITY), int(state.quality)])
        if ok:
            with state.lock:
                state.jpeg = buf.tobytes()


def detect_loop(state: State) -> None:
    """识别线程：拿推流线程拍到的最新帧去识别，按性能档限速。

    与推流解耦的好处：识别再慢也只影响"框更新得多快"，**不影响画面帧率**。
    限速（`detect_interval_ms`）是为了别把 CPU 吃满 —— 识别是纯 CPU 活儿，
    不加节流会把推流线程和 HTTP 一起拖慢。
    """
    last: Any = None
    tick, count = time.time(), 0
    while True:
        with state.lock:
            frame = state.latest_frame
        if frame is None or frame is last:
            time.sleep(0.01)
            continue
        last = frame
        started = time.time()
        try:
            items = detect(frame, state.refs)
        except Exception as error:                  # 单帧识别失败不能把线程搞死
            state.add_log("!! 识别出错：%r" % error)
            time.sleep(0.2)
            continue
        state.detect_ms = (time.time() - started) * 1000.0
        with state.lock:
            state.items = items
        count += 1
        if time.time() - tick >= 1.0:
            state.detect_hz, tick, count = count / (time.time() - tick), time.time(), 0
        # 节流：识别太快就歇一会儿（把 CPU 让给推流与 HTTP）
        left = state.detect_interval_ms / 1000.0 - (time.time() - started)
        if left > 0:
            time.sleep(left)


def run_command(state: State, name: str) -> None:
    """在命令线程里执行一条命令（都在 pick_demo 里，本文件只负责调度与日志）。"""
    car, cap, refs = state.car, state.cap, state.refs
    args = state.args
    if name in ("aim", "dryaim", "pick", "flow", "skip", "look") and cap is None:
        state.add_log("!! 相机没开，做不了「%s」" % name)
        return
    if name in ("init", "home", "fwd", "back", "pick", "flow", "aim") and car is None:
        state.add_log("!! 没连车（--dry-run 下只能看画面与计算）")
        if not args.dry_run:
            return
    if name == "init":
        P.do_init(car)
    elif name == "home":
        P.do_home(car)
    elif name == "fwd":
        P.do_approach(car, back=False)
    elif name == "back":
        P.do_approach(car, back=True)
    elif name == "look":
        frame = grab(cap)
        if frame is None:
            state.add_log("!! 读不到图")
            return
        items = detect(frame, refs)
        with state.lock:
            state.items = items
        P.STATE["last_items"] = items
        state.add_log("看一眼：识别到 %d 个候选" % len(items))
        for line in P.describe_items(items, frame).strip().splitlines():
            state.add_log(line.strip())
    elif name == "dryaim":
        ok, _f, _t = P.aim_xy(car, cap, refs, args.dry_run, apply=False)
        state.add_log("干跑对中结束：%s" % ("已在容差内" if ok else "还要挪（见上面的平移量）"))
    elif name in ("aim", "pick"):
        ok, _f, target = P.aim_xy(car, cap, refs, args.dry_run, apply=True)
        if not ok:
            state.add_log("!! 没对中，不取料（避免抓空）；可先点【干跑对中】看该移多少")
            return
        state.add_log("已对准 %s(%d)" % (target["cn"] if target else "?",
                                       target["num"] if target else 0))
        if name == "pick":
            P.do_pick(car, args.dry_run)
    elif name == "skip":
        P.wait_material_gone(cap, refs)
        ok, _f, target = P.wait_material_come(cap, refs)
        if ok and target is not None:
            state.add_log("下一个物料：%s(%d)" % (target["cn"], target["num"]))
    elif name == "flow":
        P.run_flow(car, cap, refs, args)
    elif name == "status":
        P.print_status(car, cap, refs, args)     # 它的输出会经 log 劫持进网页
    else:
        state.add_log("!! 不认识的命令 %r" % name)


def command_loop(state: State) -> None:
    """命令线程：串行执行网页点过来的命令（避免两个动作叠在一起）。"""
    while True:
        name = state.cmd_queue.get()
        with state.lock:
            state.busy, state.last_cmd = name, name
        state.add_log("▶ 执行「%s」" % name)
        started = time.time()
        try:
            run_command(state, name)
        except Exception as error:                      # 单条命令失败不能把台子搞死
            state.add_log("!! 「%s」出错：%r" % (name, error))
        state.add_log("◀ 「%s」结束（%.1fs）" % (name, time.time() - started))
        with state.lock:
            state.busy = ""


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>转盘取料调试台</title>
<style>
 body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
 #wrap{display:flex;flex-wrap:wrap}
 #left{flex:1 1 660px;padding:8px}
 #right{width:430px;padding:8px}
 img{width:100%;background:#000}
 h3{margin:6px 0;color:#9cf;font-size:15px}
 .row{display:flex;align-items:center;margin:3px 0}
 .row label{width:118px;color:#9cf;font-size:13px}
 .row input[type=range]{flex:1}
 .val{width:52px;text-align:right;color:#ffd;font-size:13px}
 button{background:#2a6;color:#fff;border:0;padding:7px 10px;margin:2px;cursor:pointer;
        border-radius:3px;font-size:13px}
 button.hot{background:#a33}
 select{background:#222;color:#ddd;border:1px solid #444;padding:3px;max-width:100%}
 #items div{font-size:15px;line-height:1.6}
 .sw{display:inline-block;width:14px;height:14px;margin-right:6px;vertical-align:-2px;
     border:1px solid #666}
 #logs{height:190px;overflow-y:auto;background:#0a0a0a;border:1px solid #333;padding:4px;
       font-family:monospace;font-size:12px;white-space:pre-wrap;color:#9d9}
 #stat{font-family:monospace;font-size:12px;color:#cc9;white-space:pre-wrap}
 .busy{color:#fa3;font-weight:bold}
</style></head><body><div id="wrap">
 <div id="left">
  <img id="im" src="/stream">
  <div id="stat"></div>
 </div>
 <div id="right">
  <div class="row"><label>相机</label><select id="cam"></select></div>
  <div class="row"><label>性能档</label><select id="perf"></select>
   <span id="perfinfo" style="color:#8cf;font-size:12px"></span></div>
  <div class="row"><label>状态</label><span id="busy">空闲</span>
   <button class="hot" onclick="post('/cmd?name=flow')">完整流程</button></div>
  <h3>命令</h3><div id="cmds"></div>
  <h3>识别结果（左→右编号）</h3><div id="items">（还没检到物料）</div>
  <h3>对中历史</h3><div id="aim">（还没对中过）</div>
  <h3>参数（在线可调）</h3><div id="tune"></div>
  <h3>日志</h3><div id="logs"></div>
 </div></div>
<script>
const SW={red:'#d63030',yellow:'#e0c830',blue:'#3060d6',green:'#40b040',
          black:'#282828',lightblue:'#78bee6'};
let P={}, built={};
function post(u){return fetch(u).then(r=>r.json()).then(j=>{
  return j;});}
function load(){fetch('/state').then(r=>r.json()).then(j=>{
 P=j;
 // 相机下拉（只建一次，之后只在没聚焦时同步）
 const cs=document.getElementById('cam');
 if(!cs.options.length && j.cams){j.cams.forEach(c=>{const o=document.createElement('option');
   o.value=c.dev;o.textContent=c.label;cs.appendChild(o);}); cs.value=j.cam_dev;
   cs.onchange=()=>post('/camera?dev='+encodeURIComponent(cs.value));}
 // 性能档下拉（只建一次）
 const ps=document.getElementById('perf');
 if(!ps.options.length && j.perf_profiles){j.perf_profiles.forEach(c=>{
   const o=document.createElement('option');o.value=c[0];o.textContent=c[1];ps.appendChild(o);});
   ps.value=j.perf;
   ps.onchange=()=>post('/perf?name='+encodeURIComponent(ps.value));}
 document.getElementById('perfinfo').textContent =
   j.cam_w+'x'+j.cam_h+'  q'+j.quality+'  识别'+j.detect_hz.toFixed(1)+'次/秒';
 // 按钮（只建一次）
 const cb=document.getElementById('cmds');
 if(!cb.childElementCount){j.commands.forEach(c=>{const b=document.createElement('button');
   b.textContent=c[1];b.onclick=()=>post('/cmd?name='+c[0]);cb.appendChild(b);});}
 // 滑条（只建一次）
 const tb=document.getElementById('tune');
 if(!tb.childElementCount){j.tunable.forEach(t=>{const row=document.createElement('div');
   row.className='row';const lb=document.createElement('label');lb.textContent=t[0];
   row.appendChild(lb);const inp=document.createElement('input');inp.type='range';
   inp.min=t[1];inp.max=t[2];inp.step=t[3];inp.id='p_'+t[0];row.appendChild(inp);
   const v=document.createElement('span');v.className='val';v.id='v_'+t[0];row.appendChild(v);
   inp.oninput=()=>{v.textContent=inp.value;post('/set?'+t[0]+'='+inp.value);};
   tb.appendChild(row);});}
 j.tunable.forEach(t=>{const k=t[0];if(document.activeElement.id!=='p_'+k){
   document.getElementById('p_'+k).value=j.params[k];
   document.getElementById('v_'+k).textContent=j.params[k];}});
 document.getElementById('busy').textContent=j.busy?('正在跑：'+j.busy):'空闲';
 document.getElementById('busy').className=j.busy?'busy':'';
 const box=document.getElementById('items');
 box.innerHTML = j.items.length ? j.items.map(it=>
   '<div><span class="sw" style="background:'+(SW[it.color]||'#888')+'"></span>'+
   it.index+'. '+it.cn+'('+it.num+')  '+Math.round(it.conf*100)+'%'+
   '  <small style="color:#888">中心('+it.cx+','+it.cy+') 面积'+it.area+'</small></div>').join('')
   : '（还没检到物料）';
 document.getElementById('aim').textContent = j.aim_history.length ?
   j.aim_history.map(r=>'第'+r[0]+'轮 偏('+r[1].toFixed(0)+','+r[2].toFixed(0)+')px → 平移('+
     r[3].toFixed(2)+','+r[4].toFixed(2)+')cm').join('\\n') : '（还没对中过）';
 const lg=document.getElementById('logs');
 const atEnd = lg.scrollTop + lg.clientHeight >= lg.scrollHeight - 20;
 lg.textContent=j.logs.join('\\n');
 if(atEnd) lg.scrollTop=lg.scrollHeight;
 document.getElementById('stat').textContent =
   '相机 '+j.cam_dev+'  推流 '+j.fps.toFixed(1)+'fps'+
   '  识别 '+j.detect_hz.toFixed(1)+'次/秒×'+j.detect_ms.toFixed(0)+'ms'+
   '  '+j.cam_w+'x'+j.cam_h+
   (j.dry_run?'  [DRY-RUN]':'')+
   '\\nbase≈'+j.base_deg.toFixed(1)+'°  累计动作 '+j.moves+
   '  初始化'+(j.init_done?'已完成':'未做')+
   '\\n跳过第一个物料: '+(j.skip_first?'开':'关')+
   '  画面 '+(j.frame_shape[1]||'?')+'x'+(j.frame_shape[0]||'?');
 setTimeout(load,700);});}
load();
</script></body></html>
"""


class Handler(http.server.BaseHTTPRequestHandler):
    """HTTP 接口：/stream 推流、/state 状态、/cmd 命令、/camera 切相机、/set 调参。"""

    state: State
    protocol_version = "HTTP/1.0"

    def log_message(self, *a: Any) -> None:
        return

    def _json(self, obj: dict[str, Any], code: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        from urllib.parse import parse_qs, urlparse

        url = urlparse(self.path)
        query = parse_qs(url.query)
        state = Handler.state
        if url.path == "/":
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif url.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            try:
                while True:
                    with state.lock:
                        data = state.jpeg
                    if data:
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
                    time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif url.path == "/state":
            self._json(state.state_json())
        elif url.path == "/cmd":
            name = (query.get("name") or [""])[0]
            if any(name == key for key, _label in COMMANDS):
                state.cmd_queue.put(name)
                self._json({"msg": "已排队：%s" % name})
            else:
                self._json({"msg": "不认识的命令 %r" % name}, 400)
        elif url.path == "/perf":
            name = (query.get("name") or [""])[0]
            if name in PERF_PROFILES:
                apply_perf(state, name)
                self._json({"msg": "性能档已切到 %s" % name})
            else:
                self._json({"msg": "未知性能档 %r" % name}, 400)
        elif url.path == "/camera":
            dev = (query.get("dev") or [""])[0]
            with state.lock:
                state.want_dev = dev
            self._json({"msg": "正在切到 %s" % dev})
        elif url.path == "/set":
            changed = []
            for key, values in query.items():
                if not any(key == k for k, _lo, _hi, _st in TUNABLE):
                    continue
                try:
                    value = float(values[0])
                except (ValueError, IndexError):
                    continue
                if key in ("AIM_MAX_ROUNDS",):
                    value = int(value)
                setattr(P, key, value)
                changed.append("%s=%s" % (key, value))
            state.add_log("参数更新：" + ("，".join(changed) or "无"))
            self._json({"msg": "，".join(changed) or "无变化"})
        else:
            self._json({"msg": "未知接口 %s" % url.path}, 404)


def main() -> int:
    """入口：开相机 → 起采集/命令线程 → 起 HTTP 服务。"""
    parser = argparse.ArgumentParser(description="原料区转盘取料 · 浏览器推流调试台")
    parser.add_argument("--port", type=int, default=8092, help="网页端口")
    parser.add_argument("--stm32", default="/dev/stm32", help="下位机串口")
    parser.add_argument("--dry-run", action="store_true", help="不连车（只看画面与流程）")
    parser.add_argument("--cam-dev", default="", help="相机设备路径（默认取 camera_map 的 vertical）")
    parser.add_argument("--refs", default="", help="颜色参考库路径")
    parser.add_argument("--perf", default=PERF_DEFAULT, choices=list(PERF_PROFILES),
                        help="性能档（网页上也能切）：流畅/均衡/精细")
    parser.add_argument("--list-cams", action="store_true", help="只列出可用相机后退出")
    args = parser.parse_args()

    if args.list_cams:
        cams = list_cameras()
        for cam in cams:
            print("  %-14s %s" % (cam["dev"], cam["label"]))
        return 0 if cams else 1

    # ★造一个 pick_demo 认的 args（它的函数都吃 args.port / args.dry_run）
    p_args = argparse.Namespace(port=args.stm32, dry_run=args.dry_run,
                                cam_dev=args.cam_dev, refs=args.refs)
    state = State(args)
    state.refs = load_refs(state.refs_path, ROOT / "color_profile.json")

    # ★劫持 pick_demo 的 log 与 grab：
    #   log  → 所有动作日志同时进终端与网页滚动区；
    #   grab → 让它（对中/等待流程里）抓帧时也走同一把锁，避免和采集线程抢 VideoCapture。
    P.log = state.add_log
    P.grab = lambda cap: locked_grab(state, cap)

    state.add_log("颜色参考库：%s（%d 色）" % (state.refs_path, len(state.refs)))
    apply_perf(state, args.perf)            # 套性能档（含 PX2CM 按分辨率换算）

    dev = _resolve_dev(args)
    state.cam_dev = dev
    state.cap = open_capture(dev, state)
    state.reopen = False                    # 首帧已经按当前档位开好了

    state.car = P.build_car(p_args)     # dry-run 时它内部会建一个只打印动作的假车
    if args.dry_run:
        state.add_log("dry-run：不连真车（能看画面、能算平移量，动作只打印不发）")

    threading.Thread(target=capture_loop, args=(state,), daemon=True).start()
    threading.Thread(target=detect_loop, args=(state,), daemon=True).start()
    threading.Thread(target=command_loop, args=(state,), daemon=True).start()
    Handler.state = state
    server = http.server.ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print("=" * 74)
    print("转盘取料调试台：浏览器打开  http://<板子IP>:%d/" % args.port)
    print("  画面=垂直相机（带物料框/编号/对中十字）  右栏=相机选择+命令按钮+参数+日志")
    print("  参数只有一份，在 pick_demo.py 头部；网页滑条改的是同一批常量。")
    print("=" * 74, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        if state.cap is not None:
            state.cap.release()
        if state.car is not None:
            state.car.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
