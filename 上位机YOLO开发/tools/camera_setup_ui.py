#!/usr/bin/env python3
"""camera_setup_ui.py — 摄像头标号确认（侧装相机 / 垂直相机）

为什么需要它：板上两颗 USB 相机**型号完全一样**（`0c45:1915 Microdia LRCP G720P`），
系统给的 ``/dev/videoN`` 只取决于枚举顺序（插拔/开机先后），换一次插法就可能互换——
光看设备名分不出来，**只能靠画面认**。这个界面就是让人看着画面把两颗相机对上号。

设备枚举会**逐个试打开**，只把真能出图的列进下拉框（`/dev/video1`、`video3` 是同相机的
metadata 节点，打开也读不到帧，自动滤掉）。

用法::

    # ① 触摸窗口（默认全屏，每次启动主程序前跑一遍）
    export DISPLAY=:0 XAUTHORITY=/var/run/lightdm/root/:0
    python3 camera_setup_ui.py

    # ② 只扫描并打印哪些设备能出图（不开窗口、不占屏）
    python3 camera_setup_ui.py --list

    # ③ 不开窗口导一张界面预览图（调布局用）
    python3 camera_setup_ui.py --dump /tmp/cam_ui.png

    # ④ 指定结果 JSON（默认 <工程目录>/camera_map.json）
    python3 camera_setup_ui.py --out /root/VisualBot3/camera_map.json

结果 JSON（主程序读这个）::

    {"side": "/dev/video0", "vertical": "/dev/video2",
     "devices": ["/dev/video0", "/dev/video2"], "updated": "2026-09-29 11:30:00"}

没标上的那一路写 ``null``（允许只标一个，缺相机会在界面上提示但不阻断）。

按键：`R` 重新扫描　`X` 交换两路　`S` 确认并退出　`Q`/`Esc` 退出（触摸屏上直接用按钮）
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np

# 关掉 OpenCV 那串 "backend is generally available but can't be used to capture by name" 警告
# （我们传的是设备路径，本来就能用，只是它会刷一堆 stderr）
os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

sys.path.insert(0, str(Path(__file__).resolve().parent))
from avoid_setup_ui import INK, Painter

# ---------------------------------------------------------------- 画布与配色
WIDTH, HEIGHT = 1024, 600
BAR_H = 44                      # 顶部状态栏
LABEL_Y = 78                    # 类别名（侧装相机 / 垂直相机）
BOX_Y, BOX_H = 100, 42          # 下拉选择框
VIEW_Y, VIEW_W, VIEW_H = 162, 480, 360   # 画面区
VIEW_X = (20, 524)              # 左列（侧装）、右列（垂直）
TIP_Y = 540                     # 底部提示行
PANEL_BG = (247, 247, 247)
BTN_BG = (70, 70, 70)
BOX_BG = (250, 250, 250)
LIST_BG = (255, 255, 255)
LIST_HL = (0, 170, 160)         # 下拉项选中/悬停
GREY = (236, 236, 236)
NO_SIGNAL = (58, 58, 58)
WARN = (208, 16, 16)
OK_GREEN = (32, 150, 70)
CAP_W, CAP_H = 640, 480         # 取流分辨率（相机原生支持）
MJPG = 0x47504A4D
GRAB_INTERVAL = 0.1             # 两次抓帧间隔（≈10fps，够看且不抢 CPU）

#: 两类相机：(键, 界面名, 列索引)
KINDS: tuple[tuple[str, str], ...] = (("side", "侧装相机"), ("vertical", "垂直相机"))
KIND_COL: dict[str, int] = {"side": 0, "vertical": 1}
KIND_LABEL: dict[str, str] = dict(KINDS)

NO_DEVICE = "（不使用）"        # 下拉里的一项：解绑，让那一路空着（也才能"交换"两路）

#: 顶部按钮（动作, 标签, 宽）
BAR_BUTTONS: tuple[tuple[str, str, int], ...] = (
    ("rescan", "重新扫描", 110),
    ("reuse", "沿用上次", 110),
    ("save", "确认并退出", 130),
)
BTN_GAP = 8


def options_for(state: dict[str, Any]) -> list[str]:
    """下拉候选：第一项是"（不使用）"，后面是所有能出图的设备。

    没有"不使用"这一项的话，两路都绑好之后就**没法交换**了
    （想给某一路换个设备，会一直撞"该设备已被占用"）。
    """
    return [NO_DEVICE, *state["available"]]


def ensure_display() -> bool:
    """确保有可用的 X 显示，没有就自动补上。

    板子的图形界面就是 ``:0``，但从 ssh / 串口进来时环境变量里**没有 DISPLAY**，
    直接开窗口会撞 Qt 的 ``could not connect to display`` —— 那是 C++ 层的 abort，
    Python 用 try/except 根本拦不住，所以只能开窗口前先自己检查。
    """
    if os.environ.get("DISPLAY"):
        return True
    if not Path("/tmp/.X11-unix/X0").exists():
        print("⚠ 找不到 X 显示（/tmp/.X11-unix/X0 不存在）—— 板子的图形界面没起来？")
        print("  先确认 HDMI 屏上有桌面，再重跑；或者加 --dump 只导图不开窗口。")
        return False
    os.environ["DISPLAY"] = ":0"
    auth = Path("/var/run/lightdm/root/:0")
    if not os.environ.get("XAUTHORITY") and auth.exists():
        os.environ["XAUTHORITY"] = str(auth)
    print("[显示] 环境里没有 DISPLAY，自动用 :0（XAUTHORITY=%s）"
          % os.environ.get("XAUTHORITY", "未设"), flush=True)
    return True


def list_capture_devices() -> list[str]:
    """列出**真能出图**的 video 节点（靠试打开 + 读一帧来判定）。

    这一下要 1~4 秒（每个设备都要等驱动初始化），所以调用前先把"扫描中"打到界面上。
    """
    import cv2

    found: list[str] = []
    for path in sorted(glob.glob("/dev/video*")):
        cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            continue
        ok, frame = cap.read()
        cap.release()
        if ok and frame is not None:
            found.append(path)
    return found


def open_capture(device: str) -> Any:
    """按确认用途的参数打开一路相机（低分辨率 MJPG，够看画面就行）。"""
    import cv2

    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, float(MJPG))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(CAP_W))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(CAP_H))
    cap.set(cv2.CAP_PROP_FPS, 30.0)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2.0)
    return cap


def default_out_path() -> Path:
    """默认存到工程根目录（跟着脚本自己走）。"""
    here = Path(__file__).resolve().parent
    root = here if (here / "models").is_dir() else here.parent
    return root / "camera_map.json"


def load_map(out_path: Path) -> dict[str, Any]:
    """读上次的配置（没有/坏掉就返回空 dict）。"""
    try:
        return json.loads(out_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def save_map(state: dict[str, Any], out_path: Path) -> int:
    """把标号结果写成 JSON。"""
    data = {
        "side": state["pick"]["side"] or None,
        "vertical": state["pick"]["vertical"] or None,
        "devices": list(state["available"]),
        "updated": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    print("已保存：%s\n%s" % (out_path, json.dumps(data, ensure_ascii=False)))
    return 0


def view_box(col: int) -> tuple[float, float, float, float]:
    """某一列的画面区矩形。"""
    x0 = float(VIEW_X[col])
    return x0, float(VIEW_Y), x0 + VIEW_W, float(VIEW_Y + VIEW_H)


def build_hotspots(state: dict[str, Any]) -> list[dict[str, Any]]:
    """算出可点元素（顶部按钮 + 两个下拉框 + 可能展开的候选列表）。"""
    spots: list[dict[str, Any]] = []
    right = float(WIDTH - 8)
    for key, label, width in reversed(BAR_BUTTONS):
        right -= width
        spots.append({"kind": "act", "id": key, "label": label, "shape": "rect",
                      "x0": right, "y0": 6.0, "x1": right + width, "y1": 6.0 + 32.0})
        right -= BTN_GAP
    for kind, _label in KINDS:
        col = KIND_COL[kind]
        cx = (VIEW_X[col] + VIEW_X[col] + VIEW_W) / 2.0
        spots.append({"kind": "select", "id": kind, "shape": "rect",
                      "x0": cx - 150, "y0": float(BOX_Y),
                      "x1": cx + 150, "y1": float(BOX_Y + BOX_H)})
    if state["open_list"]:  # 展开的候选列表盖在最上层，所以最后加
        col = KIND_COL[state["open_list"]]
        cx = (VIEW_X[col] + VIEW_X[col] + VIEW_W) / 2.0
        for index, dev in enumerate(options_for(state)):
            y0 = BOX_Y + BOX_H + index * 38
            spots.append({"kind": "option", "id": dev, "label": dev, "shape": "rect",
                          "x0": cx - 150, "y0": float(y0), "x1": cx + 150, "y1": float(y0 + 38)})
    # 两路下拉框之间的"交换"按钮（一键对调侧装/垂直绑定的设备）
    spots.append({"kind": "act", "id": "swap", "label": "交换", "shape": "rect",
                  "x0": WIDTH / 2 - 55, "y0": float(BOX_Y),
                  "x1": WIDTH / 2 + 55, "y1": float(BOX_Y + BOX_H)})
    return spots


def render(state: dict[str, Any], painter: Painter) -> np.ndarray:
    """画整张界面，返回 BGR 图像。"""
    from PIL import Image

    painter.reset()
    draw = painter.draw
    draw.rectangle([0, BAR_H, WIDTH, HEIGHT], fill=PANEL_BG)

    # ---- 两列：类别名 + 下拉框 + 画面
    for kind, label in KINDS:
        col = KIND_COL[kind]
        cx = (VIEW_X[col] + VIEW_X[col] + VIEW_W) / 2.0
        painter.text((cx, LABEL_Y), label, 26, INK)
        # 下拉框
        bx0, bx1 = cx - 150, cx + 150
        draw.rectangle([bx0, BOX_Y, bx1, BOX_Y + BOX_H], fill=BOX_BG, outline=INK, width=2)
        dev = state["pick"][kind]
        painter.text_left((bx0 + 14, BOX_Y + BOX_H / 2 + 1),
                          dev or "（未选择）", 20, INK if dev else (150, 150, 150))
        draw.polygon([(bx1 - 30, BOX_Y + 14), (bx1 - 14, BOX_Y + 14), (bx1 - 22, BOX_Y + 28)],
                     fill=INK)
        # 画面
        vx0, vy0, vx1, vy1 = view_box(col)
        frame = state["frames"][kind]
        draw.rectangle([vx0, vy0, vx1, vy1], fill=NO_SIGNAL)
        if frame is not None:
            shown = Image.fromarray(frame[:, :, ::-1]).resize((VIEW_W, VIEW_H))
            painter.image.paste(shown, (int(vx0), int(vy0)))
        else:
            painter.text((cx, (vy0 + vy1) / 2), "无画面", 26, (200, 200, 200))
        # 画面左上角角标：设备 · 分辨率
        stat = state["stats"][kind]
        info = "%s  %s" % (dev or "未选", stat)
        draw.rectangle([vx0, vy0, vx0 + 300, vy0 + 30], fill=(0, 0, 0))
        painter.text_left((vx0 + 8, vy0 + 16), info, 16, (255, 255, 255))

    # ---- 展开的候选列表
    if state["open_list"]:
        col = KIND_COL[state["open_list"]]
        cx = (VIEW_X[col] + VIEW_X[col] + VIEW_W) / 2.0
        others = [state["pick"][k] for k, _ in KINDS if k != state["open_list"]]
        for index, dev in enumerate(options_for(state)):
            y0 = BOX_Y + BOX_H + index * 38
            chosen = state["pick"][state["open_list"]] == dev
            taken = dev != NO_DEVICE and dev in others
            draw.rectangle([cx - 150, y0, cx + 150, y0 + 38],
                           fill=LIST_HL if chosen else LIST_BG, outline=INK, width=1)
            text = NO_DEVICE if dev == NO_DEVICE else dev + ("（已被占用）" if taken else "")
            painter.text_left((cx - 136, y0 + 20), text, 18,
                              (255, 255, 255) if chosen else (190, 60, 60) if taken else INK)

    # ---- 底部提示
    tip = state["tip"]
    painter.text_left((20, TIP_Y), tip, 18,
                      WARN if tip.startswith(("只找到", "该设备", "上次的")) else INK)

    # ---- 顶部状态栏
    draw.rectangle([0, 0, WIDTH, BAR_H], fill=GREY)
    draw.line([(0, BAR_H), (WIDTH, BAR_H)], fill=INK, width=1)
    painter.text_left((14, BAR_H / 2 + 1), "摄像头标号确认", 20, INK)
    ready = all(state["pick"][k] for k, _ in KINDS)
    painter.text_left((190, BAR_H / 2 + 1),
                      "可用设备 %d 个" % len(state["available"])
                      + ("　两路都选好了" if ready else ""),
                      17, OK_GREEN if ready else INK)
    for spot in state["spots"]:
        if spot["kind"] != "act":
            continue
        draw.rectangle([spot["x0"], spot["y0"], spot["x1"], spot["y1"]], fill=BTN_BG)
        painter.text(((spot["x0"] + spot["x1"]) / 2.0, (spot["y0"] + spot["y1"]) / 2.0 + 1),
                     str(spot["label"]), 18, (255, 255, 255))

    rgb = np.array(painter.image)
    return rgb[:, :, ::-1].copy()


def refresh_spots(state: dict[str, Any]) -> None:
    """几何变了（展开列表/扫描结果）就重建命中表。"""
    state["spots"] = build_hotspots(state)


def hit_test(state: dict[str, Any], x: int, y: int) -> dict[str, Any] | None:
    """命中哪个可点元素（倒着找，后加的优先）。"""
    for spot in reversed(state["spots"]):
        if spot["x0"] <= x <= spot["x1"] and spot["y0"] <= y <= spot["y1"]:
            return spot
    return None


def set_pick(state: dict[str, Any], kind: str, dev: str) -> None:
    """给某一类绑设备（会检查"同一设备不能被两路同时占用"）。"""
    other = "vertical" if kind == "side" else "side"
    if dev and state["pick"][other] == dev:
        state["tip"] = "该设备已被%s占用，换一个" % KIND_LABEL[other]
        state["dirty"] = True
        print("[选] 拒绝：%s 已被占用" % dev, flush=True)
        return
    if state["pick"][kind] == dev:
        state["open_list"] = ""
        state["dirty"] = True
        return
    # 释放旧设备，打开新设备
    old_cap = state["caps"].get(kind)
    if old_cap is not None:
        old_cap.release()
    state["caps"][kind] = None
    state["frames"][kind] = None
    state["pick"][kind] = dev
    state["stats"][kind] = ""
    if dev:
        cap = open_capture(dev)
        if cap is None:
            state["tip"] = "打不开 %s（被别的程序占用了？）" % dev
            state["pick"][kind] = ""
        else:
            state["caps"][kind] = cap
            state["tip"] = "已把 %s 设为%s" % (dev, KIND_LABEL[kind])
            print("[选] %s → %s" % (KIND_LABEL[kind], dev), flush=True)
    else:
        print("[选] %s → 解绑（不使用）" % KIND_LABEL[kind], flush=True)
    state["open_list"] = ""
    refresh_spots(state)
    state["dirty"] = True


def on_touch(event: int, x: int, y: int, flags: int, param: Any) -> None:
    """触摸回调：点下拉框展开候选、点候选项绑定设备、点按钮执行动作。"""
    state: dict[str, Any] = param if isinstance(param, dict) else {}
    if event != 1:  # cv2.EVENT_LBUTTONDOWN
        return
    spot = hit_test(state, x, y)
    if spot is None:
        state["open_list"] = ""      # 点空白处收起下拉
        state["dirty"] = True
        return
    kind = spot["kind"]
    if kind == "select":
        target = "" if state["open_list"] == spot["id"] else str(spot["id"])
        state["open_list"] = target
        refresh_spots(state)
        state["dirty"] = True
    elif kind == "option":
        dev = "" if spot["id"] == NO_DEVICE else str(spot["id"])
        set_pick(state, str(state["open_list"]), dev)
    else:
        state["action"] = str(spot["id"])
        state["dirty"] = True


def grab_frames(state: dict[str, Any]) -> None:
    """把两路相机各抓一帧（哪路没开就跳过），并更新分辨率角标。"""
    for kind, _label in KINDS:
        cap = state["caps"].get(kind)
        if cap is None:
            continue
        ok, frame = cap.read()
        if ok and frame is not None:
            state["frames"][kind] = frame
            state["stats"][kind] = "%dx%d" % (frame.shape[1], frame.shape[0])
            state["dirty"] = True


def do_rescan(state: dict[str, Any]) -> None:
    """重新枚举设备（插拔后用）；原来选中的设备如果没了就清掉。"""
    print("[扫描] 正在枚举 /dev/video* ...", flush=True)
    state["tip"] = "正在扫描设备 ..."
    state["dirty"] = True
    state["available"] = list_capture_devices()
    print("[扫描] 可用设备：%s" % (state["available"] or "（一个都没有）"), flush=True)
    for kind, _label in KINDS:
        dev = state["pick"][kind]
        if dev and dev not in state["available"]:
            set_pick(state, kind, "")
            state["pick"][kind] = ""
    refresh_spots(state)
    missing = 2 - len(state["available"])
    state["tip"] = ("只找到 %d 个相机（需要 2 个）—— 可以先标已有的，缺的会记成 null" % missing
                    if missing > 0 else
                    "扫描完成，点上面的框选择设备")
    state["dirty"] = True


def do_swap(state: dict[str, Any]) -> None:
    """把两路绑定的设备对调。

    先两路都解绑、再按新顺序绑 —— 否则直接对调会一路撞"该设备已被占用"。
    """
    side, vertical = state["pick"]["side"], state["pick"]["vertical"]
    if not side and not vertical:
        state["tip"] = "两路都还没选设备，没什么可交换的"
        state["dirty"] = True
        return
    set_pick(state, "side", "")
    set_pick(state, "vertical", "")
    if vertical:
        set_pick(state, "side", vertical)
    if side:
        set_pick(state, "vertical", side)
    state["tip"] = "已交换：侧装 %s / 垂直 %s" % (state["pick"]["side"] or "无",
                                                state["pick"]["vertical"] or "无")
    state["dirty"] = True
    print("[交换] 侧装=%s 垂直=%s" % (state["pick"]["side"] or "无",
                                    state["pick"]["vertical"] or "无"), flush=True)


def do_reuse(state: dict[str, Any], out_path: Path) -> None:
    """沿用上次配置：**只载入并显示，不退出**，让人看着画面核对完再点【确认并退出】。"""
    data = load_map(out_path)
    side, vertical = data.get("side"), data.get("vertical")
    if not side and not vertical:
        state["tip"] = "上次的配置不存在或为空，请手动确认"
        state["dirty"] = True
        return
    missing = [d for d in (side, vertical) if d and d not in state["available"]]
    if missing:
        state["tip"] = "上次的配置不可用（%s 不在了），请手动确认" % ", ".join(missing)
        state["dirty"] = True
        return
    for kind, dev in (("side", side), ("vertical", vertical)):
        if dev:
            set_pick(state, kind, dev)
    state["tip"] = "已载入上次配置（侧装 %s / 垂直 %s）—— 核对画面无误后点【确认并退出】" % (
        side or "无", vertical or "无")
    state["dirty"] = True
    print("[沿用] 已载入上次配置：side=%s vertical=%s（等着你核对画面，不自动退出）"
          % (side, vertical), flush=True)


def new_state() -> dict[str, Any]:
    """初始状态。"""
    return {
        "available": [],
        "pick": {"side": "", "vertical": ""},
        "caps": {"side": None, "vertical": None},
        "frames": {"side": None, "vertical": None},
        "stats": {"side": "", "vertical": ""},
        "open_list": "",
        "tip": "",
        "spots": [],
        "action": "",
        "dirty": True,
        "quit": False,
        "last_grab": 0.0,
    }


def dump_preview(state: dict[str, Any], painter: Painter, target: Path) -> int:
    """不开窗口导一张预览图（调布局用；有相机就抓真画面）。"""
    import cv2

    if state["available"]:
        for index, (kind, _label) in enumerate(KINDS):
            if index < len(state["available"]):
                set_pick(state, kind, state["available"][index])
        grab_frames(state)
    state["tip"] = ("看着画面确认左右各是哪个相机，核对无误后点【确认并退出】"
                    if state["available"] else "只找到 0 个相机（需要 2 个）")
    image = render(state, painter)
    target.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(target), image)
    print("已导出界面预览：%s（%dx%d）" % (target, WIDTH, HEIGHT))
    for kind, _label in KINDS:
        cap = state["caps"].get(kind)
        if cap is not None:
            cap.release()
    return 0


def main() -> int:
    """入口：--list / --dump / 触摸窗口。"""
    import cv2

    parser = argparse.ArgumentParser(description="摄像头标号确认（侧装 / 垂直）")
    parser.add_argument("--list", action="store_true", help="只扫描并打印能出图的设备")
    parser.add_argument("--dump", default="", help="不开窗口，导出界面预览 PNG")
    parser.add_argument("--out", default="", help="结果 JSON 路径（默认工程根 camera_map.json）")
    parser.add_argument("--windowed", action="store_true", help="窗口化显示（默认全屏）")
    args = parser.parse_args()

    if args.list:
        devices = list_capture_devices()
        print("能出图的设备：%s" % (devices or "（一个都没有）"))
        return 0 if devices else 1

    state = new_state()
    painter = Painter()
    out_path = Path(args.out) if args.out else default_out_path()
    do_rescan(state)

    if args.dump:
        return dump_preview(state, painter, Path(args.dump))

    if not ensure_display():
        return 1

    win = "camera_setup"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    if not args.windowed:
        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(win, on_touch, state)

    print("=" * 70)
    print("摄像头标号确认 —— 看着画面把左边选成侧装、右边选成垂直")
    print("  点下拉框选设备；【重新扫描】插拔后重枚举；【交换】一键对调左右两路")
    print("  【沿用上次】= 只把上次的配置载入并显示，核对画面后再点【确认并退出】")
    print("  按键：R 重新扫描　X 交换　S 确认并退出　Q/Esc 退出")
    print("  结果将写到：%s" % out_path)
    print("=" * 70, flush=True)

    code = 0
    try:
        while True:
            now = time.time()
            if now - state["last_grab"] >= GRAB_INTERVAL:
                grab_frames(state)
                state["last_grab"] = now
            if state["dirty"]:
                cv2.imshow(win, render(state, painter))
                state["dirty"] = False
            key = cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):
                print("退出（未保存）")
                break
            if key == ord("r"):
                do_rescan(state)
            elif key == ord("x"):
                do_swap(state)
            elif key == ord("s"):
                code = save_map(state, out_path)
                break
            action = state.pop("action", "")
            if action == "rescan":
                do_rescan(state)
            elif action == "swap":
                do_swap(state)
            elif action == "reuse":
                do_reuse(state, out_path)   # 只载入，不退出（自己核对画面后再点确认）
            elif action == "save":
                if not any(state["pick"][k] for k, _ in KINDS):
                    state["tip"] = "还没有选择任何相机，先点上面的框选一个"
                    state["dirty"] = True
                    continue
                code = save_map(state, out_path)
                break
    except KeyboardInterrupt:
        print("\nCtrl-C 退出")
    finally:
        for kind, _label in KINDS:
            cap = state["caps"].get(kind)
            if cap is not None:
                cap.release()
        cv2.destroyAllWindows()
        cv2.waitKey(1)
    return code


if __name__ == "__main__":
    sys.exit(main())
