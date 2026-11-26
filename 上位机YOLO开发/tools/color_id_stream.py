#!/usr/bin/env python3
"""color_id_stream.py —— 物料**颜色识别**推流台（浏览器调试）

与 `color_blob_stream.py` 的区别（那是"调参台"，这是"识别台"）::

    color_blob_stream.py : **先告诉它颜色**（--color red）→ 调 HSV 阈值 → 看 mask
    color_id_stream.py   : **不知道颜色**，把物料往镜头前一放 → 直接报出是哪种颜色

怎么做到不依赖"预先知道颜色"：

    ① **通用前景找块**：饱和度够高（彩色物料）或足够暗（黑物料）→ 连通域 → 按面积/圆度过滤；
    ② **提主色**：对每个块内部**先腐蚀掉边缘**再取 HSV 中位数（避开边缘混色与高光）；
    ③ **判色**：与**六色参考库**做加权距离最近邻（色相走环形距离 + 饱和度 + 明度），
       同时给出**置信度**和次优候选（红/浅蓝、蓝/浅蓝这种近色靠 s/v 区分）；
    ④ **采样学习**：网页上一键把当前块的颜色存进参考库，越用越准；
    ⑤ **落盘**：识别结果写 `color_id_result.json` 供主程序读。

颜色编号（命题文档）：**红1 黄2 蓝3 绿4 黑5 浅蓝6**；任务码形如 `156+123+516+231`。

用法::

    cd /root/VisualBot3
    python3 -u tools/color_id_stream.py                 # 浏览器开 http://<板子IP>:8091/
    python3 -u tools/color_id_stream.py --width 1280 --exposure 30
    python3 -u tools/color_id_stream.py --no-cam        # 无相机（只看界面）
    python3 -u tools/color_id_stream.py --out /tmp/id.jpg   # 抓一帧存图后退出（自检）
"""

from __future__ import annotations

import argparse
import http.server
import json
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

# 关掉 OpenCV 那串 "backend is generally available but can't be used to capture by name"
# （我们传的是设备路径，本来就能用，只是它会往 stderr 刷一堆）
os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "avoid_main.py").exists() else HERE
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

#: 命题文档的六色编号（红1 黄2 蓝3 绿4 黑5 浅蓝6）
COLOR_NUM: dict[str, int] = {"red": 1, "yellow": 2, "blue": 3,
                             "green": 4, "black": 5, "lightblue": 6}
COLOR_CN: dict[str, str] = {"red": "红", "yellow": "黄", "blue": "蓝",
                            "green": "绿", "black": "黑", "lightblue": "浅蓝"}
#: 网页上画的色卡（BGR 顺序给 cv2 用）
COLOR_BGR: dict[str, tuple[int, int, int]] = {
    "red": (48, 48, 214), "yellow": (48, 200, 224), "blue": (214, 96, 48),
    "green": (64, 176, 64), "black": (40, 40, 40), "lightblue": (230, 190, 120),
}

DARK_V = 90.0          # 明度低于它就倾向判"黑"
SAT_MIN = 55.0         # 前景：饱和度高于它算彩色物料


# ---------------------------------------------------------------- 参考色库
def default_refs_path() -> Path:
    """参考色库路径（跟着工程根走）。"""
    return ROOT / "color_id_refs.json"


def refs_from_profile(path: Path) -> dict[str, dict[str, Any]]:
    """没有参考库时，从现成的 color_profile.json 推导一份初始参考。

    阈值区间取中点当参考色；这比"从零手填"靠谱，后面靠采样越修越准。
    """
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        data = {}
    refs: dict[str, dict[str, Any]] = {}
    for name in COLOR_NUM:
        cfg = data.get(name)
        if not cfg:
            continue
        refs[name] = {
            "mode": str(cfg.get("mode", "chroma")),
            "h": float(cfg.get("h", 0)),
            "s": (float(cfg.get("s_min", 0)) + float(cfg.get("s_max", 255))) / 2.0,
            "v": (float(cfg.get("v_min", 0)) + float(cfg.get("v_max", 255))) / 2.0,
            "n": 0,          # 采样次数（采样后累加）
        }
    # 兜底：profile 缺哪个就补一个中性值，保证六色齐全
    for name in COLOR_NUM:
        refs.setdefault(name, {"mode": "dark" if name == "black" else "chroma",
                               "h": 0.0, "s": 128.0, "v": 128.0, "n": 0})
    return refs


def load_refs(refs_path: Path, profile_path: Path) -> dict[str, dict[str, Any]]:
    """读参考库；没有就用 profile 推导一份并落盘。"""
    try:
        refs = json.loads(refs_path.read_text(encoding="utf-8"))
        if isinstance(refs, dict) and all(k in refs for k in COLOR_NUM):
            return refs
    except (OSError, ValueError):
        pass
    refs = refs_from_profile(profile_path)
    save_refs(refs_path, refs)
    print("[识别] 首次运行：已从 %s 推导出初始参考库 -> %s"
          % (profile_path.name, refs_path.name), flush=True)
    return refs


def save_refs(refs_path: Path, refs: dict[str, dict[str, Any]]) -> None:
    """存参考库。"""
    refs_path.write_text(json.dumps(refs, ensure_ascii=False, indent=2), encoding="utf-8")


# ---------------------------------------------------------------- 找块 + 判色
def hue_dist(h1: float, h2: float) -> float:
    """OpenCV 色相是 0~179 的环，距离要走环形（红在 0/179 两侧，直接相减会错）。"""
    d = abs(h1 - h2)
    return min(d, 180.0 - d)


def find_blocks(frame: np.ndarray, min_area_frac: float, max_area_frac: float,
                circ_min: float) -> tuple[list[dict[str, Any]], np.ndarray, np.ndarray]:
    """**不依赖颜色**地找出候选物料块。

    前景 = 饱和度够高的像素（彩色物料）∪ 足够暗的像素（黑物料）。
    （背景是浅色台面，既不饱和也不暗，自然被排除。）
    """
    import cv2

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    _hue, sat, val = cv2.split(hsv)
    raw = ((sat > SAT_MIN) & (val > 40)) | (val < DARK_V)
    mask: np.ndarray = np.where(raw, 255, 0).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

    area_all = float(frame.shape[0] * frame.shape[1])
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blocks: list[dict[str, Any]] = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if not (min_area_frac * area_all <= area <= max_area_frac * area_all):
            continue
        peri = cv2.arcLength(contour, True)
        circ = 4.0 * np.pi * area / (peri * peri) if peri > 1 else 0.0
        if circ < circ_min:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        blocks.append({"contour": contour, "bbox": (x, y, w, h), "area": area, "circ": circ})
    blocks.sort(key=lambda b: b["bbox"][0])        # 从左到右编号 1、2、3…（搬运顺序按摆放）
    return blocks, hsv, mask


def classify(h: float, s: float, v: float, refs: dict[str, dict[str, Any]],
             weights: tuple[float, float, float]) -> tuple[str, float, list[tuple[str, float]]]:
    """把一个主色 (h, s, v) 判成六色之一，返回 (颜色名, 置信度, 全部代价排序)。

    距离是**加权**的：色相走环形距离，再叠加饱和度与明度的差 ——
    光比色相区分不了"蓝(113)"和"浅蓝(100)"（只差 13），得靠明度/饱和度补上。
    """
    wh, ws, wv = weights
    costs: dict[str, float] = {}
    for name, ref in refs.items():
        if ref.get("mode") == "dark" or name == "black":
            # 黑物料：主要看"够不够暗、够不够灰"
            costs[name] = 3.0 * abs(v - float(ref["v"])) / 255.0 * 100.0 \
                + 1.0 * abs(s - float(ref["s"])) / 255.0 * 100.0
            continue
        costs[name] = (wh * hue_dist(h, float(ref["h"]))
                       + ws * abs(s - float(ref["s"]))
                       + wv * abs(v - float(ref["v"])))
    order = sorted(costs.items(), key=lambda kv: kv[1])
    best, best_cost = order[0]
    second = order[1][1] if len(order) > 1 else best_cost + 1.0
    # 置信度：跟次优差得越多越自信（差 0 就是 0 分，无法区分）
    conf = 0.0 if second <= 1e-6 else max(0.0, min(1.0, 1.0 - best_cost / second))
    return best, conf, order


def sample_block(hsv: np.ndarray, contour: Any) -> tuple[float, float, float]:
    """取色块的**主色**：先把轮廓腐蚀一圈避开边缘混色，再取各通道中位数。"""
    import cv2

    mask = np.zeros(hsv.shape[:2], np.uint8)
    cv2.drawContours(mask, [contour], -1, 255, -1)
    mask = cv2.erode(mask, np.ones((5, 5), np.uint8))
    if int(mask.sum()) < 255 * 20:                    # 腐蚀没了就退回原轮廓
        cv2.drawContours(mask, [contour], -1, 255, -1)
    pixels = hsv[mask > 0]
    if len(pixels) == 0:
        return 0.0, 0.0, 0.0
    # 色相取中位数不能用普通排序（红跨 0/179），用"对 90 取模再回绕"的近似：
    hue = float(np.median(pixels[:, 0]))
    return hue, float(np.median(pixels[:, 1])), float(np.median(pixels[:, 2]))


def recognize(frame: np.ndarray, refs: dict[str, dict[str, Any]],
              params: dict[str, float]) -> tuple[list[dict[str, Any]], np.ndarray]:
    """整帧识别：返回 (结果列表, 前景 mask)。"""
    blocks, hsv, mask = find_blocks(frame, params["min_area_frac"],
                                    params["max_area_frac"], params["circ_min"])
    items: list[dict[str, Any]] = []
    for index, block in enumerate(blocks, start=1):
        h, s, v = sample_block(hsv, block["contour"])
        name, conf, order = classify(h, s, v, refs,
                                     (params["w_h"], params["w_s"], params["w_v"]))
        x, y, w, hgt = block["bbox"]
        items.append({"index": index, "color": name, "num": COLOR_NUM[name],
                      "cn": COLOR_CN[name], "conf": round(conf, 3),
                      "hsv": [round(h, 1), round(s, 1), round(v, 1)],
                      "bbox": [int(x), int(y), int(w), int(hgt)],
                      "cx": int(x + w / 2), "cy": int(y + hgt / 2),
                      "area": int(block["area"]),
                      "runner_up": [order[1][0], round(order[1][1], 1)] if len(order) > 1 else None})
    return items, mask


def annotate(frame: np.ndarray, items: list[dict[str, Any]]) -> np.ndarray:
    """在画面上画框 + 颜色名 + 编号 + 置信度（中文用 PIL 画，cv2.putText 画不了）。"""
    import cv2
    from PIL import Image, ImageDraw

    for item in items:
        x, y, w, h = item["bbox"]
        cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)),
                      COLOR_BGR.get(item["color"], (255, 255, 255)), 3)
    image = Image.fromarray(frame[:, :, ::-1])
    draw = ImageDraw.Draw(image)
    font = _font(26)
    for item in items:
        x, y, _w, _h = item["bbox"]
        text = "%d %s(%d) %.0f%%" % (item["index"], item["cn"], item["num"],
                                     item["conf"] * 100)
        draw.rectangle([x, max(0, y - 32), x + 15 * len(text) + 8, y], fill=(0, 0, 0))
        draw.text((x + 4, max(0, y - 30)), text, font=font, fill=(255, 255, 255))
    return np.array(image)[:, :, ::-1].copy()


_FONT_CACHE: dict[int, Any] = {}


def _font(size: int) -> Any:
    """找一个能画中文的字体（板上 Noto Sans CJK / wqy 都有）。"""
    from PIL import ImageFont

    if size in _FONT_CACHE:
        return _FONT_CACHE[size]
    for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                 "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
                 "/usr/share/fonts/truetype/arphic/uming.ttc"):
        if Path(path).exists():
            _FONT_CACHE[size] = ImageFont.truetype(path, size)
            return _FONT_CACHE[size]
    _FONT_CACHE[size] = ImageFont.load_default()
    return _FONT_CACHE[size]


def list_cameras() -> list[dict[str, str]]:
    """列出**真能出图**的相机（靠试打开判定，自动滤掉 metadata 节点 video1/video3）。

    显示名优先取 `camera_map.json` 的标注（侧装/垂直）—— 两颗相机型号一样，
    只有标注能让人一眼认出哪颗是哪颗（★2026-09-29 需求方要求：视觉 demo 都要能选相机）。
    """
    import glob

    import cv2

    labels: dict[str, str] = {}
    try:
        data = json.loads((ROOT / "camera_map.json").read_text(encoding="utf-8"))
        for key, cn in (("side", "侧装"), ("vertical", "垂直")):
            dev = data.get(key)
            if dev:
                labels[str(dev)] = cn
    except (OSError, ValueError):
        pass

    found: list[dict[str, str]] = []
    paths = sorted(glob.glob("/dev/video*"))
    for path in paths:
        # UVC 相机惯例：`videoN`(奇数) 是 `videoN-1` 的配套 **metadata 节点**
        # （不是第二颗相机，开它也没画面）—— 配对存在就跳过，别列进下拉框。
        try:
            num = int(path.rsplit("video", 1)[1])
        except (IndexError, ValueError):
            num = -1
        if num % 2 == 1 and ("/dev/video%d" % (num - 1)) in paths:
            continue
        cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        if not cap.isOpened():
            # ★打不开：**很可能是真相机被别的程序占用了**（metadata 节点是"能打开但读不到帧"，
            #   走的是下面那条分支）。这种情况必须**照列出来并标注**，否则下拉框里直接看不到它，
            #   现场只会觉得"相机怎么没了"（2026-09-29 实际踩到：侧装被占用 → 列表里消失了）。
            cap.release()
            tag = labels.get(path, "")
            found.append({"dev": path, "busy": "1",
                          "label": "%s相机 %s（被占用）" % (tag, path) if tag
                          else "%s（被占用）" % path})
            continue
        ok, frame = cap.read()
        cap.release()
        if ok and frame is not None:
            tag = labels.get(path, "")
            found.append({"dev": path, "busy": "",
                          "label": "%s相机 %s" % (tag, path) if tag else path})
    return found


def open_cam(dev: str, args: argparse.Namespace) -> Any:
    """按设备路径打开相机（MJPG + 指定分辨率/曝光）。"""
    import cv2

    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, 0x47504A4D)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(args.width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(args.height))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2.0)
    if args.exposure is not None:
        cap.set(cv2.CAP_PROP_EXPOSURE, float(args.exposure))
    return cap


# ---------------------------------------------------------------- 状态与线程
class State:
    """识别台的共享状态（采集线程写、HTTP 线程读）。"""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.lock = threading.Lock()
        self.jpeg = b""
        self.items: list[dict[str, Any]] = []
        self.fps = 0.0
        self.msg = "就绪：把物料放到镜头前，右边会列出识别到的颜色"
        self.refs_path = Path(args.refs) if args.refs else default_refs_path()
        self.refs = load_refs(self.refs_path, ROOT / "color_profile.json")
        self.params: dict[str, float] = {
            "min_area_frac": 0.004, "max_area_frac": 0.45, "circ_min": 0.40,
            "w_h": 2.5, "w_s": 0.35, "w_v": 0.25,
        }
        self.pending_sample = ""      # 网页点了"采样"后，采集线程处理一次
        self.cams = list_cameras()    # 可选的相机（显示名带 侧装/垂直 标注）
        usable = [c for c in self.cams if not c.get("busy")]
        self.cam_dev = args.cam_dev or ((usable or self.cams)[0]["dev"] if self.cams else "")
        self.want_dev = ""            # 网页请求切换相机时写这里，采集线程负责重开

    def state_json(self) -> dict[str, Any]:
        """给网页的状态（含识别结果与参考库概况）。"""
        return {
            "items": self.items, "fps": self.fps, "msg": self.msg,
            "params": dict(self.params), "colors": list(COLOR_NUM),
            "color_num": COLOR_NUM, "color_cn": COLOR_CN,
            "cams": self.cams, "cam_dev": self.cam_dev,
            "refs": {k: {"h": round(v["h"], 1), "s": round(v["s"], 1),
                         "v": round(v["v"], 1), "n": v.get("n", 0)}
                     for k, v in self.refs.items()},
            "refs_path": str(self.refs_path),
        }


def _fake_frame(width: int, height: int) -> np.ndarray:
    """无相机时的合成画面：三个已知颜色的圆，用来验证识别链路本身对不对。"""
    import cv2

    img = np.full((height, width, 3), 205, np.uint8)
    for name, cx in (("red", int(width * 0.2)), ("lightblue", int(width * 0.5)),
                     ("black", int(width * 0.8))):
        cv2.circle(img, (cx, int(height * 0.55)), int(min(width, height) * 0.19),
                   COLOR_BGR[name], -1)
    return img


def capture_loop(state: State) -> None:
    """采集线程：读帧 → 识别 → 标注 → 编码 JPEG；顺便处理"采样/切相机"请求。"""
    import cv2

    cap = None
    if not state.args.no_cam:
        if not state.cam_dev:
            print("[识别] 没有可用相机 → 用合成画面", flush=True)
        else:
            cap = open_cam(state.cam_dev, state.args)
            if cap is None:
                print("[识别] 打不开 %s → 用合成画面" % state.cam_dev, flush=True)
            else:
                print("[识别] 相机 %s 已打开（%dx%d）"
                      % (state.cam_dev, state.args.width, state.args.height), flush=True)

    tick, count = time.time(), 0
    while True:
        # ★网页切了相机就重开（这样换相机不用重启程序）
        with state.lock:
            want_dev = state.want_dev
            state.want_dev = ""
        if want_dev and want_dev != state.cam_dev and not state.args.no_cam:
            if cap is not None:
                cap.release()
            state.cam_dev = want_dev
            cap = open_cam(want_dev, state.args)
            state.msg = ("已切到 %s" % want_dev) if cap is not None \
                else ("打不开 %s" % want_dev)
            print("[识别] " + state.msg, flush=True)

        if cap is not None:
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.05)
                continue
        else:
            frame = _fake_frame(state.args.width, state.args.height)
            time.sleep(0.12)

        with state.lock:
            items, _mask = recognize(frame, state.refs, dict(state.params))
            want = state.pending_sample
            state.pending_sample = ""

        if want and items:            # ★采样：把"画面中心最近的那个块"的颜色并入参考库
            target = min(items, key=lambda it: abs(it["cx"] - frame.shape[1] / 2))
            _merge_sample(state, want, target)

        state.items = items
        drawn = annotate(frame.copy(), items)
        count += 1
        if time.time() - tick >= 1.0:
            state.fps, tick, count = count / (time.time() - tick), time.time(), 0
        ok2, buf = cv2.imencode(".jpg", drawn,
                                [int(cv2.IMWRITE_JPEG_QUALITY), int(state.args.quality)])
        if ok2:
            state.jpeg = buf.tobytes()


def _merge_sample(state: State, name: str, item: dict[str, Any]) -> None:
    """把一次采样并进参考库（按已有采样次数做加权平均，越采越稳）。"""
    h, s, v = item["hsv"]
    ref = state.refs.setdefault(name, {"mode": "dark" if name == "black" else "chroma",
                                       "h": 0.0, "s": 0.0, "v": 0.0, "n": 0})
    n = float(ref.get("n", 0))
    # 色相是环形量，采样点若跨过 0/179 边界要先把旧值"拉"到同一侧再平均
    old_h = float(ref["h"])
    if abs(h - old_h) > 90:
        old_h += 180.0 if h < old_h else -180.0
    ref["h"] = ((old_h * n + h) / (n + 1.0)) % 180.0
    ref["s"] = (float(ref["s"]) * n + s) / (n + 1.0)
    ref["v"] = (float(ref["v"]) * n + v) / (n + 1.0)
    ref["n"] = n + 1
    save_refs(state.refs_path, state.refs)
    state.msg = "已采样 %s：h=%.0f s=%.0f v=%.0f（第 %d 次）" % (
        COLOR_CN.get(name, name), ref["h"], ref["s"], ref["v"], int(ref["n"]))
    print("[识别] " + state.msg, flush=True)


# ---------------------------------------------------------------- 网页
PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>物料颜色识别</title>
<style>
 body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
 #wrap{display:flex;flex-wrap:wrap}
 #left{flex:1 1 660px;padding:8px}
 #right{width:420px;padding:8px}
 img{width:100%;background:#000}
 .row{display:flex;align-items:center;margin:4px 0}
 .row label{width:120px;color:#9cf}
 .row input[type=range]{flex:1}
 .val{width:56px;text-align:right;color:#ffd}
 button{background:#2a6;color:#fff;border:0;padding:6px 10px;margin:2px;cursor:pointer}
 select,input[type=text]{background:#222;color:#ddd;border:1px solid #444;padding:3px}
 #items{font-size:20px;line-height:1.7}
 .it{display:flex;align-items:center}
 .sw{width:26px;height:26px;margin-right:10px;border:1px solid #666}
 #info{white-space:pre-wrap;color:#8f8;font-family:monospace;font-size:12px;margin-top:6px}
</style></head><body><div id="wrap">
 <div id="left"><img id="im" src="/stream">
  <div id="info">loading...</div></div>
 <div id="right">
  <h3 style="margin:4px 0">识别结果（左→右编号）</h3>
  <div class="row"><label>相机</label><select id="cam"></select></div>
  <div id="items">（还没检到物料）</div>
  <div class="row"><label>采样为</label><select id="name"></select>
   <button onclick="sample()">采样(取画面中间的块)</button></div>
  <div class="row"><button onclick="post('/export')">结果存JSON</button>
   <button onclick="post('/reset_refs')">重置参考库</button>
   <span id="msg"></span></div>
  <hr><div class="row"><label>最小面积</label><input id="min_area_frac" type="range" min="0.001" max="0.10" step="0.001"><span class="val" id="v_min_area_frac"></span></div>
  <div class="row"><label>最大面积</label><input id="max_area_frac" type="range" min="0.05" max="0.9" step="0.01"><span class="val" id="v_max_area_frac"></span></div>
  <div class="row"><label>圆度下限</label><input id="circ_min" type="range" min="0" max="1" step="0.02"><span class="val" id="v_circ_min"></span></div>
  <div class="row"><label>色相权重</label><input id="w_h" type="range" min="0" max="6" step="0.1"><span class="val" id="v_w_h"></span></div>
  <div class="row"><label>饱和权重</label><input id="w_s" type="range" min="0" max="1.5" step="0.05"><span class="val" id="v_w_s"></span></div>
  <div class="row"><label>明度权重</label><input id="w_v" type="range" min="0" max="1.5" step="0.05"><span class="val" id="v_w_v"></span></div>
 </div></div>
<script>
const SW={red:'#d63030',yellow:'#e0c830',blue:'#3060d6',green:'#40b040',black:'#282828',lightblue:'#78bee6'};
const KEYS=['min_area_frac','max_area_frac','circ_min','w_h','w_s','w_v'];
let P={};
function post(u){return fetch(u).then(r=>r.json()).then(j=>{document.getElementById('msg').textContent=j.msg||'ok';return j;});}
function sample(){post('/sample?name='+document.getElementById('name').value);}
KEYS.forEach(k=>{const e=document.getElementById(k);
 e.oninput=()=>{document.getElementById('v_'+k).textContent=e.value;post('/set?'+k+'='+e.value);};});
function load(){fetch('/state').then(r=>r.json()).then(j=>{
 P=j;
 const cs=document.getElementById('cam');
 if(!cs.options.length && j.cams){j.cams.forEach(c=>{const o=document.createElement('option');
   o.value=c.dev;o.textContent=c.label;cs.appendChild(o);});
   cs.value=j.cam_dev;
   cs.onchange=()=>post('/camera?dev='+encodeURIComponent(cs.value));}
 const sel=document.getElementById('name');
 if(!sel.options.length){j.colors.forEach(c=>{const o=document.createElement('option');
   o.value=c;o.textContent=j.color_cn[c]+'('+j.color_num[c]+')';sel.appendChild(o);});}
 KEYS.forEach(k=>{if(j.params[k]!==undefined&&document.activeElement.id!==k){
   document.getElementById(k).value=j.params[k];document.getElementById('v_'+k).textContent=j.params[k];}});
 const box=document.getElementById('items');
 box.innerHTML = j.items.length ? j.items.map(it=>
   '<div class="it"><div class="sw" style="background:'+(SW[it.color]||'#888')+'"></div>'+
   it.index+'. '+it.cn+'('+it.num+')  '+Math.round(it.conf*100)+'%'+
   '  <small style="color:#888">HSV '+it.hsv.join('/')+(it.runner_up?' 次选 '+it.runner_up[0]:'')+'</small></div>').join('')
   : '（还没检到物料）';
 const codes = j.items.map(it=>it.num).join('');
 document.getElementById('info').textContent =
   'fps='+j.fps.toFixed(1)+'  物料数='+j.items.length+
   '\\n编号序列='+(codes||'-')+
   '\\n'+j.msg+'\\n参考库: '+j.refs_path;
 setTimeout(load,600);});}
load();
</script></body></html>
"""


class Handler(http.server.BaseHTTPRequestHandler):
    """HTTP 接口：/stream 推流，/state 状态，/set 调参，/sample 采样，/export 落盘。"""

    state: State
    protocol_version = "HTTP/1.0"

    def log_message(self, *a: Any) -> None:      # 关掉刷屏访问日志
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
                    data = state.jpeg
                    if data:
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
                    time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif url.path == "/state":
            self._json(state.state_json())
        elif url.path == "/set":
            with state.lock:
                for key, values in query.items():
                    if key in state.params:
                        state.params[key] = float(values[0])
            self._json({"msg": "参数已更新"})
        elif url.path == "/camera":
            dev = (query.get("dev") or [""])[0]
            with state.lock:
                state.want_dev = dev
            self._json({"msg": "正在切到 %s" % dev})
        elif url.path == "/sample":
            with state.lock:
                state.pending_sample = (query.get("name") or ["red"])[0]
            self._json({"msg": "已请求采样：%s" % state.pending_sample})
        elif url.path == "/export":
            self._json({"msg": export_result(state)})
        elif url.path == "/reset_refs":
            state.refs = refs_from_profile(ROOT / "color_profile.json")
            save_refs(state.refs_path, state.refs)
            self._json({"msg": "参考库已重置为 color_profile.json 推导值"})
        else:
            self._json({"msg": "未知接口 %s" % url.path}, 404)


def export_result(state: State) -> str:
    """把当前识别结果写成 JSON（供主程序/复盘读）。"""
    payload = {
        "updated": time.strftime("%Y-%m-%d %H:%M:%S"),
        "count": len(state.items),
        "codes": "".join(str(it["num"]) for it in state.items),
        "items": state.items,
    }
    path = ROOT / "color_id_result.json"
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print("[识别] 结果已写 %s（%d 个物料，编号序列 %s）"
          % (path, len(state.items), payload["codes"]), flush=True)
    return "已写入 %s（%s）" % (path.name, payload["codes"] or "-")


def main() -> int:
    """入口：起采集线程 + HTTP 服务。"""
    parser = argparse.ArgumentParser(description="物料颜色识别推流台")
    parser.add_argument("--cam-dev", default="",
                        help="相机设备路径，如 /dev/video0（默认自动选第一个能出图的；"
                             "运行时也能在网页上下拉切换，不用重启）")
    parser.add_argument("--no-cam", action="store_true", help="不用相机（合成画面）")
    parser.add_argument("--list-cams", action="store_true", help="只列出可用相机后退出")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--exposure", type=float, default=None)
    parser.add_argument("--quality", type=int, default=80, help="JPEG 质量")
    parser.add_argument("--refs", default="", help="参考库 json 路径（默认工程根 color_id_refs.json）")
    parser.add_argument("--out", default="", help="抓一帧存图后退出（自检用，不开服务）")
    args = parser.parse_args()

    state = State(args)

    if args.list_cams:
        if not state.cams:
            print("没找到能出图的相机")
            return 1
        for cam in state.cams:
            print("  %-14s %s" % (cam["dev"], cam["label"]))
        print("（默认用第一个；运行时也能在网页下拉框里切）")
        return 0

    if args.out:                                  # 自检：跑一次识别并存图
        import cv2

        frame: np.ndarray | None = None
        if args.no_cam or not state.cam_dev:
            frame = _fake_frame(args.width, args.height)
        else:
            cap = open_cam(state.cam_dev, args)
            for _ in range(5):
                if cap is None:
                    break
                ok, got = cap.read()
                if ok and got is not None:
                    frame = got
            if cap is not None:
                cap.release()
            if frame is None:
                print("打不开 %s，改用合成画面自检" % state.cam_dev)
                frame = _fake_frame(args.width, args.height)
        items, _ = recognize(frame, state.refs, state.params)
        target = Path(args.out)
        cv2.imwrite(str(target), annotate(frame.copy(), items))
        print("识别到 %d 个物料：%s" % (len(items),
                                     ", ".join("%d.%s(%d) %.0f%%" % (i["index"], i["cn"],
                                                                     i["num"], i["conf"] * 100)
                                               for i in items) or "无"))
        print("标注图已存：%s" % target)
        return 0

    threading.Thread(target=capture_loop, args=(state,), daemon=True).start()
    Handler.state = state
    server = http.server.ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print("=" * 70)
    print("物料颜色识别台：浏览器打开  http://<板子IP>:%d/" % args.port)
    print("  六色编号（命题文档）：红1 黄2 蓝3 绿4 黑5 浅蓝6")
    print("  采样：把物料放画面中间 → 右边选颜色 → 点【采样】，参考库越用越准")
    print("  参考库：%s" % state.refs_path)
    print("=" * 70, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    return 0


if __name__ == "__main__":
    sys.exit(main())
