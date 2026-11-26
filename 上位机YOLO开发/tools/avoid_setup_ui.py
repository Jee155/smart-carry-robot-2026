#!/usr/bin/env python3
"""avoid_setup_ui.py — 避障赛**赛前设置台 + 路径规划**（触摸 UI）

地图模型（"田"字场地，9 个路口 / 12 条直道）::

        (0,0)──①──(1,0)──②──(2,0)        田字格 9 个路口：
          │          │          │           · 4 个 L 形拐角（四角）
          ⑦          ⑨          ⑪           · 4 个 T 字路口（边中点）
          │          │          │           · 1 个十字路口（正中心）
        (0,1)──③──(1,1)──④──(2,1)
          │          │          │          障碍物 15 个位置：
          ⑧          ⑩          ⑫           · 1-12：直道中间（各自堵掉那条直道）
          │          │          │           · 13：十字路口中心（堵掉中心节点）
        (0,2)──⑤──(1,2)──⑥──(2,2)           · 14/15：左上 / 左下拐角（堵掉那个节点）

功能区（贴在田字格外侧）：
    原料区 = 上中 (1,0)　粗加工区 = 下中 (1,2)　暂存区 = 左中 (0,1)　二维码板 = 右中 (2,1)
    启停区 1 = 右上 (2,0)　启停区 2 = 右下 (2,2)（方块中心就在黑线交点上）

任务流程（国赛，见 ``mission_sequence``）：:

    启停区 → 二维码板(读码) → 原料区(抓第一批) → 粗加工区(放) → 暂存区(转存)
           → 原料区(抓第二批) → 粗加工区(放) → 暂存区(码垛) → 回启停区

用法::

    # ① 触摸窗口（默认全屏；HDMI 屏上跑）
    export DISPLAY=:0 XAUTHORITY=/var/run/lightdm/root/:0
    python3 avoid_setup_ui.py

    # ② 不开窗口，导出 UI 预览图（调布局用这个，不占屏）
    python3 avoid_setup_ui.py --dump /tmp/avoid_ui.png
    python3 avoid_setup_ui.py --dump /tmp/avoid_ui.png --demo           # 带示例选择 + 规划结果
    python3 avoid_setup_ui.py --dump /tmp/x.png --zone 2 --obs 1,4,9    # 指定输入试规划

    # ③ 指定结果 JSON（默认 <工程目录>/avoid_setup.json）
    python3 avoid_setup_ui.py --out /root/VisualBot3/avoid_setup.json

结果 JSON::

    {"start_zone": 1, "obstacles": [1, 4, 13], "planned": true,
     "route_nodes": [2, 5, 4, 1, ...], "route_edges": [[2, 5], ...], "updated": "..."}

按键：`C` 清空　`S` 保存并退出　`Q`/`Esc` 退出（触摸屏上直接用按钮）
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from collections import deque
from datetime import datetime
from itertools import pairwise
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# ---------------------------------------------------------------- 画布与配色
WIDTH, HEIGHT = 1024, 600
BG = (255, 255, 255)           # 整体白底
INK = (0, 0, 0)                # 线 / 文字
GREY = (236, 236, 236)         # 状态栏底
STOP_IDLE = (26, 82, 214)      # 启停区未选：蓝
STOP_DONE = (32, 176, 80)      # 启停区已选：绿
OBS_IDLE = (18, 18, 18)        # 障碍物未选：黑
OBS_DONE = (216, 32, 32)       # 障碍物已选：红
PATH_COLOR = (0, 170, 160)     # 规划出来的路线：青绿（比纯绿偏蓝一点）
STATION_BG = (232, 128, 16)    # "第几站"圆标：橙
ERR_RED = (208, 16, 16)        # 提示红
PANEL_BG = (247, 247, 247)     # 左侧按钮区底
BTN_BG = (70, 70, 70)
LINE_W = 3
PATH_W = 7                     # 绿色路线比黑线粗，一眼能看出来

#: 田字格三列 / 三行的像素坐标（正方形，间距 212）。
#: 地图整体右移，左边腾出 PANEL_W 给按钮；启停区方块中心在右上/右下格点上，
#: 所以网格上下都要让出半个方块（上方不顶状态栏、下方不压"粗加工区"）。
GRID_X = (400, 612, 824)
GRID_Y = (100, 312, 524)

PANEL_W = 200                  # 左侧按钮区宽度
OBS_R = 28                     # 障碍物圆半径（直径 56，手指/戴手套都好点）
STOP_BOX = 92                  # 启停区正方形边长
BAR_H = 44                     # 顶部状态栏高度（右侧放触摸按钮）
BTN_H = 32                     # 状态栏按钮高度
BTN_GAP = 8

#: 状态栏右侧的触摸按钮（动作, 标签, 宽）
BAR_BUTTONS: tuple[tuple[str, str, int], ...] = (
    ("clear", "清空", 96),
    ("save", "保存退出", 124),
    ("quit", "退出", 96),
)
#: 左侧竖排按钮（动作, 标签, 高, 距顶部）
PANEL_BUTTONS: tuple[tuple[str, str, int], ...] = (
    ("plan", "开始路径规划", 104),
    ("unplan", "清除路径", 64),
    ("run", "一键跑图", 88),
)
PANEL_TOP = 150

#: 中文字体候选（板上实测都有；cv2.putText 画不了中文）
FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/truetype/arphic/uming.ttc",
    "C:/Windows/Fonts/msyh.ttc",
    "C:/Windows/Fonts/simhei.ttf",
)

# ---------------------------------------------------------------- 地图拓扑
#: 12 条直道：障碍物编号 → (说明, 端点1, 端点2)，端点是 (列, 行)
EDGES: tuple[tuple[int, str, tuple[int, int], tuple[int, int]], ...] = (
    (1, "上横道·左段", (0, 0), (1, 0)),
    (2, "上横道·右段", (1, 0), (2, 0)),
    (3, "中横道·左段", (0, 1), (1, 1)),
    (4, "中横道·右段", (1, 1), (2, 1)),
    (5, "下横道·左段", (0, 2), (1, 2)),
    (6, "下横道·右段", (1, 2), (2, 2)),
    (7, "左竖道·上段", (0, 0), (0, 1)),
    (8, "左竖道·下段", (0, 1), (0, 2)),
    (9, "中竖道·上段", (1, 0), (1, 1)),
    (10, "中竖道·下段", (1, 1), (1, 2)),
    (11, "右竖道·上段", (2, 0), (2, 1)),
    (12, "右竖道·下段", (2, 1), (2, 2)),
)
#: 13 = 十字路口中心，14/15 = 左上 / 左下拐角（这三个是"堵节点"）
NODES: tuple[tuple[int, str, tuple[int, int]], ...] = (
    (13, "十字路口中心", (1, 1)),
    (14, "左上拐角", (0, 0)),
    (15, "左下拐角", (0, 2)),
)
#: 堵节点的障碍物编号 → 节点索引
NODE_BLOCKERS: dict[int, int] = {13: 4, 14: 0, 15: 6}
#: 功能区 → 节点索引（索引 = 行 * 3 + 列）
ZONE_NODES: dict[str, int] = {"qr": 5, "material": 1, "rough": 7, "temp": 3}
ZONE_NAMES: dict[str, str] = {
    "qr": "二维码板", "material": "原料区", "rough": "粗加工区", "temp": "暂存区",
}
#: 启停区 → 节点索引：1 = 右上 (2,0)，2 = 右下 (2,2)
START_NODES: dict[int, int] = {1: 2, 2: 8}
START_LABELS: dict[int, str] = {1: "启停区1（右上）", 2: "启停区2（右下）"}


def node_index(col: int, row: int) -> int:
    """(列, 行) → 节点索引 0..8。"""
    return row * 3 + col


def node_xy(node: int) -> tuple[float, float]:
    """节点索引 → 网格像素坐标。"""
    return float(GRID_X[node % 3]), float(GRID_Y[node // 3])


def edge_nodes(number: int) -> tuple[int, int]:
    """障碍物编号 1-12 → 它堵住的那条直道的两个端点节点。"""
    for num, _label, start, end in EDGES:
        if num == number:
            return node_index(*start), node_index(*end)
    raise ValueError("不是直道编号：%s" % number)


def build_graph(obstacles: set[int]) -> dict[int, set[int]]:
    """把障碍物集合翻译成"可走图"：返回 {节点: 可直达的邻居集合}。

    直道障碍（1-12）删掉那条边；路口障碍（13/14/15）删掉那个节点。
    """
    blocked: set[tuple[int, int]] = set()
    for number in obstacles:
        if 1 <= number <= 12:
            a, b = edge_nodes(number)
            blocked.add((a, b))
            blocked.add((b, a))
    dead = {NODE_BLOCKERS[n] for n in obstacles if n in NODE_BLOCKERS}

    graph: dict[int, set[int]] = {node: set() for node in range(9)}
    for number in range(1, 13):
        a, b = edge_nodes(number)
        if a in dead or b in dead or (a, b) in blocked:
            continue
        graph[a].add(b)
        graph[b].add(a)
    return graph


def shortest_path(graph: dict[int, set[int]], src: int, dst: int) -> list[int] | None:
    """BFS 最短路（每条边等长），返回含两端的节点序列；不通返回 None。"""
    if src == dst:
        return [src]
    if not graph.get(src) or not graph.get(dst):
        return None
    prev: dict[int, int] = {src: src}
    queue: deque[int] = deque([src])
    while queue:
        node = queue.popleft()
        for nxt in sorted(graph.get(node, ())):
            if nxt in prev:
                continue
            prev[nxt] = node
            if nxt == dst:
                path = [dst]
                while path[-1] != src:
                    path.append(prev[path[-1]])
                return list(reversed(path))
            queue.append(nxt)
    return None


def mission_sequence(start_node: int) -> list[int]:
    """国赛流程要依次经过的节点（含起点终点）。

    读码 → 原料区(第一批) → 粗加工区 → 暂存区 → 原料区(第二批) → 粗加工区 → 暂存区 → 回启停区。
    （"从粗加工区装车送去暂存区"这一步不需要额外节点：车本来就在粗加工区。）
    """
    return [
        start_node,
        ZONE_NODES["qr"],
        ZONE_NODES["material"],
        ZONE_NODES["rough"],
        ZONE_NODES["temp"],
        ZONE_NODES["material"],
        ZONE_NODES["rough"],
        ZONE_NODES["temp"],
        start_node,
    ]


def station_marks(start_zone: int) -> dict[int, list[int]]:
    """每个节点是"第几站"（不含起点）。

    例：原料区在任务里要被访问两次 → ``{1: [2, 5]}``，界面上显示成 ``2·5``。
    """
    if start_zone not in START_NODES:
        return {}
    marks: dict[int, list[int]] = {}
    for index, node in enumerate(mission_sequence(START_NODES[start_zone])[1:], start=1):
        marks.setdefault(node, []).append(index)
    return marks


def plan_route(obstacles: set[int], start_zone: int,
               max_legs: int = 0) -> tuple[list[int], list[tuple[int, int]], str]:
    """按任务顺序分段求最短路并拼起来。

    ``max_legs > 0`` 时**只规划前 N 段**（"一键跑图"里"跑几段"用）。

    返回 ``(节点序列, 去重后的边序列, 错误信息)``；出错时前两项为空。
    """
    if start_zone not in START_NODES:
        return [], [], "请先选择启停区"
    if not obstacles:
        return [], [], "请至少选择一个障碍物"
    graph = build_graph(obstacles)
    sequence = mission_sequence(START_NODES[start_zone])
    if max_legs > 0:
        sequence = sequence[:max_legs + 1]      # 含起点，所以是 +1
    nodes: list[int] = []
    edges: list[tuple[int, int]] = []
    qr_node = ZONE_NODES["qr"]
    for src, dst in pairwise(sequence):
        leg_graph = graph
        # ★★2026-11-19 保分改造：原来这里有一段"**禁止从正北(节点2)进入二维码板**"的硬断
        #   （leg_graph[2].discard(qr_node) / leg_graph[qr_node].discard(2)）。
        #   理由是：从北进 → 车头朝南 → 侧装相机朝北 → 得把 base 转 180° 才对得正码
        #   → 走线会被扯断（2026-09-29 需求方红线）。
        #   现在 base **全程锁死不动**，扫码改成**整车原地自旋**（见 avoid_runner.qr_base_turn），
        #   车头朝南就自旋 135° 过去，完全没有扯线风险
        #   ⇒ 这个限制**取消**，直接从正北走直线（省 2 段 ≈170cm + 2 次转向）。
        leg = shortest_path(leg_graph, src, dst)
        if leg is None:
            return [], [], "障碍物位置有误，无法规划路径"
        nodes.extend(leg if not nodes else leg[1:])
        for a, b in pairwise(leg):
            edge = (a, b) if a < b else (b, a)
            if edge not in edges:
                edges.append(edge)
    return nodes, edges, ""


# ---------------------------------------------------------------- 绘制
def find_font() -> str:
    """挑一个系统中文字体（找不到就报错，别静默画成豆腐块）。"""
    for path in FONT_CANDIDATES:
        if Path(path).exists():
            return path
    raise SystemExit("找不到中文字体，候选：%s" % ", ".join(FONT_CANDIDATES))


class Painter:
    """PIL 绘制封装（字体带缓存；整张 UI 用 PIL 画，中文/圆/方/线都省事）。"""

    def __init__(self) -> None:
        self.font_path = find_font()
        self._cache: dict[int, ImageFont.FreeTypeFont] = {}
        self.image = Image.new("RGB", (WIDTH, HEIGHT), BG)
        self.draw = ImageDraw.Draw(self.image)

    def reset(self) -> None:
        """重开一张干净画布。"""
        self.image = Image.new("RGB", (WIDTH, HEIGHT), BG)
        self.draw = ImageDraw.Draw(self.image)

    def font(self, size: int) -> ImageFont.FreeTypeFont:
        """按字号取字体（缓存）。"""
        if size not in self._cache:
            self._cache[size] = ImageFont.truetype(self.font_path, size)
        return self._cache[size]

    def text(self, xy: tuple[float, float], text: str, size: int,
             fill: tuple[int, int, int]) -> None:
        """居中画一段文字。"""
        self.draw.text(xy, text, font=self.font(size), fill=fill, anchor="mm")

    def text_left(self, xy: tuple[float, float], text: str, size: int,
                  fill: tuple[int, int, int]) -> None:
        """左对齐（垂直居中）画一段文字。"""
        self.draw.text(xy, text, font=self.font(size), fill=fill, anchor="lm")

    def text_v(self, x: float, y_center: float, text: str, size: int,
               fill: tuple[int, int, int]) -> None:
        """竖排文字（一字一行，整体以 y_center 居中）——左右两侧的区域名。"""
        step = size + 6
        start = y_center - (len(text) - 1) * step / 2.0
        for index, char in enumerate(text):
            self.text((x, start + index * step), char, size, fill)


def build_hotspots() -> list[dict[str, Any]]:
    """算出所有可点元素的几何（圆 / 方 / 条），供绘制和命中共用。"""
    spots: list[dict[str, Any]] = []
    for number, _label, start, end in EDGES:
        spots.append({"kind": "obs", "id": number, "shape": "circle",
                      "cx": (GRID_X[start[0]] + GRID_X[end[0]]) / 2.0,
                      "cy": (GRID_Y[start[1]] + GRID_Y[end[1]]) / 2.0, "r": OBS_R})
    for number, _label, node in NODES:
        spots.append({"kind": "obs", "id": number, "shape": "circle",
                      "cx": float(GRID_X[node[0]]), "cy": float(GRID_Y[node[1]]), "r": OBS_R})
    # 启停区：正方形中心就在右上 / 右下两个格点（黑线交汇处）
    for zone, node in ((1, (2, 0)), (2, (2, 2))):
        spots.append({"kind": "stop", "id": zone, "shape": "square",
                      "cx": float(GRID_X[node[0]]), "cy": float(GRID_Y[node[1]]),
                      "size": STOP_BOX})
    # 状态栏右侧三个按钮（从右往左排）
    right = float(WIDTH - 8)
    for key, label, width in reversed(BAR_BUTTONS):
        right -= width
        spots.append({"kind": "act", "id": key, "label": label, "shape": "rect",
                      "x0": right, "y0": 6.0, "x1": right + width, "y1": 6.0 + BTN_H})
        right -= BTN_GAP
    # 左侧竖排按钮
    top = float(PANEL_TOP)
    for key, label, height in PANEL_BUTTONS:
        spots.append({"kind": "act", "id": key, "label": label, "shape": "rect",
                      "x0": 20.0, "y0": top, "x1": float(PANEL_W - 20), "y1": top + height,
                      "wide": True})
        top += height + 20
    return spots


def render(state: dict[str, Any], painter: Painter) -> np.ndarray:
    """画整张 UI，返回 BGR 图像（cv2 用）。"""
    painter.reset()
    draw = painter.draw

    # ---- 左侧按钮区底
    draw.rectangle([0, BAR_H, PANEL_W, HEIGHT], fill=PANEL_BG)
    draw.line([(PANEL_W, BAR_H), (PANEL_W, HEIGHT)], fill=INK, width=1)

    # ---- 田字格：3 横 3 竖（各区与点位的黑色连线）
    for x in GRID_X:
        draw.line([(x, GRID_Y[0]), (x, GRID_Y[-1])], fill=INK, width=LINE_W)
    for y in GRID_Y:
        draw.line([(GRID_X[0], y), (GRID_X[-1], y)], fill=INK, width=LINE_W)

    # ---- 规划出来的路线：盖在黑线上，画青绿
    for a, b in state["path_edges"]:
        draw.line([node_xy(a), node_xy(b)], fill=PATH_COLOR, width=PATH_W)

    # ---- 四个区名：上下横排、左右竖排
    painter.text((612, 72), ZONE_NAMES["material"], 26, INK)
    painter.text((612, 584), ZONE_NAMES["rough"], 26, INK)
    painter.text_v(300, 312, ZONE_NAMES["temp"], 26, INK)
    painter.text_v(940, 312, ZONE_NAMES["qr"], 26, INK)

    # ---- 可点元素
    for spot in state["spots"]:
        kind = spot["kind"]
        if kind == "obs":
            fill = OBS_DONE if spot["id"] in state["obstacles"] else OBS_IDLE
            cx, cy, r = spot["cx"], spot["cy"], spot["r"]
            draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=fill)
            painter.text((cx, cy + 1), str(spot["id"]), 24, (255, 255, 255))
        elif kind == "stop":
            fill = STOP_DONE if state["start_zone"] == spot["id"] else STOP_IDLE
            half = spot["size"] / 2.0
            cx, cy = spot["cx"], spot["cy"]
            draw.rectangle([cx - half, cy - half, cx + half, cy + half], fill=fill)
            painter.text((cx, cy + 1), "启停区%d" % spot["id"], 19, (255, 255, 255))
        else:
            painter_text_on_button(painter, spot)

    # ---- "第几站"：在功能区路口上打橙色圆标（规划成功才显示）
    if state["path_edges"]:
        start_nodes = set(START_NODES.values())
        for node, stops in station_marks(state["start_zone"]).items():
            if node in start_nodes:      # 启停区方块上不叠，免得跟"启停区1"打架
                continue
            cx, cy = node_xy(node)
            draw.ellipse([cx - 20, cy - 20, cx + 20, cy + 20], fill=STATION_BG)
            painter.text((cx, cy + 1), "·".join(str(s) for s in stops), 16, (255, 255, 255))

    # ---- 顶部状态栏（最后画，压住一切）
    draw.rectangle([0, 0, WIDTH, BAR_H], fill=GREY)
    draw.line([(0, BAR_H), (WIDTH, BAR_H)], fill=INK, width=1)
    zone = state["start_zone"]
    picks = sorted(state["obstacles"])
    shown = ", ".join(str(n) for n in picks[:10]) + ("…" if len(picks) > 10 else "")
    painter.text_left((14, BAR_H / 2 + 1), "启停区：%s" % (zone if zone else "未选"), 17, INK)
    painter.text_left((190, BAR_H / 2 + 1),
                      "障碍物 %d 个%s" % (len(picks), ("：" + shown) if picks else ""), 17, INK)
    if state["path_edges"]:
        painter.text_left((470, BAR_H / 2 + 1),
                          "路线已规划：经过 %d 条直道" % len(state["path_edges"]), 17,
                          PATH_COLOR)
    elif state["notice"]:
        painter.text_left((470, BAR_H / 2 + 1), state["notice"], 17, ERR_RED)
    for spot in state["spots"]:
        if spot["kind"] == "act" and not spot.get("wide"):
            painter_text_on_button(painter, spot)

    # ---- 出错提示（红底白字，1 秒后由主循环清掉）
    if state["error"]:
        box_w, box_h = 520, 56
        x0 = (PANEL_W + WIDTH) / 2.0 - box_w / 2.0
        y0 = 208.0  # 往上挪一点，别压住中间那条横道
        draw.rectangle([x0, y0, x0 + box_w, y0 + box_h], fill=ERR_RED)
        painter.text((x0 + box_w / 2.0, y0 + box_h / 2.0 + 1), state["error"], 24,
                     (255, 255, 255))

    rgb = np.array(painter.image)
    return rgb[:, :, ::-1].copy()  # RGB → BGR


def painter_text_on_button(painter: Painter, spot: dict[str, Any]) -> None:
    """把按钮底和文字画出来（左侧大按钮字大一点）。"""
    painter.draw.rectangle([spot["x0"], spot["y0"], spot["x1"], spot["y1"]], fill=BTN_BG)
    size = 22 if spot.get("wide") else 17
    painter.text(((spot["x0"] + spot["x1"]) / 2.0, (spot["y0"] + spot["y1"]) / 2.0 + 1),
                 str(spot["label"]), size, (255, 255, 255))


def hit_test(state: dict[str, Any], x: int, y: int) -> dict[str, Any] | None:
    """命中哪个可点元素（倒着找，按钮优先）。"""
    for spot in reversed(state["spots"]):
        shape = spot["shape"]
        if shape == "circle":
            if (x - spot["cx"]) ** 2 + (y - spot["cy"]) ** 2 <= (spot["r"] + 4) ** 2:
                return spot
        elif shape == "square":
            half = spot["size"] / 2.0
            if abs(x - spot["cx"]) <= half and abs(y - spot["cy"]) <= half:
                return spot
        elif spot["x0"] <= x <= spot["x1"] and spot["y0"] <= y <= spot["y1"]:
            return spot
    return None


def run_plan(state: dict[str, Any]) -> None:
    """按当前输入规划路线；失败就亮红字并安排 1 秒后清空重来。"""
    nodes, edges, error = plan_route(state["obstacles"], state["start_zone"])
    if error:
        state["error"] = error
        state["path_edges"] = []
        state["path_nodes"] = []
        state["notice"] = ""
        state["error_until"] = time.time() + 1.0   # 用户要求：1 秒后消失
        state["clear_pending"] = True
        print("[规划] 失败：%s" % error, flush=True)
    else:
        state["path_nodes"] = nodes
        state["path_edges"] = edges
        state["error"] = ""
        state["clear_pending"] = False
        state["notice"] = "路线已规划"
        print("[规划] 成功：%d 条直道，节点序列 %s" % (len(edges), nodes), flush=True)
    state["dirty"] = True


def on_touch(event: int, x: int, y: int, flags: int, param: Any) -> None:
    """触摸回调：障碍物多选、启停区单选、按钮触发动作。"""
    state: dict[str, Any] = param if isinstance(param, dict) else {}
    if event != 1:  # cv2.EVENT_LBUTTONDOWN == 1
        return
    spot = hit_test(state, x, y)
    if spot is None:
        return
    kind = spot["kind"]
    if kind == "obs":
        picks: set[int] = state["obstacles"]
        if spot["id"] in picks:
            picks.discard(spot["id"])
        else:
            picks.add(spot["id"])
        state["path_edges"] = []      # 输入变了，旧路线作废
        state["path_nodes"] = []
        state["notice"] = ""
        print("[选] 障碍物 %d → 当前 %s" % (spot["id"], sorted(picks)), flush=True)
    elif kind == "stop":
        zone = int(spot["id"])
        state["start_zone"] = 0 if state["start_zone"] == zone else zone
        state["path_edges"] = []
        state["path_nodes"] = []
        state["notice"] = ""
        print("[选] 启停区 → %s" % (state["start_zone"] or "未选"), flush=True)
    else:
        state["action"] = str(spot["id"])
        print("[操作] %s" % spot.get("label", spot["id"]), flush=True)
    state["dirty"] = True


def run_route_ui(out_path: Path, windowed: bool = False) -> int:
    """起"跑图界面"子进程（一键跑图）。跑完返回，调用方负责重建自己的窗口。"""
    script = Path(__file__).resolve().parent / "avoid_run_ui.py"
    if not script.exists():
        print("!! 找不到 %s" % script, flush=True)
        return 1
    cmd = [sys.executable, str(script), "--file", str(out_path)]
    if windowed:
        cmd.append("--windowed")
    print("[跑图] 启动 %s" % script.name, flush=True)
    return subprocess.run(cmd, check=False).returncode


def save_result(state: dict[str, Any], out_path: Path) -> int:
    """把选择 + 规划结果写成 JSON（给路线规划/主程序读）。"""
    data = {
        "start_zone": state["start_zone"] or None,
        "obstacles": sorted(state["obstacles"]),
        "planned": bool(state["path_edges"]),
        "route_nodes": list(state["path_nodes"]),
        "route_edges": [list(edge) for edge in state["path_edges"]],
        "updated": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    print("已保存：%s\n%s" % (out_path, json.dumps(data, ensure_ascii=False)))
    return 0


def default_out_path() -> Path:
    """默认存到工程根目录（跟着脚本自己走）。"""
    here = Path(__file__).resolve().parent
    root = here if (here / "models").is_dir() else here.parent
    return root / "avoid_setup.json"


def parse_obstacles(text: str) -> set[int]:
    """``'1,4,13'`` / ``'1 4 13'`` → {1, 4, 13}。"""
    return {int(part) for part in text.replace(",", " ").split() if part.strip()}


def new_state() -> dict[str, Any]:
    """初始状态。"""
    return {
        "spots": build_hotspots(),
        "start_zone": 0,
        "obstacles": set(),
        "path_nodes": [],
        "path_edges": [],
        "notice": "",
        "error": "",
        "error_until": 0.0,
        "clear_pending": False,
        "action": "",
        "dirty": True,
    }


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


def main() -> int:
    """入口：--dump 出图 / 否则开触摸窗口。"""
    import cv2

    parser = argparse.ArgumentParser(description="避障赛前设置台（触摸 UI + 路径规划）")
    parser.add_argument("--dump", default="", help="不开窗口，把 UI 存成 PNG 到该路径")
    parser.add_argument("--demo", action="store_true", help="配 --dump：示例选择（启停区1 + 障碍物 1,4,13）")
    parser.add_argument("--zone", type=int, default=0, help="预设启停区 1 或 2")
    parser.add_argument("--obs", default="", help="预设障碍物，如 1,4,13")
    parser.add_argument("--out", default="", help="结果 JSON 路径（默认工程根 avoid_setup.json）")
    parser.add_argument("--windowed", action="store_true", help="窗口化显示（默认全屏）")
    args = parser.parse_args()

    state = new_state()
    if args.demo:
        args.zone = args.zone or 1
        args.obs = args.obs or "1,4,13"
    if args.zone:
        state["start_zone"] = args.zone
    if args.obs:
        state["obstacles"] = parse_obstacles(args.obs)

    painter = Painter()

    if args.dump:
        if state["start_zone"]:          # 给了输入就顺带把规划结果显示出来
            run_plan(state)
        image = render(state, painter)
        target = Path(args.dump)
        target.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(target), image)
        print("已导出 UI 预览：%s（%dx%d）" % (target, WIDTH, HEIGHT))
        return 0

    out_path = Path(args.out) if args.out else default_out_path()
    if not ensure_display():
        return 1
    win = "avoid_setup"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    if not args.windowed:  # 默认全屏：这块屏就是 1024×600，窗口化会被标题栏挤掉一条
        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(win, on_touch, state)

    print("=" * 70)
    print("避障赛前设置台 —— 点圆选障碍物（黑↔红）、点方块选启停区（蓝↔绿）")
    print("  障碍物编号：1-12 直道中间、13 十字路口中心、14/15 左上/左下拐角")
    print("  选完点左侧【开始路径规划】→ 路线变绿；不通会红字提示并自动清空重来")
    print("  按键：C 清空　S 保存并退出　Q/Esc 退出")
    print("  结果将写到：%s" % out_path)
    print("=" * 70, flush=True)

    code = 0
    try:
        while True:
            # 规划失败 → 1 秒后自动清空输入，让操作者重来
            if state["clear_pending"] and time.time() >= state["error_until"]:
                state["start_zone"] = 0
                state["obstacles"] = set()
                state["path_edges"] = []
                state["path_nodes"] = []
                state["error"] = ""
                state["clear_pending"] = False
                state["dirty"] = True
                print("已清空输入，请重新选择")
            if state["dirty"]:
                cv2.imshow(win, render(state, painter))
                state["dirty"] = False
            key = cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):
                print("退出（未保存）")
                break
            if key == ord("c"):
                state["start_zone"] = 0
                state["obstacles"] = set()
                state["path_edges"] = []
                state["path_nodes"] = []
                state["dirty"] = True
                print("已清空")
            elif key == ord("s"):
                code = save_result(state, out_path)
                break
            action = state.pop("action", "")
            if action == "plan":
                run_plan(state)
            elif action == "unplan":
                state["path_edges"] = []
                state["path_nodes"] = []
                state["notice"] = ""
                state["dirty"] = True
                print("已清除路线")
            elif action == "run":
                if not state["path_edges"]:
                    state["notice"] = "先点【开始路径规划】，再跑图"
                    state["dirty"] = True
                else:
                    save_result(state, out_path)      # 路线先落盘，跑图界面读它
                    cv2.destroyAllWindows()
                    cv2.waitKey(1)
                    run_route_ui(out_path, windowed=args.windowed)
                    # 跑图界面退出后，把本界面重建起来接着调
                    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
                    if not args.windowed:
                        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN,
                                              cv2.WINDOW_FULLSCREEN)
                    cv2.setMouseCallback(win, on_touch, state)
                    state["dirty"] = True
            elif action == "clear":
                state["start_zone"] = 0
                state["obstacles"] = set()
                state["path_edges"] = []
                state["path_nodes"] = []
                state["notice"] = ""
                state["dirty"] = True
                print("已清空")
            elif action == "save":
                code = save_result(state, out_path)
                break
            elif action == "quit":
                print("退出（未保存）")
                break
    except KeyboardInterrupt:
        print("\nCtrl-C 退出")
    finally:
        cv2.destroyAllWindows()
        cv2.waitKey(1)
    return code


if __name__ == "__main__":
    sys.exit(main())
