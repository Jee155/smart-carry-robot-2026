"""label_core.py — 标注相关的共享核心（预标注 / YOLO 格式读写 / 划分 / 导出）

分层原则与 ``capture_core.py`` 一致：**只做数据与算法，不碰 UI、不碰 Qt**，
所以每个函数都能在没有显示环境的机器上单测（见 ``tests/test_label_core.py``）。

被两个工具共用：

* ``tools/prelabel.py``      —— 批量预标注 CLI（给所有图生成初始框）
* ``tools/label_desktop.py`` —— PyQt6 标注器（人工逐张过、改框、导出数据集）

目录约定（都在**会话目录**里，如 ``capture_data/2026-09-20_2130/``）::

    <会话>/xxx.jpg              原始照片（不动）
    <会话>/labels/xxx.txt       YOLO 标签（就地存，和图片分目录）
    <会话>/label_state.json     人工过图进度（断点续标）
    <会话>/prelabel_report.csv  预标注报告（每张几个框、分数、是否可疑）

YOLO 标签格式：每行 ``类别 cx cy w h``，后四个都是 **0~1 归一化**（相对图宽/图高）。
"""

from __future__ import annotations

import csv
import json
import math
import random
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np

# 同目录的兄弟模块（Unicode 安全的图片读写）：保证不管谁以什么方式加载本模块都能导入
_TOOLS_DIR = Path(__file__).resolve().parent
if str(_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(_TOOLS_DIR))
import img_io  # noqa: E402  (必须先保证 tools/ 在 sys.path 上)

# ==============================================================================
# 常量
# ==============================================================================

CLASS_NAME = "black_cylinder"
CLASS_ID = 0

#: 预标注工作宽度（精度优先；实时检测用的是 640）
PRELABEL_WORK_WIDTH = 960
#: 一张图最多给几个候选（矩阵里有"双目标"组，所以要 >1）
PRELABEL_MAX_BOXES = 4
#: 低于这个分数不出框 —— 宁可让人工画，也不塞错框
PRELABEL_MIN_SCORE = 0.45
#: 绝对暗阈值上限：黑柱实测灰度 20~60，浅色场地 180+
PRELABEL_DARK_ABS = 120
#: 预标注要试的几个暗阈值上限（每个都取 ``min(Otsu, 该值)``，结果取并集）。
#: 为什么要试多个：场地顶部那条**深色边缘带**灰度 ≈89，圆柱 ≈52；圆柱摆远时两者粘连，
#: 阈值 120 会并成一块扁块被判掉，压到 80 才能分开（详见 ``propose_boxes`` 的说明）。
PRELABEL_THRESHOLDS = (80, 100, PRELABEL_DARK_ABS)
#: 框内平均灰度必须低于此值，否则不算"黑"目标
PRELABEL_BLOB_MEAN_MAX = 110.0
#: 框内必须比外圈环带暗这么多（专门挡阴影 / 深色地面 / 暗块）
PRELABEL_CONTRAST_MIN = 25.0
#: 高宽比（h/w）允许区间：圆柱 100:50 = 2.0，透视后放宽
PRELABEL_RATIO_RANGE = (1.15, 3.4)
#: 矩形填充率下限
PRELABEL_FILL_MIN = 0.5
#: 面积占比区间（相对整幅）
PRELABEL_AREA_RANGE = (0.0015, 0.25)

IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png", ".bmp")
LABEL_DIR_NAME = "labels"
STATE_NAME = "label_state.json"
REPORT_NAME = "prelabel_report.csv"

#: 数据集划分：按 **gid 整组** 划分（绝不按单张随机分 —— 相邻近似帧会同时进训练与验证）
DEFAULT_SPLIT = {"train": 0.7, "val": 0.2, "test": 0.1}
SPLIT_SEED = 20260920


# ==============================================================================
# 几何小工具
# ==============================================================================


def box_iou(one: dict[str, Any], other: dict[str, Any]) -> float:
    """两个像素框的交并比。"""
    ax0, ay0 = float(one["x"]), float(one["y"])
    ax1, ay1 = ax0 + float(one["w"]), ay0 + float(one["h"])
    bx0, by0 = float(other["x"]), float(other["y"])
    bx1, by1 = bx0 + float(other["w"]), by0 + float(other["h"])
    ix0, iy0 = max(ax0, bx0), max(ay0, by0)
    ix1, iy1 = min(ax1, bx1), min(ay1, by1)
    if ix1 <= ix0 or iy1 <= iy0:
        return 0.0
    inter = (ix1 - ix0) * (iy1 - iy0)
    union = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter
    return float(inter / union) if union > 0 else 0.0


def ring_mean(gray: np.ndarray, x: int, y: int, w: int, h: int, pad: int = 10) -> float:
    """框**外圈环带**的平均灰度（不含框内），用来判断"里暗外亮"。"""
    height, width = gray.shape[:2]
    x0, y0 = max(0, x - pad), max(0, y - pad)
    x1, y1 = min(width, x + w + pad), min(height, y + h + pad)
    outer = gray[y0:y1, x0:x1]
    inner_sum = float(gray[y : y + h, x : x + w].sum())
    inner_n = float(w * h)
    outer_n = float(outer.size)
    if outer_n <= inner_n:
        return float(outer.mean()) if outer.size else 0.0
    return (float(outer.sum()) - inner_sum) / (outer_n - inner_n)


# ==============================================================================
# 预标注：传统视觉给黑柱生成初始框
# ==============================================================================


def propose_boxes(
    frame: np.ndarray,
    max_boxes: int = PRELABEL_MAX_BOXES,
    min_score: float = PRELABEL_MIN_SCORE,
    work_width: int = PRELABEL_WORK_WIDTH,
) -> list[dict[str, Any]]:
    """给一张图生成黑柱的**初始候选框**（供人工在标注器里确认/微调）。

    用的先验就四条：**深色 + 细长 + 竖直 + 内部明显比四周暗**。

    1. **多阈值**取暗区：对 ``PRELABEL_THRESHOLDS`` 里每个上限取 ``min(Otsu, 上限)`` 各跑一遍，
       把所有候选汇总去重（见下方"为什么要试多个阈值"）；
    2. 形态学闭/开：去掉噪点与细缝；
    3. 连通域过滤：面积占比、高宽比 1.15~3.4、矩形填充率 ≥0.5；
    4. **对比度校验**：框内均值必须比外圈环带低 25 灰度以上（挡掉阴影、深色地面、暗块）；
    5. 打分排序（比例贴近 2:1、填充率高、对比度强），按 IoU 去重后取前 N 个。

    返回 ``[{"x","y","w","h","score","ratio","fill","contrast","threshold"}]``，坐标为**原图像素**。
    分数低于 ``min_score`` 的候选会被丢弃 —— 宁可让人工画，也不塞错框。

    **为什么要试多个阈值**（2026-09-21 用真实数据发现）：场地顶部常有一条**深色边缘带**
    （实测灰度 ≈89，5% 分位 65），而黑色圆柱本身只有 ≈52。圆柱摆得远（1300/1500mm）时像素少、
    又紧贴那条带，阈值放到 120 就会**和带子粘成一整块**（1280×143 的扁块，比例 0.10 → 被判掉），
    于是"圆柱明明在画面里却不出框"。把阈值压到 80，带子被滤掉、圆柱干净分离（54×88，比例 1.63 ✅）。
    光照差、画面整体偏暗时又需要宽松阈值兜底，所以三个都试、结果取并集。
    """
    width = int(frame.shape[1])
    scale = 1.0
    work = frame
    if work_width > 0 and width > work_width:
        scale = work_width / float(width)
        work = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    otsu, _ = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    work_area = float(work.shape[0] * work.shape[1])
    area_min = PRELABEL_AREA_RANGE[0] * work_area
    area_max = PRELABEL_AREA_RANGE[1] * work_area
    ratio_min, ratio_max = PRELABEL_RATIO_RANGE
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    candidates: list[dict[str, Any]] = []
    for cap in sorted({int(min(otsu, item)) for item in PRELABEL_THRESHOLDS}):
        _, mask = cv2.threshold(blur, cap, 255, cv2.THRESH_BINARY_INV)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates.extend(
            _candidates_from_contours(
                contours,
                blur,
                cap,
                area_min=area_min,
                area_max=area_max,
                ratio_range=(ratio_min, ratio_max),
                scale=scale,
            )
        )

    candidates.sort(key=lambda item: -float(item["score"]))
    kept: list[dict[str, Any]] = []
    for candidate in candidates:
        if all(box_iou(candidate, other) < 0.3 for other in kept):
            kept.append(candidate)
    return [item for item in kept[:max_boxes] if float(item["score"]) >= min_score]


def _candidates_from_contours(
    contours: Any,
    blur: np.ndarray,
    threshold: int,
    area_min: float,
    area_max: float,
    ratio_range: tuple[float, float],
    scale: float,
) -> list[dict[str, Any]]:
    """把一个阈值下的轮廓过滤 + 打分，产出候选框（像素坐标还原到原图）。"""
    ratio_min, ratio_max = ratio_range
    candidates: list[dict[str, Any]] = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if area < area_min or area > area_max:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if w <= 0 or h <= 0:
            continue
        ratio = h / float(w)
        if ratio < ratio_min or ratio > ratio_max:
            continue
        fill = area / float(w * h)
        if fill < PRELABEL_FILL_MIN:
            continue
        inside = float(blur[y : y + h, x : x + w].mean())
        if inside > PRELABEL_BLOB_MEAN_MAX:
            continue
        contrast = ring_mean(blur, x, y, w, h) - inside
        if contrast < PRELABEL_CONTRAST_MIN:
            continue
        # 三项归一化到 0~1 后加权：比例最像圆柱 > 边缘贴合 > 立体感（对比度）
        ratio_score = 1.0 - min(abs(ratio - 2.0) / 1.2, 1.0)
        fill_score = min(fill / 0.85, 1.0)
        contrast_score = min(contrast / 90.0, 1.0)
        score = 0.45 * ratio_score + 0.25 * fill_score + 0.30 * contrast_score
        candidates.append(
            {
                "x": round(x / scale),
                "y": round(y / scale),
                "w": round(w / scale),
                "h": round(h / scale),
                "score": round(score, 3),
                "ratio": round(ratio, 2),
                "fill": round(fill, 2),
                "contrast": round(contrast, 1),
                "threshold": threshold,
            }
        )
    return candidates


# ==============================================================================
# YOLO 标签读写
# ==============================================================================


def to_yolo_lines(
    boxes: list[dict[str, Any]], width: int, height: int, class_id: int = CLASS_ID
) -> list[str]:
    """像素框 → YOLO 文本行（``cls cx cy w h``，归一化）。"""
    lines = []
    for box in boxes:
        cx = (float(box["x"]) + float(box["w"]) / 2.0) / width
        cy = (float(box["y"]) + float(box["h"]) / 2.0) / height
        # 四个值都夹到 0~1：越界会让训练直接报错（框跑出图外）
        bw = min(max(float(box["w"]) / width, 0.0), 1.0)
        bh = min(max(float(box["h"]) / height, 0.0), 1.0)
        cx = min(max(cx, 0.0), 1.0)
        cy = min(max(cy, 0.0), 1.0)
        lines.append("%d %.6f %.6f %.6f %.6f" % (class_id, cx, cy, bw, bh))
    return lines


def from_yolo_lines(
    lines: list[str], width: int, height: int
) -> list[dict[str, Any]]:
    """YOLO 文本行 → 像素框（读回标注器用）。"""
    boxes: list[dict[str, Any]] = []
    for line in lines:
        parts = line.split()
        if len(parts) < 5:
            continue
        try:
            cls = int(float(parts[0]))
            cx, cy, bw, bh = (float(value) for value in parts[1:5])
        except ValueError:
            continue
        box_w = bw * width
        box_h = bh * height
        boxes.append(
            {
                "cls": cls,
                "x": round(cx * width - box_w / 2.0),
                "y": round(cy * height - box_h / 2.0),
                "w": round(box_w),
                "h": round(box_h),
            }
        )
    return boxes


def write_labels(
    path: Path, boxes: list[dict[str, Any]], width: int, height: int
) -> None:
    """把框写进 ``.txt``（**没有框也写一个空文件** —— 空文件 = 合法的"背景图"标签）。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(to_yolo_lines(boxes, width, height)) + "\n", encoding="utf-8")


def read_labels(path: Path, width: int, height: int) -> list[dict[str, Any]]:
    """读 ``.txt``；文件不存在返回空列表。"""
    if not path.exists():
        return []
    return from_yolo_lines(path.read_text(encoding="utf-8").splitlines(), width, height)


def count_label_files(session_dir: Path) -> int:
    """会话里已有多少个标签文件。"""
    directory = session_dir / LABEL_DIR_NAME
    if not directory.is_dir():
        return 0
    return sum(1 for item in directory.glob("*.txt"))


# ==============================================================================
# 会话扫描
# ==============================================================================


@dataclass
class Sample:
    """一张待标注的图（外加它对应的元数据）。"""

    name: str
    image: Path
    label: Path
    gid: str = ""
    distance_mm: str = ""
    lateral: str = ""
    scene: str = ""
    light: str = ""
    note: str = ""
    extra: dict[str, str] = field(default_factory=dict)

    def caption(self) -> str:
        """一行说明（界面顶部显示，帮标注人判断该有几个框、框多大）。"""
        parts = []
        if self.gid:
            parts.append(self.gid)
        if self.distance_mm:
            parts.append("%smm" % self.distance_mm)
        if self.lateral:
            parts.append(self.lateral)
        if self.scene:
            parts.append(self.scene)
        if self.light:
            parts.append(self.light)
        if self.note:
            parts.append("备注:%s" % self.note)
        return "　".join(parts)


def read_meta(session_dir: Path) -> dict[str, dict[str, str]]:
    """读 ``meta.csv``（按文件名索引）；没有就返回空字典。"""
    path = session_dir / "meta.csv"
    if not path.exists():
        return {}
    table: dict[str, dict[str, str]] = {}
    with path.open("r", encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            key = str(row.get("filename", "")).strip()
            if key:
                table[key] = {str(k): str(v or "") for k, v in row.items()}
    return table


def scan_session(session_dir: Path) -> list[Sample]:
    """扫描会话目录，返回按文件名排序的待标注样本列表。"""
    meta = read_meta(session_dir)
    label_dir = session_dir / LABEL_DIR_NAME
    samples: list[Sample] = []
    for path in sorted(session_dir.iterdir()):
        if not path.is_file() or path.suffix.lower() not in IMAGE_SUFFIXES:
            continue
        row = meta.get(path.name, {})
        samples.append(
            Sample(
                name=path.name,
                image=path,
                label=label_dir / (path.stem + ".txt"),
                gid=row.get("gid", ""),
                distance_mm=row.get("distance_mm", ""),
                lateral=row.get("lateral", ""),
                scene=row.get("scene", ""),
                light=row.get("light", ""),
                note=row.get("note", ""),
                extra=row,
            )
        )
    return samples


def read_image_size(path: Path, fallback: tuple[int, int] = (1280, 720)) -> tuple[int, int]:
    """读图片尺寸（不加载整图，省内存）；读不到就用兜底值。"""
    image = img_io.imread(path, cv2.IMREAD_REDUCED_COLOR_8)
    if image is None:
        return fallback
    height, width = image.shape[:2]
    return width * 8, height * 8


# ==============================================================================
# 人工过图进度（断点续标）
# ==============================================================================


class ReviewState:
    """记录"哪些图人工过完了"以及每张图的框来源（auto = 机器、human = 人工改过）。"""

    def __init__(self, session_dir: Path) -> None:
        self.path = session_dir / STATE_NAME
        self.index = 0
        self.reviewed: set[str] = set()
        self.sources: dict[str, str] = {}

    def load(self) -> ReviewState:
        """从磁盘读；文件不存在或坏掉都当空状态（不能因为状态文件坏了就打不开）。"""
        if not self.path.exists():
            return self
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            return self
        self.index = int(data.get("index", 0))
        self.reviewed = {str(name) for name in data.get("reviewed", [])}
        self.sources = {str(k): str(v) for k, v in (data.get("sources") or {}).items()}
        return self

    def save(self) -> None:
        """写盘（原子替换，避免中途断电留下半个文件）。"""
        payload = {
            "index": self.index,
            "reviewed": sorted(self.reviewed),
            "sources": self.sources,
        }
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        temporary.replace(self.path)

    def mark(self, name: str, source: str) -> None:
        """标记某张图已人工过目，并记录框来源。"""
        self.reviewed.add(name)
        self.sources[name] = source

    def is_reviewed(self, name: str) -> bool:
        """这张图人工过完了吗。"""
        return name in self.reviewed

    def reset(self, name: str) -> None:
        """取消"已过目"标记（重做某张时用）。"""
        self.reviewed.discard(name)

    def reviewed_count(self, samples: list[Sample]) -> int:
        """已过目的张数（只统计还在会话里的图）。"""
        return sum(1 for sample in samples if sample.name in self.reviewed)


# ==============================================================================
# 划分与导出
# ==============================================================================


def group_key(sample: Sample) -> str:
    """划分用的**"条件"标识**（注意：不是 gid）。

    ⚠️ 为什么不能按 gid 分组（2026-09-21 在真实数据上撞到）：拍摄矩阵里有 **13 对"条件完全相同"的组**
    （例：`600mm / C / 1t / s3 / a0 / g1` 同时对应 **g039 与 g043**），它们生成的文件名**一模一样**、
    照片内容是同一个位置同一个距离的近重复帧。按 gid 划分时这两组可能一个进 train、一个进 val ——
    等于**近重复帧泄漏**，验证指标会虚高（实测 g039 的 004~006 进了 train、g043 的 001~003 进了 val）。

    所以：**正样本按条件指纹分组**（距离+横向+目标数+场景+角度+光照），
    负样本没有这些条件，退回按文件名前缀（每个 neg 组本来就互不相同）。

    ⚠️ 判定"是不是正样本"必须看 ``targets``，**不能看 distance/lateral** ——
    负样本的 ``lateral`` 是占位符 ``'-'``（实测），用它判断会把 131 张负样本并成一个巨组。
    """
    positive = str(sample.extra.get("targets", "")) not in ("", "0")
    if positive:
        return "cond|%s|%s|%s|%s|%s|%s" % (
            sample.distance_mm,
            sample.lateral,
            sample.extra.get("targets", ""),
            sample.scene,
            sample.extra.get("angle", ""),
            sample.light,
        )
    head, _, tail = sample.name.rpartition("_")
    return head if head and tail.split(".")[0].isdigit() else sample.name


def plan_split(
    samples: list[Sample],
    ratios: dict[str, float] | None = None,
    seed: int = SPLIT_SEED,
) -> dict[str, str]:
    """按 **组** 划分 train/val/test，返回 ``{文件名: 集合名}``。

    同一组（同场景同距离的连拍/多张）**必须整体进同一个集合**，否则相邻近似帧
    会同时出现在训练和验证里，指标虚高。组顺序先固定排序再用固定种子打乱，
    保证**每次导出结果一致**（可复现）。

    归属按"组中点落在累计比例的哪一段"决定 —— 比"谁欠得多给谁"更简单，
    而且小数据集上也能保证 test 不为空。
    """
    ratios = dict(ratios or DEFAULT_SPLIT)
    groups: dict[str, list[str]] = {}
    for sample in samples:
        groups.setdefault(group_key(sample), []).append(sample.name)
    keys = sorted(groups)
    random.Random(seed).shuffle(keys)
    # ★再按**组大小从大到小**排（LPT 启发式）：先分大组、后分小组，
    #   否则大组会把 train 一次撑过头，剩下的小组填不满 val/test
    #   （实测过：不排序会得到 train 239 / val 25 / test **0**，等于没有测试集）。
    keys.sort(key=lambda key: -len(groups[key]))

    names = list(ratios)
    assignment: dict[str, str] = {}
    # ★正样本与负样本**各自独立按比例分**，再合并。
    #   为什么：负样本组很大（实测 45/28/21/18/12/6/1 张）且**不能拆**（组内是同一场景的连续帧，
    #   拆了就是近重复帧泄漏）。若与正样本混在一起分，LPT 先分大组 → 负样本几乎全落进 train
    #   （实测 130/1/0），val/test 就没有"背景样本"可用来测误检了。分开分之后是 91/27/13 ✅。
    positive_keys = [key for key in keys if key.startswith("cond|")]
    negative_keys = [key for key in keys if not key.startswith("cond|")]
    for subset in (positive_keys, negative_keys):
        subset_total = sum(len(groups[key]) for key in subset)
        if not subset_total:
            continue
        limits = {name: ratios[name] * subset_total for name in names}
        counts = dict.fromkeys(names, 0)
        for position, key in enumerate(subset):
            remaining = len(subset) - position
            empty = [name for name in names if counts[name] == 0]
            if remaining <= len(empty):
                # 剩下的组数不多于空集合数 → **先保证每个集合都不为空**
                # （组数很少时纯按比例分可能把 val/test 留空，实测有过：3 个负样本组 → 27/9/0）
                target = max(empty, key=lambda name: limits[name])
            else:
                # 谁"欠"得最多就给谁；**欠得一样多时给当前张数更少的集合** ——
                # 这条 tie-break 很关键：组大小不均匀时（一个负样本组 45 张、正样本条件组只有 3 张），
                # 单纯按比例切会让 val 变成 0 张（实测过），tie-break 保证 val / test 至少各拿到一组。
                target = max(names, key=lambda name: (limits[name] - counts[name], -counts[name]))
            for sample_name in groups[key]:
                assignment[sample_name] = target
            counts[target] += len(groups[key])
    return assignment


def export_dataset(
    session_dir: Path,
    out_dir: Path,
    samples: list[Sample] | None = None,
    ratios: dict[str, float] | None = None,
    only_reviewed: bool = False,
    state: ReviewState | None = None,
    copy_images: bool = True,
) -> dict[str, Any]:
    """导出 YOLO 数据集目录结构 + ``data.yaml``，返回统计信息。

    ``only_reviewed=True`` 时只导出人工过完的图（推荐：宁可少，不要脏）。
    """
    samples = samples if samples is not None else scan_session(session_dir)
    if only_reviewed and state is not None:
        samples = [sample for sample in samples if state.is_reviewed(sample.name)]
    assignment = plan_split(samples, ratios)
    counts = {"train": 0, "val": 0, "test": 0}
    missing_labels = 0
    for sample in samples:
        split = assignment.get(sample.name)
        if split is None:
            continue
        if not sample.label.exists():
            missing_labels += 1
            continue
        image_dir = out_dir / "images" / split
        label_dir = out_dir / "labels" / split
        image_dir.mkdir(parents=True, exist_ok=True)
        label_dir.mkdir(parents=True, exist_ok=True)
        target_image = image_dir / sample.name
        if copy_images:
            shutil.copy2(sample.image, target_image)
        else:
            target_image = sample.image
        shutil.copy2(sample.label, label_dir / (sample.image.stem + ".txt"))
        counts[split] += 1

    yaml_path = out_dir / "data.yaml"
    yaml_path.parent.mkdir(parents=True, exist_ok=True)
    yaml_text = (
        "# 自动生成：tools/label_desktop.py 导出\n"
        "path: %s\n"
        "train: images/train\n"
        "val: images/val\n"
        "test: images/test\n"
        "names:\n"
        "  0: %s\n" % (out_dir.resolve().as_posix(), CLASS_NAME)
    )
    yaml_path.write_text(yaml_text, encoding="utf-8")
    return {
        "root": str(out_dir),
        "yaml": str(yaml_path),
        "counts": counts,
        "total": sum(counts.values()),
        "missing_labels": missing_labels,
    }


# ==============================================================================
# 预标注报告
# ==============================================================================


def write_prelabel_report(session_dir: Path, rows: list[dict[str, Any]]) -> Path:
    """把预标注结果写成 CSV（方便回查"哪张没出框、哪张分数低"）。"""
    path = session_dir / REPORT_NAME
    fields = ("filename", "boxes", "best_score", "suspect", "ratios", "note")
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(fields))
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fields})
    return path


def label_stats(boxes: list[dict[str, Any]], width: int, height: int) -> dict[str, Any]:
    """一个框集合的质控数字：宽高比、是否贴边、面积占比。"""
    if not boxes:
        return {"count": 0}
    ratios = [float(box["h"]) / max(float(box["w"]), 1.0) for box in boxes]
    areas = [
        float(box["w"]) * float(box["h"]) / max(float(width * height), 1.0) for box in boxes
    ]
    return {
        "count": len(boxes),
        "ratio_min": round(min(ratios), 2),
        "ratio_max": round(max(ratios), 2),
        "area_min": round(min(areas), 4),
        "area_max": round(max(areas), 4),
        "ratio_ok": bool(all(1.0 <= value <= 3.6 for value in ratios)),
    }


def suspect_reason(box: dict[str, Any]) -> str:
    """给一个框一句"哪里可疑"的提示（标注器里显示，提醒人工重点看）。"""
    ratio = float(box["h"]) / max(float(box["w"]), 1.0)
    if float(box.get("y", 0)) <= 2:
        # 真实数据（2026-09-21）：场地顶部/背景里有深色**立柱**，灰度与圆柱一样黑（~35），
        # 预标注会把它也框出来（24 张单目标图因此多一个框）。它贴顶且很小，
        # 而角落里 1500mm 的真实圆柱离顶还有 16px —— 所以只提示、不自动删（避免误杀真目标）。
        return "贴顶：可能是背景立柱，请确认后删掉"
    if ratio < 1.2:
        return "太扁（像阴影或误连）"
    if ratio > 3.2:
        return "太瘦长（可能把阴影框进来了）"
    if float(box.get("score", 1.0)) < 0.6:
        return "分数偏低，请确认"
    return ""


def grid_distance(width: int, height: int, box: dict[str, Any]) -> float:
    """框底边到画面底部的距离占图高比例（判断是否贴地，供人工参考）。"""
    bottom = float(box["y"]) + float(box["h"])
    return float(math.fabs(height - bottom)) / max(float(height), 1.0)
