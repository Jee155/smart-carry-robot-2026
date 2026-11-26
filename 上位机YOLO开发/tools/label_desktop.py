"""label_desktop.py — PyQt6 标注器（预标注草稿 + 人工逐张过 + 导出 YOLO 数据集）

工作方式：**先让机器画草稿，你只做确认 / 微调 / 删掉**。
预标注可以由 ``tools/prelabel.py`` 批量跑，也可以在本界面按 ``R`` 对当前这张重跑。

用法::

    .venv\\Scripts\\python.exe tools\\label_desktop.py                      # 自动找最新的会话
    .venv\\Scripts\\python.exe tools\\label_desktop.py --session capture_data\\2026-09-20_2130

类型只有一个：``black_cylinder``（id = 0）。空白图 = 合法的背景样本（标签文件是空的）。

快捷键
------
====  ==========================  ====  ==========================
A/←   上一张                      D/→   下一张
空格  确认本张并下一张            Q     本张无目标（负样本）并下一张
F     跳到下一张**未过目**        R     对当前这张重跑预标注
Del   删除选中的框                Ctrl+Z 撤销
Z     适应窗口 / 1:1 切换         中键拖动 平移（滚轮缩放）
右键  删掉光标下的框
====  ==========================  ====  ==========================

标注结果就地存在 ``<会话>/labels/<同名>.txt``（YOLO 格式），进度存在 ``<会话>/label_state.json``，
所以随时关掉、下次接着标。
"""

from __future__ import annotations

import argparse
import contextlib
import os
import sys
import threading
from pathlib import Path
from typing import Any

import cv2
import img_io
from label_core import (
    CLASS_NAME,
    ReviewState,
    Sample,
    export_dataset,
    propose_boxes,
    read_labels,
    scan_session,
    suspect_reason,
    write_labels,
)
from PyQt6.QtCore import QPoint, QRect, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QImage, QKeySequence, QPainter, QPen, QShortcut
from PyQt6.QtWidgets import (
    QApplication,
    QFileDialog,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

#: 深色主题（与采集台一致，长时间标注不刺眼）
QSS = """
QMainWindow, QWidget { background:#0d1117; color:#c9d1d9; font-size:13px; }
QGroupBox { border:1px solid #30363d; border-radius:6px; margin-top:10px; padding-top:8px; }
QGroupBox::title { subcontrol-origin:margin; left:8px; color:#8b949e; }
QPushButton { background:#21262d; border:1px solid #30363d; border-radius:6px; padding:6px 10px; }
QPushButton:hover { background:#30363d; }
QPushButton#primary { background:#238636; border-color:#2ea043; color:#ffffff; font-weight:600; }
QPushButton#primary:hover { background:#2ea043; }
QLabel#muted { color:#8b949e; }
QLabel#title { font-size:15px; font-weight:600; color:#c9d1d9; }
QListWidget { background:#0d1117; border:1px solid #30363d; border-radius:6px; }
QListWidget::item:selected { background:#1f6feb; color:#ffffff; }
QComboBox { background:#21262d; border:1px solid #30363d; border-radius:6px; padding:4px 8px; }
"""

HANDLE_SIZE = 8
MIN_BOX_SIZE = 5
UNDO_DEPTH = 60

COLOR_BG = QColor("#0d1117")
COLOR_AUTO = QColor("#f0883e")  # 机器预标注（未确认）
COLOR_HUMAN = QColor("#7ee787")  # 人工改过
COLOR_SELECT = QColor("#58a6ff")
COLOR_DRAFT = QColor("#d2a8ff")


def load_qimage(path: Path) -> tuple[QImage | None, int, int]:
    """读图并转成 QImage（``.copy()`` 让自己持有像素，避免悬空指针）。

    用 ``img_io.imread`` 而不是 ``cv2.imread``：本机 OpenCV 5 读不了含中文的**绝对路径**，
    而会话目录常常是绝对路径（截图的 `E:\\工程文档\\...`）。
    """
    frame = img_io.imread(path)
    if frame is None:
        return None, 0, 0
    height, width = frame.shape[:2]
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    image = QImage(rgb.tobytes(), width, height, 3 * width, QImage.Format.Format_RGB888).copy()
    return image, width, height


class Canvas(QWidget):
    """画布：显示图片 + 直接在上面画框 / 移动 / 缩放 / 删除。"""

    boxesChanged = pyqtSignal()  # noqa: N815  (Qt 信号名必须是 camelCase，改不了)
    selectionChanged = pyqtSignal(int)  # noqa: N815

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(640, 420)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self._image: QImage | None = None
        self.image_width = 0
        self.image_height = 0
        self.boxes: list[dict[str, Any]] = []
        self.selected = -1
        self.scale = 1.0
        self.offset = QPoint(0, 0)
        self._fit_mode = True
        self._undo: list[list[dict[str, Any]]] = []
        self._mode = ""  # "", "new", "move", "resize", "pan"
        self._handle = ""
        self._start = QPoint(0, 0)
        self._origin: dict[str, Any] = {}
        self._draft: dict[str, Any] | None = None
        self._pan_from = QPoint(0, 0)

    # ---------------------------------------------------------------- 数据
    def set_image(self, image: QImage | None, width: int, height: int) -> None:
        """换图：重置缩放/平移/撤销栈。"""
        self._image = image
        self.image_width = width
        self.image_height = height
        self._undo = []
        self._draft = None
        self.fit()

    def set_boxes(self, boxes: list[dict[str, Any]]) -> None:
        """载入一张图的框（每个框带 ``source``：auto / human）。**清空撤销栈**。"""
        self.boxes = [dict(box) for box in boxes]
        self.selected = 0 if self.boxes else -1
        self._undo = []
        self.selectionChanged.emit(self.selected)
        self.update()

    def replace_boxes(self, boxes: list[dict[str, Any]], source: str = "auto") -> None:
        """整批替换框，**会入撤销栈**（用于"对这张重跑预标注"）。"""
        self.push_undo()
        self.boxes = [dict(box) for box in boxes]
        for box in self.boxes:
            box["source"] = source
        self.selected = 0 if self.boxes else -1
        self.selectionChanged.emit(self.selected)
        self.update()

    def push_undo(self) -> None:
        """把当前框列表存进撤销栈。"""
        self._undo.append([dict(box) for box in self.boxes])
        if len(self._undo) > UNDO_DEPTH:
            self._undo.pop(0)

    def undo(self) -> bool:
        """撤销一步。"""
        if not self._undo:
            return False
        self.boxes = self._undo.pop()
        self.selected = min(self.selected, len(self.boxes) - 1)
        self.selectionChanged.emit(self.selected)
        self.update()
        return True

    def select(self, index: int) -> None:
        """选中第 index 个框。"""
        self.selected = index if 0 <= index < len(self.boxes) else -1
        self.selectionChanged.emit(self.selected)
        self.update()

    def delete_selected(self) -> bool:
        """删除选中的框。"""
        if not (0 <= self.selected < len(self.boxes)):
            return False
        self.push_undo()
        self.boxes.pop(self.selected)
        self.selected = min(self.selected, len(self.boxes) - 1)
        self.selectionChanged.emit(self.selected)
        self.update()
        self.boxesChanged.emit()
        return True

    # ---------------------------------------------------------------- 视图
    def fit(self) -> None:
        """整图适应窗口。"""
        if self._image is None:
            return
        self._fit_mode = True
        available_w = max(self.width(), 100)
        available_h = max(self.height(), 100)
        self.scale = min(available_w / self.image_width, available_h / self.image_height) * 0.98
        self.offset = QPoint(
            int((available_w - self.image_width * self.scale) / 2),
            int((available_h - self.image_height * self.scale) / 2),
        )
        self.update()

    def toggle_zoom(self) -> None:
        """适应窗口 ↔ 1:1。"""
        if self._fit_mode:
            self._fit_mode = False
            self.scale = 1.0
            self.offset = QPoint(10, 10)
        else:
            self.fit()
        self.update()

    def to_widget(self, x: float, y: float) -> QPoint:
        """图片坐标 → 窗口坐标。"""
        return QPoint(int(self.offset.x() + x * self.scale), int(self.offset.y() + y * self.scale))

    def to_image(self, point: QPoint) -> tuple[float, float]:
        """窗口坐标 → 图片坐标。"""
        return (
            (point.x() - self.offset.x()) / max(self.scale, 1e-6),
            (point.y() - self.offset.y()) / max(self.scale, 1e-6),
        )

    def _box_rect(self, box: dict[str, Any]) -> QRect:
        top_left = self.to_widget(float(box["x"]), float(box["y"]))
        return QRect(
            top_left,
            QPoint(
                int(self.offset.x() + (float(box["x"]) + float(box["w"])) * self.scale),
                int(self.offset.y() + (float(box["y"]) + float(box["h"])) * self.scale),
            ),
        )

    def _handles(self, box: dict[str, Any]) -> dict[str, QRect]:
        """8 个缩放把手的矩形（中心点 + 名字）。"""
        rect = self._box_rect(box)
        half = HANDLE_SIZE // 2
        points = {
            "nw": rect.topLeft(),
            "n": QPoint(rect.center().x(), rect.top()),
            "ne": rect.topRight(),
            "e": QPoint(rect.right(), rect.center().y()),
            "se": rect.bottomRight(),
            "s": QPoint(rect.center().x(), rect.bottom()),
            "sw": rect.bottomLeft(),
            "w": QPoint(rect.left(), rect.center().y()),
        }
        return {
            name: QRect(point.x() - half, point.y() - half, HANDLE_SIZE, HANDLE_SIZE)
            for name, point in points.items()
        }

    def _hit_box(self, point: QPoint) -> int:
        """光标落在哪个框里（后画的优先）。"""
        for index in range(len(self.boxes) - 1, -1, -1):
            if self._box_rect(self.boxes[index]).contains(point):
                return index
        return -1

    def _hit_handle(self, point: QPoint) -> str:
        """光标落在选中框的哪个把手上。"""
        if not (0 <= self.selected < len(self.boxes)):
            return ""
        for name, rect in self._handles(self.boxes[self.selected]).items():
            if rect.adjusted(-3, -3, 3, 3).contains(point):
                return name
        return ""

    # ---------------------------------------------------------------- 事件
    def mousePressEvent(self, event: Any) -> None:  # noqa: N802  (Qt 事件回调名固定)
        """按下：中键平移 / 右键删框 / 左键画框、移动、缩放。"""
        if self._image is None:
            return
        point = event.position().toPoint()
        if event.button() == Qt.MouseButton.MiddleButton:
            self._mode = "pan"
            self._pan_from = point
            return
        if event.button() == Qt.MouseButton.RightButton:
            index = self._hit_box(point)
            if index >= 0:
                self.push_undo()
                removed = self.boxes.pop(index)
                self.selected = min(index, len(self.boxes) - 1)
                self.selectionChanged.emit(self.selected)
                self.update()
                self.boxesChanged.emit()
                self.setToolTip("已删除一个框（宽高比 %.2f）" % (float(removed["h"]) / max(float(removed["w"]), 1)))
            return
        if event.button() != Qt.MouseButton.LeftButton:
            return
        self.setFocus()
        handle = self._hit_handle(point)
        if handle:
            self.push_undo()
            self._mode = "resize"
            self._handle = handle
            self._start = point
            self._origin = dict(self.boxes[self.selected])
            return
        index = self._hit_box(point)
        if index >= 0:
            self.selected = index
            self.selectionChanged.emit(index)
            self.push_undo()
            self._mode = "move"
            self._start = point
            self._origin = dict(self.boxes[index])
            self.update()
            return
        # 空白处：拉一个新框
        self._mode = "new"
        self._start = point
        self._draft = {"x": 0.0, "y": 0.0, "w": 0.0, "h": 0.0}
        self.update()

    def mouseMoveEvent(self, event: Any) -> None:  # noqa: N802
        """拖动中：更新草稿框 / 移动 / 缩放 / 平移。"""
        point = event.position().toPoint()
        if self._mode == "pan":
            self.offset += point - self._pan_from
            self._pan_from = point
            self.update()
            return
        if self._image is None or not self._mode:
            return
        x0, y0 = self.to_image(self._start)
        x1, y1 = self.to_image(point)
        if self._mode == "new" and self._draft is not None:
            self._draft = {
                "x": min(x0, x1),
                "y": min(y0, y1),
                "w": abs(x1 - x0),
                "h": abs(y1 - y0),
            }
        elif self._mode == "move":
            box = self.boxes[self.selected]
            dx, dy = x1 - x0, y1 - y0
            box["x"] = self._origin["x"] + dx
            box["y"] = self._origin["y"] + dy
        elif self._mode == "resize":
            self._resize_to(self._handle, x1, y1)
        self.update()

    def mouseReleaseEvent(self, event: Any) -> None:  # noqa: N802
        """松开：提交新框或修改结果（并立刻写盘由上层负责）。"""
        if self._mode == "pan":
            self._mode = ""
            return
        if self._mode == "new" and self._draft is not None:
            box = self._clamp(self._draft)
            self._draft = None
            if box["w"] >= MIN_BOX_SIZE and box["h"] >= MIN_BOX_SIZE:
                self.push_undo()
                box["source"] = "human"
                self.boxes.append(box)
                self.selected = len(self.boxes) - 1
                self.selectionChanged.emit(self.selected)
                self.boxesChanged.emit()
        elif self._mode in ("move", "resize"):
            self.boxes[self.selected] = self._clamp(self.boxes[self.selected])
            self.boxes[self.selected]["source"] = "human"
            self.boxesChanged.emit()
        self._mode = ""
        self._handle = ""
        self.update()

    def resizeEvent(self, event: Any) -> None:  # noqa: N802
        """窗口尺寸变了：处在"适应窗口"模式时重新居中。

        （不重新 fit 的话，窗口一放大图就贴在左上角 —— 因为 fit 是在控件还没布局完时算的。）
        """
        if self._fit_mode:
            self.fit()
        super().resizeEvent(event)

    def wheelEvent(self, event: Any) -> None:  # noqa: N802
        """滚轮缩放（以光标为中心）。"""
        if self._image is None:
            return
        factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        new_scale = max(0.1, min(self.scale * factor, 8.0))
        ratio = new_scale / self.scale
        point = event.position().toPoint()
        self.offset = QPoint(
            int(point.x() - (point.x() - self.offset.x()) * ratio),
            int(point.y() - (point.y() - self.offset.y()) * ratio),
        )
        self.scale = new_scale
        self._fit_mode = False
        self.update()

    # ---------------------------------------------------------------- 内部
    def _resize_to(self, handle: str, x: float, y: float) -> None:
        """按把手方向改框。"""
        box = self.boxes[self.selected]
        left = float(self._origin["x"])
        top = float(self._origin["y"])
        right = left + float(self._origin["w"])
        bottom = top + float(self._origin["h"])
        if "w" in handle:
            left = x
        if "e" in handle:
            right = x
        if "n" in handle:
            top = y
        if "s" in handle:
            bottom = y
        box["x"], box["y"] = min(left, right), min(top, bottom)
        box["w"], box["h"] = abs(right - left), abs(bottom - top)

    def _clamp(self, box: dict[str, Any]) -> dict[str, Any]:
        """把框限制在图片范围内（并取整）。"""
        x = max(0.0, min(float(box["x"]), float(self.image_width)))
        y = max(0.0, min(float(box["y"]), float(self.image_height)))
        w = max(1.0, min(float(box["w"]), self.image_width - x))
        h = max(1.0, min(float(box["h"]), self.image_height - y))
        clamped = {key: value for key, value in box.items() if key not in ("x", "y", "w", "h")}
        clamped.update({"x": round(x), "y": round(y), "w": round(w), "h": round(h)})
        return clamped

    # ---------------------------------------------------------------- 绘制
    def paintEvent(self, event: Any) -> None:  # noqa: N802
        """画图 + 画框 + 画把手。"""
        painter = QPainter(self)
        painter.fillRect(self.rect(), COLOR_BG)
        if self._image is None:
            painter.setPen(QColor("#8b949e"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "打开一个会话目录开始标注")
            return
        target = QRect(
            self.offset,
            QPoint(
                int(self.offset.x() + self.image_width * self.scale),
                int(self.offset.y() + self.image_height * self.scale),
            ),
        )
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, self.scale < 1.0)
        painter.drawImage(target, self._image)

        for index, box in enumerate(self.boxes):
            selected = index == self.selected
            color = COLOR_SELECT if selected else (
                COLOR_HUMAN if box.get("source") == "human" else COLOR_AUTO
            )
            painter.setPen(QPen(color, 3 if selected else 2))
            rect = self._box_rect(box)
            painter.drawRect(rect)
            tag = "确认" if box.get("source") == "human" else "预标注"
            if "score" in box:
                tag += " %.2f" % float(box["score"])
            painter.setPen(QPen(color, 1))
            painter.drawText(rect.topLeft() + QPoint(2, -4), tag)
            if selected:
                painter.setPen(QPen(QColor("#0d1117"), 1))
                painter.setBrush(QColor("#ffffff"))
                for handle_rect in self._handles(box).values():
                    painter.drawRect(handle_rect)
                painter.setBrush(Qt.BrushStyle.NoBrush)

        if self._draft is not None:
            painter.setPen(QPen(COLOR_DRAFT, 2, Qt.PenStyle.DashLine))
            painter.drawRect(self._box_rect(self._draft))


class LabelWindow(QMainWindow):
    """标注器主窗口。"""

    def __init__(self, session: Path, args: Any) -> None:
        super().__init__()
        self.session = session
        self.args = args
        self.samples: list[Sample] = []
        self.state = ReviewState(session).load()
        self.index = 0
        self.image_width = 0
        self.image_height = 0
        self._dirty = False  # 当前这张有没有被改过（没改过就不写标签文件，免得刷出一堆空 txt）
        self._batch_running = False
        self._batch_done = 0
        self._batch_total = 0
        self._batch_stop = False
        self._batch_thread: threading.Thread | None = None

        self.setWindowTitle("标注器 · %s" % session.name)
        self.resize(1680, 980)
        self._build_ui()
        self._bind_shortcuts()
        start = self.args.start - 1 if self.args.start > 0 else None
        self._reload_samples(start=start)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(200)

    # ---------------------------------------------------------------- UI
    def _build_ui(self) -> None:
        """搭界面：左边画布，右边信息与操作。"""
        self.setWindowTitle("标注器 · %s（%s）" % (CLASS_NAME, self.session.name))
        splitter = QSplitter(Qt.Orientation.Horizontal)

        self.canvas = Canvas()
        self.canvas.boxesChanged.connect(self._on_boxes_changed)
        self.canvas.selectionChanged.connect(self._on_selection_changed)
        left = QWidget()
        left_box = QVBoxLayout(left)
        left_box.setContentsMargins(8, 8, 4, 8)
        left_box.addWidget(self.canvas, 1)
        hint = QLabel(
            "左键拖=画框｜拖框内=移动｜拖把手=缩放｜右键=删框｜滚轮=缩放｜中键拖=平移"
            "　（存盘的是原始干净图，这里画的框只写进 labels/*.txt）"
        )
        hint.setObjectName("muted")
        left_box.addWidget(hint)
        splitter.addWidget(left)

        splitter.addWidget(self._side_panel())
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 1)
        self.setCentralWidget(splitter)

        self.lb_status = QLabel("准备就绪")
        self.lb_status.setObjectName("muted")
        self.lb_progress = QLabel("-")
        bar = self.statusBar()
        if bar is not None:
            bar.addWidget(self.lb_status, 1)
            bar.addPermanentWidget(self.lb_progress)

    def _side_panel(self) -> QWidget:
        """右侧面板：信息 / 框列表 / 按钮。"""
        panel = QWidget()
        panel.setMinimumWidth(360)
        panel.setMaximumWidth(460)
        box = QVBoxLayout(panel)
        box.setContentsMargins(4, 8, 8, 8)

        self.lb_file = QLabel("-")
        self.lb_file.setObjectName("title")
        self.lb_file.setWordWrap(True)
        box.addWidget(self.lb_file)
        self.lb_meta = QLabel("-")
        self.lb_meta.setObjectName("muted")
        self.lb_meta.setWordWrap(True)
        box.addWidget(self.lb_meta)

        group = QGroupBox("本张的框（点一行可选中）")
        group_box = QVBoxLayout(group)
        self.list_boxes = QListWidget()
        self.list_boxes.currentRowChanged.connect(self._on_list_row)
        group_box.addWidget(self.list_boxes)
        self.lb_box_info = QLabel("-")
        self.lb_box_info.setObjectName("muted")
        self.lb_box_info.setWordWrap(True)
        group_box.addWidget(self.lb_box_info)
        box.addWidget(group)

        group2 = QGroupBox("操作")
        grid = QVBoxLayout(group2)
        for label, slot, primary in (
            ("确认本张并下一张 (空格)", self.on_confirm, True),
            ("本张无目标（负样本, Q）", self.on_no_target, False),
            ("下一张未过目 (F)", self.on_next_unreviewed, False),
        ):
            grid.addWidget(self._btn(label, slot, primary))
        row = QHBoxLayout()
        row.addWidget(self._btn("上一张 (A)", self.on_prev))
        row.addWidget(self._btn("下一张 (D)", self.on_next))
        grid.addLayout(row)
        row2 = QHBoxLayout()
        row2.addWidget(self._btn("预标注本张 (R)", self.on_prelabel_one))
        row2.addWidget(self._btn("清空本张框", self.on_clear_boxes))
        grid.addLayout(row2)
        row3 = QHBoxLayout()
        row3.addWidget(self._btn("删选中框 (Del)", self.on_delete_box))
        row3.addWidget(self._btn("撤销 (Ctrl+Z)", self.on_undo))
        grid.addLayout(row3)
        box.addWidget(group2)

        group3 = QGroupBox("批量 / 导出")
        grid3 = QVBoxLayout(group3)
        grid3.addWidget(self._btn("预标注全部未过目", self.on_prelabel_all))
        grid3.addWidget(self._btn("导出数据集（7:2:1 按组划分）", self.on_export, True))
        grid3.addWidget(self._btn("打开会话目录", self.on_open_dir))
        box.addWidget(group3)

        self.lb_hint = QLabel(
            "流程：① 先跑 tools/prelabel.py 生成草稿（或点上面的「预标注全部未过目」）"
            "② 逐张看，橙色=机器框、绿色=你改过的 ③ 没问题就空格确认"
        )
        self.lb_hint.setObjectName("muted")
        self.lb_hint.setWordWrap(True)
        box.addWidget(self.lb_hint)
        box.addStretch(1)
        return panel

    def _btn(self, text: str, slot: Any, primary: bool = False) -> QPushButton:
        """造按钮（**一律不接受焦点**，否则空格会去点按钮而不是"确认并下一张"）。"""
        button = QPushButton(text)
        button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        if primary:
            button.setObjectName("primary")
        button.clicked.connect(slot)
        return button

    def _bind_shortcuts(self) -> None:
        """快捷键。"""
        pairs = (
            ("A", self.on_prev),
            ("Left", self.on_prev),
            ("D", self.on_next),
            ("Right", self.on_next),
            ("Space", self.on_confirm),
            ("Return", self.on_confirm),
            ("Q", self.on_no_target),
            ("F", self.on_next_unreviewed),
            ("R", self.on_prelabel_one),
            ("Z", self.canvas.toggle_zoom),
            ("Ctrl+Z", self.on_undo),
            ("Delete", self.on_delete_box),
            ("Backspace", self.on_delete_box),
            ("Esc", lambda: self.canvas.select(-1)),
        )
        for key, slot in pairs:
            QShortcut(QKeySequence(key), self).activated.connect(slot)

    # ---------------------------------------------------------------- 载入
    def _reload_samples(self, start: int | None = None) -> None:
        """重新扫描会话目录并跳到指定位置。"""
        self.samples = scan_session(self.session)
        if not self.samples:
            self.lb_status.setText("会话目录里没有图片：%s" % self.session)
            self.canvas.set_image(None, 0, 0)
            return
        index = self.state.index if start is None else start
        self.index = max(0, min(index, len(self.samples) - 1))
        self._load_current(first=True)

    def _load_current(self, first: bool = False) -> None:
        """载入当前这一张（图 + 已有标签）。"""
        if not self.samples:
            return
        sample = self.samples[self.index]
        image, width, height = load_qimage(sample.image)
        if image is None:
            self.lb_status.setText("读不了这张图：%s" % sample.name)
            return
        self.image_width, self.image_height = width, height
        self.canvas.set_image(image, width, height)
        boxes = read_labels(sample.label, width, height)
        for box in boxes:
            box.setdefault("source", "human" if self.state.is_reviewed(sample.name) else "auto")
        self.canvas.set_boxes(boxes)
        self._dirty = False
        self.state.index = self.index
        self.state.save()
        self._refresh_side()
        if first:
            self._say("已载入 %d 张，从第 %d 张开始" % (len(self.samples), self.index + 1))

    def goto(self, index: int) -> None:
        """跳到第 index 张（0 起，命令行 ``--start`` 用）。"""
        self._reload_samples(start=index)

    def _refresh_side(self) -> None:
        """刷新右侧信息与进度。"""
        if not self.samples:
            return
        sample = self.samples[self.index]
        reviewed = self.state.reviewed_count(self.samples)
        total = len(self.samples)
        self.lb_file.setText("%d/%d　%s" % (self.index + 1, total, sample.name))
        mark = "已过目 ✅" if self.state.is_reviewed(sample.name) else "未过目"
        self.lb_meta.setText(
            "%s　｜　%d×%d\n%s" % (mark, self.image_width, self.image_height, sample.caption() or "（meta 无信息）")
        )
        self.list_boxes.blockSignals(True)
        self.list_boxes.clear()
        for position, box in enumerate(self.canvas.boxes, start=1):
            ratio = float(box["h"]) / max(float(box["w"]), 1.0)
            source = "人工" if box.get("source") == "human" else "机器"
            score = " %.2f" % float(box["score"]) if "score" in box else ""
            reason = suspect_reason(box)
            self.list_boxes.addItem(
                "#%d [%s%s] 宽高比 %.2f  %d×%d%s"
                % (position, source, score, ratio, int(box["w"]), int(box["h"]), "　" + reason if reason else "")
            )
        self.list_boxes.setCurrentRow(self.canvas.selected)
        self.list_boxes.blockSignals(False)
        self._refresh_selection()
        percent = reviewed * 100.0 / max(total, 1)
        self.lb_progress.setText(
            "已过目 %d/%d（%.0f%%）｜本张 %d 框" % (reviewed, total, percent, len(self.canvas.boxes))
        )

    def _refresh_selection(self) -> None:
        """刷新"选中框"的质控信息。"""
        index = self.canvas.selected
        if not (0 <= index < len(self.canvas.boxes)):
            self.lb_box_info.setText("-")
            return
        box = self.canvas.boxes[index]
        ratio = float(box["h"]) / max(float(box["w"]), 1.0)
        area = float(box["w"]) * float(box["h"]) / max(self.image_width * self.image_height, 1)
        reason = suspect_reason(box)
        self.lb_box_info.setText(
            "#%d　宽高比 %.2f（目标≈2.0）　占图 %.1f%%　%s"
            % (index + 1, ratio, area * 100, reason or "看起来正常")
        )

    # ---------------------------------------------------------------- 保存
    def _on_boxes_changed(self) -> None:
        """框被改过 → 立刻写盘（防止忘记保存），并标成本张已人工处理。"""
        if not self.samples:
            return
        sample = self.samples[self.index]
        write_labels(sample.label, self.canvas.boxes, self.image_width, self.image_height)
        self._dirty = True
        self.state.mark(sample.name, "human")
        self.state.save()
        self._refresh_side()

    def _on_selection_changed(self, index: int) -> None:
        """选中变化 → 同步右侧列表。"""
        if self.list_boxes.currentRow() != index:
            self.list_boxes.blockSignals(True)
            self.list_boxes.setCurrentRow(index)
            self.list_boxes.blockSignals(False)
        self._refresh_selection()

    def _on_list_row(self, row: int) -> None:
        """点列表选框。"""
        self.canvas.select(row)

    # ---------------------------------------------------------------- 导航
    def _go(self, index: int) -> None:
        """跳到第 index 张（先保存当前张）。"""
        if not self.samples:
            return
        index = max(0, min(index, len(self.samples) - 1))
        if index == self.index:
            self._say("已经是第 %d 张" % (index + 1))
            return
        self._persist_current()
        self.index = index
        self._load_current()

    def _persist_current(self) -> None:
        """离开前把当前张的标签落盘。

        只在**改过**或**已确认**时才写 —— 否则一路翻过去会给每张都刷出一个空 txt，
        看起来像"已经标完了"，很容易误导出脏数据集。
        """
        if not self.samples:
            return
        sample = self.samples[self.index]
        if not self._dirty and not self.state.is_reviewed(sample.name):
            return
        write_labels(sample.label, self.canvas.boxes, self.image_width, self.image_height)

    def on_prev(self) -> None:
        """上一张。"""
        self._go(self.index - 1)

    def on_next(self) -> None:
        """下一张。"""
        self._go(self.index + 1)

    def on_next_unreviewed(self) -> None:
        """跳到下一张未过目的（绕回开头找）。"""
        for offset in range(1, len(self.samples) + 1):
            position = (self.index + offset) % len(self.samples)
            if not self.state.is_reviewed(self.samples[position].name):
                self._go(position)
                return
        self._say("全部 %d 张都过完了 🎉 可以导出数据集了" % len(self.samples))

    # ---------------------------------------------------------------- 标注动作
    def on_confirm(self) -> None:
        """确认本张（框或空都算确认过）并下一张。"""
        if not self.samples:
            return
        sample = self.samples[self.index]
        write_labels(sample.label, self.canvas.boxes, self.image_width, self.image_height)
        self._dirty = True
        source = "human" if any(box.get("source") == "human" for box in self.canvas.boxes) else "auto"
        self.state.mark(sample.name, source)
        self.state.save()
        self._say(
            "已确认 %s（%d 个框，来自%s）"
            % (sample.name, len(self.canvas.boxes), "人工修正" if source == "human" else "机器预标注")
        )
        self._refresh_side()
        if self.index < len(self.samples) - 1:
            self._go(self.index + 1)
        else:
            self._say("这是最后一张，全部处理完了 —— 点「导出数据集」即可")

    def on_no_target(self) -> None:
        """本张无目标（负样本）：清空框并确认。"""
        if not self.samples:
            return
        if self.canvas.boxes:
            self.canvas.push_undo()
            self.canvas.boxes = []
            self.canvas.select(-1)
            self.canvas.update()
        self.on_confirm()

    def on_delete_box(self) -> None:
        """删除选中的框。"""
        if not self.canvas.delete_selected():
            self._say("没有选中的框（点一下框或列表里的一行）", bad=True)

    def on_undo(self) -> None:
        """撤销。"""
        if not self.canvas.undo():
            self._say("没有可撤销的操作", bad=True)

    def on_clear_boxes(self) -> None:
        """清空本张所有框（慎重：要用 Ctrl+Z 可撤销）。"""
        if not self.canvas.boxes:
            self._say("本张本来就没有框")
            return
        self.canvas.push_undo()
        self.canvas.boxes = []
        self.canvas.select(-1)
        self.canvas.update()
        self._on_boxes_changed()
        self._say("已清空本张的框（Ctrl+Z 可撤销）")

    def on_prelabel_one(self) -> None:
        """对当前这张重跑预标注（覆盖现有框，可 Ctrl+Z 撤销）。"""
        if not self.samples:
            return
        sample = self.samples[self.index]
        frames = img_io.imread(sample.image)
        if frames is None:
            self._say("读不了这张图", bad=True)
            return
        boxes = propose_boxes(frames)
        self.canvas.replace_boxes(boxes, source="auto")
        self._on_boxes_changed()
        self._say(
            "预标注完成：%d 个候选框%s（Ctrl+Z 可撤销）"
            % (len(boxes), "" if boxes else "（没把握，交给你手画）")
        )

    def on_prelabel_all(self) -> None:
        """后台批量预标注所有未过目的图。"""
        if self._batch_running:
            self._say("正在批量预标注，请稍候…")
            return
        targets = [sample for sample in self.samples if not self.state.is_reviewed(sample.name)]
        if not targets:
            self._say("所有图都已过目，无需预标注")
            return
        self._batch_running = True
        self._batch_done = 0
        self._batch_total = len(targets)
        self._batch_stop = False
        self._batch_thread = threading.Thread(target=self._prelabel_worker, args=(targets,), daemon=True)
        self._batch_thread.start()
        self._say("开始批量预标注 %d 张…" % len(targets))

    def _prelabel_worker(self, targets: list[Sample]) -> None:
        """后台线程：逐张跑预标注并写标签（不碰 UI）。"""
        for sample in targets:
            if self._batch_stop:
                break
            frame = img_io.imread(sample.image)
            if frame is None:
                self._batch_done += 1
                continue
            height, width = frame.shape[:2]
            write_labels(sample.label, propose_boxes(frame), width, height)
            self._batch_done += 1
        self._batch_running = False

    def _tick(self) -> None:
        """定时刷新批量预标注进度（保证只在主线程动 UI）。"""
        if not self._batch_total:
            return
        if self._batch_running:
            self.lb_status.setText(
                "批量预标注中… %d/%d（可以继续看别的图，跑完会自动刷新）"
                % (self._batch_done, self._batch_total)
            )
            return
        self.lb_status.setText("批量预标注完成：共 %d 张" % self._batch_done)
        self._batch_total = 0
        self._load_current()

    # ---------------------------------------------------------------- 导出
    def on_export(self) -> None:
        """导出 YOLO 数据集（按组 7:2:1 划分）。"""
        reviewed = self.state.reviewed_count(self.samples)
        total = len(self.samples)
        only_reviewed = True
        if reviewed < total:
            answer = QMessageBox.question(
                self,
                "还有未过目的图",
                "已过目 %d/%d 张。\n\n只导出已过目的（推荐）？\n选「No」= 全部导出（未过目的会用机器草稿）"
                % (reviewed, total),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
            only_reviewed = answer == QMessageBox.StandardButton.Yes
        default_dir = self.session.parent / "dataset"
        chosen = QFileDialog.getExistingDirectory(
            self, "选择导出目录", str(default_dir), QFileDialog.Option.ShowDirsOnly
        )
        if not chosen:
            return
        self._persist_current()
        result = export_dataset(
            self.session,
            Path(chosen),
            samples=self.samples,
            only_reviewed=only_reviewed,
            state=self.state,
        )
        counts = result["counts"]
        QMessageBox.information(
            self,
            "导出完成",
            "导出 %d 张：train %d / val %d / test %d\n%s\n\n配置文件：%s\n缺失标签：%d"
            % (
                result["total"],
                counts["train"],
                counts["val"],
                counts["test"],
                result["root"],
                result["yaml"],
                result["missing_labels"],
            ),
        )
        self._say("已导出到 %s（data.yaml 可直接给训练脚本）" % result["root"])

    def on_open_dir(self) -> None:
        """在文件管理器里打开会话目录（Windows）。"""
        with contextlib.suppress(Exception):
            os.startfile(str(self.session))

    def _say(self, message: str, bad: bool = False) -> None:
        """状态栏提示。"""
        self.lb_status.setText(("⚠ " if bad else "") + message)

    def closeEvent(self, event: Any) -> None:  # noqa: N802
        """关窗前保存进度（并停掉后台批量任务）。"""
        self._batch_stop = True
        with contextlib.suppress(Exception):
            self._persist_current()
            self.state.index = self.index
            self.state.save()
        super().closeEvent(event)


def find_latest_session(root: Path) -> Path | None:
    """找"图片最多"的会话目录（``root`` 自己就是会话目录时也认）。"""
    candidates = [root] + [path for path in root.glob("*") if path.is_dir()]
    best: Path | None = None
    best_count = 0
    for path in candidates:
        try:
            count = sum(1 for item in path.iterdir() if item.suffix.lower() in (".jpg", ".jpeg", ".png"))
        except OSError:
            continue
        if count > best_count:
            best, best_count = path, count
    if best is not None:
        return best
    return root if root.is_dir() else None


def main() -> int:
    """入口。"""
    parser = argparse.ArgumentParser(description="黑色圆柱标注器（PyQt6）")
    parser.add_argument(
        "folder",
        nargs="?",
        default="",
        help="会话目录（位置参数，方便把文件夹直接拖到 run_label_desktop.bat 上）",
    )
    parser.add_argument("--session", default="", help="会话目录（默认自动找最新的）")
    parser.add_argument("--root", default="capture_data", help="自动找会话时在哪个目录下找")
    parser.add_argument("--start", type=int, default=-1, help="从第几张开始（1 起；默认接着上次）")
    parser.add_argument("--shot", default="", help="启动后自动截图到该路径（验证界面用）")
    parser.add_argument("--shot-delay", type=float, default=4.0, help="自动截图延迟秒数")
    args = parser.parse_args()

    requested = args.session or args.folder
    session = Path(requested) if requested else find_latest_session(Path(args.root))
    if session is None or not session.is_dir():
        print("找不到会话目录：%s（用 --session 指定，或把文件夹拖到启动器上）" % (requested or args.root))
        return 1

    app = QApplication(sys.argv)
    app.setStyleSheet(QSS)
    window = LabelWindow(session, args)
    window.show()
    if args.start > 1:
        window.goto(args.start - 1)

    if args.shot:
        def shoot() -> None:
            """截图后退出（无人值守验证用）。"""
            window.grab().save(args.shot)
            print("screenshot saved: %s" % args.shot)
            app.quit()

        QTimer.singleShot(int(args.shot_delay * 1000), shoot)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
