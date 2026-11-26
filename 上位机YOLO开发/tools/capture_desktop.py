#!/usr/bin/env python3
"""capture_desktop.py — 数据采集台 · **PC 桌面版**（PyQt6，相机 USB 直连笔记本）

为什么有这个版本（需求方 2026-09-20 定的方案）：
  * 相机 USB 线接**笔记本**，物理仍装在车上原来的侧装位（要用时转 base 轴朝前）；
  * 不推流、不做 Web，本地直接显示 —— 延迟更低、界面更像正经工具；
  * 标定完全等价（内参与主机无关；外参只取决于相机相对车体的几何，安装位没变）。

与 `capture_ui.py`（板上浏览器版）共用 `capture_core.py` 的矩阵 / 命名 / 进度 / 检测 / 画质逻辑。

用法
----
::

    python capture_desktop.py                        # 自动找相机
    python capture_desktop.py --device 1             # 指定设备号
    python capture_desktop.py --outdir D:/cap_data   # 指定数据目录
    python capture_desktop.py --fake                 # 没有相机时：合成帧源，用来验证界面
    python capture_desktop.py --exposure 100         # 启动即锁定曝光

快捷键：空格/回车=拍摄　B=连拍　N=下一组　P=上一组　S=跳过本组　D=删上一张
        R=重拍上一张　C=锁定曝光　1~7=按距离档跳转　F11=全屏
"""

from __future__ import annotations

import argparse
import contextlib
import sys
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from capture_core import (
    DEFAULT_BASE_DEG,
    DEFAULT_F_PX,
    DEFAULT_HEIGHT,
    DEFAULT_WIDTH,
    Camera,
    Session,
    SoftwareAdjust,
    apply_software_adjust,
    build_matrix,
    detect_cylinder,
    device_label,
    draw_overlay,
    estimate_distance_mm,
    fix_auto_white_balance,
    list_cameras,
    quality_metrics,
    read_controls,
)
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QImage, QKeySequence, QPixmap, QShortcut
from PyQt6.QtWidgets import (
    QApplication,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

#: 控件名 → 中文标签（「查看相机参数」用同一套名字）
CONTROL_LABEL_CN: dict[str, str] = {
    "AUTO_EXPOSURE": "自动曝光",
    "EXPOSURE": "曝光",
    "GAIN": "增益",
    "BRIGHTNESS": "亮度",
    "CONTRAST": "对比度",
    "SATURATION": "饱和度",
    "HUE": "色调H",
    "SHARPNESS": "锐度",
    "GAMMA": "伽马",
    "WB_TEMPERATURE": "白平衡K",
    "AUTO_WB": "自动白平衡",
}

#: 深色主题（Qt 里中文没问题，不像 OpenCV putText 只能画 ASCII）
QSS = """
QMainWindow, QWidget { background:#11151c; color:#e6edf3; font-size:13px; }
QGroupBox { border:1px solid #2a323d; border-radius:8px; margin-top:14px; padding:8px; background:#1c232c; }
QGroupBox::title { subcontrol-origin: margin; left:10px; padding:0 6px; color:#8b98a5; }
QPushButton { background:#21262d; border:1px solid #30363d; border-radius:6px; padding:6px 10px; }
QPushButton:hover { background:#30363d; }
QPushButton:pressed { background:#3d444d; }
QPushButton#primary { background:#238636; border-color:#2ea043; font-weight:600; }
QPushButton#danger { background:#8b1f1f; border-color:#b03a3a; }
QLabel#big { font-size:16px; font-weight:600; color:#7ee787; }
QLabel#hint { color:#c9d1d9; }
QLabel#muted { color:#8b98a5; }
QLabel#video { background:#000; border:1px solid #2a323d; border-radius:6px; }
QLineEdit, QSpinBox, QComboBox { background:#0d1117; border:1px solid #30363d; border-radius:5px; padding:4px; }
QSlider::groove:horizontal { height:5px; background:#30363d; border-radius:2px; }
QSlider::handle:horizontal { width:13px; background:#58a6ff; border-radius:6px; margin:-5px 0; }
QScrollArea { border:none; }
"""


class FakeCamera:
    """合成帧源：本机没接相机时用它验证界面（灰底 + 一个缓慢移动的黑柱）。

    接口与 ``capture_core.Camera`` 保持一致，可直接替换。
    """

    def __init__(self, width: int = DEFAULT_WIDTH, height: int = DEFAULT_HEIGHT) -> None:
        self.width = width
        self.height = height
        self.frames = 0
        self.fps = 0.0
        self.error = ""
        self._t0 = time.perf_counter()
        self._count = 0
        self._phase = 0.0

    def read(self) -> np.ndarray | None:
        """造一帧：浅灰底 + 深色圆柱（随时间左右移动、远近变化）。"""
        self._phase += 0.02
        frame = np.full((self.height, self.width, 3), 205, dtype=np.uint8)
        frame[: self.height // 4, :] = 150  # 顶部深一点，模拟远处背景
        scale = 1.0 + 0.35 * np.sin(self._phase)
        bar_h = int(100 * scale * self.width / 1280.0)
        bar_w = int(bar_h / 2)
        cx = int(self.width * (0.5 + 0.28 * np.sin(self._phase * 0.7)))
        cy = int(self.height * 0.72)
        x0, x1 = cx - bar_w // 2, cx + bar_w // 2
        y0, y1 = cy - bar_h, cy
        cv2.rectangle(frame, (x0, y0), (x1, y1), (18, 18, 18), -1)
        cv2.ellipse(frame, (cx, y0), (bar_w // 2, max(2, bar_w // 6)), 0, 0, 360, (40, 40, 40), -1)
        self.frames += 1
        self._count += 1
        now = time.perf_counter()
        if now - self._t0 >= 1.0:
            self.fps = self._count / (now - self._t0)
            self._t0 = now
            self._count = 0
        return frame

    def info(self) -> dict[str, Any]:
        """假装是真相机（字段与 Camera.info 对齐）。"""
        return {
            "open": True,
            "width": self.width,
            "height": self.height,
            "fps": round(self.fps, 1),
            "fourcc": "FAKE",
            "exposure": 100.0,
            "auto_exposure": 1.0,
            "gain": 0.0,
            "brightness": 0.0,
            "contrast": 32.0,
            "wb_temperature": 4600.0,
            "buffersize": 0.0,
            "backend": "FAKE",
        }

    def set_control(self, name: str, value: float) -> bool:
        """假相机：假装设置成功。"""
        return True

    def lock_exposure(self, exposure: int, gain: int = 0, wb: bool = True) -> list[str]:
        """假相机：返回一条说明。"""
        return ["fake: 曝光已锁 %d（合成帧源，仅用于界面验证）" % exposure]

    def unlock_exposure(self) -> list[str]:
        """假相机。"""
        return ["fake: 已恢复自动曝光"]

    def set_wb_temperature(self, kelvin: int) -> list[str]:
        """假相机。"""
        return ["fake: 白平衡 %dK" % kelvin]

    def open(self) -> bool:
        """假相机永远打得开。"""
        return True

    def close(self) -> None:
        """假相机无需释放。"""
        return


class NullCamera:
    """占位相机：**还没打开 / 正在打开**时顶上采集线程（``read()`` 永远返回 None）。

    为什么需要它：打开相机可能要几秒、设备卡住时甚至无限期阻塞（详见
    ``capture_core.OPEN_TIMEOUT``），所以"打开相机"必须放到后台线程去做；
    等待期间用这个占位对象让界面照常刷新、按钮照常能点。
    """

    def __init__(
        self, width: int = DEFAULT_WIDTH, height: int = DEFAULT_HEIGHT, note: str = "正在打开相机…"
    ) -> None:
        self.width = width
        self.height = height
        self.device = ""
        self.error = note
        self.fps = 0.0
        self.note = note
        self.backend_used = ""

    def read(self) -> np.ndarray | None:
        """占位相机没有画面。"""
        return None

    def info(self) -> dict[str, Any]:
        """告诉界面：还没打开，并说明原因。"""
        return {"open": False, "error": self.note}

    def set_control(self, name: str, value: float) -> bool:
        """没相机可设。"""
        return False

    def lock_exposure(self, exposure: int, gain: int = 0, wb: bool = True) -> list[str]:
        """没相机可锁。"""
        return ["相机未打开"]

    def unlock_exposure(self) -> list[str]:
        """没相机可解锁。"""
        return ["相机未打开"]

    def open(self) -> bool:
        """占位相机打不开（真打开由后台线程负责）。"""
        return False

    def close(self) -> None:
        """无需释放。"""
        return None


class CaptureEngine:
    """后台采集线程：取帧 → （降频）检测与画质 → 发布最新原始帧与结果。

    与板上浏览器版同构（先按 640 宽做检测，否则 720p 全分辨率很贵）。
    """

    def __init__(self, camera: Any, work_width: int, detect_every: int, quality_every: int) -> None:
        self.camera = camera
        self.work_width = work_width
        self.detect_every = max(1, detect_every)
        self.quality_every = max(1, quality_every)
        self.lock = threading.Lock()
        self.raw: np.ndarray | None = None
        self.seq = 0
        self.detection: dict[str, Any] | None = None
        self.metrics: dict[str, Any] = {}
        #: 相机状态快照（由**采集线程**定期刷新，主线程只读这个缓存）
        #: —— 界面上每 120ms 去调 camera.info() 会做十几次 cap.get()，
        #: 设备一旦被搞乱/卡住，主线程就卡在驱动调用里 → 整个界面"啥都动不了"。
        self.cam_info: dict[str, Any] = {}
        self.show_detect = True
        self.show_lines = True
        self.show_quality = True
        self.running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        """采集循环。"""
        tick = 0
        misses = 0
        while self.running:
            frame = self.camera.read()
            if frame is None:
                misses += 1
                if misses % 20 == 0:
                    # 没画面时也要让界面知道"为什么没有画面"（占位相机/设备异常）
                    self.cam_info = self.camera.info()
                time.sleep(0.03)
                continue
            misses = 0
            tick += 1
            detection = self.detection
            if self.show_detect and tick % self.detect_every == 0:
                detection = detect_cylinder(frame, self.work_width)
            metrics = self.metrics
            if tick % self.quality_every == 0:
                metrics = quality_metrics(frame)
            with self.lock:
                self.raw = frame
                self.seq += 1
                self.detection = detection
                self.metrics = metrics
            if tick % 15 == 0:
                # 相机状态只在**采集线程**里读（cap.get 可能阻塞，绝不能放主线程）
                self.cam_info = self.camera.info()

    def set_camera(self, camera: Any) -> None:
        """切换相机（设备下拉框用）：换掉采集线程正在读的对象并清掉旧帧。"""
        with self.lock:
            self.camera = camera
            self.raw = None
            self.detection = None
            self.metrics = {}
            self.cam_info = {}

    def snapshot(self, timeout: float = 1.0) -> np.ndarray | None:
        """拍照用：取**最新一帧**，等采集线程出新帧（**绝不自己读相机**）。

        老实现是 ``self.camera.read()`` —— 那是在**主线程**里读相机，设备一卡住
        界面就跟着卡死（2026-09-20 事故）。现在改成等采集线程发布的帧：
        最多等 ``timeout`` 秒；等不到就把手上最新那帧交出去（宁可重复一帧，也不要卡界面）。
        """
        with self.lock:
            start_seq = self.seq
            latest = self.raw
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            with self.lock:
                if self.seq != start_seq and self.raw is not None:
                    return self.raw.copy()
            time.sleep(0.01)
        return None if latest is None else latest.copy()

    def view(self, f_px: float) -> np.ndarray | None:
        """预览用：取最新帧并叠加上去（给界面显示）。"""
        with self.lock:
            raw = self.raw
            detection = self.detection
            metrics = dict(self.metrics)
        if raw is None:
            return None
        return draw_overlay(
            raw,
            detection if self.show_detect else None,
            metrics,
            f_px=f_px,
            lines=self.show_lines,
            quality_text=self.show_quality,
        )

    def stop(self) -> None:
        """停止采集线程。"""
        self.running = False


class MainWindow(QMainWindow):
    """采集台主窗口。"""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__()
        self.args = args
        self.matrix = build_matrix()
        self.f_px = args.f_px
        self.burst = 3
        # 相机设备扫描：后台线程跑，结果由 _tick 取走填下拉框
        self._devices: list[dict[str, Any]] = []
        self._scan_result: list[dict[str, Any]] | None = None
        self._scan_error = ""
        self._scanning = False
        self._filling = False
        self._controls_text = ""

        # 软件后处理参数（**所有滑块都走这里**，且会写进保存的照片）
        self.software = SoftwareAdjust()
        #: 后台任务的结果暂存区（后台线程只写、主线程在 _tick 里取走并处理）
        self._pending: dict[str, Any] = {}
        self._real_device = str(args.device)
        # ★启动**不阻塞界面**：先挂占位相机，真正的打开丢给后台线程。
        #   设备卡住时打开会挂很久（实测 >50s），放在主线程就是"一启动就死"。
        if args.fake:
            self.camera: Any = FakeCamera(args.width, args.height)
        else:
            self.camera = NullCamera(args.width, args.height, "正在打开相机…")
        self.session = Session(Path(args.outdir), self.matrix)
        self.session.state.base_deg = int(args.base_deg)
        self.engine = CaptureEngine(
            self.camera, args.work_width, args.detect_every, args.quality_every
        )

        self._build_ui()
        self._bind_shortcuts()

        if args.exposure > 0:
            self.camera.lock_exposure(args.exposure)
            self.session.state.exposure = args.exposure
            self.session.save()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(120)

        if not self.args.fake:
            # ⚠️ **启动路径零写入**（需求方 2026-09-20 要求）：不设曝光、不设饱和度、
            # 不恢复任何"安全默认值"，相机是什么参数就用什么参数。
            # 历史教训：以前这里调用过 apply_safe_defaults()，等于每次启动都改用户的相机设置。
            self._say("正在打开相机 %s…（后台打开，界面可以照常操作）" % self._real_device)
            self._start_open(self._real_device, initial=True)
        else:
            self._say("合成帧源模式（--fake）：没有真实相机")

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        """搭界面：左边画面，右边控制面板。"""
        self.setWindowTitle("数据采集台 · PC 版")
        self.resize(1680, 980)
        splitter = QSplitter(Qt.Orientation.Horizontal)

        # ---- 左：画面 + 一排按钮 ----
        left = QWidget()
        left_box = QVBoxLayout(left)
        left_box.setContentsMargins(8, 8, 4, 8)
        self.video = QLabel("等待画面…")
        self.video.setObjectName("video")
        self.video.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.video.setMinimumSize(640, 360)
        self.video.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        left_box.addWidget(self.video, 1)

        bar = QHBoxLayout()
        bar.addWidget(self._btn("拍摄 (空格)", self.on_shoot, primary=True))
        bar.addWidget(self._btn("连拍", self.on_burst))
        bar.addWidget(self._btn("重拍上一张 (R)", self.on_reshoot))
        bar.addWidget(self._btn("删除上一张 (D)", self.on_delete_last))
        bar.addWidget(self._btn("全屏 (F11)", self.on_fullscreen))
        bar.addStretch(1)
        left_box.addLayout(bar)

        ov = QHBoxLayout()
        ov.addWidget(QLabel("叠加："))
        self.cb_detect: QPushButton = self._btn(
            "黑柱框", lambda: self._toggle("show_detect", self.cb_detect)
        )
        self.cb_lines: QPushButton = self._btn(
            "辅助线", lambda: self._toggle("show_lines", self.cb_lines)
        )
        self.cb_quality: QPushButton = self._btn(
            "画质文字", lambda: self._toggle("show_quality", self.cb_quality)
        )
        for widget in (self.cb_detect, self.cb_lines, self.cb_quality):
            ov.addWidget(widget)
        ov.addStretch(1)
        left_box.addLayout(ov)

        # ---- 右：控制面板（可滚动）----
        panel = QWidget()
        panel_box = QVBoxLayout(panel)
        panel_box.setContentsMargins(4, 8, 8, 8)
        panel_box.addWidget(self._group_next())
        panel_box.addWidget(self._group_shoot())
        panel_box.addWidget(self._group_camera())
        panel_box.addWidget(self._group_diag())
        panel_box.addWidget(self._group_progress())
        panel_box.addWidget(self._group_last())
        panel_box.addStretch(1)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        scroll.setMinimumWidth(430)
        scroll.setMaximumWidth(520)

        splitter.addWidget(left)
        splitter.addWidget(scroll)
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 0)
        self.setCentralWidget(splitter)
        self._status("就绪")

    def _btn(
        self, text: str, slot: Any, primary: bool = False, danger: bool = False
    ) -> QPushButton:
        """造一个按钮。"""
        button = QPushButton(text)
        button.clicked.connect(slot)
        if primary:
            button.setObjectName("primary")
        if danger:
            button.setObjectName("danger")
        return button

    def _group_next(self) -> QGroupBox:
        """「下一组」卡片：摆圆柱 / 摆车 / 光照 三联提示。"""
        box = QGroupBox("下一组（拍摄计划）")
        layout = QVBoxLayout(box)
        self.lb_index = QLabel("第 1 / 1 组")
        self.lb_index.setObjectName("muted")
        self.lb_label = QLabel("…")
        self.lb_label.setObjectName("big")
        self.lb_place = QLabel("-")
        self.lb_car = QLabel("-")
        self.lb_light = QLabel("-")
        self.lb_file = QLabel("-")
        self.lb_file.setObjectName("muted")
        for widget in (
            self.lb_index,
            self.lb_label,
            self.lb_place,
            self.lb_car,
            self.lb_light,
            self.lb_file,
        ):
            widget.setWordWrap(True)
            layout.addWidget(widget)

        row1 = QHBoxLayout()
        row1.addWidget(self._btn("← 上一组 (P)", lambda: self.on_nav(-1)))
        row1.addWidget(self._btn("下一组 → (N)", lambda: self.on_nav(1)))
        row1.addWidget(self._btn("跳到下一个待拍", self.on_next_pending))
        layout.addLayout(row1)

        row2 = QHBoxLayout()
        row2.addWidget(self._btn("标记完成 (回车)", lambda: self.on_mark("done"), primary=True))
        row2.addWidget(self._btn("跳过本组 (S)", lambda: self.on_mark("skipped")))
        row2.addWidget(self._btn("重置本组计数", self.on_reset_group))
        layout.addLayout(row2)

        row3 = QHBoxLayout()
        row3.addWidget(QLabel("跳到组号"))
        self.sp_jump = QSpinBox()
        self.sp_jump.setRange(1, len(self.matrix))
        row3.addWidget(self.sp_jump)
        row3.addWidget(self._btn("跳", self.on_jump))
        row3.addWidget(QLabel("或距离"))
        self.cb_dist = QComboBox()
        self.cb_dist.addItems(
            [str(d) for d in (250, 400, 600, 800, 1000, 1300, 1500, 200, 300, 500)]
        )
        row3.addWidget(self.cb_dist)
        row3.addWidget(self._btn("跳", self.on_jump_distance))
        layout.addLayout(row3)

        row4 = QHBoxLayout()
        row4.addWidget(QLabel("base 角度(°)"))
        self.sp_base = QSpinBox()
        self.sp_base.setRange(-360, 360)
        self.sp_base.setValue(int(self.session.state.base_deg))
        self.sp_base.valueChanged.connect(self.on_base_changed)
        row4.addWidget(self.sp_base)
        hint = QLabel("侧装相机朝前的角度，写进 meta.csv")
        hint.setObjectName("muted")
        row4.addWidget(hint)
        layout.addLayout(row4)
        return box

    def _group_shoot(self) -> QGroupBox:
        """拍摄面板。"""
        box = QGroupBox("拍摄")
        layout = QVBoxLayout(box)
        row = QHBoxLayout()
        row.addWidget(QLabel("本组连拍"))
        self.sp_burst = QSpinBox()
        self.sp_burst.setRange(1, 20)
        self.sp_burst.setValue(self.burst)
        row.addWidget(self.sp_burst)
        row.addWidget(QLabel("张"))
        row.addWidget(self._btn("拍 1 张", self.on_shoot, primary=True))
        row.addWidget(self._btn("连拍", self.on_burst, primary=True))
        layout.addLayout(row)
        self.ed_note = QLineEdit()
        self.ed_note.setPlaceholderText("备注（写进 meta.csv）")
        layout.addWidget(self.ed_note)
        self.lb_msg = QLabel(" ")
        self.lb_msg.setWordWrap(True)
        layout.addWidget(self.lb_msg)
        return box

    def _group_camera(self) -> QGroupBox:
        """相机控制面板（含设备下拉框）。"""
        box = QGroupBox("相机")
        grid = QGridLayout(box)

        self.lb_cam = QLabel("-")
        self.lb_cam.setObjectName("muted")
        grid.addWidget(self.lb_cam, 0, 0, 1, 3)

        picker = QHBoxLayout()
        picker.addWidget(QLabel("相机设备"))
        self.cb_device = QComboBox()
        self.cb_device.setMinimumWidth(200)
        self.cb_device.setToolTip("插着多台相机时在这里选；切换后预览与拍照立即改用新相机")
        self.cb_device.currentIndexChanged.connect(self.on_device_picked)
        picker.addWidget(self.cb_device, 1)
        picker.addWidget(self._btn("扫描/刷新", self.on_refresh_devices))
        grid.addLayout(picker, 1, 0, 1, 3)

        self.lb_scan = QLabel("点「扫描/刷新」列出可用相机（插拔相机后请重新扫描）")
        self.lb_scan.setObjectName("muted")
        self.lb_scan.setWordWrap(True)
        grid.addWidget(self.lb_scan, 2, 0, 1, 3)

        # ★2026-09-20 需求方决定：**相机原图进，六条滑块全部走后处理**。
        # 起因：硬件层面设曝光/增益/饱和度在这台 USB 相机上"根本没有任何效果"；
        # 而且启动时写相机参数会改掉用户觉得好用的默认值（还把自动白平衡写坏过一次）。
        # 所以启动零写入，一切调整都用 OpenCV 在这里做，并**写进保存的照片**。
        self.sl_exp, self.sp_exp, _ = self._slider_row(
            grid, 3, "曝光（软件·影响照片）", -100, 100, 0, self.on_soft_exposure
        )
        self.sl_sat, self.sp_sat, _ = self._slider_row(
            grid, 4, "饱和度（软件·影响照片）", 0, 200, 100, self.on_soft_saturation
        )
        self.sl_bri, self.sp_bri, _ = self._slider_row(
            grid, 5, "亮度（软件·影响照片）", -100, 100, 0, self.on_soft_brightness
        )
        self.sl_con, self.sp_con, _ = self._slider_row(
            grid, 6, "对比度（软件·影响照片）", 50, 200, 100, self.on_soft_contrast
        )
        self.sl_wb, self.sp_wb, _ = self._slider_row(
            grid, 7, "色温（软件·负冷正暖）", -100, 100, 0, self.on_soft_temperature
        )
        self.sl_tint, self.sp_tint, _ = self._slider_row(
            grid, 8, "色调（软件·负绿正品红）", -100, 100, 0, self.on_soft_tint
        )

        # 按钮分两行：五个塞一行会超出右侧面板宽度（出现横向滚动条，末一个按钮看不到）
        row1 = QHBoxLayout()
        row1.addWidget(self._btn("一键锁定曝光 (C)", self.on_lock_exposure, primary=True))
        row1.addWidget(self._btn("修复偏色（开自动白平衡）", self.on_fix_awb))
        row1.addWidget(self._btn("重开相机", self.on_reopen))
        grid.addLayout(row1, 9, 0, 1, 3)

        row2 = QHBoxLayout()
        row2.addWidget(self._btn("查看相机参数（只读）", self.on_show_controls))
        row2.addWidget(self._btn("重置软件调整", self.on_reset_software))
        grid.addLayout(row2, 10, 0, 1, 3)

        self.lb_controls = QLabel(
            "相机原图进、不写相机任何参数；六条滑块全部走 OpenCV 后处理，并写进保存的照片"
        )
        self.lb_controls.setObjectName("muted")
        self.lb_controls.setWordWrap(True)
        # ★必须放下一行：老代码把按钮行和这个说明标签都塞在第 9 行，两者会**叠在一起**
        grid.addWidget(self.lb_controls, 11, 0, 1, 3)
        return box

    def _slider_row(
        self,
        grid: QGridLayout,
        row: int,
        name: str,
        low: int,
        high: int,
        value: int,
        slot: Any,
        step: int = 1,
    ) -> tuple[QSlider, QSpinBox, QLabel]:
        """造一行「标签 + 滑块 + 数字框」；标签一起返回，探测后要变灰/加说明。"""
        label = QLabel(name)
        grid.addWidget(label, row, 0)
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(low, high)
        slider.setSingleStep(step)
        slider.setValue(value)
        grid.addWidget(slider, row, 1)
        spin = QSpinBox()
        spin.setRange(low, high)
        spin.setSingleStep(step)
        spin.setValue(value)
        grid.addWidget(spin, row, 2)
        slider.valueChanged.connect(spin.setValue)
        spin.valueChanged.connect(slider.setValue)
        spin.valueChanged.connect(slot)
        return slider, spin, label

    def _group_diag(self) -> QGroupBox:
        """画面诊断面板。"""
        box = QGroupBox("画面诊断")
        grid = QGridLayout(box)
        self.lb_mean = QLabel("-")
        self.lb_over = QLabel("-")
        self.lb_sharp = QLabel("-")
        self.lb_verdict = QLabel("-")
        self.lb_height = QLabel("未检出")
        self.lb_dist = QLabel("-")
        rows = (
            ("亮度均值", self.lb_mean),
            ("过曝像素占比", self.lb_over),
            ("清晰度（拉普拉斯方差）", self.lb_sharp),
            ("判定", self.lb_verdict),
            ("黑柱像素高度", self.lb_height),
            ("估算距离（粗估，标定后替换 f_px）", self.lb_dist),
        )
        for index, (name, widget) in enumerate(rows):
            grid.addWidget(QLabel(name), index, 0)
            widget.setStyleSheet("font-weight:600")
            grid.addWidget(widget, index, 1)
        return box

    def _group_progress(self) -> QGroupBox:
        """进度与会话面板。"""
        box = QGroupBox("进度")
        layout = QVBoxLayout(box)
        self.lb_session = QLabel("-")
        self.lb_groups = QLabel("-")
        self.lb_shots = QLabel("-")
        for widget in (self.lb_session, self.lb_groups, self.lb_shots):
            layout.addWidget(widget)
        row = QHBoxLayout()
        row.addWidget(self._btn("打开数据目录", self.on_open_dir))
        row.addWidget(self._btn("打开 meta.csv", self.on_open_meta))
        row.addWidget(self._btn("导出 zip", self.on_export_zip))
        layout.addLayout(row)
        row2 = QHBoxLayout()
        self.ed_session = QLineEdit()
        self.ed_session.setPlaceholderText("新会话名（留空=时间戳）")
        row2.addWidget(self.ed_session)
        row2.addWidget(self._btn("新建会话", self.on_new_session, danger=True))
        layout.addLayout(row2)
        return box

    def _group_last(self) -> QGroupBox:
        """上一张回看面板。"""
        box = QGroupBox("上一张（回看 / 重拍）")
        layout = QVBoxLayout(box)
        self.lb_last_img = QLabel("还没有照片")
        self.lb_last_img.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lb_last_img.setMinimumHeight(150)
        self.lb_last_img.setStyleSheet(
            "background:#0d1117;border:1px solid #30363d;border-radius:6px;"
        )
        layout.addWidget(self.lb_last_img)
        self.lb_last_name = QLabel("-")
        self.lb_last_name.setObjectName("muted")
        self.lb_last_name.setWordWrap(True)
        layout.addWidget(self.lb_last_name)
        row = QHBoxLayout()
        row.addWidget(self._btn("重拍这一张 (R)", self.on_reshoot, primary=True))
        row.addWidget(self._btn("删除这一张 (D)", self.on_delete_last))
        layout.addLayout(row)
        return box

    def _bind_shortcuts(self) -> None:
        """键盘快捷键。"""
        pairs = (
            ("Space", self.on_shoot),
            ("Return", self.on_shoot),
            ("B", self.on_burst),
            ("N", lambda: self.on_nav(1)),
            ("P", lambda: self.on_nav(-1)),
            ("S", lambda: self.on_mark("skipped")),
            ("D", self.on_delete_last),
            ("R", self.on_reshoot),
            ("C", self.on_lock_exposure),
            ("F11", self.on_fullscreen),
        )
        for key, slot in pairs:
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.activated.connect(slot)
        for index, distance in enumerate((250, 400, 600, 800, 1000, 1300, 1500), start=1):
            shortcut = QShortcut(QKeySequence(str(index)), self)
            shortcut.activated.connect(lambda d=distance: self.on_jump_distance(d))

    # ------------------------------------------------- 后台打开相机（不卡界面）
    def _start_open(self, device: str, initial: bool = False) -> None:
        """在**后台线程**里打开相机（打开可能耗时几秒甚至挂住，绝不能放主线程）。"""
        if self._pending.get("opening"):
            self._say("相机正在打开中，请稍候…")
            return
        self._pending["opening"] = True
        threading.Thread(
            target=self._open_worker, args=(str(device), initial), daemon=True
        ).start()

    def _open_worker(self, device: str, initial: bool) -> None:
        """后台线程：打开相机（含启动时的设备号自动探测），结果交给 _tick 应用。"""
        camera = Camera(
            device, self.args.width, self.args.height, self.args.buffersize, self.args.backend
        )
        note = ""
        if not camera.info().get("open") and initial:
            # 插上 USB 相机后设备号不一定是 0：自动往后试几个（每个都限时，不会挂死）
            note = "设备 %s 打不开，自动往后试…" % device
            start = 1
            for index in range(start, 5):
                if str(index) == device:
                    continue
                candidate = Camera(
                    str(index),
                    self.args.width,
                    self.args.height,
                    self.args.buffersize,
                    self.args.backend,
                )
                if candidate.info().get("open"):
                    with contextlib.suppress(Exception):
                        camera.close()
                    camera = candidate
                    note = ""
                    break
                with contextlib.suppress(Exception):
                    candidate.close()
        self._pending["camera"] = camera
        self._pending["open_note"] = note

    def _apply_pending_open(self) -> None:
        """主线程：把后台打开的相机换上（只在 _tick 里调用）。"""
        camera = self._pending.pop("camera", None)
        if camera is None:
            return  # 后台还在打开中，界面继续照常响应
        note = str(self._pending.pop("open_note", ""))
        self._pending.pop("opening", None)
        ok = bool(camera.info().get("open"))
        old = self.engine.camera
        self.camera = camera
        self.engine.set_camera(camera)
        if old is not None and old is not camera:
            threading.Thread(target=old.close, daemon=True).start()  # 关也放后台（可能慢）
        if ok:
            self._say(
                "相机就绪：设备 %s（%s）—— 未改动相机任何参数"
                % (getattr(camera, "device", "?"), camera.backend_used or "?")
            )
        else:
            self._say("相机打不开：%s%s" % (camera.error, ("　" + note) if note else ""), bad=True)

    # ------------------------------------------------------------- 定时刷新
    def _tick(self) -> None:
        """刷新画面与状态（每 120ms）。"""
        self._apply_scan_result()
        self._apply_pending_open()
        view = self.engine.view(self.f_px)
        if view is not None:
            self._show_frame(apply_software_adjust(view, self.software))

        index = self.session.state.current
        group = self.matrix[index]
        item = self.session.state.group_state(group.gid, group.target_shots)
        state_cn = {"pending": "待拍", "done": "已完成", "skipped": "已跳过"}.get(
            item["state"], item["state"]
        )
        self.lb_index.setText("第 %d / %d 组   [%s]" % (index + 1, len(self.matrix), state_cn))
        self.lb_label.setText(group.label())
        self.lb_place.setText("【摆圆柱】%s" % group.place_hint)
        self.lb_car.setText("【摆车】%s" % group.car_hint)
        self.lb_light.setText("【光照】%s" % group.light_hint)
        self.lb_file.setText(
            "本组 %d/%d 张 ｜ 下一张：%s"
            % (item["done"], item["target"], self.session.filename(group))
        )

        # ★读**采集线程缓存的**相机状态，绝不在这里碰相机对象：
        #   camera.info() 内部是十几次 cap.get()，设备一卡住主线程就跟着卡死（"啥都动不了"）
        info = dict(self.engine.cam_info)
        if not info:
            info = {"open": False, "error": "正在读取相机状态…"}
        if info.get("open"):
            self.lb_cam.setText(
                "%dx%d %s ｜ %.1f fps ｜ %s ｜ 曝光 %s"
                % (
                    info.get("width", 0),
                    info.get("height", 0),
                    info.get("fourcc", "?"),
                    info.get("fps", 0.0),
                    info.get("backend", "?"),
                    info.get("exposure", "?"),
                )
            )
        else:
            self.lb_cam.setText("相机未打开：%s" % info.get("error", ""))

        metrics = dict(self.engine.metrics)
        self.lb_mean.setText(str(metrics.get("mean", "-")))
        self.lb_over.setText("%.1f%%" % (float(metrics.get("over_ratio", 0)) * 100))
        self.lb_sharp.setText(str(metrics.get("sharpness", "-")))
        verdict = str(metrics.get("verdict", ""))
        self.lb_verdict.setText(str(metrics.get("verdict_cn", "-")))
        self.lb_verdict.setStyleSheet(
            "font-weight:600;color:%s" % ("#7ee787" if verdict == "ok" else "#ff7b72")
        )
        # 偏绿自检提示（只读统计；相机自动白平衡被关掉时画面会明显偏绿 —— 2026-09-20 事故）
        if metrics.get("green_cast") and "偏绿" not in self.lb_cam.text():
            self.lb_cam.setText(self.lb_cam.text() + "　｜　画面偏绿？点「修复偏色」")
        detection = self.engine.detection
        if detection:
            self.lb_height.setText("%d px" % detection["h"])
            self.lb_dist.setText("%.0f mm" % estimate_distance_mm(detection["h"], self.f_px))
        else:
            self.lb_height.setText("未检出")
            self.lb_dist.setText("-")

        summary = self.session.state.summary(self.matrix)
        self.lb_session.setText("会话：%s" % self.session.state.name)
        self.lb_groups.setText(
            "组：%d/%d（跳过 %d，待拍 %d）"
            % (
                summary["groups_done"],
                summary["groups_total"],
                summary["groups_skipped"],
                summary["groups_pending"],
            )
        )
        self.lb_shots.setText("张数：%d/%d" % (summary["shots"], summary["shots_target"]))

        last = self.session.state.files[-1] if self.session.state.files else None
        if last:
            self.lb_last_name.setText(
                "%s ｜ %s ｜ base %s° ｜ %s"
                % (last["filename"], last["gid"], last.get("base_deg", "-"), last["shot_time"])
            )
            if self.lb_last_img.property("shown") != last["filename"]:
                thumb = self.session.thumbs / str(last["filename"])
                if thumb.exists():
                    pixmap = QPixmap(str(thumb))
                    if not pixmap.isNull():
                        self.lb_last_img.setPixmap(
                            pixmap.scaledToWidth(380, Qt.TransformationMode.SmoothTransformation)
                        )
                        self.lb_last_img.setProperty("shown", last["filename"])
        else:
            self.lb_last_name.setText("还没有照片")

        self._status(
            "base %d° ｜ %s ｜ 数据目录 %s"
            % (self.session.state.base_deg, self.session.state.name, self.session.dir)
        )

    def _show_frame(self, frame: np.ndarray) -> None:
        """把 OpenCV 帧贴到 QLabel 上（保持宽高比）。"""
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        height, width = rgb.shape[:2]
        image = QImage(rgb.tobytes(), width, height, 3 * width, QImage.Format.Format_RGB888)
        pixmap = QPixmap.fromImage(image)
        target = self.video.size()
        self.video.setPixmap(
            pixmap.scaled(
                target,
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
        )

    def _toggle(self, attr: str, button: QPushButton) -> None:
        """开关某个叠加层。"""
        value = not getattr(self.engine, attr)
        setattr(self.engine, attr, value)
        button.setStyleSheet("background:#238636;" if value else "")

    def _say(self, text: str, bad: bool = False) -> None:
        """在拍摄面板里出一条提示。"""
        self.lb_msg.setText(text)
        self.lb_msg.setStyleSheet("color:%s" % ("#ff7b72" if bad else "#7ee787"))

    def _status(self, text: str) -> None:
        """更新底部状态栏（statusBar() 可能是 None，这里统一兜住）。"""
        bar = self.statusBar()
        if bar is not None:
            bar.showMessage(text)

    # ----------------------------------------------------------------- 动作
    def on_shoot(self) -> None:
        """拍 1 张。"""
        self._shoot(1)

    def on_burst(self) -> None:
        """连拍 N 张。"""
        self._shoot(self.sp_burst.value())

    def _shoot(self, count: int) -> None:
        """执行拍摄。"""
        group = self.matrix[self.session.state.current]
        saved: list[str] = []
        for _ in range(max(1, count)):
            frame = self.engine.snapshot()
            if frame is None:
                self._say("取帧失败（相机占用或掉线）", bad=True)
                return
            frame = apply_software_adjust(frame, self.software)  # 软件调整写进照片
            result = self.session.shoot(
                frame,
                group,
                self.session.state.exposure,
                self.ed_note.text(),
                soft=self.software.as_text(),
            )
            if not result.get("ok"):
                self._say(str(result.get("error")), bad=True)
                return
            saved.append(str(result["file"]))
            time.sleep(0.1)
        self.ed_note.clear()
        self._say("已保存 %d 张：%s" % (len(saved), ", ".join(saved)))

    def on_reshoot(self) -> None:
        """重拍上一张。"""
        files = self.session.state.files
        if not files:
            self._say("还没有可重拍的照片", bad=True)
            return
        gid = str(files[-1]["gid"])
        self.session.delete([str(files[-1]["filename"])])
        self.session.state.current = next(
            (i for i, group in enumerate(self.matrix) if group.gid == gid),
            self.session.state.current,
        )
        self._shoot(1)

    def on_delete_last(self) -> None:
        """删除上一张。"""
        files = self.session.state.files
        if not files:
            self._say("没有可删的", bad=True)
            return
        self.session.delete([str(files[-1]["filename"])])
        self._say("已删除上一张")

    def on_nav(self, delta: int) -> None:
        """上一组 / 下一组。"""
        self.session.state.current = max(
            0, min(self.session.state.current + delta, len(self.matrix) - 1)
        )
        self.session.save()

    def on_next_pending(self) -> None:
        """跳到下一个待拍组。"""
        total = len(self.matrix)
        for offset in range(total):
            index = (self.session.state.current + offset) % total
            group = self.matrix[index]
            if self.session.state.group_state(group.gid, group.target_shots)["state"] == "pending":
                self.session.state.current = index
                self.session.save()
                return
        self._say("所有组都已拍完或跳过")

    def on_mark(self, state: str) -> None:
        """标记当前组。"""
        group = self.matrix[self.session.state.current]
        self.session.state.group_state(group.gid, group.target_shots)["state"] = state
        self.session.save()

    def on_reset_group(self) -> None:
        """重置本组计数。"""
        group = self.matrix[self.session.state.current]
        item = self.session.state.group_state(group.gid, group.target_shots)
        item["done"] = 0
        item["state"] = "pending"
        self.session.save()
        self._say("本组计数已清零（文件未删除）")

    def on_jump(self) -> None:
        """跳到指定组号。"""
        self.session.state.current = max(0, min(self.sp_jump.value() - 1, len(self.matrix) - 1))
        self.session.save()

    def on_jump_distance(self, distance: int | None = None) -> None:
        """跳到某个距离档的第一组。"""
        target = distance if distance is not None else int(self.cb_dist.currentText())
        for index, group in enumerate(self.matrix):
            if group.dist_mm == target:
                self.session.state.current = index
                self.session.save()
                self._say("已跳到 %dmm 的组" % target)
                return
        self._say("没有 %dmm 的组" % target, bad=True)

    def on_base_changed(self, value: int) -> None:
        """记录 base 角度。"""
        self.session.state.base_deg = int(value)
        self.session.save()

    # ---- 六条滑块：全部走软件后处理（相机原图进，绝不写相机）----
    def on_soft_exposure(self, value: int) -> None:
        """曝光（软件：整体乘性增益，±50 约等于亮/暗一档）。"""
        self.software.exposure = float(value)
        self._say(
            "软件曝光 = %+d（×%.2f，会写进保存的照片）" % (value, 2.0 ** (value / 50.0))
        )

    def on_soft_saturation(self, value: int) -> None:
        """饱和度（软件：100 = 不变，0 = 灰度，200 = 加浓一倍）。"""
        self.software.saturation = float(value) / 100.0
        self._say("软件饱和度 = %.2f（会写进保存的照片）" % self.software.saturation)

    def on_soft_brightness(self, value: int) -> None:
        """亮度（软件：整体加减，±100 = ±100 灰度级）。"""
        self.software.brightness = float(value)
        self._say("软件亮度 = %+d（会写进保存的照片）" % value)

    def on_soft_contrast(self, value: int) -> None:
        """对比度（软件：100 = 不变）。"""
        self.software.contrast = float(value) / 100.0
        self._say("软件对比度 = %.2f（会写进保存的照片）" % self.software.contrast)

    def on_soft_temperature(self, value: int) -> None:
        """色温（软件：负 = 偏冷/蓝，正 = 偏暖/红）。"""
        self.software.temperature = float(value)
        self._say("软件色温 = %+d（会写进保存的照片）" % value)

    def on_soft_tint(self, value: int) -> None:
        """色调（软件：负 = 偏绿，正 = 偏品红；画面偏绿就往正拖）。"""
        self.software.tint = float(value)
        self._say("软件色调 = %+d（正值减绿/偏品红，会写进保存的照片）" % value)

    def on_reset_software(self) -> None:
        """把六条软件滑块全部归零（不动相机）。"""
        self.software = SoftwareAdjust()
        for widget, default in (
            (self.sp_exp, 0),
            (self.sp_sat, 100),
            (self.sp_bri, 0),
            (self.sp_con, 100),
            (self.sp_wb, 0),
            (self.sp_tint, 0),
        ):
            widget.blockSignals(True)
            widget.setValue(default)
            widget.blockSignals(False)
        self._say("六条软件滑块已全部归零（相机参数一概没动）")

    def _default_exposure(self) -> int:
        """读不到曝光时用的兜底值（Windows 是对数刻度，Linux 是绝对时间）。"""
        return -6 if sys.platform.startswith("win") else 200

    def on_lock_exposure(self) -> None:
        """一键锁定曝光（采集前必做）。

        ⚠️ 这是**整个程序里唯一会写相机**的功能，只在你按 C / 点按钮时才执行。
        锁定值取相机**当前正在用的**曝光与增益 —— 我们不再预设数值，避免把用户觉得
        好用的相机默认参数改掉。
        """
        info = dict(self.engine.cam_info)
        if not info.get("open"):
            self._say("相机没打开，无法锁定曝光", bad=True)
            return
        exposure = int(info.get("exposure") or self._default_exposure())
        gain = int(info.get("gain") or 0)
        logs = self.camera.lock_exposure(exposure, gain)
        self.session.state.exposure = exposure
        self.session.save()
        self._say(
            "已按当前值锁定曝光 %d / 增益 %d（相机不再自动调节）：%s"
            % (exposure, gain, logs[-1] if logs else "")
        )

    def on_unlock_exposure(self) -> None:
        """恢复自动曝光（调试用）。"""
        self.camera.unlock_exposure()
        self._say("已恢复自动曝光（采集时不要用）", bad=True)

    def on_fix_awb(self) -> None:
        """修复画面偏色：把相机的自动白平衡打开（= 相机原本的默认值）。

        ⚠️ 整个流程都要**独占相机**（关掉 → 用 DSHOW 写 → 重新打开），
        而每一步都可能耗时甚至挂住，所以**全部放到后台线程**，界面只负责显示进度。
        """
        if self.args.fake:
            self._say("合成帧源模式，没有真实相机可修复", bad=True)
            return
        device = str(getattr(self.camera, "device", ""))
        if not device:
            self._say("拿不到设备号（相机还没打开？），无法修复", bad=True)
            return
        self._say("正在修复偏色（会短暂断开相机）…")
        threading.Thread(target=self._fix_awb_worker, args=(device,), daemon=True).start()

    def _fix_awb_worker(self, device: str) -> None:
        """后台线程：释放相机 → 用 DSHOW 打开自动白平衡 → 重新打开相机。"""
        placeholder = NullCamera(self.args.width, self.args.height, "正在修复偏色…")
        old = self.engine.camera
        self.engine.set_camera(placeholder)
        time.sleep(0.2)  # 给采集线程一点时间走完当前这帧，再真正释放设备
        with contextlib.suppress(Exception):
            old.close()
        try:
            ok, message = fix_auto_white_balance(device, on=True)
        except Exception as error:  # 相机状态相关操作一律兜住，别让界面崩
            ok, message = False, str(error)
        camera = Camera(
            device, self.args.width, self.args.height, self.args.buffersize, self.args.backend
        )
        self._pending["camera"] = camera
        self._pending["open_note"] = ("偏色修复：%s" % message) if ok else ("修复失败：%s" % message)

    def on_reopen(self) -> None:
        """重开相机（后台打开，不改动任何参数）。"""
        if self.args.fake:
            self._say("合成帧源模式，无需重开")
            return
        device = str(getattr(self.camera, "device", "") or self._real_device)
        self._say("正在重开相机 %s…" % device)
        self._start_open(device)

    # ---- 相机参数查看（**只读**，一个都不写）----
    def on_show_controls(self) -> None:
        """把相机参数显示出来（只读；用来排查"画面不对"这类问题）。

        读控件也要 11 次 ``cap.get()``，设备异常时同样会阻塞 —— 所以放后台线程。
        """
        if self.args.fake:
            self.lb_controls.setText("合成帧源模式，没有真实相机参数")
            return
        self.lb_controls.setText("正在读取相机参数…")
        threading.Thread(target=self._read_controls_worker, daemon=True).start()

    def _read_controls_worker(self) -> None:
        """后台线程：读一次相机参数（**只写暂存字段**，界面文字由 _tick 统一设置）。"""
        try:
            values = read_controls(self.engine.camera)
        except Exception as error:
            self._controls_text = "读参数出错：%s" % error
            return
        if not values:
            self._controls_text = "读不到相机参数（相机没打开？）"
            return
        parts = []
        for name, value in values.items():
            label = CONTROL_LABEL_CN.get(name.upper(), name)
            shown = "读不到" if value < 0 and name in ("auto_wb", "wb_temperature") else "%g" % value
            parts.append("%s %s" % (label, shown))
        self._controls_text = "相机当前参数（只读）：" + "　｜　".join(parts)

    # ---- 相机设备下拉框 ----
    def _apply_scan_result(self) -> None:
        """把后台扫描结果填进下拉框（在 _tick 里调用，保证只在主线程动 UI）。"""
        if getattr(self, "_controls_text", ""):
            self.lb_controls.setText(self._controls_text)
            self._controls_text = ""
            self._say("已读取相机当前参数（只读，未做任何修改）")
        result = self._scan_result
        if result is None:
            return
        self._scan_result = None
        self._scanning = False
        self._devices = result
        current = str(getattr(self.camera, "device", ""))
        self._filling = True
        try:
            self.cb_device.clear()
            for position, entry in enumerate(result):
                self.cb_device.addItem(device_label(entry))
                if str(entry["index"]) == current:
                    self.cb_device.setCurrentIndex(position)
        finally:
            self._filling = False
        if not result:
            self.lb_scan.setText("没有扫描到可用相机（检查 USB、或是不是被别的程序占用了）")
        else:
            listed = "、".join(device_label(entry) for entry in result)
            self.lb_scan.setText("找到 %d 台：%s" % (len(result), listed))

    def on_refresh_devices(self) -> None:
        """扫描可用相机（放后台线程做，否则界面会卡住十几秒）。"""
        if self._scanning:
            self._say("正在扫描，请稍候…")
            return
        self._scanning = True
        self.lb_scan.setText(
            "正在扫描相机…（跳过正在用的那台；每个设备最多等 3 秒，无响应的会标出来）"
        )
        threading.Thread(target=self._scan_worker, daemon=True).start()

    def _scan_worker(self) -> None:
        """后台扫描线程：结果交给 _tick 去填 UI。

        ⚠️ **必须跳过"当前正在采集的那台设备"**：两个句柄抢同一台相机会把正在跑的流
        打断、甚至把设备卡死 —— 2026-09-20 实测：点「扫描/刷新」直接把整个界面冻死，
        根因就是扫描去开了采集线程正在用的相机（还会给它设 MJPG+720p 改配置）。
        """
        skip = [str(getattr(self.camera, "device", "") or "")]
        try:
            self._scan_result = list_cameras(
                self.args.scan_max,
                self.args.width,
                self.args.height,
                skip=[item for item in skip if item],
            )
        except Exception as error:
            self._scan_error = str(error)
            self._scan_result = []

    def on_device_picked(self, position: int) -> None:
        """用户从下拉框选了一台相机 → 切过去。"""
        if self._filling or position < 0 or position >= len(self._devices):
            return
        self._switch_camera(int(self._devices[position]["index"]))

    def _switch_camera(self, index: int) -> None:
        """切换采集用的相机设备（**后台打开**，界面不卡）。

        ⚠️ 切换时**不写相机任何参数**（老版本会顺手把曝光重锁一遍，等于改用户设置）。
        """
        current = getattr(self.camera, "device", None)
        if str(current) == str(index) and self.engine.cam_info.get("open"):
            self._say("已经在用设备 %d" % index)
            return
        self._say("正在切换到设备 %d…（后台打开）" % index)
        self._start_open(str(index))

    def on_open_dir(self) -> None:
        """用系统文件管理器打开数据目录。"""
        QMessageBox.information(self, "数据目录", str(self.session.dir))

    def on_open_meta(self) -> None:
        """打开 meta.csv 所在目录。"""
        QMessageBox.information(self, "meta.csv", str(self.session.meta_path))

    def on_export_zip(self) -> None:
        """导出 zip。"""
        out = self.session.zip_bytes()
        self._say("已导出：%s" % out)

    def on_new_session(self) -> None:
        """新建会话。"""
        name = self.ed_session.text().strip()
        answer = QMessageBox.question(self, "新建会话", "将切换到新目录（旧会话保留）。继续？")
        if answer != QMessageBox.StandardButton.Yes:
            return
        self.session.new_session(name)
        self.ed_session.clear()
        self._say("已新建会话：%s" % self.session.state.name)

    def on_fullscreen(self) -> None:
        """全屏切换。"""
        if self.isFullScreen():
            self.showNormal()
        else:
            self.showFullScreen()

    def closeEvent(self, event: Any) -> None:  # noqa: N802
        """退出时停止采集线程并释放相机。"""
        self.engine.stop()
        self.camera.close()
        event.accept()


def parse_args() -> argparse.Namespace:
    """命令行参数。"""
    parser = argparse.ArgumentParser(description="数据采集台 · PC 桌面版（PyQt6）")
    parser.add_argument("--device", default="0", help="相机设备号（Windows 上常见 0/1/2）")
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--buffersize", type=int, default=2, help="仅 Linux 生效")
    parser.add_argument("--outdir", default="capture_data", help="数据目录（相对/绝对路径）")
    parser.add_argument(
        "--f-px", type=float, default=DEFAULT_F_PX, help="距离粗估焦距（标定后替换）"
    )
    parser.add_argument(
        "--backend",
        default="",
        choices=["", "msmf", "dshow", "v4l2", "any"],
        help="相机后端；Windows 默认 MSMF（实测 DSHOW 对某些 USB 相机只有 2fps）",
    )
    parser.add_argument("--exposure", type=int, default=0, help="启动即锁定的曝光值（0=不锁）")
    parser.add_argument(
        "--base-deg", type=int, default=DEFAULT_BASE_DEG, help="记录到 meta.csv 的 base 角度"
    )
    parser.add_argument("--detect-every", type=int, default=3, help="每 N 帧做一次黑柱检测")
    parser.add_argument("--quality-every", type=int, default=3, help="每 N 帧算一次画质指标")
    parser.add_argument("--work-width", type=int, default=640, help="黑柱检测的下采样宽度")
    parser.add_argument("--scan-max", type=int, default=8, help="扫描相机时最多试几个索引")
    parser.add_argument("--fake", action="store_true", help="合成帧源（没有相机时验证界面）")
    parser.add_argument("--shot", default="", help="启动后自动截图到该路径（调试用）")
    parser.add_argument("--shot-delay", type=float, default=4.0, help="自动截图的延迟秒数")
    return parser.parse_args()


def main() -> int:
    """入口。"""
    args = parse_args()
    app = QApplication(sys.argv)
    app.setStyleSheet(QSS)
    window = MainWindow(args)
    window.show()
    if args.shot:
        # 无人值守截图：给界面一点时间完成首帧与状态刷新，然后抓图退出
        def _grab() -> None:
            """抓主窗口截图并退出。"""
            pixmap = window.grab()
            pixmap.save(args.shot)
            print("screenshot saved:", args.shot)
            window.close()
            app.quit()

        QTimer.singleShot(int(args.shot_delay * 1000), _grab)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
