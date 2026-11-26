"""capture_core.py — 数据采集台的**共享核心**（矩阵 / 命名 / 进度 / 检测 / 画质 / 相机）

两套 UI 共用这一份逻辑：

* ``tools/capture_ui.py``       —— 板上浏览器版（HTTP + MJPEG，跑在 RDK X5）
* ``tools/capture_desktop.py``  —— PC 版（PyQt6，相机 USB 直连笔记本）

分层原则：**核心只做数据与算法，不碰 UI、不碰 HTTP、不碰 Qt**。
所以这里的每个函数都可以在没有任何显示环境的机器上单测（见 ``tests/test_capture_core.py``）。

采集矩阵、文件名规范、meta.csv 字段都对齐 ``doc/data_collection_plan.md``。
"""

from __future__ import annotations

import contextlib
import csv
import json
import math
import shutil
import statistics
import subprocess
import sys
import threading
import time
import zipfile
from collections.abc import Iterable
from dataclasses import asdict, dataclass, field
from datetime import datetime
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

CYL_HEIGHT_MM = 100.0
CYL_DIAMETER_MM = 50.0
DEFAULT_F_PX = 914.0  # 1280x720 + 水平 FOV≈70° 的估算值；标定后替换成实测值
DEFAULT_WIDTH = 1280
DEFAULT_HEIGHT = 720
DEFAULT_BUFFERSIZE = 2  # 必须 >=2，否则驱动无法流水线、取流砍半（实测 1→15fps / 2→30fps）

#: 打开相机时**每个后端**的限时（秒）。
#: ⚠️ Windows 上打开一个被占用 / 驱动卡住的 UVC 设备，``cv2.VideoCapture`` 会**无限期阻塞**
#: （2026-09-20 实测：6 秒硬超时都抓不到返回；设备管理器里还显示 Status=OK），
#: 而 OpenCV **没有提供打开超时**。没有这道闸，一次"打开相机"就能把界面永久卡死 ——
#: 用户原话"一扫描摄像头接口就直接卡死然后啥都动不了"就是这么来的。
OPEN_TIMEOUT = 5.0

#: 扫描相机时**每个索引**的限时（秒）：比正常打开更短，扫不到就跳过，不能让扫描拖死
SCAN_INDEX_TIMEOUT = 3.0

#: 后端名 → OpenCV 标志（Windows 上 DSHOW 对某些 USB 相机只有 2fps，MSMF 有 27.8fps）
BACKEND_FLAGS: dict[str, int] = {
    "msmf": cv2.CAP_MSMF,
    "dshow": cv2.CAP_DSHOW,
    "v4l2": cv2.CAP_V4L2,
    "any": cv2.CAP_ANY,
}
DEFAULT_BASE_DEG = 180  # 侧装相机要 base 转半圈才朝前（既有工程的 BASE_180）
JPEG_QUALITY = 95
DEFAULT_PORT = 8093
DEFAULT_OUTDIR = "/root/capture_data"

#: 黑柱粗检测参数（现场可按光照微调）
DARK_THRESHOLD = 80
MIN_BLOB_AREA = 300
MAX_BLOB_AREA = 400_000
RATIO_MIN, RATIO_MAX = 1.25, 3.2  # 高/宽：圆柱 100:50 = 2.0
FILL_MIN = 0.55

#: 过曝/过暗判据
OVEREXPOSE_LEVEL = 250
OVEREXPOSE_RATIO_WARN = 0.06
UNDEREXPOSE_MEAN_WARN = 40.0
#: 清晰度（拉普拉斯方差）参考区间
SHARPNESS_LOW = 60.0
SHARPNESS_HIGH = 400.0

DISTANCES_MM = (250, 400, 600, 800, 1000, 1300, 1500)
LATERAL_LABEL = {"L": "画面左侧 1/3", "C": "画面正中", "R": "画面右侧 1/3", "E": "贴画面边缘"}
SCENE_LABEL = {
    "s1": "直道中央",
    "s2": "车道边缘",
    "s3": "十字路口",
    "s4": "环道拐角",
    "s5": "场地边缘带",
}
ANGLE_LABEL = {"a0": "车头正对圆柱", "ap20": "车头左偏 20°", "am20": "车头右偏 20°"}
LIGHT_LABEL = {"g1": "场地照明全开", "g2": "关掉部分灯"}

#: 画质判定：内部用英文键，界面再翻成中文
#: （OpenCV 的 putText 不支持中文字形，画在画面上的文字必须是 ASCII，否则会变成 ?）
VERDICT_TEXT = {
    "ok": "正常",
    "dark": "偏暗",
    "over": "有过曝",
    "blur": "可能失焦/抖动",
}
VERDICT_ASCII = {
    "ok": "OK",
    "dark": "DARK",
    "over": "OVER-EXP",
    "blur": "BLURRY",
}

NEG_CATEGORIES: list[tuple[str, str, int]] = [
    ("N1", "空场地（灰道 / 白底 / 淡黄方块，各角度）", 20),
    ("N2", "地面阴影（硬影 / 软影 / 拉长影 / 圆柱自身影子）", 20),
    ("N3", "灰道与淡黄方块交界、道路边缘线", 10),
    ("N4", "机械臂 / 龙门架 / 夹爪入画（不同 base 角度与开合）", 20),
    ("N5", "车体部件、线缆、扎带、螺丝", 10),
    ("N6", "人手、工具、卷尺", 10),
    ("N7", "其他深色物体（黑胶带 / 深色布 / 电池 / 黑盒）", 10),
    ("N8", "高光与反光斑（灯直射灰道、镜头眩光）", 10),
    ("N9", "二维码板、加工区标靶圆环、数字标记", 5),
    ("N10", "彩色物料块（红/绿/蓝/浅蓝/黄/黑 ABS 与 PLA）", 5),
]

#: meta.csv 的列（顺序即写盘顺序）
META_FIELDS = (
    "filename",
    "gid",
    "zone",
    "distance_mm",
    "lateral",
    "targets",
    "scene",
    "angle",
    "light",
    "base_deg",
    "seq",
    "exposure",
    "soft",
    "shot_time",
    "note",
)


# ==============================================================================
# 采集矩阵
# ==============================================================================


@dataclass
class Group:
    """一个采集组合（= 一种摆放条件）。"""

    gid: str
    zone: str
    dist_mm: int | None
    lateral: str
    targets: int
    scene: str
    angle: str
    light: str
    target_shots: int
    place_hint: str  # 【摆圆柱】
    car_hint: str  # 【摆车】
    light_hint: str  # 【光照】

    def label(self) -> str:
        """人类可读的组标题。"""
        if self.targets == 0:
            return "%s · %s" % (self.zone, self.place_hint)
        return "%s · %dmm · %s" % (
            self.zone,
            self.dist_mm or 0,
            LATERAL_LABEL.get(self.lateral, self.lateral),
        )


def build_matrix() -> list[Group]:
    """按 doc/data_collection_plan.md 附录 A.2/A.3 生成完整采集矩阵（82 组 / 345 张）。"""
    groups: list[Group] = []
    index = 0

    def add(
        zone: str,
        dist: int | None,
        lateral: str,
        targets: int,
        scene: str,
        angle: str,
        light: str,
        shots: int,
        place: str,
        car: str,
        lighthint: str,
    ) -> None:
        nonlocal index
        index += 1
        groups.append(
            Group(
                gid="g%03d" % index,
                zone=zone,
                dist_mm=dist,
                lateral=lateral,
                targets=targets,
                scene=scene,
                angle=angle,
                light=light,
                target_shots=shots,
                place_hint=place,
                car_hint=car,
                light_hint=lighthint,
            )
        )

    # 1) 主矩阵：7 距离 × 3 横向
    for dist in DISTANCES_MM:
        for lateral in ("L", "C", "R"):
            add(
                "主矩阵",
                dist,
                lateral,
                1,
                "s1",
                "a0",
                "g1",
                3,
                "车正前方 %d mm，横向：%s" % (dist, LATERAL_LABEL[lateral]),
                "场景：%s；%s" % (SCENE_LABEL["s1"], ANGLE_LABEL["a0"]),
                LIGHT_LABEL["g1"],
            )

    # 2) 双目标
    for dist in (400, 600, 1000, 1300):
        for layout in ("两个都在画面内（左右分开）", "两个靠近（间距约 2 倍柱径）"):
            add(
                "双目标",
                dist,
                "C",
                2,
                "s1",
                "a0",
                "g1",
                3,
                "车正前方 %d mm，放 2 个圆柱：%s" % (dist, layout),
                "场景：%s；%s" % (SCENE_LABEL["s1"], ANGLE_LABEL["a0"]),
                LIGHT_LABEL["g1"],
            )

    # 3) 三目标
    for dist in (500, 800, 1000, 1300):
        add(
            "三目标",
            dist,
            "C",
            3,
            "s1",
            "a0",
            "g1",
            3,
            "车正前方 %d mm，放 3 个圆柱（横向铺开）" % dist,
            "场景：%s；%s" % (SCENE_LABEL["s1"], ANGLE_LABEL["a0"]),
            LIGHT_LABEL["g1"],
        )

    # 4) 近距专项（转弯后突然出现）
    for dist in (200, 250, 300):
        add(
            "近距专项",
            dist,
            "C",
            1,
            "s1",
            "a0",
            "g1",
            6,
            "车正前方 %d mm（很近了，模拟转弯后突然出现）" % dist,
            "场景：%s；%s" % (SCENE_LABEL["s1"], ANGLE_LABEL["a0"]),
            LIGHT_LABEL["g1"],
        )

    # 5) 十字路口：4 个方向 × 2 距离
    for direction in ("从正面进路口", "从左侧进路口", "从右侧进路口", "从对向进路口"):
        for dist in (600, 1000):
            add(
                "十字路口",
                dist,
                "C",
                1,
                "s3",
                "a0",
                "g1",
                3,
                "路口 %s，圆柱在路口另一侧约 %d mm 处" % (direction, dist),
                "场景：%s；车停在路口入口" % direction,
                LIGHT_LABEL["g1"],
            )

    # 6) 环道拐角：4 个角 × 2 距离
    for corner in ("左上角", "右上角", "左下角", "右下角"):
        for dist in (600, 1000):
            add(
                "环道拐角",
                dist,
                "C",
                1,
                "s4",
                "a0",
                "g1",
                3,
                "%s拐角，圆柱在拐角另一侧约 %d mm" % (corner, dist),
                "场景：车在拐角前，车头对着拐角",
                LIGHT_LABEL["g1"],
            )

    # 7) 贴边
    for lateral in ("L", "R"):
        for dist in (400, 800, 1300):
            add(
                "贴边",
                dist,
                "E",
                1,
                "s2",
                "a0",
                "g1",
                3,
                "车正前方 %d mm，圆柱紧贴画面%s边缘" % (dist, "左" if lateral == "L" else "右"),
                "场景：%s；%s" % (SCENE_LABEL["s2"], ANGLE_LABEL["a0"]),
                LIGHT_LABEL["g1"],
            )

    # 8) 角度
    for angle in ("ap20", "am20"):
        for dist in (400, 800, 1300):
            add(
                "角度",
                dist,
                "C",
                1,
                "s1",
                angle,
                "g1",
                3,
                "车正前方 %d mm，圆柱保持在画面中部" % dist,
                "场景：%s；%s" % (SCENE_LABEL["s1"], ANGLE_LABEL[angle]),
                LIGHT_LABEL["g1"],
            )

    # 9) 光照变暗
    for dist in (400, 600, 1000, 1300):
        for lateral in ("C", "L"):
            add(
                "光照变暗",
                dist,
                lateral,
                1,
                "s1",
                "a0",
                "g2",
                3,
                "车正前方 %d mm，横向：%s" % (dist, LATERAL_LABEL[lateral]),
                "场景：%s；%s" % (SCENE_LABEL["s1"], ANGLE_LABEL["a0"]),
                LIGHT_LABEL["g2"],
            )

    # 10) 负样本
    for _code, desc, shots in NEG_CATEGORIES:
        add(
            "负样本",
            None,
            "-",
            0,
            "s1",
            "a0",
            "g1",
            shots,
            desc,
            "画面里**不要**出现黑色圆柱",
            "按该类别的自然条件",
        )

    return groups


# ==============================================================================
# 相机（Linux 走 V4L2 + v4l2-ctl；Windows 走 DirectShow + OpenCV 属性）
# ==============================================================================


def fourcc_value(text: str) -> int:
    """把 'MJPG' 编成 cv2 需要的 32 位整数（兼容 OpenCV 4.x / 5.x）。"""
    value = 0
    for index, char in enumerate(text[:4].ljust(4)):
        value |= ord(char) << (8 * index)
    return value


def fourcc_text(value: float) -> str:
    """把 cv2 返回的 FOURCC 数值转回可读文本。"""
    code = int(value)
    text = "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))
    return text if all(32 <= ord(c) < 127 for c in text) else "<%d>" % code


class Camera:
    """独占相机：打开 / 取最新帧 / 调参 / 锁定曝光。

    * Linux（RDK X5）：``CAP_V4L2`` + ``v4l2-ctl`` —— 曝光与白平衡靠 v4l2-ctl 才锁得牢
    * Windows（笔记本）：``CAP_DSHOW`` + OpenCV 属性；``v4l2-ctl`` 不可用，会自动降级
    """

    def __init__(
        self,
        device: str = "0",
        width: int = DEFAULT_WIDTH,
        height: int = DEFAULT_HEIGHT,
        buffersize: int = DEFAULT_BUFFERSIZE,
        backend: str = "",
        configure: bool = True,
        open_timeout: float = OPEN_TIMEOUT,
    ) -> None:
        self.device = str(device)
        self.width = width
        self.height = height
        self.buffersize = buffersize
        self.backend_pref = backend  # "", "msmf", "dshow", "v4l2", "any"
        self.backend_used = ""
        #: 打开后是否设置像素格式/分辨率/FPS。**扫描时要设成 False** ——
        #: 扫描不该改相机配置，否则会打断正在跑的采集流（2026-09-20 卡死事故成因之一）
        self.configure = configure
        self.open_timeout = open_timeout
        self.cap: cv2.VideoCapture | None = None
        self.lock = threading.Lock()
        self.frames = 0
        self.fps = 0.0
        self.error = ""
        self._t0 = time.perf_counter()
        self._count = 0
        self.open()

    # ---- 基础 ----
    @property
    def is_linux(self) -> bool:
        """是否运行在 Linux（决定能否用 v4l2-ctl）。"""
        return sys.platform.startswith("linux")

    def _source(self) -> int | str:
        """把设备参数转成 cv2 能吃的形式。"""
        if self.device.isdigit():
            return int(self.device)
        return self.device

    def _backend_order(self) -> list[tuple[str, int]]:
        """后端优先顺序（实测决定，不是拍脑袋）。

        Windows 上同一台 USB 相机实测：``DSHOW`` 只有 **2 fps** 而且默认把画面拉爆到 255，
        ``MSMF`` 有 **27.8 fps**、亮度正常 —— 所以默认 MSMF 优先，DSHOW 仅作兜底。
        Linux 固定 V4L2。
        """
        if self.backend_pref:
            flag = BACKEND_FLAGS.get(self.backend_pref.lower(), cv2.CAP_ANY)
            return [(self.backend_pref.upper(), flag)]
        if self.is_linux:
            return [("V4L2", cv2.CAP_V4L2)]
        return [("MSMF", cv2.CAP_MSMF), ("DSHOW", cv2.CAP_DSHOW), ("ANY", cv2.CAP_ANY)]

    def open(self) -> bool:
        """按后端优先顺序打开相机（**每个后端限时** ``open_timeout`` 秒）。

        超时/打不开都只是"这个后端不行"，会继续试下一个；全部不行才失败，并给出
        **能照着做**的提示（拔插 USB / 重启电脑），而不是让程序永久挂死。
        """
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        source = self._source()
        order = self._backend_order()
        cap: cv2.VideoCapture | None = None
        timed_out: list[str] = []
        last_error = ""
        for name, flag in order:
            box = open_capture_with_timeout(source, flag, self.open_timeout)
            if box.get("timeout"):
                timed_out.append(name)
                continue
            candidate = box.get("cap")
            if box.get("opened") and candidate is not None:
                cap = candidate
                self.backend_used = name
                break
            if candidate is not None:
                with contextlib.suppress(Exception):
                    candidate.release()
            if box.get("error"):
                last_error = str(box["error"])
        if cap is None:
            self.backend_used = ""
            if timed_out and len(timed_out) == len(order):
                self.error = (
                    "打开相机 %s 超时：%s 各 %.0f 秒都没响应 —— 设备可能被别的程序占用、"
                    "或驱动卡住了，请**拔插 USB 相机**（必要时重启电脑）"
                    % (self.device, "/".join(timed_out), self.open_timeout)
                )
            elif timed_out:
                self.error = "打开相机 %s 失败（%s 超时；其余后端也打不开）%s" % (
                    self.device,
                    "/".join(timed_out),
                    "：%s" % last_error if last_error else "",
                )
            else:
                self.error = last_error or "打不开相机 %s（被别的程序占用？插好了？）" % self.device
            return False
        if self.configure:
            cap.set(cv2.CAP_PROP_FOURCC, fourcc_value("MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
            cap.set(cv2.CAP_PROP_FPS, 30.0)
            if self.is_linux and self.buffersize > 0:
                # Windows 下设 BUFFERSIZE 会明显变慢，只在 Linux 上设
                cap.set(cv2.CAP_PROP_BUFFERSIZE, float(self.buffersize))
        self.cap = cap
        self.error = ""
        return True

    def read(self) -> np.ndarray | None:
        """取一帧（顺带统计实际帧率）。"""
        cap = self.cap
        if cap is None:
            return None
        try:
            ok, frame = cap.read()
        except Exception:
            # 相机正在被换/被关的那一瞬间可能抛异常。这里必须吞掉并当作"这帧没取到"，
            # 否则后台采集线程会直接死掉 —— 界面从此永远停在最后一帧（很难查的故障）。
            return None
        if not ok or frame is None:
            return None
        self.frames += 1
        self._count += 1
        now = time.perf_counter()
        if now - self._t0 >= 1.0:
            self.fps = self._count / (now - self._t0)
            self._t0 = now
            self._count = 0
        return frame

    def info(self) -> dict[str, Any]:
        """当前实际分辨率 / 格式 / 曝光等。"""
        if self.cap is None:
            return {"open": False, "error": self.error}
        return {
            "open": True,
            "width": int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "height": int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "fps": round(self.fps, 1),
            "fourcc": fourcc_text(self.cap.get(cv2.CAP_PROP_FOURCC)),
            "exposure": round(float(self.cap.get(cv2.CAP_PROP_EXPOSURE)), 2),
            "auto_exposure": round(float(self.cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)), 2),
            "gain": round(float(self.cap.get(cv2.CAP_PROP_GAIN)), 1),
            "brightness": round(float(self.cap.get(cv2.CAP_PROP_BRIGHTNESS)), 1),
            "contrast": round(float(self.cap.get(cv2.CAP_PROP_CONTRAST)), 1),
            "wb_temperature": round(float(self.cap.get(cv2.CAP_PROP_WB_TEMPERATURE)), 1),
            "buffersize": round(float(self.cap.get(cv2.CAP_PROP_BUFFERSIZE)), 1),
            "backend": self.backend_used or ("V4L2" if self.is_linux else "?"),
        }

    def set_control(self, name: str, value: float) -> bool:
        """设置相机控制项（OpenCV 属性名）。"""
        if self.cap is None:
            return False
        prop = getattr(cv2, "CAP_PROP_" + name.upper(), None)
        if prop is None:
            return False
        return bool(self.cap.set(prop, float(value)))

    def v4l2(self, *args: str) -> str:
        """调用 v4l2-ctl（仅 Linux；Windows 上返回提示串）。"""
        if not self.is_linux:
            return "n/a（非 Linux，改用 OpenCV 属性）"
        device = self.device if self.device.startswith("/dev/") else "/dev/video%s" % self.device
        cmd = ["v4l2-ctl", "-d", device, *args]
        try:
            done = subprocess.run(cmd, capture_output=True, text=True, timeout=6)
            return (done.stdout or done.stderr).strip()
        except Exception as error:
            return "error: %s" % error

    # ---- 采集前必须做的两件事 ----
    def lock_exposure(self, exposure: int, gain: int = 0, wb: bool = True) -> list[str]:
        """锁定手动曝光（含关闭动态帧率）。

        这是采集数据的前提：不锁曝光既会让亮度漂移，也会**让帧率从 30 掉到 ~16**。
        """
        logs: list[str] = []
        if self.is_linux:
            steps: list[tuple[str, list[str]]] = [
                ("auto_exposure=1", ["-c", "auto_exposure=1"]),
                ("exposure_dynamic_framerate=0", ["-c", "exposure_dynamic_framerate=0"]),
                (
                    "exposure_time_absolute=%d" % exposure,
                    ["-c", "exposure_time_absolute=%d" % exposure],
                ),
                ("gain=%d" % gain, ["-c", "gain=%d" % gain]),
            ]
            if wb:
                steps.append(("white_balance_automatic=0", ["-c", "white_balance_automatic=0"]))
            for label, args in steps:
                logs.append("%s -> %s" % (label, self.v4l2(*args) or "ok"))
        # OpenCV 侧也设一遍（Linux/Windows 都适用；Windows 上这是唯一途径）
        self.set_control("auto_exposure", 1 if self.is_linux else 0.25)
        self.set_control("exposure", float(exposure))
        self.set_control("gain", float(gain))
        if wb:
            self.set_control("auto_wb", 0)
        logs.append("opencv: auto_exposure/exposure/gain 已设置")
        return logs

    def unlock_exposure(self) -> list[str]:
        """恢复自动曝光（调试用，采集时不要用）。"""
        logs: list[str] = []
        if self.is_linux:
            logs.append(self.v4l2("-c", "auto_exposure=3"))
            logs.append(self.v4l2("-c", "exposure_dynamic_framerate=1"))
        self.set_control("auto_exposure", 3 if self.is_linux else 0.75)
        return logs

    def set_wb_temperature(self, kelvin: int) -> list[str]:
        """固定白平衡色温（Linux 上必须先关自动白平衡，否则控件 inactive 设不进去）。"""
        logs: list[str] = []
        if self.is_linux:
            logs.append(self.v4l2("-c", "white_balance_automatic=0"))
            logs.append(self.v4l2("-c", "white_balance_temperature=%d" % kelvin))
        self.set_control("auto_wb", 0)
        self.set_control("wb_temperature", float(kelvin))
        return logs

    def close(self) -> None:
        """释放相机。"""
        if self.cap is not None:
            self.cap.release()
            self.cap = None


# ==============================================================================
# 相机枚举（给 UI 的设备下拉框用）
# ==============================================================================


def linux_camera_names() -> dict[str, str]:
    """Linux：用 ``v4l2-ctl --list-devices`` 拿 ``/dev/videoN`` → 设备名。"""
    names: dict[str, str] = {}
    if not sys.platform.startswith("linux") or shutil.which("v4l2-ctl") is None:
        return names
    try:
        done = subprocess.run(
            ["v4l2-ctl", "--list-devices"], capture_output=True, text=True, timeout=8
        )
    except Exception:
        return names
    current = ""
    for line in (done.stdout or "").splitlines():
        if not line.strip():
            continue
        if line[0] not in ("\t", " "):
            current = line.split(":")[0].strip()
        else:
            node = line.strip()
            if node.startswith("/dev/video"):
                names[node] = current
    return names


def probe_camera(
    index: int,
    width: int = DEFAULT_WIDTH,
    height: int = DEFAULT_HEIGHT,
    timeout: float = SCAN_INDEX_TIMEOUT,
    configure: bool = False,
) -> dict[str, Any]:
    """试开一个相机索引：**只判断能不能打开**，并报告实际分辨率。

    ⚠️ 与老版本的两个关键区别（都是 2026-09-20 卡死事故的直接修复）：

    * ``configure=False``（默认）：**不写像素格式/分辨率/FPS** —— 扫描绝不能改相机配置，
      否则会把正在运行的采集流打断；
    * ``timeout``：打开限时（默认 3 秒），卡住就放弃 —— 不让一个坏索引拖死整个扫描。
    """
    entry: dict[str, Any] = {
        "index": index,
        "device": str(index),
        "openable": False,
        "width": 0,
        "height": 0,
        "fps": 0.0,
        "backend": "V4L2" if sys.platform.startswith("linux") else "MSMF",
        "name": "",
        "error": "",
        "timeout": False,
    }
    camera = Camera(
        str(index), width, height, configure=configure, open_timeout=timeout
    )
    info = camera.info()
    if info.get("open"):
        entry.update(
            {
                "openable": True,
                "width": info.get("width", 0),
                "height": info.get("height", 0),
                "fps": info.get("fps", 0.0),
                "backend": info.get("backend", entry["backend"]),
                "name": linux_camera_names().get("/dev/video%d" % index, ""),
            }
        )
    else:
        entry["error"] = camera.error
        entry["timeout"] = "超时" in camera.error
    camera.close()
    return entry


def list_cameras(
    max_index: int = 8,
    width: int = DEFAULT_WIDTH,
    height: int = DEFAULT_HEIGHT,
    skip: Iterable[str] = (),
    per_index_timeout: float = SCAN_INDEX_TIMEOUT,
    probe: Any = None,
) -> list[dict[str, Any]]:
    """枚举可用相机（逐个试开，**比较慢**，请在后台线程里调用）。

    ``skip``：**必须跳过"当前正在采集的那台设备"**。两个句柄抢同一台相机会把正在跑的流
    打断、甚至把设备卡死 —— 2026-09-20 实测：点「扫描/刷新」直接把整个界面冻死，
    根因就是扫描去开了采集线程正在用的那台相机（而且还会给它设 MJPG+720p 改配置）。
    被跳过的设备仍会出现在结果里（标 ``in_use=True``），只是不探测。

    ``probe`` 可注入（单测用），默认 ``probe_camera``。
    """
    skip_set = {str(item) for item in skip}
    probe = probe or probe_camera
    getter, setter = opencv_logging()
    previous = None
    if getter is not None and setter is not None:
        try:  # 打不开的索引会让 OpenCV 往 stderr 刷警告，这里临时静音
            previous = getter()
            setter(0)
        except Exception:
            previous = None
    found: list[dict[str, Any]] = []
    try:
        for index in range(max(1, max_index)):
            if str(index) in skip_set:
                found.append(
                    {
                        "index": index,
                        "device": str(index),
                        "openable": True,
                        "in_use": True,
                        "width": width,
                        "height": height,
                        "fps": 0.0,
                        "backend": "",
                        "name": "",
                        "error": "正在使用，跳过探测",
                        "timeout": False,
                    }
                )
                continue
            entry = probe(index, width, height, timeout=per_index_timeout)
            if entry.get("openable"):
                found.append(entry)
    finally:
        if previous is not None and setter is not None:
            with contextlib.suppress(Exception):
                setter(previous)
    return found


def open_capture_with_timeout(
    source: Any,
    flag: int,
    timeout: float = OPEN_TIMEOUT,
    opener: Any = None,
) -> dict[str, Any]:
    """**限时**打开一个 ``cv2.VideoCapture``，超时立刻放弃。

    返回 ``{"cap", "opened", "timeout", "error", "ms"}``。

    ⚠️ 超时后那个工作线程**还卡在驱动里出不来**（Python 杀不掉线程），所以这里做了一个
    约定：父线程给它打上 ``abandoned`` 标记，它一旦真的返回就**立刻 release**，
    免得它拿着设备不放、把后面每一次尝试也一起拖死。
    （这也是为什么不能在同进程里连续试多个后端 —— 见 ``tools/probe_open_matrix.py``）
    """
    box: dict[str, Any] = {}
    opener = opener or cv2.VideoCapture
    started = time.perf_counter()

    def work() -> None:
        try:
            cap = opener(source, flag)
            if box.get("abandoned"):
                with contextlib.suppress(Exception):
                    cap.release()
                return
            box["cap"] = cap
            box["opened"] = bool(cap.isOpened())
        except Exception as error:  # 驱动层异常也要报出来，不能吞
            box["error"] = str(error)

    worker = threading.Thread(target=work, daemon=True)
    worker.start()
    worker.join(timeout)
    if not box:  # 超时：线程还卡着，拿不到任何结果
        box.update({"abandoned": True, "timeout": True, "cap": None, "opened": False})
    box["ms"] = round((time.perf_counter() - started) * 1000)
    return box


def opencv_logging() -> tuple[Any, Any]:
    """取 OpenCV 的日志读/写接口。

    接口位置随版本变（``cv2.setLogLevel`` / ``cv2.utils.logging.setLogLevel``），
    统一用 getattr 取；取不到返回 ``(None, None)``——静音失败不影响功能。
    """
    module: Any = getattr(getattr(cv2, "utils", None), "logging", None)
    if module is None:
        module = cv2
    return getattr(module, "getLogLevel", None), getattr(module, "setLogLevel", None)


def device_label(entry: dict[str, Any]) -> str:
    """给下拉框用的显示文案。"""
    name = str(entry.get("name") or "")
    size = " · %dx%d" % (entry["width"], entry["height"]) if entry.get("width") else ""
    if entry.get("in_use"):
        return "设备 %d（使用中·未探测）" % entry["index"]
    if entry.get("timeout"):
        return "设备 %d（无响应）" % entry["index"]
    if name:
        return "%d: %s%s" % (entry["index"], name, size)
    return "设备 %d%s" % (entry["index"], size)


# ==============================================================================
# 控件可用性实测（决定 UI 里哪些滑条能用、哪些该变灰）
# ==============================================================================


def frame_stats(camera: Any, frames: int = 4) -> dict[str, float]:
    """抓几帧算：亮度均值、灰度标准差、R/B 比、饱和度均值。"""
    lumas: list[float] = []
    stds: list[float] = []
    ratios: list[float] = []
    sats: list[float] = []
    for _ in range(frames):
        frame = camera.read()
        if frame is None:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        means = frame.reshape(-1, 3).mean(axis=0)
        blue = float(means[0])
        red = float(means[2])
        lumas.append(float(gray.mean()))
        stds.append(float(gray.std()))
        ratios.append(red / blue if blue > 1.0 else 1.0)
        sats.append(float(hsv[:, :, 1].mean()))
    if not lumas:
        return {}
    return {
        "luma": round(statistics.fmean(lumas), 1),
        "std": round(statistics.fmean(stds), 1),
        "rb": round(statistics.fmean(ratios), 3),
        "sat": round(statistics.fmean(sats), 1),
    }


#: 需要保存、事后恢复的控件（只给"控制变量探测"这类诊断用）。
#:
#: ⚠️ 白平衡（``auto_wb`` / ``wb_temperature``）**故意不在列表里** —— 2026-09-20 事故：
#: MSMF 后端读这两个控件返回无效值 −1，恢复阶段又把 −1 写了回去，等于**把自动白平衡关掉**，
#: 相机从此固定 6500K、画面永久偏绿（实测 ``auto_wb=0`` 时 G/R=1.46，打开后 0.96）。
#: 结论：**任何自动流程都不许写白平衡**；需要修复只用 ``tools/camera_fix_awb.py``。
SNAPSHOT_CONTROLS = (
    "auto_exposure",
    "exposure",
    "gain",
    "brightness",
    "contrast",
    "saturation",
)

#: 「查看相机参数」按钮读取的控件（**只读**，一个都不写）
CONTROL_READ_LIST = (
    "auto_exposure",
    "exposure",
    "gain",
    "brightness",
    "contrast",
    "saturation",
    "hue",
    "sharpness",
    "gamma",
    "wb_temperature",
    "auto_wb",
)

#: 读不到时相机会返回 −1 的控件（这类控件的合法值都 ≥0）。
#: 曝光**不在此列** —— Windows 上曝光本身就是 −13~0 的负数刻度。
#: 白平衡两个控件也放进来：MSMF 下它们恒返回 −1，一旦被当成有效值写回去就会
#: 把自动白平衡关掉（2026-09-20 偏绿事故），这里做第二道防线。
SENTINEL_CONTROLS = (
    "auto_exposure",
    "gain",
    "brightness",
    "contrast",
    "saturation",
    "auto_wb",
    "wb_temperature",
)


def valid_control_value(name: str, value: Any) -> bool:
    """读回来的控件值是否真的有效（挡掉 −1 这类"读不到"的哨兵值）。"""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return False
    if not math.isfinite(number):
        return False
    return not (name in SENTINEL_CONTROLS and number < 0)


def read_controls(camera: Any) -> dict[str, float]:
    """**只读**地把当前控件值读一遍（绝不写相机）。

    用来替代原来的"控件可用性探测"：探测会写相机、还可能写坏（见 SNAPSHOT_CONTROLS
    上的事故说明）；而调参现在全部走后处理，已经不需要知道"哪条硬件真生效"。
    """
    values: dict[str, float] = {}
    cap = getattr(camera, "cap", None)
    if cap is None:
        return values
    for name in CONTROL_READ_LIST:
        prop = getattr(cv2, "CAP_PROP_" + name.upper(), None)
        if prop is None:
            continue
        try:
            raw = round(float(cap.get(prop)), 2)
        except Exception:
            continue
        values[name] = raw if valid_control_value(name, raw) else -1.0
    return values


def control_snapshot(camera: Any) -> dict[str, float]:
    """保存一组控件的当前值（供探测前后恢复）；**读不到的一律不记**，免得把坏值写回去。"""
    snapshot: dict[str, float] = {}
    cap = getattr(camera, "cap", None)
    if cap is None:
        return snapshot
    for name in SNAPSHOT_CONTROLS:
        prop = getattr(cv2, "CAP_PROP_" + name.upper(), None)
        if prop is None:
            continue
        try:
            value = float(cap.get(prop))
        except Exception:
            continue
        if valid_control_value(name, value):
            snapshot[name] = value
    return snapshot


def restore_controls(camera: Any, snapshot: dict[str, float]) -> None:
    """把控件恢复到快照的值（探测完必须调用）；**无效值一律跳过**。"""
    for name, value in snapshot.items():
        if valid_control_value(name, value):
            camera.set_control(name, value)


def fix_auto_white_balance(device: str | int, on: bool = True) -> tuple[bool, str]:
    """打开相机的**自动白平衡**（= 相机原本的默认），返回 ``(是否成功, 说明)``。

    为什么必须用 DSHOW：MSMF 后端读 ``CAP_PROP_AUTO_WB`` 只会得到无效值 −1，
    写它也未必生效；DSHOW 能正确读写这一对控件（实测 6500K ↔ 自动白平衡都生效）。

    ⚠️ 只在**用户明确点击**时调用；程序启动路径绝不调用（需求方要求启动零写入）。
    ⚠️ 调用前必须先释放相机（本函数要独占设备）。
    """
    source: Any = int(device) if str(device).isdigit() else device
    # 打开同样要限时：设备卡住时这里也会永久阻塞（2026-09-20 实测）
    box = open_capture_with_timeout(source, cv2.CAP_DSHOW, OPEN_TIMEOUT)
    if box.get("timeout"):
        return False, "打不开相机：DSHOW %.0f 秒无响应（设备被占用或驱动卡住，请拔插 USB）" % OPEN_TIMEOUT
    cap = box.get("cap")
    if cap is None or not box.get("opened"):
        with contextlib.suppress(Exception):
            if cap is not None:
                cap.release()
        return False, "打不开相机（被别的程序占用？）"
    try:
        before = cap.get(cv2.CAP_PROP_AUTO_WB)
        cap.set(cv2.CAP_PROP_AUTO_WB, 1.0 if on else 0.0)
        after = cap.get(cv2.CAP_PROP_AUTO_WB)
    finally:
        cap.release()
    ok = (after > 0) == on
    return ok, "自动白平衡 %g → %g（%s）" % (before, after, "已打开" if ok else "写入未生效")


def probe_control_effects(camera: Any) -> dict[str, dict[str, Any]]:
    """实测哪些控件**真的能影响画面**（只有 ``tools/probe_camera_controls.py`` 手动跑）。

    判据不是"读回值变没变"—— Windows 上读回值普遍不可信（实测曝光读回恒 -6、
    增益读回恒 0，但设置其实是生效的）。这里的判据是**画面统计量真的变了**：

    * 曝光 / 增益 / 亮度 → 看亮度均值跨度
    * 对比度 → 看灰度标准差跨度
    * 饱和度 → 看 S 通道均值跨度

    ⚠️ 关键技巧：探测前**先把手动曝光压到中间值**。否则画面一旦接近全白，
    增益/亮度的差异会被饱和吃掉，会被误判成"不支持"（2026-09-20 实测踩到）。

    ⚠️⚠️ **绝不允许探测白平衡**（``auto_wb`` / ``wb_temperature``）：这两个控件在 MSMF 下
    读到的是无效值 −1，恢复阶段写回去会把相机的自动白平衡关掉 → 画面**永久偏绿**
    （2026-09-20 事故，实测 auto_wb=0 时 G/R=1.46、打开后 0.96）。
    所以本函数不在任何自动流程里，只能由人手动跑，且永远不碰白平衡。
    """
    win = sys.platform.startswith("win")
    # ★先保存全部控件：探测会把它们改得乱七八糟，测完必须原样还回去
    snapshot = control_snapshot(camera)
    manual = 0.25 if win else 1.0
    camera.set_control("auto_exposure", manual)
    time.sleep(0.35)

    def sample(metric: str, repeats: int = 5) -> list[float]:
        """连读若干帧，返回指标序列（用于估计组内波动）。"""
        return [frame_stats(camera, 1).get(metric, -1.0) for _ in range(repeats)]

    def step(name: str, low: float, high: float, metric: str, min_diff: float) -> dict[str, Any]:
        """阶跃响应判据：低值稳定后的读数 vs 高值稳定后的读数。

        判定"生效"的条件是**组间差异显著大于组内波动**（≥3 倍标准差）。
        只看"跨度"不行 —— 画面统计量自己会漂移，同一份代码两次运行会得出相反结论。
        """
        camera.set_control(name.lower(), low)
        time.sleep(1.2)
        sample(metric, 3)  # 预热：丢掉收敛过程中的帧，否则组内波动会有几十
        before = sample(metric, 6)
        camera.set_control(name.lower(), high)
        time.sleep(1.2)
        sample(metric, 3)
        after = sample(metric, 6)
        diff = abs(statistics.fmean(before) - statistics.fmean(after))
        noise = max(statistics.pstdev(before), statistics.pstdev(after), 0.3)
        return {
            "effective": bool(diff >= max(min_diff, 2.0 * noise)),
            "metric": metric,
            "span": round(diff, 3),
            "noise": round(noise, 3),
            "before": round(statistics.fmean(before), 2),
            "after": round(statistics.fmean(after), 2),
        }

    result: dict[str, dict[str, Any]] = {}
    plan: list[tuple[str, float, float, str, float]] = [
        ("EXPOSURE", -13.0 if win else 30.0, -1.0 if win else 1200.0, "luma", 12.0),
        ("GAIN", 0.0, 255.0 if win else 100.0, "luma", 10.0),
        ("BRIGHTNESS", 0.0 if win else -64.0, 255.0 if win else 64.0, "luma", 10.0),
        ("CONTRAST", 0.0, 255.0 if win else 64.0, "std", 5.0),
        # ⚠️ 这里**曾经有 WB_TEMPERATURE**：探测它会把相机自动白平衡关掉、画面永久偏绿。
        # 白平衡永远不在探测范围内（见函数 docstring）。
        # ⚠️ 饱和度**绝对不能用 0**：这台相机把 0 持久化之后画面会永久变灰度
        ("SATURATION", 48.0, 200.0 if win else 100.0, "sat", 8.0),
    ]
    for name, low, high, metric, min_diff in plan:
        result[name] = step(name, low, high, metric, min_diff)
        if name == "EXPOSURE":
            # 探完曝光先压到中间值：否则画面接近全白时，后面几个控件的差异会被饱和吃掉
            camera.set_control("exposure", -9.0 if win else 250.0)
            time.sleep(0.5)
        elif name == "GAIN":
            camera.set_control("gain", 0.0)
            time.sleep(0.25)
    # ★把控件原样还回去（尤其是饱和度 —— 见 SAFE_DEFAULTS 上的事故说明）
    restore_controls(camera, snapshot)
    time.sleep(0.3)
    return result


# ==============================================================================
# 画质指标与黑柱粗检测
# ==============================================================================


def quality_metrics(frame: np.ndarray) -> dict[str, Any]:
    """亮度均值、过曝比例、清晰度（拉普拉斯方差），并给出判定键。"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    mean = float(gray.mean())
    over = float((gray >= OVEREXPOSE_LEVEL).mean())
    sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    if mean < UNDEREXPOSE_MEAN_WARN:
        verdict = "dark"
    elif over > OVEREXPOSE_RATIO_WARN:
        verdict = "over"
    elif sharp < SHARPNESS_LOW:
        verdict = "blur"
    else:
        verdict = "ok"
    # 偏色自检（**只读**统计）：相机自动白平衡一旦被关掉，画面会明显偏绿 —— 2026-09-20 事故。
    # 这里只报数，不做任何写入；判定阈值取得很宽，避免把"场景本身就是绿的"误报成故障。
    small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA).astype(np.float32)
    chan_b, chan_g, chan_r = (float(small[:, :, i].mean()) for i in range(3))
    g_over_r = chan_g / max(chan_r, 1e-6)
    g_over_b = chan_g / max(chan_b, 1e-6)
    return {
        "mean": round(mean, 1),
        "over_ratio": round(over, 4),
        "sharpness": round(sharp, 1),
        "verdict": verdict,
        "verdict_cn": VERDICT_TEXT[verdict],
        "g_over_r": round(g_over_r, 2),
        "green_cast": bool(g_over_r >= 1.3 and g_over_b >= 1.3),
        "verdict_ascii": VERDICT_ASCII[verdict],
    }


def detect_cylinder(frame: np.ndarray, work_width: int = 640) -> dict[str, Any] | None:
    """传统视觉粗检测黑色圆柱（只用于取景辅助，不参与训练/测距）。

    为了省 CPU，先把图缩到 ``work_width`` 宽再做阈值/形态学/找轮廓，
    最后把框按比例还原回原图坐标。实测 720p 全分辨率要 ~40ms，缩到 640 宽只要 ~10ms。

    返回 {x, y, w, h, ratio, fill, area} 或 None。
    """
    _, width = frame.shape[:2]
    scale = 1.0
    work = frame
    if work_width > 0 and width > work_width:
        scale = work_width / float(width)
        work = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _, mask = cv2.threshold(blur, DARK_THRESHOLD, 255, cv2.THRESH_BINARY_INV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    area_min = MIN_BLOB_AREA * scale * scale
    area_max = MAX_BLOB_AREA * scale * scale
    best: dict[str, Any] | None = None
    best_score = 0.0
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < area_min or area > area_max:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if w <= 0 or h <= 0:
            continue
        ratio = h / float(w)
        if ratio < RATIO_MIN or ratio > RATIO_MAX:
            continue
        fill = area / float(w * h)
        if fill < FILL_MIN:
            continue
        # 越接近圆柱真实比例 2:1、填充率越高，分越高
        score = (1.0 - abs(ratio - CYL_HEIGHT_MM / CYL_DIAMETER_MM) / 2.0) * fill * area
        if score > best_score:
            best_score = score
            best = {
                "x": int(x / scale),
                "y": int(y / scale),
                "w": int(w / scale),
                "h": int(h / scale),
                "ratio": round(ratio, 2),
                "fill": round(fill, 2),
                "area": int(area / (scale * scale)),
            }
    return best


def estimate_distance_mm(h_px: int, f_px: float = DEFAULT_F_PX) -> float:
    """单目粗估距离：Z = f * H_real / h_px。"""
    if h_px <= 0:
        return 0.0
    return f_px * CYL_HEIGHT_MM / float(h_px)


@dataclass
class SoftwareAdjust:
    """软件后处理参数（**所有滑块都走这里**：相机原图进，不做任何硬件调参）。

    ⚠️ 需求方 2026-09-20 明确要求：
      ① 启动时用相机**原本的参数**，不做任何硬件层面调参（实测硬件设置也基本无效果）；
      ② 所有调整一律走后处理；
      ③ 后处理必须对**保存的照片**生效（预览与成片一致）。

    各项语义（一律"0 / 1.0 = 不变"）：

    * ``exposure``    −100~100：整体乘性增益 ×0.25 ~ ×4（每 +50 约等于亮一档）
    * ``saturation``     0~2  ：HSV 的 S 通道缩放
    * ``brightness``  −100~100：整体加减（±100 灰度级）
    * ``contrast``     0.5~2.0：围绕 128 拉伸 / 压缩
    * ``temperature`` −100~100：负 = 偏冷（蓝），正 = 偏暖（红）
    * ``tint``        −100~100：负 = 偏绿，正 = 偏品红（**画面偏绿就往正拖**）
    """

    exposure: float = 0.0
    saturation: float = 1.0
    brightness: float = 0.0
    contrast: float = 1.0
    temperature: float = 0.0
    tint: float = 0.0

    def is_identity(self) -> bool:
        """是否所有项都是"不变"。"""
        return (
            self.exposure == 0.0
            and self.saturation == 1.0
            and self.brightness == 0.0
            and self.contrast == 1.0
            and self.temperature == 0.0
            and self.tint == 0.0
        )

    def as_text(self) -> str:
        """紧凑文本形式（写进 meta.csv 的 soft 列，便于复现）。"""
        if self.is_identity():
            return ""
        parts = []
        if self.exposure:
            parts.append("e=%g" % self.exposure)
        if self.saturation != 1.0:
            parts.append("s=%g" % self.saturation)
        if self.brightness:
            parts.append("b=%g" % self.brightness)
        if self.contrast != 1.0:
            parts.append("c=%g" % self.contrast)
        if self.temperature:
            parts.append("t=%g" % self.temperature)
        if self.tint:
            parts.append("n=%g" % self.tint)
        return ",".join(parts)


def apply_software_adjust(frame: np.ndarray, adjust: SoftwareAdjust) -> np.ndarray:
    """把软件后处理应用到一帧（预览与保存都调用，保证所见即所得）。

    顺序：曝光（乘）→ 色温/色调（通道增益）→ 亮度（加）→ 对比度（围绕 128）
    → 截断到 [0,255] → 饱和度（HSV 的 S 通道）。

    ⚠️ **绝不能用 ``cv2.convertScaleAbs``**：它取绝对值，亮度调到最小（偏移为负）时
    暗像素会被翻成亮像素 —— 整个画面反色。这正是需求方 2026-09-20 实测到的 bug。
    必须用 float 运算 + ``np.clip`` 截断。
    """
    if adjust.is_identity():
        return frame
    image: np.ndarray = frame.astype(np.float32)
    if adjust.exposure:
        image *= 2.0 ** (adjust.exposure / 50.0)
    if adjust.temperature or adjust.tint:
        # BGR 顺序：色温正 = 暖（红↑ 蓝↓）；色调正 = 品红（绿↓、红蓝↑），负 = 偏绿
        gain_b = 1.0 - adjust.temperature / 250.0 + adjust.tint / 400.0
        gain_g = 1.0 - adjust.tint / 250.0
        gain_r = 1.0 + adjust.temperature / 250.0 + adjust.tint / 400.0
        image *= np.array([gain_b, gain_g, gain_r], dtype=np.float32)
    if adjust.brightness:
        image += adjust.brightness * 2.55
    if adjust.contrast != 1.0:
        image = (image - 128.0) * adjust.contrast + 128.0
    image = np.clip(image, 0, 255).astype(np.uint8)
    if adjust.saturation != 1.0:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV).astype(np.float32)
        hsv[:, :, 1] = np.clip(hsv[:, :, 1] * adjust.saturation, 0, 255)
        image = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)
    return image


def draw_overlay(
    frame: np.ndarray,
    detection: dict[str, Any] | None,
    metrics: dict[str, Any],
    f_px: float = DEFAULT_F_PX,
    lines: bool = True,
    quality_text: bool = True,
) -> np.ndarray:
    """在原图上画辅助线与检测框（**只给预览用，绝不写进照片文件**）。

    注意：``cv2.putText`` 不支持中文字形，所以这里一律用 ASCII 文案
    （中文写在界面控件上，别画在画面里，否则会变成一串 ?）。
    """
    view = frame.copy()
    height, width = view.shape[:2]
    if lines:
        color = (0, 200, 255)
        cv2.line(view, (width // 2, 0), (width // 2, height), color, 1)
        cv2.line(view, (0, height // 2), (width, height // 2), color, 1)
        for ratio in (1 / 3.0, 2 / 3.0):
            x = int(width * ratio)
            cv2.line(view, (x, 0), (x, height), (0, 160, 255), 1)
    if detection is not None:
        x, y, w, h = detection["x"], detection["y"], detection["w"], detection["h"]
        cv2.rectangle(view, (x, y), (x + w, y + h), (0, 255, 0), 2)
        caption = "h=%dpx  ~%.0fmm" % (h, estimate_distance_mm(h, f_px))
        cv2.putText(
            view, caption, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
        )
    if quality_text:
        text = "brightness %.0f  sharp %.0f  %s" % (
            metrics.get("mean", 0),
            metrics.get("sharpness", 0),
            metrics.get("verdict_ascii", "?"),
        )
        cv2.putText(view, text, (10, height - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    return view


# ==============================================================================
# 会话与进度
# ==============================================================================


@dataclass
class SessionState:
    """会话进度（持久化到 progress.json）。"""

    name: str = ""
    created: str = ""
    operator: str = ""
    site: str = ""
    note: str = ""
    current: int = 0
    exposure: int = 0
    base_deg: int = DEFAULT_BASE_DEG
    groups: dict[str, dict[str, Any]] = field(default_factory=dict)
    files: list[dict[str, Any]] = field(default_factory=list)

    def group_state(self, gid: str, target: int) -> dict[str, Any]:
        """取（必要时初始化）某组的状态。"""
        item = self.groups.get(gid)
        if item is None:
            item = {"done": 0, "target": target, "state": "pending"}
            self.groups[gid] = item
        item["target"] = target
        return item

    def summary(self, matrix: list[Group]) -> dict[str, Any]:
        """整体进度统计。"""
        done_groups = sum(
            1 for g in matrix if self.group_state(g.gid, g.target_shots)["state"] == "done"
        )
        skipped = sum(
            1 for g in matrix if self.group_state(g.gid, g.target_shots)["state"] == "skipped"
        )
        shots = sum(int(self.group_state(g.gid, g.target_shots)["done"]) for g in matrix)
        want = sum(g.target_shots for g in matrix)
        return {
            "groups_total": len(matrix),
            "groups_done": done_groups,
            "groups_skipped": skipped,
            "groups_pending": len(matrix) - done_groups - skipped,
            "shots": shots,
            "shots_target": want,
        }


class Session:
    """负责落盘：目录、progress.json、meta.csv、文件命名、打包。"""

    def __init__(self, root: Path, matrix: list[Group]) -> None:
        self.root = Path(root)
        self.matrix = matrix
        self.lock = threading.Lock()
        self.state = SessionState()
        self.dir = self.root
        self.progress_path = self.root / "progress.json"
        self.meta_path = self.root / "meta.csv"
        self.thumbs = self.root / ".thumbs"
        self.load_or_create()

    # ---- 生命周期 ----
    def load_or_create(self) -> None:
        """有进度就续上（取最近修改的那个会话），没有就新建。

        注意：progress.json 存在**会话子目录**里（``<root>/<会话名>/progress.json``），
        所以重启时要扫描子目录；只看 ``<root>/progress.json`` 会永远找不到进度而新建会话。
        """
        self.root.mkdir(parents=True, exist_ok=True)
        candidates = sorted(
            self.root.glob("*/progress.json"),
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )
        for path in candidates:
            try:
                state = SessionState(**json.loads(path.read_text(encoding="utf-8")))
            except Exception:
                continue
            self._bind(path.parent)
            self.state = state
            return
        self.new_session()

    def _bind(self, directory: Path) -> None:
        """把会话文件路径绑到某个目录。"""
        self.dir = directory
        self.dir.mkdir(parents=True, exist_ok=True)
        self.progress_path = self.dir / "progress.json"
        self.meta_path = self.dir / "meta.csv"
        self.thumbs = self.dir / ".thumbs"
        self.thumbs.mkdir(parents=True, exist_ok=True)

    def new_session(
        self, name: str = "", operator: str = "", site: str = "", note: str = ""
    ) -> None:
        """新建会话目录并写表头。"""
        stamp = name or datetime.now().strftime("%Y-%m-%d_%H%M")
        self._bind(self.root / stamp)
        self.state = SessionState(
            name=stamp,
            created=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            operator=operator,
            site=site,
            note=note,
        )
        self.write_meta_header()
        self.save()

    def write_meta_header(self) -> None:
        """meta.csv 表头。"""
        with self.meta_path.open("w", newline="", encoding="utf-8") as handle:
            csv.writer(handle).writerow(list(META_FIELDS))

    def save(self) -> None:
        """进度落盘。"""
        self.progress_path.write_text(
            json.dumps(asdict(self.state), ensure_ascii=False, indent=2), encoding="utf-8"
        )

    # ---- 拍摄 ----
    def filename(self, group: Group, seq: int | None = None) -> str:
        """按规范生成文件名；``seq`` 不给就用该组当前的拍摄张数 +1。"""
        if seq is None:
            item = self.state.group_state(group.gid, group.target_shots)
            seq = int(item["done"]) + 1
        if group.targets == 0:
            return "neg_%s_%03d.jpg" % (group.gid, seq)
        return "tr_%04dmm_%s_%dt_%s_%s_%s_%03d.jpg" % (
            group.dist_mm or 0,
            group.lateral,
            group.targets,
            group.scene,
            group.angle,
            group.light,
            seq,
        )

    def free_filename(self, group: Group) -> tuple[str, int]:
        """找一个**不会覆盖已有照片**的文件名，返回 ``(文件名, 序号)``。

        ⚠️ 为什么需要：序号来自该组的拍摄计数，一旦计数被回绕
        （界面上按过「**重置本组计数**」），序号会从 001 重来 ——
        老版本会**直接把同名旧照片覆盖掉**（2026-09-21 实测：一次采集因此丢了 60 张的记录，
        meta.csv 里留下 60 行重名）。这里改成往后找空位，宁可序号跳号，也不覆盖已有数据。
        """
        item = self.state.group_state(group.gid, group.target_shots)
        seq = int(item["done"]) + 1
        existing = {str(record["filename"]) for record in self.state.files}
        name = self.filename(group, seq)
        while (self.dir / name).exists() or name in existing:
            seq += 1
            name = self.filename(group, seq)
        return name, seq

    def shoot(
        self,
        frame: np.ndarray,
        group: Group,
        exposure: int,
        note: str = "",
        base_deg: int | None = None,
        soft: str = "",
    ) -> dict[str, Any]:
        """存图 + 写 meta.csv + 更新进度。"""
        with self.lock:
            item = self.state.group_state(group.gid, group.target_shots)
            # ★用 free_filename：序号回绕时**往后找空位**，绝不覆盖已有照片
            name, seq = self.free_filename(group)
            path = self.dir / name
            # ★必须用 img_io.imwrite（Unicode 安全）：裸 cv2.imwrite 在**绝对中文路径**下
            #   返回 False（OpenCV 5.0.0.93 实测），而本项目的路径恰好含中文
            #   （E:\工程文档\...）→ 以前每次拍照都报「写文件失败」。
            if not img_io.imwrite_quality(path, frame, JPEG_QUALITY):
                return {
                    "ok": False,
                    "error": "写文件失败: %s（磁盘满/文件被占用？）" % path,
                }
            item["done"] = max(int(item["done"]) + 1, seq)
            if item["done"] >= item["target"]:
                item["state"] = "done"
            record = {
                "filename": name,
                "gid": group.gid,
                "zone": group.zone,
                "distance_mm": group.dist_mm or "",
                "lateral": group.lateral,
                "targets": group.targets,
                "scene": group.scene,
                "angle": group.angle,
                "light": group.light,
                "base_deg": self.state.base_deg if base_deg is None else base_deg,
                "seq": seq,
                "exposure": exposure,
                "soft": soft,
                "shot_time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                "note": note,
            }
            with self.meta_path.open("a", newline="", encoding="utf-8") as handle:
                csv.writer(handle).writerow([record[key] for key in META_FIELDS])
            self.state.files.append(record)
            self.save()
            self.make_thumb(name, frame)
            return {
                "ok": True,
                "file": name,
                "group_done": item["done"],
                "group_target": item["target"],
            }

    def make_thumb(self, name: str, frame: np.ndarray) -> None:
        """生成缩略图（长边 240）。"""
        try:
            scale = 240.0 / max(frame.shape[:2])
            small = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            img_io.imwrite_quality(self.thumbs / name, small, 80)
        except Exception:
            pass

    def delete(self, names: list[str]) -> dict[str, Any]:
        """删除若干张（同时清 meta 记录并回退计数）。"""
        with self.lock:
            removed = []
            for name in names:
                path = self.dir / name
                if path.exists():
                    path.unlink()
                thumb = self.thumbs / name
                if thumb.exists():
                    thumb.unlink()
                record = next((r for r in self.state.files if r["filename"] == name), None)
                if record is not None:
                    self.state.files.remove(record)
                    item = self.state.group_state(str(record["gid"]), 0)
                    item["done"] = max(0, int(item["done"]) - 1)
                    if item["state"] == "done" and item["done"] < item["target"]:
                        item["state"] = "pending"
                removed.append(name)
            self.rewrite_meta()
            self.save()
            return {"ok": True, "removed": removed}

    def rewrite_meta(self) -> None:
        """按当前 files 重写 meta.csv（删除后保持一致）。"""
        self.write_meta_header()
        with self.meta_path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            for record in self.state.files:
                writer.writerow([record.get(key, "") for key in META_FIELDS])

    def counts(self) -> dict[str, int]:
        """按组统计已拍数量。"""
        return {
            group.gid: int(self.state.group_state(group.gid, group.target_shots)["done"])
            for group in self.matrix
        }

    def zip_bytes(self) -> Path:
        """把会话目录打包成 zip（返回文件路径）。"""
        out = self.root / ("%s_export.zip" % self.state.name)
        with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as archive:
            for path in sorted(self.dir.glob("*.jpg")):
                archive.write(path, path.name)
            if self.meta_path.exists():
                archive.write(self.meta_path, "meta.csv")
            if self.progress_path.exists():
                archive.write(self.progress_path, "progress.json")
        return out
