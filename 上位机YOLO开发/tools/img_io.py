"""img_io.py — **Unicode 安全的**图片读写（Windows 中文路径必用）

背景（2026-09-20 实测，本机 OpenCV **5.0.0.93**）：

    cv2.imwrite  相对路径  capture_data/x.jpg                      → True
    cv2.imwrite  绝对中文  E:\\工程文档\\...\\capture_data\\x.jpg  → **False**
    cv2.imread   绝对中文  E:\\工程文档\\...\\capture_data\\x.jpg  → **None**（读不到）
    imencode + Python 文件对象写盘                                 → True

采集台是由 ``tools/run_capture_desktop.bat`` 用 ``--outdir "%CD%\\capture_data"`` 启动的，
拿到的就是**绝对中文路径**，于是每次拍照都报「写文件失败」—— 根因就在这里，不在磁盘/权限。

所以全项目的图片读写统一走本模块：**先在内存里编解码，再用 Python 的文件对象读写**
（``imencode`` + ``numpy.tofile`` / ``numpy.fromfile`` + ``imdecode``），
相对路径、绝对路径、中文路径都能用。本模块**不依赖项目里任何其它模块**，可被各处自由引用。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np


def imwrite(path: str | Path, frame: np.ndarray | None, params: list[int] | None = None) -> bool:
    """Unicode 安全的 ``cv2.imwrite``：返回是否成功（**不抛异常**，调用方好判断）。

    * 空帧/None → False（而不是让 OpenCV 抛异常把界面打断）；
    * 目标目录不存在 → 自动创建（``cv2.imwrite`` 不会建目录，这也是个坑）；
    * 编码格式按扩展名推断（``.jpg`` / ``.png`` …），默认 ``.jpg``。
    """
    if frame is None or getattr(frame, "size", 0) == 0:
        return False
    suffix = Path(path).suffix or ".jpg"
    try:
        ok, buffer = cv2.imencode(suffix, frame, params or [])
    except Exception:
        return False
    if not ok:
        return False
    try:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        buffer.tofile(str(target))
    except Exception:
        return False
    return True


def imread(path: str | Path, flags: int = cv2.IMREAD_COLOR) -> np.ndarray | None:
    """Unicode 安全的 ``cv2.imread``：读不到返回 ``None``。"""
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
    except Exception:
        return None
    if data.size == 0:
        return None
    try:
        return cv2.imdecode(data, flags)
    except Exception:
        return None


def imwrite_quality(path: str | Path, frame: np.ndarray, quality: int = 95) -> bool:
    """按 JPEG 质量写盘（JPEG 专用的小包装，省得每处都写那串参数）。"""
    return imwrite(path, frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])


def probe_unicode_paths(directory: str | Path) -> dict[str, Any]:
    """自检：在给定目录里用本模块与裸 cv2 各写一张，返回对比结果。

    用来一眼看出"这台机器/这个路径到底能不能直接 imwrite"（诊断脚本与单测共用）。
    """
    directory = Path(directory)
    frame = np.full((16, 16, 3), 128, dtype=np.uint8)
    ours = imwrite_quality(directory / "_imgio_ours.jpg", frame)
    with_relative = None
    try:  # 裸 cv2 + 相对路径（在工作目录下写，避免中文）
        with_relative = bool(cv2.imwrite("_imgio_raw.jpg", frame))
    except Exception:
        with_relative = False
    return {
        "dir": str(directory),
        "is_ascii": str(directory).isascii(),
        "imgio_absolute": ours,
        "raw_cv2_relative": with_relative,
        "read_back": imread(directory / "_imgio_ours.jpg") is not None,
    }
