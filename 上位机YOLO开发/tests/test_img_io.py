"""img_io 的单测：**中文路径必须能读写**。

2026-09-20 实测（本机 OpenCV 5.0.0.93）：裸 ``cv2.imwrite`` / ``cv2.imread`` 遇到
**含中文的绝对路径**直接失败（写返回 False、读返回 None），而本项目根目录就是
``E:\\工程文档\\27工创赛\\上位机YOLO开发``，采集台又用 ``--outdir "%CD%\\capture_data"``
（绝对路径）启动 → 于是每次拍照都报「写文件失败」。所以图片读写一律走 ``img_io``。
"""

from __future__ import annotations

from pathlib import Path

import capture_core
import img_io
import numpy as np


def test_write_and_read_with_chinese_path(tmp_path: Path) -> None:
    """中文目录 + 中文文件名：写得进、读得回来。"""
    target_dir = tmp_path / "工程文档" / "采集数据"
    frame = np.full((32, 48, 3), 90, dtype=np.uint8)
    frame[:, :24] = 200
    path = target_dir / "测试_001.jpg"
    assert img_io.imwrite_quality(path, frame) is True
    assert path.exists() and path.stat().st_size > 0
    back = img_io.imread(path)
    assert back is not None
    assert back.shape == frame.shape


def test_imwrite_creates_missing_directories(tmp_path: Path) -> None:
    """目标目录不存在时要自动建（裸 cv2.imwrite 不会建目录，这也是个坑）。"""
    path = tmp_path / "新目录" / "子目录" / "a.jpg"
    assert img_io.imwrite(path, np.zeros((8, 8, 3), dtype=np.uint8)) is True
    assert path.exists()


def test_imwrite_returns_false_instead_of_raising(tmp_path: Path) -> None:
    """空帧必须**返回 False**，而不是像裸 cv2.imwrite 那样抛异常打断界面。"""
    assert img_io.imwrite(tmp_path / "x.jpg", None) is False
    assert img_io.imwrite(tmp_path / "y.jpg", np.zeros((0, 0, 3), dtype=np.uint8)) is False


def test_imread_returns_none_for_missing_file(tmp_path: Path) -> None:
    """读不到就返回 None（调用方好判断），不抛异常。"""
    assert img_io.imread(tmp_path / "不存在.jpg") is None


def test_session_shoot_with_absolute_chinese_path(tmp_path: Path) -> None:
    """回归：采集台用**绝对中文路径**拍照必须成功（用户报的「写文件失败」）。

    这条用例在修复前会失败 —— 因为 ``Session.shoot`` 里用的是裸 ``cv2.imwrite``。
    """
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path / "工程文档" / "capture_data", matrix)
    assert str(session.dir).isascii() is False, "这个用例必须在含中文的路径下跑才有意义"
    frame = np.full((64, 96, 3), 120, dtype=np.uint8)
    result = session.shoot(frame, matrix[0], 0, note="单测")
    assert result.get("ok") is True, result
    name = str(result["file"])
    assert (session.dir / name).exists(), "原图没落盘"
    assert (session.thumbs / name).exists(), "缩略图没落盘"
    assert session.meta_path.read_text(encoding="utf-8").count("\n") >= 2  # 表头 + 1 行数据


def test_probe_unicode_paths_selfcheck(tmp_path: Path) -> None:
    """自检函数要如实报告"这条路能不能走通"。"""
    report = img_io.probe_unicode_paths(tmp_path / "工程文档")
    assert report["imgio_absolute"] is True
    assert report["read_back"] is True
    assert report["is_ascii"] is False
