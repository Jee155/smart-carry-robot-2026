"""采集台（tools/capture_core.py）的纯逻辑单元测试。

不依赖相机、不依赖网络：只测矩阵生成、命名规范、进度回退、检测与画质这些纯函数。
"""

from __future__ import annotations

import time
from pathlib import Path

import capture_core
import numpy as np
import pytest


def test_open_capture_with_timeout_gives_up_and_releases() -> None:
    """回归：打开相机**必须限时**，超时后那个迟到的手柄要被释放。

    2026-09-20 实测：设备卡住时 ``cv2.VideoCapture`` 会无限期阻塞（6 秒硬超时都抓不到返回），
    而 OpenCV 没有打开超时 —— 没有这道闸，程序就是"一打开相机就永久卡死"。
    """
    made: list[FakeCap] = []

    class FakeCap:
        def __init__(self) -> None:
            self.released = False

        def isOpened(self) -> bool:  # noqa: N802  (模仿 OpenCV 接口)
            return False

        def release(self) -> None:
            self.released = True

    def slow_opener(source: object, flag: int) -> object:
        """模拟"卡住的驱动"：0.5 秒后才返回。"""
        time.sleep(0.5)
        cap = FakeCap()
        made.append(cap)
        return cap

    started = time.perf_counter()
    box = capture_core.open_capture_with_timeout(1, 0, timeout=0.1, opener=slow_opener)
    elapsed = time.perf_counter() - started
    assert box["timeout"] is True
    assert box["opened"] is False
    assert box["cap"] is None
    assert elapsed < 0.4, "超时必须立刻返回，不能等驱动"
    time.sleep(0.6)  # 等那个迟到的线程醒过来
    assert made and made[0].released is True, "超时放弃后，迟到的手柄必须被 release（否则它一直占着设备）"


def test_list_cameras_skips_in_use_device() -> None:
    """回归：扫描**必须跳过正在采集的那台设备**。

    两个句柄抢同一台相机会打断正在跑的流、甚至把设备卡死 —— 这就是
    "点扫描/刷新直接卡死"的根因。被跳过的设备仍要出现在列表里（标注"使用中"）。
    """
    probed: list[int] = []

    def fake_probe(
        index: int, width: int, height: int, timeout: float = 0.0
    ) -> dict[str, object]:
        probed.append(index)
        return {
            "index": index,
            "device": str(index),
            "openable": index in (0, 2),
            "width": width,
            "height": height,
            "fps": 0.0,
            "backend": "FAKE",
            "name": "",
            "error": "",
            "timeout": False,
        }

    found = capture_core.list_cameras(
        4, 1280, 720, skip=["1"], per_index_timeout=0.01, probe=fake_probe
    )
    assert 1 not in probed, "正在使用的设备绝不能被探测"
    assert sorted(probed) == [0, 2, 3]
    assert [entry["index"] for entry in found] == [0, 1, 2]
    skipped = next(entry for entry in found if entry["index"] == 1)
    assert skipped["in_use"] is True


def test_device_label_marks_in_use_and_timeout() -> None:
    """下拉框文案要把"使用中/无响应"标出来，别让用户以为扫不到。"""
    assert "使用中" in capture_core.device_label({"index": 1, "in_use": True, "width": 0, "height": 0})
    assert "无响应" in capture_core.device_label({"index": 2, "timeout": True, "width": 0, "height": 0})
    assert (
        capture_core.device_label({"index": 0, "width": 1280, "height": 720})
        == "设备 0 · 1280x720"
    )


def test_matrix_shape() -> None:
    """矩阵规模必须与采集方案一致（82 组 / 345 张）。"""
    matrix = capture_core.build_matrix()
    assert len(matrix) == 82
    assert sum(group.target_shots for group in matrix) == 345
    assert len({group.gid for group in matrix}) == len(matrix)


def test_matrix_covers_all_distances_and_negative_zone() -> None:
    """7 个距离档都要有；负样本单独成区且目标数为 0。"""
    matrix = capture_core.build_matrix()
    distances = {group.dist_mm for group in matrix if group.dist_mm}
    # 主矩阵的 7 个距离档必须全覆盖（专项组还会有 200/300/500 等额外档）
    assert set(capture_core.DISTANCES_MM).issubset(distances)
    negatives = [group for group in matrix if group.targets == 0]
    assert len(negatives) == len(capture_core.NEG_CATEGORIES)
    assert all(group.zone == "负样本" for group in negatives)


def test_estimate_distance() -> None:
    """Z = f * H / h：f=914、H=100mm、h=91px 时应约 1004mm。"""
    assert capture_core.estimate_distance_mm(91, 914.0) == pytest.approx(1004.4, abs=1.0)
    assert capture_core.estimate_distance_mm(0, 914.0) == 0.0


def test_detect_cylinder_restores_coordinates() -> None:
    """在 1280×720 上画的 50×100 黑柱，检测后坐标要还原到原图尺度。"""
    frame = np.full((720, 1280, 3), 220, dtype=np.uint8)
    frame[300:400, 600:650] = 10
    detection = capture_core.detect_cylinder(frame)
    assert detection is not None
    assert 590 <= detection["x"] <= 610
    assert 40 <= detection["w"] <= 60
    assert 90 <= detection["h"] <= 110
    # 比例应接近圆柱的 2:1
    assert 1.8 <= detection["ratio"] <= 2.2


def test_detect_cylinder_ignores_flat_background() -> None:
    """纯白底不应误检。"""
    frame = np.full((720, 1280, 3), 230, dtype=np.uint8)
    assert capture_core.detect_cylinder(frame) is None


def test_quality_metrics_verdicts() -> None:
    """过曝与偏暗要能被判出来（键是英文，中文只作为展示文案）。"""
    over = capture_core.quality_metrics(np.full((480, 640, 3), 255, dtype=np.uint8))
    assert over["verdict"] == "over"
    assert over["verdict_cn"] == "有过曝"
    assert over["verdict_ascii"] == "OVER-EXP"
    dark = capture_core.quality_metrics(np.full((480, 640, 3), 5, dtype=np.uint8))
    assert dark["verdict"] == "dark"
    ok = capture_core.quality_metrics(np.full((480, 640, 3), 128, dtype=np.uint8))
    assert ok["verdict"] in ("ok", "blur")


def test_shoot_never_overwrites_existing_photo(tmp_path: Path) -> None:
    """回归：序号回绕时（按过「重置本组计数」）**绝不能覆盖已有照片**。

    2026-09-21 事故：`shoot()` 直接用"该组张数 +1"当序号，计数被重置后序号从 001 重来 →
    同名照片被**静默覆盖**，一次采集丢了 60 张的记录（meta.csv 里留下 60 行重名）。
    现在改成往后找空位：宁可序号跳号，也不覆盖数据。
    """
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path / "工程文档" / "cap", matrix)
    group = matrix[0]
    frame = np.full((16, 16, 3), 100, dtype=np.uint8)

    first = session.shoot(frame, group, 0)
    assert first["ok"] is True
    first_name = str(first["file"])
    assert first_name.endswith("_001.jpg")

    # 模拟"重置本组计数"：把已完成张数清零
    item = session.state.group_state(group.gid, group.target_shots)
    item["done"] = 0
    second = session.shoot(frame, group, 0)
    assert second["ok"] is True
    second_name = str(second["file"])

    assert second_name != first_name, "重名会覆盖旧照片"
    assert (session.dir / first_name).exists(), "老照片必须还在"
    assert (session.dir / second_name).exists()
    names = [record["filename"] for record in session.state.files]
    assert len(names) == len(set(names)), "meta 里不该出现重名"
    assert len(list(session.dir.glob("*.jpg"))) == 2


def test_software_brightness_min_does_not_invert() -> None:
    """回归：亮度拖到最小**不能反色**（需求方 2026-09-20 报的 bug）。

    旧实现用 ``cv2.convertScaleAbs``，它取**绝对值** —— 偏移为负时暗像素被翻成亮像素，
    整幅画面反色。现在必须用 float 运算 + ``np.clip`` 截断。
    """
    frame = np.zeros((40, 40, 3), dtype=np.uint8)
    frame[::2] = 200  # 一半全黑、一半亮
    dark = capture_core.apply_software_adjust(
        frame, capture_core.SoftwareAdjust(brightness=-100.0)
    )
    assert dark.max() == 0, "亮度最小应该全黑，而不是反色变成亮的"
    assert float(dark.mean()) == 0.0


def test_software_brightness_and_contrast_direction() -> None:
    """亮度是加法；对比度围绕 128 拉伸（亮暗差距变大）。"""
    frame = np.full((20, 20, 3), 100, dtype=np.uint8)
    brighter = capture_core.apply_software_adjust(
        frame, capture_core.SoftwareAdjust(brightness=40.0)
    )
    assert float(brighter.mean()) > float(frame.mean())

    stacked = np.concatenate(
        [np.full((20, 20, 3), 100, dtype=np.uint8), np.full((20, 20, 3), 160, dtype=np.uint8)]
    )
    stretched = capture_core.apply_software_adjust(
        stacked, capture_core.SoftwareAdjust(contrast=1.6)
    )
    gap = float(stretched[20:].mean()) - float(stretched[:20].mean())
    assert gap > 60.0  # 原本差 60，拉 1.6 倍后差约 96


def test_software_exposure_is_multiplicative() -> None:
    """曝光是乘性增益：+50 = ×2，−100 = ×0.25。"""
    frame = np.full((10, 10, 3), 50, dtype=np.uint8)
    up = capture_core.apply_software_adjust(frame, capture_core.SoftwareAdjust(exposure=50.0))
    down = capture_core.apply_software_adjust(frame, capture_core.SoftwareAdjust(exposure=-100.0))
    assert 95.0 <= float(up.mean()) <= 105.0
    assert 10.0 <= float(down.mean()) <= 15.0


def test_software_tint_direction() -> None:
    """色调：正 = 偏品红（减绿），负 = 偏绿。"""
    frame = np.full((10, 10, 3), 128, dtype=np.uint8)
    magenta = capture_core.apply_software_adjust(frame, capture_core.SoftwareAdjust(tint=60.0))
    green = capture_core.apply_software_adjust(frame, capture_core.SoftwareAdjust(tint=-60.0))
    b_m, g_m, r_m = (float(magenta[:, :, i].mean()) for i in range(3))
    b_g, g_g, r_g = (float(green[:, :, i].mean()) for i in range(3))
    assert g_m < g_g, "正值必须减绿"
    assert r_m > r_g and b_m > b_g, "正值同时抬红蓝 → 偏品红"


def test_software_saturation_and_identity() -> None:
    """饱和度 0 = 灰度；参数全零 = 原图一个像素都不动。"""
    frame = np.zeros((10, 10, 3), dtype=np.uint8)
    frame[:, :, 2] = 200  # 纯红
    grey = capture_core.apply_software_adjust(frame, capture_core.SoftwareAdjust(saturation=0.0))
    assert float(grey[:, :, 0].std()) == 0.0
    assert abs(float(grey[:, :, 0].mean()) - float(grey[:, :, 2].mean())) < 1.0
    assert np.array_equal(capture_core.apply_software_adjust(frame, capture_core.SoftwareAdjust()), frame)


def test_restore_and_validity_skip_sentinel_values() -> None:
    """回归：恢复控件时必须跳过 −1 这类无效值。

    否则 MSMF 下读到的 ``auto_wb = -1`` 会被写回相机 → 自动白平衡被关 → 画面永久偏绿
    （2026-09-20 事故）。同时曝光的负值（Windows 对数刻度）是**合法**的，不能误杀。
    """

    class FakeCamera:
        def __init__(self) -> None:
            self.writes: list[tuple[str, float]] = []

        def set_control(self, name: str, value: float) -> bool:
            self.writes.append((name, value))
            return True

    camera = FakeCamera()
    capture_core.restore_controls(
        camera, {"auto_wb": -1.0, "saturation": 128.0, "gain": -1.0, "exposure": -6.0}
    )
    assert camera.writes == [("saturation", 128.0), ("exposure", -6.0)]
    assert capture_core.valid_control_value("exposure", -6.0) is True
    assert capture_core.valid_control_value("auto_wb", -1.0) is False
    assert capture_core.valid_control_value("saturation", -1.0) is False
    assert capture_core.valid_control_value("wb_temperature", -1.0) is False


def test_quality_metrics_flags_green_cast() -> None:
    """偏绿自检：绿色占优的画面要能被标出来（只报数，绝不写相机）。"""
    green = np.zeros((180, 320, 3), dtype=np.uint8)
    green[:, :, 1] = 160  # G
    green[:, :, 2] = 90  # R
    green[:, :, 0] = 40  # B
    metrics = capture_core.quality_metrics(green)
    assert metrics["green_cast"] is True
    assert float(metrics["g_over_r"]) > 1.3
    neutral = capture_core.quality_metrics(np.full((180, 320, 3), 128, dtype=np.uint8))
    assert neutral["green_cast"] is False


def test_software_adjust_text_has_all_keys() -> None:
    """meta.csv 的 soft 列要能完整记录六个参数（照片可复现）。"""
    text = capture_core.SoftwareAdjust(
        exposure=10.0, saturation=1.2, brightness=5.0, contrast=1.1, temperature=20.0, tint=-8.0
    ).as_text()
    for key in ("e=10", "s=1.2", "b=5", "c=1.1", "t=20", "n=-8"):
        assert key in text
    assert capture_core.SoftwareAdjust().as_text() == ""


def test_filename_follows_plan(tmp_path: Path) -> None:
    """文件名必须符合 data_collection_plan.md 的命名规范。"""
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path, matrix)
    group = matrix[0]
    assert group.gid == "g001"
    assert session.filename(group) == "tr_0250mm_L_1t_s1_a0_g1_001.jpg"
    negative = next(item for item in matrix if item.targets == 0)
    assert session.filename(negative).startswith("neg_g")


def test_shoot_writes_file_meta_and_progress(tmp_path: Path) -> None:
    """拍一张：落图 + 追加 meta.csv + 组计数 +1。"""
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path, matrix)
    group = matrix[0]
    result = session.shoot(np.zeros((64, 64, 3), dtype=np.uint8), group, 100, "unit")
    assert result["ok"] is True
    assert result["file"] == "tr_0250mm_L_1t_s1_a0_g1_001.jpg"
    assert (session.dir / str(result["file"])).exists()
    assert session.state.group_state(group.gid, group.target_shots)["done"] == 1
    text = session.meta_path.read_text(encoding="utf-8")
    assert "tr_0250mm_L_1t_s1_a0_g1_001.jpg" in text
    assert "unit" in text


def test_delete_rolls_back_progress(tmp_path: Path) -> None:
    """删除后计数回退、文件消失、meta 同步重写。"""
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path, matrix)
    group = matrix[0]
    first = session.shoot(np.zeros((64, 64, 3), dtype=np.uint8), group, 100)
    session.delete([str(first["file"])])
    assert session.state.group_state(group.gid, group.target_shots)["done"] == 0
    assert not (session.dir / str(first["file"])).exists()
    assert "tr_0250mm" not in session.meta_path.read_text(encoding="utf-8")


def test_progress_survives_restart(tmp_path: Path) -> None:
    """重开进程后进度要能续上（分多次拍摄的前提）。"""
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path, matrix)
    group = matrix[0]
    session.shoot(np.zeros((64, 64, 3), dtype=np.uint8), group, 100)
    session.state.current = 5
    session.save()

    reopened = capture_core.Session(tmp_path, matrix)
    assert reopened.state.current == 5
    assert reopened.state.group_state(group.gid, group.target_shots)["done"] == 1


def test_summary_counts_states(tmp_path: Path) -> None:
    """进度汇总：已拍/跳过/待拍三类要分开统计。"""
    matrix = capture_core.build_matrix()
    session = capture_core.Session(tmp_path, matrix)
    first = matrix[0]
    session.state.group_state(first.gid, first.target_shots)["state"] = "skipped"
    session.save()
    summary = session.state.summary(matrix)
    assert summary["groups_skipped"] == 1
    assert summary["groups_pending"] == len(matrix) - 1
    assert summary["groups_total"] == len(matrix)
    assert summary["shots_target"] == sum(group.target_shots for group in matrix)
