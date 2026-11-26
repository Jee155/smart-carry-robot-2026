"""label_core 的单测：预标注、YOLO 格式读写、按组划分、进度、导出。

这些都**不需要相机、不需要显示器**，直接跑：
``.venv\\Scripts\\python.exe -m pytest tests/test_label_core.py -q``
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import label_core
import numpy as np
import pytest

WIDTH, HEIGHT = 640, 360
FLOOR = 200  # 浅灰场地
DARK = 25  # 黑色圆柱


def make_scene(boxes: list[tuple[int, int, int, int]], floor: int = FLOOR) -> np.ndarray:
    """造一张"浅色场地 + 若干黑柱"的合成图。boxes 是 (x, y, w, h)。"""
    frame = np.full((HEIGHT, WIDTH, 3), floor, dtype=np.uint8)
    for x, y, w, h in boxes:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (DARK, DARK, DARK), -1)
    return frame


# ---------------------------------------------------------------- 预标注


def test_propose_boxes_finds_cylinder() -> None:
    """浅色场地上的黑柱要能被框出来，且位置误差很小。"""
    truth = (300, 120, 60, 120)  # 宽高比 2.0，和 φ50×H100 一致
    boxes = label_core.propose_boxes(make_scene([truth]))
    assert len(boxes) == 1, "应该恰好给出一个候选框"
    box = boxes[0]
    assert label_core.box_iou(box, {"x": truth[0], "y": truth[1], "w": truth[2], "h": truth[3]}) > 0.8
    assert box["score"] > 0.8
    assert abs(box["ratio"] - 2.0) < 0.2
    assert box["contrast"] > 100


def test_propose_boxes_finds_two_targets() -> None:
    """双目标组：两个黑柱要给出两个框（矩阵里有双目标布置）。"""
    boxes = label_core.propose_boxes(make_scene([(120, 140, 50, 100), (430, 120, 60, 125)]))
    assert len(boxes) == 2
    assert boxes[0]["x"] < boxes[1]["x"]


def test_propose_boxes_empty_on_plain_floor() -> None:
    """纯浅色场地（负样本）不能凭空出框。"""
    assert label_core.propose_boxes(make_scene([])) == []


def test_propose_boxes_rejects_flat_dark_blob() -> None:
    """又宽又扁的暗块（阴影 / 深色地面）不能出框 —— 高宽比先验会挡掉。"""
    assert label_core.propose_boxes(make_scene([(200, 300, 300, 50)])) == []


def test_propose_boxes_rejects_dark_background() -> None:
    """整幅都暗（严重欠曝）时不该给出"框住半个画面"的荒谬结果。"""
    assert label_core.propose_boxes(make_scene([], floor=15)) == []


def test_propose_boxes_splits_cylinder_from_dark_band() -> None:
    """回归：圆柱顶端与画面顶部**深色边缘带**粘连时，也必须能出框。

    2026-09-21 用真实数据发现：场地顶部有一条灰度 ≈89 的深色边缘带（5% 分位 65），
    而黑柱只有 ≈52。圆柱摆远时（1300/1500mm）像素少又紧贴那条带，单阈值
    （``min(Otsu, 120)``）会把两者**并成一整块扁块**（1280×143，比例 0.10）判掉 ——
    表现就是"圆柱明明在画面里却不出框"（实测命中率只有 75%）。
    多阈值扫描（压到 80）能把带子滤掉、圆柱干净分离，命中率回到 98%。
    """
    frame = np.full((HEIGHT, WIDTH, 3), FLOOR, dtype=np.uint8)
    frame[0:22, :] = 89  # 顶部深色边缘带
    truth = {"x": 300, "y": 10, "w": 40, "h": 120}  # 圆柱顶端顶到带子里
    cv2.rectangle(
        frame,
        (truth["x"], truth["y"]),
        (truth["x"] + truth["w"], truth["y"] + truth["h"]),
        (52, 52, 52),
        -1,
    )
    boxes = label_core.propose_boxes(frame)
    assert boxes, "圆柱与暗带粘连时应该仍能出框"
    assert label_core.box_iou(boxes[0], truth) > 0.6
    # 顶部那条带子本身不能被当成目标（框的下沿必须明显低于带子）
    assert all(box["y"] + box["h"] > 40 for box in boxes)


def test_ring_mean_and_iou() -> None:
    """两个几何小工具的边界行为。"""
    gray = np.full((100, 100), 200, dtype=np.uint8)
    gray[40:60, 40:60] = 50
    assert label_core.ring_mean(gray, 40, 40, 20, 20) == pytest.approx(200.0)
    assert label_core.box_iou({"x": 0, "y": 0, "w": 10, "h": 10}, {"x": 5, "y": 0, "w": 10, "h": 10}) == pytest.approx(
        1 / 3, abs=1e-6
    )
    assert label_core.box_iou({"x": 0, "y": 0, "w": 10, "h": 10}, {"x": 50, "y": 0, "w": 10, "h": 10}) == 0.0


# ---------------------------------------------------------------- YOLO 格式


def test_yolo_roundtrip() -> None:
    """像素框 → YOLO 文本 → 像素框，误差不超过 1 像素。"""
    boxes = [{"x": 100, "y": 60, "w": 50, "h": 100}, {"x": 400, "y": 200, "w": 30, "h": 62}]
    lines = label_core.to_yolo_lines(boxes, WIDTH, HEIGHT)
    assert lines[0].startswith("0 ")
    back = label_core.from_yolo_lines(lines, WIDTH, HEIGHT)
    assert len(back) == 2
    for original, restored in zip(boxes, back, strict=True):
        for key in ("x", "y", "w", "h"):
            assert abs(original[key] - restored[key]) <= 1


def test_yolo_values_are_normalized_and_clamped() -> None:
    """归一化必须在 0~1（越界的框要被夹住，否则训练会报错）。"""
    lines = label_core.to_yolo_lines([{"x": -50, "y": -20, "w": WIDTH + 100, "h": HEIGHT + 50}], WIDTH, HEIGHT)
    values = [float(item) for item in lines[0].split()[1:]]
    assert all(0.0 <= value <= 1.0 for value in values)


def test_write_read_labels_with_empty_boxes(tmp_path: Path) -> None:
    """没有框也要写一个**空文件**（空文件 = 合法的背景样本标签）。"""
    path = tmp_path / "labels" / "a.txt"
    label_core.write_labels(path, [], WIDTH, HEIGHT)
    assert path.exists() and path.read_text(encoding="utf-8") == "\n"
    assert label_core.read_labels(path, WIDTH, HEIGHT) == []
    assert label_core.read_labels(tmp_path / "missing.txt", WIDTH, HEIGHT) == []


def test_read_labels_skips_broken_lines(tmp_path: Path) -> None:
    """坏行（少字段 / 非数字）直接跳过，不能让标注器崩掉。"""
    path = tmp_path / "b.txt"
    path.write_text("0 0.5 0.5 0.1 0.2\n坏行\n0 0.1 0.2\n", encoding="utf-8")
    boxes = label_core.read_labels(path, WIDTH, HEIGHT)
    assert len(boxes) == 1


# ---------------------------------------------------------------- 会话扫描与进度


def build_session(root: Path, names: list[str], gids: dict[str, str] | None = None) -> Path:
    """造一个假的会话目录（图 + meta.csv）。

    ⚠️ 每个 gid 给一个**不同的距离**：划分是按"条件指纹"分组的（见 ``group_key``），
    如果所有组的条件都一样，它们会合成一个组、只能进同一个集合 —— 那是夹具的问题，不是代码的。
    """
    root.mkdir(parents=True, exist_ok=True)
    frame = make_scene([(300, 120, 60, 120)])
    for name in names:
        cv2.imwrite(str(root / name), frame)
    table = gids or dict.fromkeys(names, "g001")
    order = sorted(set(table.values()))
    with (root / "meta.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            ["filename", "gid", "distance_mm", "lateral", "targets", "scene", "angle", "light", "note"]
        )
        for name in names:
            gid = table.get(name, "g001")
            distance = str(250 + order.index(gid) * 50)
            writer.writerow([name, gid, distance, "C", "1", "s1", "a0", "g1", ""])
    return root


def test_scan_session_reads_meta(tmp_path: Path) -> None:
    """扫描会话目录：按文件名排序，并把 meta.csv 的信息挂上。"""
    session = build_session(tmp_path / "s", ["b.jpg", "a.jpg"])
    samples = label_core.scan_session(session)
    assert [sample.name for sample in samples] == ["a.jpg", "b.jpg"]
    assert samples[0].gid == "g001"
    assert samples[0].distance_mm == "250"
    assert samples[0].label == session / "labels" / "a.txt"
    assert "250mm" in samples[0].caption()


def test_scan_session_without_meta(tmp_path: Path) -> None:
    """没有 meta.csv 也要能扫出图（只是没有额外信息）。"""
    session = tmp_path / "s2"
    session.mkdir()
    cv2.imwrite(str(session / "x.jpg"), make_scene([]))
    samples = label_core.scan_session(session)
    assert len(samples) == 1
    assert samples[0].gid == ""


def test_review_state_roundtrip(tmp_path: Path) -> None:
    """人工过图进度要能存盘、读回（断点续标的关键）。"""
    session = tmp_path / "s3"
    session.mkdir()
    state = label_core.ReviewState(session)
    state.mark("a.jpg", "human")
    state.index = 7
    state.save()
    loaded = label_core.ReviewState(session).load()
    assert loaded.is_reviewed("a.jpg")
    assert loaded.sources["a.jpg"] == "human"
    assert loaded.index == 7
    loaded.reset("a.jpg")
    assert not loaded.is_reviewed("a.jpg")


def test_review_state_survives_broken_file(tmp_path: Path) -> None:
    """状态文件坏掉时不能打不开标注器（当空状态处理）。"""
    session = tmp_path / "s4"
    session.mkdir()
    (session / label_core.STATE_NAME).write_text("{ 这不是 json", encoding="utf-8")
    state = label_core.ReviewState(session).load()
    assert state.reviewed == set()
    assert state.index == 0


# ---------------------------------------------------------------- 划分与导出


def test_plan_split_keeps_groups_together(tmp_path: Path) -> None:
    """**同一组必须整体进同一个集合**（否则相邻近似帧会同时进训练和验证）。"""
    names = ["g%03d_%d.jpg" % (index, shot) for index in range(1, 11) for shot in range(3)]
    gids = {name: name.split("_")[0] for name in names}
    session = build_session(tmp_path / "s5", names, gids)
    samples = label_core.scan_session(session)
    assignment = label_core.plan_split(samples)
    for sample in samples:
        same_group = [assignment[item.name] for item in samples if item.gid == sample.gid]
        assert len(set(same_group)) == 1, "同组被拆到不同集合了"
    counts = {"train": 0, "val": 0, "test": 0}
    for split in assignment.values():
        counts[split] += 1
    assert counts["train"] + counts["val"] + counts["test"] == len(names)
    assert counts["train"] > counts["val"] > 0
    # 可复现：同样的输入必须给出同样的划分
    assert label_core.plan_split(samples) == assignment


def test_plan_split_keeps_same_condition_groups_together() -> None:
    """回归：**条件相同**的两个组必须进同一个集合。

    拍摄矩阵里有 13 对"条件完全相同"的组（例：`600mm C 1t s3 a0 g1` = **g039 与 g043**），
    它们的文件名一模一样、内容是同一个位置同一个距离的近重复帧。若按 gid 划分，
    这两组会一个进 train、一个进 val —— **近重复帧泄漏**，验证指标虚高
    （2026-09-21 在真实数据上撞到：g039 的 004~006 进了 train、g043 的 001~003 进了 val）。
    """

    def make(name: str, gid: str, distance: str, lateral: str, scene: str) -> label_core.Sample:
        return label_core.Sample(
            name=name,
            image=Path(name),
            label=Path(name),
            gid=gid,
            distance_mm=distance,
            lateral=lateral,
            scene=scene,
            light="g1",
            extra={"angle": "a0", "targets": "1"},
        )

    samples: list[label_core.Sample] = []
    # 5 个"条件" × 2 个 gid × 3 张 = 30 张；每个条件的两组必须落在同一个集合
    for index, distance in enumerate(("250", "400", "600", "800", "1000")):
        for gid in ("g%03dA" % index, "g%03dB" % index):
            for shot in range(1, 4):
                samples.append(
                    make(
                        "tr_%04dmm_C_1t_s1_a0_g1_%03d.jpg" % (int(distance), shot),
                        gid,
                        distance,
                        "C",
                        "s1",
                    )
                )
    assignment = label_core.plan_split(samples)
    by_condition: dict[str, set[str]] = {}
    for sample in samples:
        key = "%s|%s|%s" % (sample.distance_mm, sample.lateral, sample.scene)
        by_condition.setdefault(key, set()).add(assignment[sample.name])
    assert all(len(splits) == 1 for splits in by_condition.values()), by_condition
    assert set(assignment.values()) >= {"train", "val"}


def test_plan_split_mixes_negatives_into_every_split() -> None:
    """回归：**每个集合都要有负样本**，否则 val/test 测不出误检率。

    负样本组很大（实测 45/28/21…张）又不能拆（同场景连续帧），若和正样本混在一起按
    组大小排序分配，负样本会几乎全落进 train（实测 130/1/0）→ val/test 全是正样本图。
    修法：正、负样本**各自**按 7:2:1 分，再合并。
    """
    samples: list[label_core.Sample] = []
    # 正样本：8 个条件组 × 3 张
    for index in range(8):
        for shot in range(1, 4):
            name = "tr_%04dmm_C_1t_s1_a0_g1_%03d.jpg" % (250 + index * 50, shot)
            samples.append(
                label_core.Sample(
                    name=name,
                    image=Path(name),
                    label=Path(name),
                    gid="gp%02d" % index,
                    distance_mm=str(250 + index * 50),
                    lateral="C",
                    scene="s1",
                    light="g1",
                    extra={"angle": "a0", "targets": "1"},
                )
            )
    # 负样本：3 个大组（15/12/9 张），模拟"组很大且不能拆"
    for index, count in enumerate((15, 12, 9)):
        for shot in range(1, count + 1):
            name = "neg_g%03d_%03d.jpg" % (index, shot)
            samples.append(
                label_core.Sample(
                    name=name,
                    image=Path(name),
                    label=Path(name),
                    gid="g%03d" % index,
                    distance_mm="",
                    lateral="-",
                    scene="s1",
                    light="g1",
                    extra={"angle": "a0", "targets": "0"},
                )
            )
    assignment = label_core.plan_split(samples)
    negatives: dict[str, int] = dict.fromkeys(("train", "val", "test"), 0)
    positives: dict[str, int] = dict.fromkeys(("train", "val", "test"), 0)
    for sample in samples:
        bucket = negatives if sample.extra["targets"] == "0" else positives
        bucket[assignment[sample.name]] += 1
    assert all(count > 0 for count in negatives.values()), negatives
    assert all(count > 0 for count in positives.values()), positives


def test_export_dataset(tmp_path: Path) -> None:
    """导出：目录结构、data.yaml、计数都要对。"""
    names = ["g%03d_%d.jpg" % (index, shot) for index in range(1, 6) for shot in range(3)]
    gids = {name: name.split("_")[0] for name in names}
    session = build_session(tmp_path / "s6", names, gids)
    samples = label_core.scan_session(session)
    for sample in samples:
        label_core.write_labels(sample.label, [{"x": 300, "y": 120, "w": 60, "h": 120}], WIDTH, HEIGHT)
    out = tmp_path / "dataset"
    result = label_core.export_dataset(session, out, samples=samples)
    assert result["total"] == len(names)
    assert result["missing_labels"] == 0
    yaml_text = (out / "data.yaml").read_text(encoding="utf-8")
    assert "black_cylinder" in yaml_text
    assert "train: images/train" in yaml_text
    for split in ("train", "val", "test"):
        images = list((out / "images" / split).glob("*.jpg"))
        labels = list((out / "labels" / split).glob("*.txt"))
        assert len(images) == len(labels) == result["counts"][split]
        assert result["counts"][split] > 0


def test_export_dataset_only_reviewed(tmp_path: Path) -> None:
    """只导出人工过完的图（宁可少，不要脏）。"""
    session = build_session(tmp_path / "s7", ["a.jpg", "b.jpg"])
    samples = label_core.scan_session(session)
    for sample in samples:
        label_core.write_labels(sample.label, [], WIDTH, HEIGHT)
    state = label_core.ReviewState(session)
    state.mark("a.jpg", "human")
    result = label_core.export_dataset(
        session, tmp_path / "out", samples=samples, only_reviewed=True, state=state
    )
    assert result["total"] == 1


# ---------------------------------------------------------------- 质控小工具


def test_label_stats_and_suspect_reason() -> None:
    """质控提示：比例正常就别说可疑，比例离谱要能指出来。"""
    good = [{"x": 0, "y": 100, "w": 50, "h": 100, "score": 0.9}]
    stats = label_core.label_stats(good, WIDTH, HEIGHT)
    assert stats["count"] == 1
    assert stats["ratio_ok"] is True
    assert label_core.suspect_reason(good[0]) == ""
    assert "贴顶" in label_core.suspect_reason({"x": 0, "y": 0, "w": 33, "h": 68, "score": 0.9})
    assert "扁" in label_core.suspect_reason({"x": 0, "y": 100, "w": 200, "h": 100, "score": 0.9})
    assert "瘦长" in label_core.suspect_reason({"x": 0, "y": 100, "w": 20, "h": 200, "score": 0.9})
    assert "分数偏低" in label_core.suspect_reason({"x": 0, "y": 100, "w": 50, "h": 100, "score": 0.5})
    assert label_core.label_stats([], WIDTH, HEIGHT) == {"count": 0}


def test_prelabel_report(tmp_path: Path) -> None:
    """预标注报告要能落成 CSV（回查哪张没出框）。"""
    session = tmp_path / "s8"
    session.mkdir()
    path = label_core.write_prelabel_report(
        session,
        [{"filename": "a.jpg", "boxes": 1, "best_score": 0.9, "suspect": "", "ratios": "2.00", "note": ""}],
    )
    assert path.exists()
    rows = list(csv.DictReader(path.read_text(encoding="utf-8").splitlines()))
    assert rows[0]["filename"] == "a.jpg"
    assert json.dumps(rows[0])  # 可序列化（不出意外类型）
