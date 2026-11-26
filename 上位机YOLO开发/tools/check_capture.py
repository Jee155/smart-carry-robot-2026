"""check_capture.py — 采集数据体检：照片/组覆盖、画质、文件与 meta 是否对得上

拍完（或分几天拍完）先跑这个，一眼看出**这份数据能不能拿去标注训练**：

* 组覆盖：矩阵里 82 组，哪些拍了、哪些完整、哪些被跳过（只拍了几张）
* 维度覆盖：距离 / 横向 / 目标数 / 场景 / 光照 各档够不够
* 画质：逐张算 亮度均值、过曝比例、清晰度，分出 太暗 / 过曝 / 模糊 / 正常
* 一致性：文件与 ``meta.csv`` 是否一一对应（有没有"有记录没图"或"有图没记录"）
* 命名与分辨率：文件名是否符合规范、是不是统一 1280×720

用法::

    .venv\\Scripts\\python.exe tools\\check_capture.py                    # 自动找图片最多的会话
    .venv\\Scripts\\python.exe tools\\check_capture.py --session capture_data\\2026-09-20_2022
    .venv\\Scripts\\python.exe tools\\check_capture.py --csv               # 额外导出逐张明细

产出：屏幕报告；``--csv`` 时另写 ``<会话>/capture_check.csv``（逐张画质与判定，方便挑图重拍）。
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

import img_io
from capture_core import (
    SCENE_LABEL,
    build_matrix,
    quality_metrics,
)
from label_core import read_meta

#: 亮度低于这个值就算"暗环境"（拍黑柱需要看清轮廓，太暗的图不适合训练）
DARK_MEAN = 55.0
#: 亮度高于这个值就算"偏亮/接近过曝"
BRIGHT_MEAN = 210.0
#: 清晰度（拉普拉斯方差）低于这个值才算**真的糊**。
#: ⚠️ 不能用 capture_core 里那个 60 的阈值：拉普拉斯方差**跟场景纹理强相关**，
#: 本赛题场地是近乎纯色的白地板 → 即使画面清晰，这个值也天然偏低（实测 1300mm 那批
#: 只有 16~30，但打开原图看是清楚的）。所以这里把门槛压到 25，并要求人工复核低分图。
SHARP_BLUR = 25.0


def find_session(root: Path) -> Path | None:
    """找图片最多的会话目录。"""
    best: Path | None = None
    best_count = -1
    for path in [root] + [item for item in root.glob("*") if item.is_dir()]:
        count = sum(1 for item in path.glob("*.jpg"))
        if count > best_count:
            best, best_count = path, count
    return best


def analyse(session: Path, matrix: list[Any]) -> dict[str, Any]:
    """逐张体检 + 组覆盖统计。"""
    meta = read_meta(session)
    images = sorted(session.glob("*.jpg"))
    rows: list[dict[str, Any]] = []
    by_gid: dict[str, list[str]] = defaultdict(list)
    for path in images:
        record = meta.get(path.name, {})
        frame = img_io.imread(path)
        if frame is None:
            rows.append(
                {
                    "filename": path.name,
                    "readable": False,
                    "gid": record.get("gid", ""),
                    "verdict": "读不出",
                    "mean": 0.0,
                    "over": 0.0,
                    "sharp": 0.0,
                    "size": "",
                }
            )
            continue
        height, width = frame.shape[:2]
        metrics = quality_metrics(frame)
        mean = float(metrics["mean"])
        over = float(metrics["over_ratio"])
        sharp = float(metrics["sharpness"])
        if metrics["verdict"] == "over":
            verdict = "过曝"
        elif mean < DARK_MEAN:
            verdict = "太暗"
        elif metrics["verdict"] == "dark":
            verdict = "偏暗"
        elif sharp < SHARP_BLUR:
            verdict = "模糊"
        elif mean > BRIGHT_MEAN:
            verdict = "偏亮"
        else:
            verdict = "正常"
        gid = str(record.get("gid", ""))
        by_gid[gid].append(path.name)
        rows.append(
            {
                "filename": path.name,
                "readable": True,
                "gid": gid,
                "distance": record.get("distance_mm", ""),
                "lateral": record.get("lateral", ""),
                "targets": record.get("targets", ""),
                "scene": record.get("scene", ""),
                "light": record.get("light", ""),
                "verdict": verdict,
                "mean": round(mean, 1),
                "over": round(over, 4),
                "sharp": round(sharp, 1),
                "size": "%dx%d" % (width, height),
            }
        )

    # ---- 组覆盖 ----
    groups: list[dict[str, Any]] = []
    for group in matrix:
        names = by_gid.get(group.gid, [])
        target = group.target_shots
        if not names:
            state = "未拍"
        elif len(names) >= target:
            state = "完整"
        else:
            state = "不足"
        groups.append(
            {
                "gid": group.gid,
                "label": "%s %smm %s %st %s" % (
                    group.zone,
                    group.dist_mm or "-",
                    group.lateral,
                    group.targets,
                    group.scene,
                ),
                "have": len(names),
                "target": target,
                "state": state,
            }
        )

    verdicts = Counter(row["verdict"] for row in rows)
    sizes = Counter(row["size"] for row in rows)
    missing_files = sorted(set(meta) - {path.name for path in images})
    extra_files = [row["filename"] for row in rows if row["gid"] == ""]
    return {
        "session": session,
        "rows": rows,
        "groups": groups,
        "verdicts": verdicts,
        "sizes": sizes,
        "missing_files": missing_files,
        "no_meta": extra_files,
        "by_gid": by_gid,
        "meta_count": len(meta),
        "image_count": len(images),
    }


def dimension_table(rows: list[dict[str, Any]], key: str, labels: dict[str, str] | None = None) -> str:
    """按某个维度统计张数（距离 / 横向 / 目标数 / 场景 / 光照）。"""
    counter: Counter[str] = Counter()
    for row in rows:
        value = str(row.get(key, "") or "?")
        counter[labels.get(value, value) if labels else value] += 1
    ordered = sorted(counter.items(), key=lambda item: item[0])
    return "　".join("%s:%d" % (name, count) for name, count in ordered)


def read_meta_rows(session: Path) -> list[dict[str, str]]:
    """按**行**读 meta.csv（保留重复行 —— 重名会让同名照片被覆盖，必须能查出来）。"""
    path = session / "meta.csv"
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8", newline="") as handle:
        return [dict(row) for row in csv.DictReader(handle)]


def main() -> int:
    parser = argparse.ArgumentParser(description="采集数据体检")
    parser.add_argument("--session", default="", help="会话目录（默认找图片最多的）")
    parser.add_argument("--root", default="capture_data")
    parser.add_argument("--csv", action="store_true", help="额外导出逐张明细 CSV")
    args = parser.parse_args()

    session = Path(args.session) if args.session else find_session(Path(args.root))
    if session is None or not session.is_dir():
        print("找不到会话目录")
        return 1
    matrix = build_matrix()
    report = analyse(session, matrix)
    rows = report["rows"]

    print("=" * 72)
    print("会话目录：%s" % session.resolve())
    print("照片：%d 张　｜　meta.csv 记录：%d 行　｜　矩阵：%d 组 / 目标 %d 张" % (
        report["image_count"],
        report["meta_count"],
        len(matrix),
        sum(group.target_shots for group in matrix),
    ))
    print("=" * 72)

    # ---- 文件与 meta 一致性 ----
    print("\n【一】文件与 meta 一致性")
    meta_rows = read_meta_rows(session)
    names_in_rows = [str(row.get("filename", "")) for row in meta_rows]
    duplicated = [name for name, count in Counter(names_in_rows).items() if count > 1]
    if len(meta_rows) != report["meta_count"]:
        print("  ⚠ meta.csv 有 %d 行，但只有 %d 个**不同文件名** → %d 行是重名"
              % (len(meta_rows), report["meta_count"], len(meta_rows) - report["meta_count"]))
    if duplicated:
        print("  ⚠ 重复文件名 %d 个（重名的照片会**互相覆盖**，只剩最后一张）：%s%s"
              % (len(duplicated), ", ".join(duplicated[:5]), " …" if len(duplicated) > 5 else ""))
        print("     → 通常是按过「重置本组计数」：序号回到 001 就会覆盖旧图。"
              "photo 本身没坏，但 meta 里有多余行，训练脚本请按**文件**遍历，别按 meta 行遍历。")
    if report["missing_files"]:
        print("  ⚠ 有 meta 记录但**文件不存在**：%d 张（前 5 个：%s）"
              % (len(report["missing_files"]), ", ".join(report["missing_files"][:5])))
        print("     → 这些图被删过（在资源管理器里删的？）或没写成功；meta 里会留下空记录，训练前请以文件为准。")
    else:
        print("  ✓ meta 里的每一行都能在磁盘上找到对应文件")
    if report["no_meta"]:
        print("  ⚠ 有文件但 meta 里没有记录：%d 张（%s）"
              % (len(report["no_meta"]), ", ".join(report["no_meta"][:5])))
    if not report["missing_files"] and not report["no_meta"]:
        print("  ✓ 文件与 meta 一一对应")

    # ---- 分辨率 ----
    print("\n【二】分辨率")
    for size, count in report["sizes"].most_common():
        print("  %s：%d 张" % (size or "读不出", count))

    # ---- 组覆盖 ----
    print("\n【三】组覆盖（矩阵 %d 组）" % len(matrix))
    states = Counter(group["state"] for group in report["groups"])
    print("  完整 %d 组　｜　不足 %d 组　｜　未拍 %d 组" % (
        states.get("完整", 0), states.get("不足", 0), states.get("未拍", 0)
    ))
    partial = [group for group in report["groups"] if group["state"] == "不足"]
    if partial:
        print("  只拍了一部分的组：")
        for group in partial[:15]:
            print("    %s  %d/%d  %s" % (group["gid"], group["have"], group["target"], group["label"]))
    skipped = [group for group in report["groups"] if group["state"] == "未拍"]
    if skipped:
        print("  完全没拍的组（%d 个）：%s" % (
            len(skipped), ", ".join(group["gid"] for group in skipped)
        ))

    # ---- 维度覆盖 ----
    print("\n【四】维度覆盖")
    print("  距离：%s" % dimension_table(rows, "distance"))
    print("  横向：%s" % dimension_table(rows, "lateral"))
    print("  目标数：%s" % dimension_table(rows, "targets"))
    print("  场景：%s" % dimension_table(rows, "scene", SCENE_LABEL))
    print("  光照：%s" % dimension_table(rows, "light"))

    # ---- 画质 ----
    print("\n【五】画质判定（阈值：暗 <%.0f，偏亮 >%.0f，过曝 >6%%，模糊由拉普拉斯方差判）"
          % (DARK_MEAN, BRIGHT_MEAN))
    for verdict, count in report["verdicts"].most_common():
        print("  %-4s：%d 张（%.1f%%）" % (verdict, count, count * 100.0 / max(len(rows), 1)))
    usable = sum(
        count for verdict, count in report["verdicts"].items() if verdict in ("正常", "偏亮")
    )
    print("  → 可直接用于训练（正常/偏亮）：%d 张" % usable)
    bad = [row for row in rows if row["verdict"] in ("太暗", "过曝", "模糊", "读不出")]
    if bad:
        print("  → 建议剔除或重拍：%d 张" % len(bad))
        for row in sorted(bad, key=lambda item: item["mean"])[:10]:
            print("     %-46s %-4s 亮度%6.1f 过曝%.1f%% 清晰%6.1f" % (
                row["filename"], row["verdict"], row["mean"], row["over"] * 100, row["sharp"]
            ))
    means = [float(row["mean"]) for row in rows if row.get("readable")]
    sharps = [float(row["sharp"]) for row in rows if row.get("readable")]
    if means:
        print("  亮度均值：中位 %.1f　范围 %.1f~%.1f" % (
            statistics.median(means), min(means), max(means)
        ))
        print("  清晰度：中位 %.1f　最低 %.1f" % (statistics.median(sharps), min(sharps)))

    # ---- 模糊集中在哪些距离档（判断是"没对好焦"还是"近距离超出最近对焦距离"）----
    by_distance: dict[str, list[str]] = defaultdict(list)
    for row in rows:
        if not row.get("readable"):
            continue
        key = str(row.get("distance") or "负样本/无距离")
        by_distance[key].append(str(row["verdict"]))
    if by_distance:
        print("\n  按距离档看判定：")
        for key in sorted(by_distance, key=lambda item: (item == "负样本/无距离", item)):
            verdicts_here = Counter(by_distance[key])
            blurry = verdicts_here.get("模糊", 0)
            total = len(by_distance[key])
            flag = "  ← 模糊集中" if blurry >= max(3, total * 0.4) else ""
            print("    %-12s 共 %3d 张：%s%s" % (
                key, total,
                "　".join("%s %d" % (name, count) for name, count in verdicts_here.most_common()),
                flag,
            ))

    # ---- 可用量按"正样本 / 负样本"拆开 ----
    print("\n  可用量拆分：")
    for label, predicate in (
        ("正样本（有目标）", lambda row: str(row.get("targets", "")) not in ("", "0")),
        ("负样本（无目标）", lambda row: str(row.get("targets", "")) == "0"),
    ):
        subset = [row for row in rows if row.get("readable") and predicate(row)]
        good = sum(1 for row in subset if row["verdict"] in ("正常", "偏亮"))
        print("    %s：%d 张，其中可用 %d 张" % (label, len(subset), good))

    # ---- 结论 ----
    print("\n【六】结论")
    complete_ratio = states.get("完整", 0) * 100.0 / max(len(matrix), 1)
    print("  完整组比例：%.0f%%（%d/%d）" % (complete_ratio, states.get("完整", 0), len(matrix)))
    print("  可用照片：%d 张（含负样本 %d 张）" % (
        usable, sum(1 for row in rows if str(row.get("targets", "")) == "0")
    ))
    if usable >= 250:
        print("  ✅ 数量足够训练第一版模型（建议 ≥200 张正样本 + ≥100 张负样本）")
    elif usable >= 150:
        print("  ⚠ 数量偏少但能先训一版；建议按缺的维度补拍")
    else:
        print("  ❌ 数量不足，建议补拍后再训练")
    print("  下一步：python tools\\prelabel.py --session \"%s\"" % session)

    if args.csv and rows:
        out = session / "capture_check.csv"
        fields = ["filename", "gid", "distance", "lateral", "targets", "scene", "light",
                  "verdict", "mean", "over", "sharp", "size"]
        with out.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for row in rows:
                writer.writerow(row)
        print("\n逐张明细已导出：%s" % out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
