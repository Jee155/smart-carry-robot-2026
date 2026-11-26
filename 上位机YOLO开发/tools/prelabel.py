"""prelabel.py — 批量预标注：用传统视觉给所有照片生成**初始框**（YOLO 格式）

这一步是"给标注器打草稿"：机器先把框画上，人工在 ``tools/label_desktop.py`` 里
只做**确认 / 微调 / 删掉**，比从零手画省一大半时间。

用法::

    # 先看会出什么框，不写文件
    .venv\\Scripts\\python.exe tools\\prelabel.py --session capture_data\\2026-09-20_2130 --dry-run

    # 正式生成（写入 <会话>/labels/*.txt + <会话>/prelabel_report.csv）
    .venv\\Scripts\\python.exe tools\\prelabel.py --session capture_data\\2026-09-20_2130

安全约定（很重要）：

* **绝不覆盖人工改过的标签** —— 已被标记为人工过目的图默认跳过；
* ``--force`` 才会重写（会先备份成 ``*.txt.bak``）；
* 分数太低的图**故意不出框**（宁可让你手画，也不塞错框），报告里会列出来。
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import img_io
from capture_core import opencv_logging
from label_core import (
    REPORT_NAME,
    ReviewState,
    propose_boxes,
    scan_session,
    suspect_reason,
    write_labels,
    write_prelabel_report,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="批量预标注（给标注器生成初始框）")
    parser.add_argument("--session", required=True, help="会话目录（含 jpg + meta.csv）")
    parser.add_argument("--dry-run", action="store_true", help="只报告，不写任何文件")
    parser.add_argument("--force", action="store_true", help="连人工过目的图也重写（先备份）")
    parser.add_argument("--limit", type=int, default=0, help="只处理前 N 张（调试用）")
    args = parser.parse_args()

    _getter, setter = opencv_logging()
    if setter is not None:
        setter(0)

    session = Path(args.session)
    if not session.is_dir():
        print("会话目录不存在：%s" % session)
        return 1
    samples = scan_session(session)
    if not samples:
        print("会话目录里没有图片：%s" % session)
        return 1
    if args.limit > 0:
        samples = samples[: args.limit]

    state = ReviewState(session).load()
    rows: list[dict[str, object]] = []
    done = skipped = empty = suspects = 0
    started = time.perf_counter()

    for sample in samples:
        if state.is_reviewed(sample.name) and not args.force:
            skipped += 1
            continue
        frame = img_io.imread(sample.image)
        if frame is None:
            print("读不了：%s" % sample.name)
            continue
        height, width = frame.shape[:2]
        boxes = propose_boxes(frame)
        best = max((float(box["score"]) for box in boxes), default=0.0)
        reasons = [reason for reason in (suspect_reason(box) for box in boxes) if reason]
        if not boxes:
            empty += 1
        if reasons:
            suspects += 1
        rows.append(
            {
                "filename": sample.name,
                "boxes": len(boxes),
                "best_score": round(best, 3),
                "suspect": "是" if reasons else "",
                "ratios": ";".join("%.2f" % float(box["ratio"]) for box in boxes),
                "note": "｜".join(reasons),
            }
        )
        if not args.dry_run:
            if args.force and sample.label.exists():
                sample.label.with_suffix(".txt.bak").write_bytes(sample.label.read_bytes())
            write_labels(sample.label, boxes, width, height)
        done += 1

    if not args.dry_run and rows:
        report = write_prelabel_report(session, rows)
    else:
        report = session / REPORT_NAME

    elapsed = time.perf_counter() - started
    print(
        "\n预标注完成：处理 %d 张（跳过已人工过目 %d 张）｜无框 %d 张｜可疑 %d 张｜耗时 %.1fs"
        % (done, skipped, empty, suspects, elapsed)
    )
    if done:
        print("平均 %.0f ms/张" % (elapsed / done * 1000))
    if args.dry_run:
        print("（--dry-run：没有写任何文件）")
    else:
        print("标签目录：%s\n报告：%s" % (session / "labels", report))
        print("下一步：用标注器逐张过一遍 →  python tools/label_desktop.py --session \"%s\"" % session)
    print("\n无框或可疑的图**不是错误**：算法故意在没把握时不出框，交给你手画。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
