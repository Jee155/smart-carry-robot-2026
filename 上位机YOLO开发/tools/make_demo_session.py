"""make_demo_session.py — 造一个**合成会话目录**，用来在没有真实照片时验证标注流程

它画的是"浅灰场地 + 车道 + 淡黄方块 + 1~2 个黑色圆柱"，并按单目公式
``h_px = f × 100 / Z``（f≈914）把圆柱画成对应距离该有的大小，
同时生成与采集台同字段的 ``meta.csv`` —— 所以标注器里显示的"距离/横向"信息是真的。

用途：

* 先把 ``tools/prelabel.py`` / ``tools/label_desktop.py`` 跑通、熟悉操作；
* 校验"框高 ↔ 距离"这条测距先验（合成图的真值我直接写在报告里）。

用法::

    .venv\\Scripts\\python.exe tools\\make_demo_session.py --out doc\\label_demo
    .venv\\Scripts\\python.exe tools\\prelabel.py --session doc\\label_demo
    .venv\\Scripts\\python.exe tools\\label_desktop.py --session doc\\label_demo
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_core import CYL_HEIGHT_MM, DEFAULT_F_PX, META_FIELDS

FLOOR = (198, 200, 202)  # 浅灰场地（BGR）
LANE = (150, 152, 154)  # 灰色车道
BLOCK = (170, 215, 235)  # 淡黄色方块
CYLINDER = (32, 32, 34)  # 黑色圆柱


def draw_field(width: int, height: int, rng: np.random.Generator) -> np.ndarray:
    """画一张场地底图：地面 + 十字车道 + 淡黄方块 + 轻微噪声与暗角。"""
    frame = np.full((height, width, 3), FLOOR, dtype=np.uint8)
    # 十字车道（400mm 宽 ≈ 画面里 1/4 宽）
    lane = int(width * 0.22)
    cv2.rectangle(frame, (width // 2 - lane // 2, 0), (width // 2 + lane // 2, height), LANE, -1)
    cv2.rectangle(frame, (0, height // 2 - lane // 2), (width, height // 2 + lane // 2), LANE, -1)
    # 淡黄色方块（450×450mm，摆在左下当干扰物）
    block = int(width * 0.18)
    cv2.rectangle(frame, (int(width * 0.05), int(height * 0.6)), (int(width * 0.05) + block, int(height * 0.6) + block), BLOCK, -1)
    noise = rng.normal(0, 3.0, frame.shape).astype(np.float32)
    frame = np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    # 暗角：模拟镜头渐晕，让预标注不至于"太干净"
    yy, xx = np.mgrid[0:height, 0:width]
    radius = np.sqrt(((xx - width / 2) / (width / 2)) ** 2 + ((yy - height / 2) / (height / 2)) ** 2)
    frame = np.clip(frame.astype(np.float32) * (1.0 - 0.12 * np.clip(radius, 0, 1.4))[:, :, None], 0, 255).astype(np.uint8)
    return frame


def draw_cylinder(frame: np.ndarray, cx: int, base_y: int, height_px: int, diameter_px: int) -> tuple[int, int, int, int]:
    """画一个黑色圆柱（矩形 + 顶面椭圆），返回它的真值框 (x, y, w, h)。

    真值框**包含顶面椭圆**（椭圆也是圆柱的一部分，人标注时也该框进去），
    所以上边界要往上让出椭圆的半高。
    """
    x0 = int(cx - diameter_px / 2)
    y0 = int(base_y - height_px)
    cap_rx = max(diameter_px // 2, 2)
    cap_ry = max(diameter_px // 6, 2)
    # 圆柱身：左右略亮、中间最深，做出一点立体感
    body = frame[y0:base_y, x0 : x0 + diameter_px]
    if body.size:
        gradient = np.linspace(1.25, 0.85, max(body.shape[1], 1), dtype=np.float32)[None, :, None]
        tinted = np.array(CYLINDER, dtype=np.float32)[None, None, :] * gradient
        body[:] = np.clip(tinted, 0, 255).astype(np.uint8)[:, : body.shape[1], :]
    cv2.ellipse(frame, (cx, y0), (cap_rx, cap_ry), 0, 0, 360, (60, 60, 62), -1)
    return x0, y0 - cap_ry, diameter_px, height_px + cap_ry


def main() -> int:
    parser = argparse.ArgumentParser(description="造合成会话目录（验证标注流程用）")
    parser.add_argument("--out", default="doc/label_demo", help="输出目录（会话目录）")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--shots", type=int, default=2, help="每组拍几张")
    args = parser.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    rows: list[dict[str, object]] = []

    cases: list[tuple[str, int, str, int]] = []
    for distance in (250, 400, 600, 800, 1000):
        for lateral, ratio in (("L", 0.30), ("C", 0.50), ("R", 0.70)):
            cases.append(("g%03d" % (len(cases) + 1), distance, lateral, int(args.width * ratio)))

    for gid, distance, lateral, cx in cases:
        height_px = int(DEFAULT_F_PX * CYL_HEIGHT_MM / distance)
        diameter_px = max(int(height_px / 2), 8)
        # 让圆柱看起来是"站在地上"：底边落在画面下部（远处更高一点）
        base_y = int(args.height * (0.82 if distance <= 600 else 0.72))
        for shot in range(1, args.shots + 1):
            frame = draw_field(args.width, args.height, rng)
            truth = draw_cylinder(frame, cx + (shot - 1) * 6, base_y, height_px, diameter_px)
            name = "demo_%04dmm_%s_%s_s%d.jpg" % (distance, lateral, gid, shot)
            cv2.imwrite(str(out / name), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
            rows.append(
                {
                    "filename": name,
                    "gid": gid,
                    "zone": "demo",
                    "distance_mm": distance,
                    "lateral": lateral,
                    "targets": 1,
                    "scene": "s1",
                    "angle": "a0",
                    "light": "g1",
                    "base_deg": 0,
                    "seq": shot,
                    "exposure": 0,
                    "soft": "",
                    "shot_time": "",
                    "note": "合成图 真值框 x=%d y=%d w=%d h=%d" % truth,
                }
            )

    with (out / "meta.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(META_FIELDS))
        writer.writeheader()
        for row in rows:
            writer.writerow(row)

    # 顺手把"真值框"也写成报告，方便核对预标注准不准
    lines = ["filename,x,y,w,h,distance_mm"]
    for row in rows:
        note = str(row["note"])
        truth_values = [item.split("=")[1] for item in note.split() if "=" in item]
        lines.append("%s,%s,%s" % (row["filename"], ",".join(truth_values), row["distance_mm"]))
    (out / "truth.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")

    print("合成会话已生成：%s（%d 张，%d 组）" % (out, len(rows), len(cases)))
    print("真值框：%s" % (out / "truth.csv"))
    print("覆盖距离：%s mm" % ", ".join(str(item[1]) for item in cases[::3]))
    print("像素高度：%s" % ", ".join("%dmm→%dpx" % (d, int(DEFAULT_F_PX * CYL_HEIGHT_MM / d)) for d in (250, 400, 600, 800, 1000)))
    print("框高宽比应恒定 ≈ %.2f（= %.0f/%.0f）" % (CYL_HEIGHT_MM / 50.0, CYL_HEIGHT_MM, 50.0))
    print("\n下一步：python tools/prelabel.py --session %s" % out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
