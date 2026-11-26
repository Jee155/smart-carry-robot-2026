#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
mission2026.py —— 2026 智能搬运赛项 · 任务码 / 场地几何 / 计分常量
===============================================================================
依据：附件2-1《命题与运行》第 3~7 页（初赛）、附件2-2《评分与规则》
      以及《视觉系统程序设计方案.md》

★任务码真实语义（附件2-1 第7页原文，务必按这个来）
--------------------------------------------------------------------------
    四组三位数，以 "+" 连接：  156+123+516+231

      ①  第一组三位数 = 第一批三个物料的【颜色 + 搬运顺序】
      ②  第二组三位数 = 第一批三个物料的【放置圆环号】(1~3)
      ③  第三组三位数 = 第二批三个物料的【颜色 + 搬运顺序】
      ④  第四组三位数 = 第二批三个物料的【放置圆环号】(1~3)

    颜色编号：红色=1 黄色=2 蓝色=3 绿色=4 黑色=5 浅蓝=6

    例 156+123+516+231 →
        第一批：红→黑→浅蓝，放到 1/2/3 号环
        第二批：黑→红→浅蓝，放到 2/3/1 号环

    ⚠️ 第 1、3 组的位 ∈ 1..6（颜色）
    ⚠️ 第 2、4 组的位 ∈ 1..3（**位置**，不是颜色！）
       （《视觉系统程序设计方案.md》里写的"位置码∈{1..3}"说的就是这个）

★场地（附件2-1 第3、5页）
--------------------------------------------------------------------------
    场地      2400 × 2400 mm，十字灰色车道宽 400 mm
    淡黄禁区  450 × 450 mm × 4 个
    启停区    300 × 300 mm × 2 处（蓝）
    原料区/成品区  顶面 φ300 电动转盘，高 80~100mm，3 物料 120° 均布，
                   6~10 s/圈，转向随机，停止位置有误差
    暂存区/粗加工区/精加工区  580 × 150 mm，3 个圆环，
                   环心间距 300 mm（即环心距两端各 140 mm）
    圆环      线宽 1.5 mm，环心标数字 1/2/3
    障碍物    黑色圆柱 φ50 × 100 mm，数量与位置随机抽签
    二维码板  A4 横放竖装，QR 80 × 80 mm 居中，位置随机

★圆环尺寸与分数（附件2-1 第5页 表3）  φ = 物料最大直径
--------------------------------------------------------------------------
    1环 φ+3   15分      4环 φ3+10   5分
    2环 φ1+5  10分      5环 φ4+10   3分
    3环 φ2+7   7分      6环 φ5+10   1分
    6环外或物料倾倒 → 0 分
===============================================================================
"""
from __future__ import annotations

import re

# ---------------------------------------------------------------------------
# 一、颜色（附件2-1 第7页）
# ---------------------------------------------------------------------------
COLOR_ID = {
    "red": 1, "yellow": 2, "blue": 3,
    "green": 4, "black": 5, "lightblue": 6,
}
ID_COLOR = {v: k for k, v in COLOR_ID.items()}

# 中文名（日志/显示用）
COLOR_CN = {
    "red": "红", "yellow": "黄", "blue": "蓝",
    "green": "绿", "black": "黑", "lightblue": "浅蓝",
}

# 材质备注：浅蓝是 PLA（饱和/亮度与蓝色 ABS 不同，分类时要用 S/V 区分）
COLOR_MATERIAL = {
    "red": "ABS", "yellow": "ABS", "blue": "ABS",
    "green": "ABS", "black": "ABS", "lightblue": "PLA",
}


def color_name(cid: int) -> str:
    """1 -> 'red'"""
    return ID_COLOR.get(int(cid), "?")


def color_cn(cid: int) -> str:
    """1 -> '红'"""
    return COLOR_CN.get(ID_COLOR.get(int(cid)), "?")


# ---------------------------------------------------------------------------
# 二、任务码解析
# ---------------------------------------------------------------------------
TASK_CODE_RE = re.compile(r"^\d{3}\+\d{3}\+\d{3}\+\d{3}$")


class TaskCodeError(ValueError):
    pass


def parse_task_code(text: str):
    """解析任务码，返回两个批次的结构化结果。

    返回（成功）
    ----
    [
      {"colors": [1, 5, 6], "rings": [1, 2, 3]},   # 第一批
      {"colors": [5, 1, 6], "rings": [2, 3, 1]},   # 第二批
    ]

    返回（失败）
    --------
    None

    ★校验规则（这就是骨架 vision_skeleton.py:305 写错的地方）
        第 1、3 组：每位 ∈ 1..6   （颜色）
        第 2、4 组：每位 ∈ 1..3   （圆环号！不是颜色）
    """
    if not isinstance(text, str):
        return None
    t = text.strip().replace("＋", "+").replace(" ", "")
    if not TASK_CODE_RE.match(t):
        return None

    g = [[int(ch) for ch in grp] for grp in t.split("+")]

    for d in g[0] + g[2]:                    # 颜色组
        if not (1 <= d <= 6):
            return None
    for d in g[1] + g[3]:                    # ★位置组：1..3
        if not (1 <= d <= 3):
            return None

    # 同一批里不能有重复的圆环号（3 件放 3 个不同环）
    if len(set(g[1])) != 3:
        return None
    if len(set(g[3])) != 3:
        return None

    return [
        {"colors": g[0], "rings": g[1]},
        {"colors": g[2], "rings": g[3]},
    ]


def describe_task_code(text: str) -> str:
    """把任务码变成人话，方便日志/显示。"""
    batches = parse_task_code(text)
    if batches is None:
        return "任务码非法: %r" % (text,)
    lines = ["任务码 %s" % text]
    for i, b in enumerate(batches, 1):
        cs = "→".join("%s(%d)" % (color_cn(c), c) for c in b["colors"])
        rs = "、".join("%d号环" % r for r in b["rings"])
        lines.append("  第%d批：抓 %s，放 %s" % (i, cs, rs))
    return "\n".join(lines)


def display_text(text: str) -> str:
    """车上显示屏要显示的任务码 + 完成情况（赛规要求 ≥12mm 字高）。"""
    batches = parse_task_code(text)
    if batches is None:
        return "CODE ERR"
    return text


# ---------------------------------------------------------------------------
# 三、圆环几何与分数（附件2-1 表3）
# ---------------------------------------------------------------------------
# 环号 -> (外径公式, 分数)
#   φ  = 物料最大直径（物料一 φ=50；物料二 φ=60）
RING_SPEC = [
    (1, lambda p: p + 3,              15),
    (2, lambda p: (p + 3) + 5,        10),
    (3, lambda p: (p + 3) + 5 + 7,     7),
    (4, lambda p: ((p + 3) + 5 + 7) + 10,  5),
    (5, lambda p: (((p + 3) + 5 + 7) + 10) + 10, 3),
    (6, lambda p: ((((p + 3) + 5 + 7) + 10) + 10) + 10, 1),
]


def ring_diameters(phi_mm: float):
    """返回 {环号: 外径 mm}，共 6 档。φ=50 → {1:53,2:58,3:65,4:75,5:85,6:95}"""
    out = {}
    p1 = phi_mm + 3
    vals = [p1]
    for inc in (5, 7, 10, 10, 10):
        vals.append(vals[-1] + inc)
    for i, v in enumerate(vals, 1):
        out[i] = round(v, 2)
    return out


RING_SCORE = {1: 15, 2: 10, 3: 7, 4: 5, 5: 3, 6: 1, 0: 0}


def ring_level_from_center_error(err_mm: float, phi_mm: float) -> int:
    """按"物料中心偏离环心多少 mm"估算压在哪一环（1~6），压到 6 环外返回 0。

    ★保守估算（实物判罚以裁判看"物料轮廓压在哪条环线上"为准）：
        物料中心落在 环k 外径以内、环(k-1) 以外 → 压 k 环线 → k 环
        物料外缘超出 6 环 → 0 分
    """
    dias = ring_diameters(phi_mm)
    r_mat = phi_mm / 2.0
    for k in range(1, 7):
        if err_mm + r_mat <= dias[k] / 2.0:
            return k
    return 0            # 6 环外（或倾倒）


# ---------------------------------------------------------------------------
# 四、场地几何（附件2-1 第3、5页）—— 定距走路线要用
# ---------------------------------------------------------------------------
FIELD = {
    "size_mm": (2400, 2400),
    "lane_width_mm": 400,             # 十字灰色车道宽
    "yellow_zone_mm": (450, 450),     # 淡黄禁区 4 个
    "start_zone_mm": (300, 300),      # 蓝色启停区 2 处
    "turntable_dia_mm": 300,          # 原料区/成品区转盘
    "turntable_height_mm": (80, 100),
    "turntable_3_items_deg": 120,     # 3 物料 120° 均布
    "turntable_period_s": (6.0, 10.0),
    "ring_area_mm": (580, 150),       # 暂存/粗加工/精加工
    "ring_center_spacing_mm": 300,    # 3 个环心间距（环心距两端各 140）
    "ring_line_width_mm": 1.5,
    "obstacle_dia_mm": 50,
    "obstacle_height_mm": 100,
    "qr_board": "A4 横放竖装，QR 80×80mm 居中",
    "qr_size_mm": 80,
}

# 3 个环心相对"区域中心"的横向偏移（mm）：环心间距 300 → -150 / 0 / +150
RING_CENTER_OFFSET_MM = {1: -150, 2: 0, 3: +150}


# ---------------------------------------------------------------------------
# 五、物料（附件2-1 图6）
# ---------------------------------------------------------------------------
MATERIALS = {
    "mat1": {"name": "物料一（圆台）", "phi_mm": 50, "height_mm": 60 + 8 + 8,
             "top_dia_mm": 30, "bottom_dia_mm": 50},
    "mat2": {"name": "物料二（三角台）", "phi_mm": 60, "height_mm": 60,
             "circle_dia_mm": 45, "outer_dia_mm": 60},
}


# ---------------------------------------------------------------------------
# 六、自检（python3 mission2026.py）
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    print("=" * 68)
    print(" mission2026 自检")
    print("=" * 68)

    ok = 0
    fail = 0

    def chk(cond, msg):
        global ok, fail
        if cond:
            ok += 1
            print("  [PASS] %s" % msg)
        else:
            fail += 1
            print("  [FAIL] %s   <<<<<" % msg)

    # ① 规则原文那个例子
    b = parse_task_code("156+123+516+231")
    chk(b is not None, "156+123+516+231 解析成功")
    chk(b and b[0]["colors"] == [1, 5, 6], "第一批颜色 = 红,黑,浅蓝")
    chk(b and b[0]["rings"] == [1, 2, 3], "第一批环号 = 1,2,3")
    chk(b and b[1]["colors"] == [5, 1, 6], "第二批颜色 = 黑,红,浅蓝")
    chk(b and b[1]["rings"] == [2, 3, 1], "第二批环号 = 2,3,1")

    # ② ★骨架的 bug 回归：位置组出现 4~6 必须判非法
    chk(parse_task_code("156+456+123+231") is None,
        "位置组含 4/5/6 → 判非法（骨架原版会误判合法）")
    chk(parse_task_code("156+123+516+789") is None, "位置组含 7/8/9 → 非法")
    chk(parse_task_code("156+124+516+231") is None, "位置组有重复环号 → 非法")

    # ③ 颜色组 1..6 都合法
    chk(parse_task_code("123+123+456+123") is not None, "颜色组 4/5/6 合法")
    chk(parse_task_code("126+123+345+231") is not None, "颜色组含 6 合法")

    # ④ 格式错误
    for bad in ("156+123+516", "156+123+516+231+1", "15+123+516+231",
                "156*123*516*231", "", None, "abc+def+ghi+jkl"):
        chk(parse_task_code(bad) is None, "非法格式被拒: %r" % (bad,))

    # ⑤ 圆环尺寸（φ=50）
    d = ring_diameters(50)
    chk(d[1] == 53 and d[2] == 58 and d[3] == 65
        and d[4] == 75 and d[5] == 85 and d[6] == 95,
        "φ=50 时环外径 = 53/58/65/75/85/95")
    d2 = ring_diameters(60)
    chk(d2[1] == 63 and d2[6] == 105, "φ=60 时环外径 63 ... 105")

    # ⑥ 环级判定
    #   φ=50 时：物料半径 25；1环半径 26.5 → 居中容差仅 1.5mm
    #            2环 29、3环 32.5、4环 37.5、5环 42.5、6环 47.5
    chk(ring_level_from_center_error(0.0, 50) == 1, "完全居中 → 1 环（15分）")
    chk(ring_level_from_center_error(1.4, 50) == 1, "偏 1.4mm → 仍 1 环（容差仅 1.5mm）")
    chk(ring_level_from_center_error(2.0, 50) == 2, "偏 2.0mm → 掉到 2 环")
    chk(ring_level_from_center_error(5.0, 50) == 3, "偏 5.0mm → 3 环")
    chk(ring_level_from_center_error(12.0, 50) == 4, "偏 12mm → 4 环")
    chk(ring_level_from_center_error(20.0, 50) == 6, "偏 20mm → 6 环")
    chk(ring_level_from_center_error(100.0, 50) == 0, "偏 100mm → 6 环外 0 分")

    # ⑦ 分数表
    chk(RING_SCORE[1] == 15 and RING_SCORE[6] == 1 and RING_SCORE[0] == 0,
        "分数 1环15 / 6环1 / 环外0")

    # ⑧ 人话描述
    print()
    print(describe_task_code("156+123+516+231"))
    print()

    print("=" * 68)
    print(" 结果: %d PASS / %d FAIL" % (ok, fail))
    print("=" * 68)
    raise SystemExit(0 if fail == 0 else 1)
