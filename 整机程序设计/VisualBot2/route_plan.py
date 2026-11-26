#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
route_plan.py —— 初赛定距路线规划（A* 绕黄区 + 绕障碍槽位）
===============================================================================
场地事实（已确认 2026-11-17）：整片地面都是灰色 → 可走区域 = 整个 2400×2400
减去 4 个淡黄禁区、减去被判为有障碍的槽位。

--------------------------------------------------------------------------
输出什么
--------------------------------------------------------------------------
一段"定距动作序列"，可以直接喂给 route_car：

    [("right",  11.0), ("fwd", 33.0), ("right", -5.2), ...]

· 车体**全程保持朝向 0（+Y）不变**，只做「右移 / 前进」两种平移
  —— 全向底盘不需要转向，减少误差源；转向只在需要时用陀螺闭环单独做
· 单位 mm，正 right = 向右，正 fwd = 向前
· 相邻的同类动作已合并

--------------------------------------------------------------------------
为什么不用「转向 + 前进」
--------------------------------------------------------------------------
· 每次旋转都会引入角度误差（闭环能压到 ±0.05°，但仍是误差源）
· 平移时不管横竖，编码器都是直线距离，误差性质一致
· 现有 route_main 已经验证过「不转向、纯平移」能跑完整条路线

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    # 看一条路线（启停区1，槽位 5 和 9 有障碍）
    python3 route_plan.py --start 1 --block 5,9

    # 画成 ASCII 场地图
    python3 route_plan.py --start 2 --block 6,11 --ascii

    # 全组合自检（66 种障碍组合 × 2 个启停区 = 132 条）
    python3 route_plan.py --selftest
===============================================================================
"""
from __future__ import annotations

import argparse
import heapq
import math
import sys

import field2026 as F

# ---------------------------------------------------------------------------
# 一、任务点（车要停下去做事的位置，场地坐标 mm）
# ---------------------------------------------------------------------------
# 转弯/停车的"接近点"：不能贴到区域中心（那里是放料点，车体够不到）
TASK_POINTS = {
    # 原料区转盘在 (0,+1117)，车从下方接近
    "RAW":     dict(x=0,     y=+820, note="原料区转盘前（抓 3 件）"),
    # 粗加工区中心 (-106,-1082)，580×150 长轴沿 X → 车从北侧接近
    "ROUGH":   dict(x=-106,  y=-880, note="粗加工区前（放 3 件）"),
    # 暂存区中心 (-1175,+26)，长轴沿 Y → 车从东侧接近
    "TEMP":    dict(x=-980,  y=+26,  note="暂存区前（放 3 件）"),
}

# 一次初赛的巡回顺序（可改）
ROUTE_ORDER = ["RAW", "ROUGH", "TEMP"]


def start_point(zone: int):
    """启停区中心（车的出发点）"""
    z = F.START_ZONES[int(zone)]
    return (z["x"], z["y"])


# ---------------------------------------------------------------------------
# 二、栅格 + A*
# ---------------------------------------------------------------------------
GRID_MM = 25.0            # 栅格边长
#: 黄区膨胀（车半宽 150 + 余量 5）
#: 十字走廊净宽约 381mm，膨胀 155 后仍留 71mm 的车心活动带 → 走廊能走
INFLATE_YELLOW = 155.0
#: ★障碍槽位膨胀（比黄区更大）：车 300×300，400mm 走廊里放一个 φ50 柱子后，
#:   每侧只剩 (400-50)/2 = 175mm < 车半宽 150+余量 → **物理上挤不过去**。
#:   所以障碍一律按 190 膨胀（25 半径 + 190 = 215），让"有障碍的走廊"直接判成
#:   不可通行，路径自然绕到别的走廊去，而不是贴着柱子挤。
INFLATE_SLOT = 190.0
INFLATE_MM = INFLATE_YELLOW        # 兼容旧调用
FIELD_HALF = F.FIELD_SIZE_MM[0] / 2.0     # 1200

NX = int(2 * FIELD_HALF / GRID_MM) + 1
NY = NX


def g2w(ix, iy):
    """栅格索引 → 场地坐标"""
    return (-FIELD_HALF + ix * GRID_MM, -FIELD_HALF + iy * GRID_MM)


def w2g(x, y):
    """场地坐标 → 栅格索引"""
    return (int(round((x + FIELD_HALF) / GRID_MM)),
            int(round((y + FIELD_HALF) / GRID_MM)))


def snap_grid(x, y):
    """把任意点吸到栅格中心 —— 这样所有线段都严格水平/竖直。
    吸附误差 <= 12.5mm（车 300mm，可忽略）。"""
    ix, iy = w2g(x, y)
    return g2w(ix, iy)


def build_blocked(blocked_slots, inflate_yellow=None, inflate_slot=None):
    """返回布尔栅格：True = 不能走

    ★两类障碍用**不同膨胀**：
        · 黄区   → 155（只留车半宽 + 5mm 余量，走廊还能走）
        · 障碍柱 → 190（比半宽多 40mm）⇒ 400mm 走廊里有柱子就整条判死，
                   不许贴着柱子挤过去（车 300×300，物理上挤不过）
    """
    if inflate_yellow is None:
        inflate_yellow = INFLATE_YELLOW
    if inflate_slot is None:
        inflate_slot = INFLATE_SLOT
    blocked = [[False] * NX for _ in range(NY)]

    # ① 淡黄禁区（矩形膨胀）
    for z in F.YELLOW_ZONES:
        hw = z["w"] / 2.0 + inflate_yellow
        hh = z["h"] / 2.0 + inflate_yellow
        for iy in range(NY):
            y = -FIELD_HALF + iy * GRID_MM
            if abs(y - z["y"]) > hh:
                continue
            row = blocked[iy]
            for ix in range(NX):
                x = -FIELD_HALF + ix * GRID_MM
                if abs(x - z["x"]) <= hw:
                    row[ix] = True

    # ② 场地边界（留出车半宽）
    edge = int(math.ceil(max(inflate_yellow, inflate_slot) / GRID_MM))
    for iy in range(NY):
        for ix in range(NX):
            if ix < edge or iy < edge or ix >= NX - edge or iy >= NY - edge:
                blocked[iy][ix] = True

    # ③ 被判为有障碍的槽位（圆形膨胀，用更大的 inflate_slot）
    for sid in blocked_slots:
        s = next((t for t in F.SLOTS if t["id"] == int(sid)), None)
        if s is None:
            continue
        r2 = (F.OBSTACLE_DIA_MM / 2.0 + inflate_slot) ** 2
        for iy in range(NY):
            y = -FIELD_HALF + iy * GRID_MM
            dy = y - s["y"]
            if dy * dy > r2:
                continue
            row = blocked[iy]
            for ix in range(NX):
                x = -FIELD_HALF + ix * GRID_MM
                dx = x - s["x"]
                if dx * dx + dy * dy <= r2:
                    row[ix] = True

    return blocked


def free_near(blocked, gx, gy, max_r=12):
    """如果目标格被占，就近找一个空格（返回最近的空格或 None）"""
    if 0 <= gy < NY and 0 <= gx < NX and not blocked[gy][gx]:
        return (gx, gy)
    best, bd = None, 1e18
    for r in range(1, max_r + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                nx, ny = gx + dx, gy + dy
                if 0 <= nx < NX and 0 <= ny < NY and not blocked[ny][nx]:
                    d = dx * dx + dy * dy
                    if d < bd:
                        bd, best = d, (nx, ny)
        if best:
            return best
    return None


def astar(blocked, start, goal, turn_penalty=0.8):
    """**4 邻接（曼哈顿）** A*，只走上下左右 → 路径天然是水平/竖直的。

    ★不用 8 邻接：斜着走既让车头频繁转，又容易在窄走廊里蹭到。
      用户要求「只走 X/Y 方向，不要斜线」，这里从算法层面保证。
    ★turn_penalty：每改变一次方向加一点代价，压掉没必要的锯齿拐弯。
    """
    s = free_near(blocked, *w2g(*start))
    g = free_near(blocked, *w2g(*goal))
    if s is None or g is None:
        return None
    if s == g:
        return [s]

    def h(a):
        return (abs(a[0] - g[0]) + abs(a[1] - g[1]))     # 曼哈顿启发

    # 状态带"进入方向"，用于算转向罚分：(格子, 方向索引)
    DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]           # 0:+x 1:+y 2:-x 3:-y
    s0 = (s, 4)                                          # 4 = 还没方向
    openq = [(h(s), 0.0, s0)]
    came = {s0: None}
    cost = {s0: 0.0}
    seen = set()
    while openq:
        _, gc, st = heapq.heappop(openq)
        if st in seen:
            continue
        seen.add(st)
        cur, cd = st
        if cur == g:
            path = []
            node = st
            while node is not None:
                path.append(node[0])
                node = came[node]
            return list(reversed(path))
        for di, (dx, dy) in enumerate(DIRS):
            nx, ny = cur[0] + dx, cur[1] + dy
            if not (0 <= nx < NX and 0 <= ny < NY) or blocked[ny][nx]:
                continue
            step = 1.0
            if cd != 4 and di != cd:
                step += turn_penalty                       # 转向加代价
            nst = ((nx, ny), di)
            ng = gc + step
            if ng < cost.get(nst, 1e18):
                cost[nst] = ng
                came[nst] = st
                heapq.heappush(openq, (ng + h((nx, ny)), ng, nst))
    return None


def los_free(blocked, a, b):
    """栅格 a→b 的直线是否全程无阻挡（密集采样）"""
    ax, ay = a
    bx, by = b
    n = int(max(abs(bx - ax), abs(by - ay)) * 2) + 1
    for k in range(n + 1):
        t = k / float(n)
        x = int(round(ax + (bx - ax) * t))
        y = int(round(ay + (by - ay) * t))
        if not (0 <= x < NX and 0 <= y < NY) or blocked[y][x]:
            return False
    return True


def string_pull(grid_path, blocked):
    """视线捷径平滑：把 A* 的锯齿台阶压成尽量少的直线段。

    ★这一步是必须的：8 邻接 A* 会走成"斜一格、直一格"的楼梯，
      不平滑的话 1 米的直线会变成 40 个 25mm 的小动作 ——
      每个动作都要底盘走一次加减速，时间和平移误差都会爆。
    """
    if len(grid_path) <= 2:
        return list(grid_path)
    out = [grid_path[0]]
    i = 0
    while i < len(grid_path) - 1:
        j = len(grid_path) - 1
        while j > i + 1:
            a, b = grid_path[i], grid_path[j]
            # ★只允许"水平或竖直"的捷径。否则会把台阶拉成斜线。
            axis_aligned = (a[0] == b[0] or a[1] == b[1])
            if axis_aligned and los_free(blocked, a, b):
                break
            j -= 1
        out.append(grid_path[j])
        i = j
    return out


def reduce_world(wpts, blocked_safe, tol_mm=45.0):
    """世界坐标折线的冗余点削减。

    两步：
      ① 去掉挨得太近的点（< tol_mm）—— 那些是栅格对齐产生的碎片
      ② 贪心删点：只要删掉后仍能直线通过（在**更大膨胀**的栅格上检查，留安全余量），
         就把该点删掉
    """
    if len(wpts) <= 2:
        return list(wpts)
    # ① 去近点
    out = [wpts[0]]
    for p in wpts[1:-1]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= tol_mm:
            out.append(p)
    out.append(wpts[-1])

    # ② 贪心删点（反复扫，直到删不动）
    changed = True
    while changed and len(out) > 2:
        changed = False
        i = 1
        while i < len(out) - 1:
            a, b = out[i - 1], out[i + 1]
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-6:
                out.pop(i)
                changed = True
                continue
            # ★只允许删掉"删完之后 a→b 仍是水平或竖直"的点。
            #   否则会把曼哈顿台阶拉成斜线 —— 用户要求路线不能有斜线。
            if abs(a[0] - b[0]) > 0.5 and abs(a[1] - b[1]) > 0.5:
                i += 1
                continue
            if los_free_world(blocked_safe, a, b):
                out.pop(i)
                changed = True
            else:
                i += 1
    return out


def los_free_world(blocked, a, b):
    """世界坐标 a→b 直线在栅格上是否无阻挡"""
    ax, ay = a
    bx, by = b
    n = int(max(abs(bx - ax), abs(by - ay)) / (GRID_MM * 0.4)) + 1
    for k in range(n + 1):
        t = k / float(n)
        gx, gy = w2g(ax + (bx - ax) * t, ay + (by - ay) * t)
        if not (0 <= gx < NX and 0 <= gy < NY) or blocked[gy][gx]:
            return False
    return True


def path_to_actions(path, h0=0.0, settle_s=0.45):
    """把折线路径转成底盘动作序列 —— **只做「转向 + 前进」，绝不横移**。

    ★为什么彻底不做横移：
      1) 麦轮横向平移抓地力只有前进的 30~50%，实测 1.8 米纯横移会完全打滑
      2) 用户要求：先转到目标角度、**等车稳定**，再做前后左右平移
      3) 4 邻接 A* 出来的路径本身就是水平/竖直的，转向量只有 0°/±90°/180°

    动作格式：("spin_closed", deg, settle_s) / ("fwd", mm, settle_s)
        deg 正 = 逆时针（左转）
        settle_s 只对转向有意义（转完等这么久再平移）
    """
    acts = []
    h = h0
    for i in range(len(path) - 1):
        x0, y0 = path[i]
        x1, y1 = path[i + 1]
        dx = x1 - x0
        dy = y1 - y0
        if abs(dx) < 1.0 and abs(dy) < 1.0:
            continue
        # ★兜底：万一还有残余斜段（比如 astar 的 free_near 把终点挪了一格），
        #   一律拆成"先走长轴、再走短轴"的两段轴对齐运动。
        #   这样**输出的动作永远是水平/竖直的**，从根上杜绝斜线。
        if abs(dx) > 0.5 and abs(dy) > 0.5:
            if abs(dx) >= abs(dy):
                subs = [(dx, 0.0), (0.0, dy)]
            else:
                subs = [(0.0, dy), (dx, 0.0)]
        else:
            subs = [(dx, dy)]
        for sdx, sdy in subs:
            d = math.hypot(sdx, sdy)
            if d < 1.0:
                continue
            bear = F.heading_to(0, 0, sdx, sdy)
            turn = F.norm180(bear - h)
            if abs(turn) >= 1.0:
                acts.append(("spin_closed", round(turn, 1), settle_s))
            acts.append(("fwd", round(d, 1), 0.0))
            h = bear
    return acts


EMIT_TMPL = r'''#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""由 route_plan.py 自动生成 —— 启停区{zone}，障碍槽位{blocks}

    总路程 {total:.0f} mm，{n} 个动作。
    执行逻辑全在 route_exec.py 里（符号配置 / 分段纠偏 / 距离修正）。

    直接跑：  python3 -u route_gen.py           # 会等你按回车
             python3 -u route_gen.py --auto    # 跳过确认
"""
BASIS = "{basis}"
ACTIONS = {actions!r}


if __name__ == "__main__":
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import route_exec as RE
    sys.argv = ["route_exec", "--file", os.path.abspath(__file__)] + sys.argv[1:]
    raise SystemExit(RE.main())
'''


def emit_script(res, zone, blocks, path):
    total = sum(s["dist"] for s in res["stages"])
    basis = "启停区%d  +  障碍槽位%s  （人工指定，非自动识别）" % (zone, list(blocks))
    txt = EMIT_TMPL.format(zone=zone, blocks=list(blocks), basis=basis,
                           total=total, n=len(res["actions"]),
                           actions=res["actions"])
    with open(path, "w", encoding="utf-8") as f:
        f.write(txt)
    return path


def simplify(pts_world):
    """去掉共线的中间点（保留转折点）"""
    if len(pts_world) <= 2:
        return list(pts_world)
    out = [pts_world[0]]
    for i in range(1, len(pts_world) - 1):
        x0, y0 = out[-1]
        x1, y1 = pts_world[i]
        x2, y2 = pts_world[i + 1]
        a1 = math.atan2(y1 - y0, x1 - x0)
        a2 = math.atan2(y2 - y1, x2 - x1)
        if abs(F.norm180(math.degrees(a2 - a1))) > 2.0:
            out.append(pts_world[i])
    out.append(pts_world[-1])
    return out


# ---------------------------------------------------------------------------
# 三、规划一条完整路线
# ---------------------------------------------------------------------------
def plan(start_zone=1, blocked_slots=(), inflate=INFLATE_MM,
         order=None, verbose=False, heading0=0.0):
    """规划初赛巡回路线。

    返回 dict:
        ok        : 是否成功
        stages    : [{name, note, path:[(x,y)...], legs:[(kind,mm)...]}]
        actions   : [("right"/"fwd"/"spin_closed", mm_or_deg), ...]  全程合并后
        err       : 失败原因
    """
    blocked = build_blocked(blocked_slots, inflate)
    blocked_safe = build_blocked(blocked_slots, inflate + 20.0)   # 削点时多留 20mm
    cur = snap_grid(*start_point(start_zone))
    # 车体初始朝向（度，逆时针正，0 = 车头指向 +Y=原料区）
    # ★摆车方向可以随便选，只要把实际朝向告诉这里，所有转向会自动重算
    h_cur = float(heading0)
    stages = []
    err = None

    seq = list(order or ROUTE_ORDER)
    for name in seq + ["HOME"]:
        if name == "HOME":
            goal = snap_grid(*start_point(start_zone))
            note = "回启停区"
        else:
            goal = snap_grid(TASK_POINTS[name]["x"], TASK_POINTS[name]["y"])
            note = TASK_POINTS[name]["note"]

        grid_path = astar(blocked, cur, goal)
        if grid_path is None:
            err = "去 %s 的路线不可达（障碍太密 / 障碍挡死了走廊）" % note
            return dict(ok=False, stages=stages, actions=[], err=err)

        wpts = [g2w(ix, iy) for ix, iy in string_pull(grid_path, blocked)]
        wpts[0] = cur                       # 用真实起点
        wpts[-1] = goal                     # 用真实终点
        wpts = simplify(wpts)
        # 再削一层冗余点（在膨胀 +20mm 的栅格上检查，留安全余量）
        wpts = reduce_world(wpts, blocked_safe)

        legs = path_to_actions(wpts, h_cur)
        for _k, _v, _s in legs:
            if _k == "spin_closed":
                h_cur = F.norm180(h_cur + _v)

        stages.append(dict(name=name, note=note, goal=goal,
                           path=wpts, legs=legs,
                           dist=round(sum(math.hypot(wpts[i + 1][0] - wpts[i][0],
                                                     wpts[i + 1][1] - wpts[i][1])
                                          for i in range(len(wpts) - 1)), 1)))
        cur = goal
        if verbose:
            print("  → %-18s 走 %6.0fmm，%d 个转折点，%d 个动作"
                  % (note, stages[-1]["dist"], len(wpts), len(legs)))

    # 合并相邻同类动作，并在每段之间插入【陀螺闭环纠偏】标记
    #   ★为什么要纠偏：车身理论上全程朝向 0°不变，但平移过程中左右轮打滑不一致
    #     会让车体慢慢歪掉。每段结束时用陀螺读一次真实朝向，偏了就用
    #     Chassis_Rotate_cdeg（0x25 闭环，精度 ±0.05°）扭回来。
    merged = []
    for st in stages:
        for kind, val, settle in st["legs"]:
            if kind == "spin_closed":
                merged.append((kind, val, settle))   # 转向不合并（方向可能相反）
            elif merged and merged[-1][0] == kind:
                merged[-1] = (kind, round(merged[-1][1] + val, 1), settle)
            else:
                merged.append((kind, val, settle))
    merged = [a for a in merged
              if a[0] == "spin_closed" or abs(a[1]) >= 1.0]

    return dict(ok=True, stages=stages, actions=merged, err=None)


# ---------------------------------------------------------------------------
# 四、校验：每一段都不碰黄区、不碰障碍
# ---------------------------------------------------------------------------
def validate(res, blocked_slots, inflate=0.0, n=40):
    """检查所有折线段是否穿过黄区/障碍（inflate=0 是物理检查，不管安全余量）"""
    problems = []
    for st in res["stages"]:
        pth = st["path"]
        for i in range(len(pth) - 1):
            x0, y0 = pth[i]
            x1, y1 = pth[i + 1]
            for k in range(n + 1):
                t = k / float(n)
                x = x0 + (x1 - x0) * t
                y = y0 + (y1 - y0) * t
                if F.in_yellow(x, y, margin=0.0):
                    problems.append("%s: 线段穿过黄区 (%.0f,%.0f)" % (st["note"], x, y))
                    break
                for sid in blocked_slots:
                    s = next((q for q in F.SLOTS if q["id"] == int(sid)), None)
                    if s and math.hypot(x - s["x"], y - s["y"]) < (F.OBSTACLE_DIA_MM / 2.0):
                        problems.append("%s: 线段撞到槽位%d" % (st["note"], sid))
                        break
    return problems


# ---------------------------------------------------------------------------
# 五、ASCII 预览
# ---------------------------------------------------------------------------
def render_ascii(res, blocked_slots, cols=60):
    rows = int(cols * F.FIELD_SIZE_MM[1] / F.FIELD_SIZE_MM[0] / 2.1)
    grid = [[" "] * cols for _ in range(rows)]

    def put(x, y, ch):
        cx = int((x + FIELD_HALF) / (2 * FIELD_HALF) * (cols - 1))
        cy = int((FIELD_HALF - y) / (2 * FIELD_HALF) * (rows - 1))
        if 0 <= cx < cols and 0 <= cy < rows:
            grid[cy][cx] = ch

    # 黄区
    for z in F.YELLOW_ZONES:
        for i in range(0, 21):
            for j in range(0, 21):
                put(z["x"] - z["w"] / 2 + z["w"] * i / 20.0,
                    z["y"] - z["h"] / 2 + z["h"] * j / 20.0, "#")
    # 槽位
    for s in F.SLOTS:
        put(s["x"], s["y"], "x" if s["id"] in blocked_slots else "o")
    # 路线
    chs = "1234567"
    for k, st in enumerate(res["stages"]):
        c = chs[k % len(chs)]
        pth = st["path"]
        for i in range(len(pth) - 1):
            x0, y0 = pth[i]
            x1, y1 = pth[i + 1]
            L = max(2, int(math.hypot(x1 - x0, y1 - y0) / 25))
            for t in range(L + 1):
                put(x0 + (x1 - x0) * t / L, y0 + (y1 - y0) * t / L, c)
    print("\n".join("".join(r) for r in grid))
    print("  图例: # 黄区   o 空槽位   x 有障碍   %s 路线段顺序"
          % chs[:len(res["stages"])])


# ---------------------------------------------------------------------------
# 六、自检
# ---------------------------------------------------------------------------
def selftest():
    import itertools
    ok = fail = 0
    unreachable = []

    def chk(c, m):
        nonlocal ok, fail
        if c:
            ok += 1
        else:
            fail += 1
            print("  [FAIL] %s   <<<" % m)

    print("=" * 76)
    print(" route_plan 全组合自检（66 种障碍组合 × 2 个启停区）")
    print("=" * 76)

    combos = list(itertools.combinations([s["id"] for s in F.SLOTS], 2))
    total_legs = 0
    max_dist = 0
    for zone in (1, 2):
        for combo in combos:
            res = plan(zone, combo, verbose=False)
            tag = "启停区%d + 障碍%s" % (zone, list(combo))
            if not res["ok"]:
                unreachable.append((tag, res["err"]))
                fail += 1
                continue
            probs = validate(res, combo)
            if probs:
                print("  [FAIL] %s: %s" % (tag, probs[0]))
                fail += 1
                continue
            ok += 1
            total_legs += len(res["actions"])
            max_dist = max(max_dist, sum(s["dist"] for s in res["stages"]))

    print("  通过 %d / %d 条路线" % (ok, ok + fail))
    print("  平均动作数 %.1f 个；最长路线 %.0f mm"
          % (total_legs / max(ok, 1), max_dist))
    if unreachable:
        print()
        print("  ★不可达的 %d 种组合（障碍把走廊堵死了）：" % len(unreachable))
        seen = set()
        for tag, err in unreachable:
            key = tag.split("+")[1]
            if key in seen:
                continue
            seen.add(key)
            print("    %s  →  %s" % (tag, err))
            if len(seen) >= 12:
                print("    ...")
                break

    print()
    print("=" * 76)
    print(" 结果: %d PASS / %d FAIL" % (ok, fail))
    print("=" * 76)
    return 0 if fail == 0 else 1


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="初赛定距路线规划（A*）")
    ap.add_argument("--start", type=int, default=1, choices=(1, 2), help="启停区")
    ap.add_argument("--block", default="", help="有障碍的槽位号，逗号分隔，如 5,9")
    ap.add_argument("--inflate", type=float, default=INFLATE_MM)
    ap.add_argument("--heading", type=float, default=0.0,
                    help="车摆好后车头朝向（度）：0=朝原料区(+Y) "
                         "90=朝左 180=朝下 270=朝右")
    ap.add_argument("--ascii", action="store_true", help="画 ASCII 场地图")
    ap.add_argument("--selftest", action="store_true", help="全组合自检")
    ap.add_argument("--emit", default="", metavar="PATH",
                    help="把规划结果生成一个可运行脚本，如 route_gen.py")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    if a.selftest:
        return selftest()

    blocks = [int(t) for t in a.block.replace(" ", "").split(",") if t]
    print("=" * 76)
    print(" 初赛路线规划   启停区 %d   障碍槽位 %s   膨胀 %.0fmm"
          % (a.start, blocks or "无", a.inflate))
    print("=" * 76)
    res = plan(a.start, blocks, inflate=a.inflate, verbose=True,
               heading0=a.heading)
    if not res["ok"]:
        print("✗ 规划失败：%s" % res["err"])
        return 2

    print()
    print(" 动作序列（车头对准方向再前进，转向走陀螺闭环 0x25）：")
    for k, act in enumerate(res["actions"], 1):
        kind, val = act[0], act[1]
        if kind == "spin_closed":
            print("   %2d. 闭环旋转 %+8.1f°  （正=逆时针/左转）" % (k, val))
        elif kind == "heading_fix":
            print("   %2d. 【陀螺闭环纠偏】读朝向，偏了用 0x25 扭回来" % k)
        elif kind == "right":
            print("   %2d. 横移     %+8.0f mm" % (k, val))
        else:
            print("   %2d. 前进     %+8.0f mm" % (k, val))
    print()
    total = sum(s["dist"] for s in res["stages"])
    print(" 总路程 %.0f mm (%.2f m)，%d 个动作" % (total, total / 1000.0,
                                              len(res["actions"])))
    probs = validate(res, blocks)
    print(" 安全校验：%s" % ("✅ 全部线段不碰黄区/障碍" if not probs
                           else "❌ " + "; ".join(probs[:3])))
    if a.ascii:
        render_ascii(res, blocks)
    if a.emit:
        p = emit_script(res, a.start, blocks, a.emit)
        print()
        print(" 已生成可运行脚本: %s" % p)
        print(" 跑它:  python3 -u %s" % p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
