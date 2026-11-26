#!/usr/bin/env python3
"""avoid_runner.py —— 拓扑路径 → 底盘动作序列 → 执行（避障赛"一键跑图"的引擎）

分工::

    avoid_setup_ui.py  （界面/规划）→ avoid_setup.json 里的 route_nodes（节点序列）
    avoid_runner.py    （本文件）  → 把节点序列翻译成 前进Xcm / 原地转N° → 驱动底盘
    avoid_main.py      （主程序）  → 正式比赛流程也复用它

几何（★2026-09-29 需求方确认）::

    地图 240×240cm；外框道路外边缘距地图边 15cm（场外带 150mm），道路宽 40cm
        ⇒ 道路中心线距边 35cm、内边缘距边 55cm；外框中心线围成 170cm
    车中心初始【距地图两条边各 15cm】（停在启停区角落），车头朝地图左侧。
    出启停区两步：向前 20cm，再向左/右 20cm（启停区1 向左、启停区2 向右；20cm = 道路半宽）
        ⇒ 落点距两边各 35cm = 车道中心线
    ⇒ 9 个路口坐标 x,y ∈ {35, 120, 205}；**每段直道 85cm**；车头初始朝 -x（西）。

节点编号沿用 `avoid_setup_ui` 里的：节点索引 = 行*3 + 列，行 0 = 界面最上排（= 地图上方）。

用法::

    python3 avoid_runner.py --dry-run --route 2,5,2,1,2,5,8,7,6,3,6,7,8,5,2   # 只打印动作
    python3 avoid_runner.py --zone 1 --obs 1,4,13                              # 直接跑规划好的路线
    python3 avoid_runner.py --zone 1 --obs 1,4,13 --step                       # 每条动作等回车
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

# ---------------------------------------------------------------- 几何参数
# ★2026-09-29 需求方最终确认（前一版按 15cm 出区是错的）：
#   外框道路【外边缘】距地图边 15cm（= 场外带 150mm），道路宽 40cm
#     → 中心线距边 35cm、内边缘距边 55cm（需求方说的"55cm"就是路边沿）
#   车中心初始距地图边 15cm（正好停在道路外边缘上，车头朝左）
#   出启停区：向前 20cm + 左/右 20cm（20cm 恰好 = 道路半宽）
#     → 落点距地图边 35cm，正好落在车道中心线上 = 右上/右下角路口
#   9 个路口坐标 x,y ∈ {35, 120, 205}（35+85=120、120+85=205、205+35=240 全对得上）
LANE_INSET_CM = 35.0     # 车道中心线距地图边
SEGMENT_CM = 85.0        # 相邻路口间距 = 每段直道长度
EXIT_FWD_CM = 20.0       # 出启停区：向前
EXIT_SIDE_CM = 20.0      # 出启停区：向左/右（启停区1 向左，启停区2 向右）

#: 朝向角（度，地图坐标：x 正为 0°，逆时针为正 → +y 是 90°）
DIR_EAST, DIR_NORTH, DIR_WEST, DIR_SOUTH = 0.0, 90.0, 180.0, 270.0
START_HEADING = DIR_WEST          # 车头初始朝地图左侧（暂存区方向）
#: 启停区 → 出区后所在的节点（1 = 右上角 (2,0) → 节点 2；2 = 右下角 (2,2) → 节点 8）
START_NODES: dict[int, int] = {1: 2, 2: 8}

# ---- 底盘档位（与 route_main.py / avoid_main.py 的现场参数区一致）----
CHASSIS_VEL, CHASSIS_ACC, CHASSIS_DEC = 7, 6, 3
BASE_90, TTL_VEL = 4800, 80

#: 自旋角度修正系数。
#: ★2026-09-29：这个偏差**已经改到固件里**了（`26091601TEST/CLEAN/car_config.h` 的
#:   `STEPS_PER_DEGREE_X100 = 3629`，即每度 36.29 步，90° 给 3266 步），所以这里
#:   **必须留 1.0**，否则会和固件重复修正（转成 90 × 1.008 × 1.008）。
#:   留着这个旋钮是备用的：万一以后不想动固件，可以用 tools/spin_calib.py 标定后填这里。
SPIN_GAIN = 1.0
#: 单次下发的自旋角度上限：固件那侧 `buf[3]` 是 int8（±127），超了上位机直接抛 PackError
SPIN_MAX_DEG = 127.0

#: 陀螺仪闭环连续失败几次之后自动降级为纯标定自旋。
#: 防的是"陀螺仪半坏（偶尔读不到）时一直空转补转"把跑图拖死 —— 宁可退回老办法。
GYRO_MAX_FAILS = 3
#: 粗略耗时（秒），只用来给界面估个总时长；实车以实际为准
SEC_PER_SEGMENT = 8.5     # 85cm 直行
SEC_PER_SPIN90 = 1.5      # 原地 90°
SEC_PER_SCAN = 22.0       # 到二维码板那一站：base 左旋 90° + 读码 + 右旋回正

#: base 单次转角上限（度）。超过它就走"底盘掉头"替代，**绝不真去转 180°**（走线会扯断）
#: 扫码前允许的"最大准直角"。★2026-11-19 从 90 放宽到 180：
#:   原来限 90 是因为 **base 转超过 90° 会扯断走线**；
#:   现在 base 锁死不动、改用**整车自旋**，转 135°/180° 都毫无压力。
#:   放宽后 `_append_scan` 不会再多绕一次"掉头 180° + scan(0)"，省一次停稳。
QR_TURN_LIMIT = 180.0

# ---------------------------------------------------------------- 二维码扫描
#: 二维码板所在的节点（= avoid_setup_ui.ZONE_NODES["qr"]，节点 5 = 中排右列）
QR_NODE = 5
#: base 轴转 90° 的脉冲数（与 route_main.py 的 BASE_90 一致，现场实测值）
BASE_90_PULSES = 4800
#: 扫码用哪颗相机（★2026-09-29 需求方指定：侧装）
QR_CAM = "side"
QR_TIMEOUT_S = 15.0        # 扫不到等这么久，然后用兜底码
QR_CONSISTENT_N = 3        # 同一个码连续几帧一致才采纳（做法同工程根 qr_scan.py）
#: ★兜底码：扫不到时打印它。**具体值待需求方确认**（格式已明确：四组三位数、+ 连接）
QR_FALLBACK = "123+321+213+132"


@dataclass
class Action:
    """一条底盘动作。"""

    kind: str                       # fwd / back / left / right / spin
    value: float                    # cm 或 度
    note: str = ""
    ccw: bool = False               # 仅 spin 用：True = 逆时针

    def text(self) -> str:
        """给日志/界面看的一行说明。"""
        if self.kind == "scan":
            if abs(self.value) < 0.5:
                return "到二维码板：读码（base 不动、不用转）"
            # ★2026-11-19 保分：base 锁死，改成整车原地自旋对准二维码
            return "到二维码板：整车%s自旋 %.0f° → 读码 → **原路转回**" % (
                "逆时针/左" if self.value > 0 else "顺时针/右", abs(self.value))
        if self.kind == "spin":
            return "原地%s %.0f°%s" % ("逆时针" if self.ccw else "顺时针", self.value,
                                      ("　（%s）" % self.note) if self.note else "")
        name = {"fwd": "前进", "back": "后退", "left": "左移", "right": "右移"}.get(
            self.kind, self.kind)
        return "%s %.0fcm%s" % (name, self.value, ("　（%s）" % self.note) if self.note else "")


@dataclass
class Plan:
    """一整条跑图计划。"""

    actions: list[Action] = field(default_factory=list)
    route_nodes: list[int] = field(default_factory=list)
    left_spins: int = 0            # 左旋（逆时针）90° 次数
    right_spins: int = 0           # 右旋（顺时针）90° 次数

    def balance_note(self) -> str:
        """左右旋配平情况。

        顺/逆时针的单次角度偏差常常**方向相反**（机械回差），所以让两边次数尽量相等，
        净误差会互相抵消 —— 比死用一侧更抗累计误差。
        """
        diff = self.left_spins - self.right_spins
        hint = "配平良好" if abs(diff) <= 2 else "偏差会往%s攒" % ("左" if diff > 0 else "右")
        return "左旋 %d 次 / 右旋 %d 次（净差 %+d，%s）" % (
            self.left_spins, self.right_spins, diff, hint)

    def total_seconds(self) -> float:
        """粗估总时长（秒）。"""
        total = 0.0
        for action in self.actions:
            if action.kind == "scan":
                total += SEC_PER_SCAN
            elif action.kind == "spin":
                total += SEC_PER_SPIN90 * (action.value / 90.0)
            elif action.kind in ("fwd", "back", "left", "right"):
                total += SEC_PER_SEGMENT * (action.value / SEGMENT_CM)
        return total


def find_serial() -> str:
    """找串口：优先 udev 固定名 /dev/stm32，退而求其次 ttyUSB / ttyACM。"""
    if Path("/dev/stm32").exists():
        return "/dev/stm32"
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return ""


def node_map_xy(node: int) -> tuple[float, float]:
    """节点索引 → 地图坐标 (cm)。行 0 = 界面最上排 = 地图上方（y 最大）。"""
    col, row = node % 3, node // 3
    return (LANE_INSET_CM + col * SEGMENT_CM,
            LANE_INSET_CM + (2 - row) * SEGMENT_CM)


def direction_between(a: int, b: int) -> float:
    """从节点 a 走到相邻节点 b 的朝向角。"""
    ax, ay = node_map_xy(a)
    bx, by = node_map_xy(b)
    dx, dy = bx - ax, by - ay
    if abs(dx) >= abs(dy):
        return DIR_EAST if dx > 0 else DIR_WEST
    return DIR_NORTH if dy > 0 else DIR_SOUTH


def qr_base_turn(heading: float) -> float:
    """到二维码板时**整车要自旋多少度**（**正 = 逆时针/左**，负 = 顺时针/右，0 = 不用转）。

    ★★2026-11-19 保分改造（原来算的是 base 转角，现在 base 锁死不动、改整车自旋）★★

    几何前提（新）：
        · base 固定在"斜向左 45°"（初始化动作下放结束后的姿态），**全程不转**；
        · 侧装相机装在 base 上、相对 base 再朝右 90°
          ⇒ **相机实际朝向 = 车头方向 + 右 45°**（= 车头 heading − 45°，以左为正）
        · 二维码板在地图**右侧(+x)**，即绝对方位 90°（东）

    于是要让相机对准 +x：
        自旋角 = 90° − (heading + 45°) = **45° − heading**

        车头朝北(+y, 0°)   → 相机朝 +45°         →  **+45°**（逆时针/左）
        车头朝东(+x, 90°)  → 相机朝 +135°        →  **−45°**（顺时针/右）
        车头朝南(-y, 180°) → 相机朝 +225°        → **−135°**（顺时针/右）
        车头朝西(-x, 270°) → 相机朝 +315°(=-45°) → **+135°**（逆时针/左）

    ★和旧版的区别：旧版是 `{90:0, 0:90, 180:-90, 270:180}`（假设相机在车头正右 90°），
      现在相机偏右 45°、且 base 不再参与，所以整张表都要改。
      **现在不需要"从正北进二维码板"的限制了** —— 整车自旋可以任意角度，
      车头朝南就自旋 135° 过去，不存在"base 转 180° 扯断走线"的问题。
      （对应地 avoid_setup_ui.plan_route 里那段"禁止 2→5"的硬断也已去掉。）
    """
    key = round(heading) % 360
    return {0: 45.0, 90: -45.0, 180: -135.0, 270: 135.0}.get(key, 0.0)


def build_plan(route_nodes: Iterable[int], start_zone: int) -> Plan:
    """把节点序列翻译成动作序列。

    开头两下是"出启停区"；之后每段先按需原地转向（90° / 180°），再直行 SEGMENT_CM。

    ★**掉头方向是自由量**：180° 要拆成两次 90°（0x03 是 int8，发 180 会抛 PackError），
      而这两次既可以都左转、也可以都右转 —— 这里自动挑"让左右旋次数更平衡"的那一侧。
      机械回差让顺/逆时针的偏差方向常常相反，配平后净误差互相抵消，比死用一侧更抗累计。
    """
    nodes = [int(n) for n in route_nodes]
    plan = Plan(route_nodes=nodes)
    if start_zone not in START_NODES or len(nodes) < 2:
        return plan

    # ---- ① 预扫描：数出"几何定死"的左转/右转，以及可自由选向的掉头次数
    heading = START_HEADING
    n_left = n_right = n_uturn = 0
    scanned_pre = False
    for index in range(len(nodes) - 1):
        a, b = nodes[index], nodes[index + 1]
        want = direction_between(a, b)
        delta = (want - heading) % 360.0
        if 80.0 < delta < 100.0:
            n_left += 1
        elif 260.0 < delta < 280.0:
            n_right += 1
        elif 170.0 < delta < 190.0:
            n_uturn += 1
        heading = want
        # ★扫码处多出来的旋转也要统计进来，否则配平只是"预测值"，实际会差好几次
        #   （实测：漏掉这段时净差从 ±2 恶化到 ±6）。这里和 _append_scan 保持同一套逻辑。
        if b == QR_NODE and not scanned_pre:
            scanned_pre = True
            if abs(qr_base_turn(want)) > QR_TURN_LIMIT + 0.5:
                n_uturn += 1                       # 扫码前掉头（左2/右2 到达同一姿态，方向自由）
                scan_h = (want + 180.0) % 360.0
                if index + 2 < len(nodes):
                    nxt = direction_between(b, nodes[index + 2])
                    back = (nxt - scan_h) % 360.0
                    if 80.0 < back < 100.0:
                        n_left += 1
                    elif 260.0 < back < 280.0:
                        n_right += 1
                    elif 170.0 < back < 190.0:
                        n_uturn += 1
                    heading = nxt                  # 扫码后车头已经在下一段方向上了

    # ---- ② 决定"几个掉头用左转"：左 = n_left + 2x，右 = n_right + 2(n_uturn - x)
    #         净差 = (n_left - n_right) + 4x - 2·n_uturn → 枚举 x 取绝对值最小（掉头次数很少）
    best_x = 0
    best_cost = abs((n_left - n_right) - 2 * n_uturn)
    for x in range(n_uturn + 1):
        cost = abs((n_left - n_right) + 4 * x - 2 * n_uturn)
        if cost < best_cost:
            best_x, best_cost = x, cost

    # ---- ③ 生成动作
    plan.actions.append(Action("fwd", EXIT_FWD_CM, "出启停区：向前挪出车位"))
    plan.actions.append(Action("left" if start_zone == 1 else "right", EXIT_SIDE_CM,
                               "出启停区：向%s对齐车道中心线"
                               % ("左" if start_zone == 1 else "右")))
    used_uturn = 0
    scanned = False       # ★整个跑图只在"第一次到达二维码板"时扫一次
    heading = START_HEADING
    for index in range(len(nodes) - 1):
        want = direction_between(nodes[index], nodes[index + 1])
        delta = (want - heading) % 360.0
        if 80.0 < delta < 100.0:
            plan.actions.append(Action("spin", 90.0, "左转", ccw=True))
        elif 260.0 < delta < 280.0:
            plan.actions.append(Action("spin", 90.0, "右转", ccw=False))
        elif 170.0 < delta < 190.0:
            # ⚠️ 掉头不能一次发 180°（0x03 的度数是 int8±127，180 直接抛 PackError，
            #    2026-09-29 实车踩过）→ 拆成两条同向 90°；方向按配平结果选
            use_ccw = used_uturn < best_x
            used_uturn += 1
            side = "左" if use_ccw else "右"
            # ★2026-09-29：掉头由"两次 90°"改成**一次 180°**。
            #   原来拆两次是被协议逼的（0x03 是 int8±127，发 180 会 PackError）；
            #   现在 0x0E 是 int16（±3276.7°），一次发得出去，也少一次停稳/收敛。
            #   代价：失去"两次左/两次右"的回差配平 —— 但有陀螺仪闭环直接量结果，
            #   本来就不需要靠配平这种间接手段（没陀螺仪时由 _dispatch 自动拆回两次 90°）。
            plan.actions.append(Action("spin", 180.0, "掉头（一次%s转 180°）" % side,
                                       ccw=use_ccw))
        plan.actions.append(Action("fwd", SEGMENT_CM, "直行一段"))
        heading = want
        # ★到达二维码板那一站：插入扫码；返回值 = 扫码结束后车头所在朝向
        #   （扫码可能要掉头对准相机，**扫完不再掉回**，而是接着朝下一段走 —— 见 _append_scan）
        if nodes[index + 1] == QR_NODE and not scanned:
            # ⚠️ 只有**真要掉头**时才能占用一个"掉头名额"（used_uturn），
            #    否则车头朝北那种情况（base 转一下就行）会把后续掉头的配平指针顶偏一位。
            qr_ccw = True
            if abs(qr_base_turn(heading)) > QR_TURN_LIMIT + 0.5:
                qr_ccw = used_uturn < best_x
                used_uturn += 1
            heading = _append_scan(plan, heading, nodes, index, qr_ccw)
            scanned = True

    # ---- ⑤ ★2026-11-19 新增：回启停区（与"出启停区"反向）
    #   出：`fwd(EXIT_FWD_CM)` → `left/right(EXIT_SIDE_CM)`
    #   回：`right/left(EXIT_SIDE_CM)` → `back(EXIT_FWD_CM)`
    #   ⚠️ 但 left/right 是**相对车头**的，而跑完一圈后车头朝向 = 最后一段的方向，
    #      不一定还是起始的 START_HEADING（西）。所以**必须先转回起始朝向**，
    #      否则侧移方向会反、车会歪着回库。
    delta = (START_HEADING - heading) % 360.0
    if 80.0 < delta < 100.0:
        plan.actions.append(Action("spin", 90.0, "回程前：车头转回起始朝向（左转）", ccw=True))
        heading = START_HEADING
    elif 260.0 < delta < 280.0:
        plan.actions.append(Action("spin", 90.0, "回程前：车头转回起始朝向（右转）", ccw=False))
        heading = START_HEADING
    elif 170.0 < delta < 190.0:
        use_ccw = used_uturn < best_x
        used_uturn += 1
        plan.actions.append(Action("spin", 180.0, "回程前：掉头回起始朝向", ccw=use_ccw))
        heading = START_HEADING
    # 侧移反向：启停区1 出时 left → 回时 right；启停区2 反之
    plan.actions.append(Action("right" if start_zone == 1 else "left", EXIT_SIDE_CM,
                               "回启停区：反向对齐车位"))
    # 最后倒车进库（出时是 fwd，回时是 back）
    plan.actions.append(Action("back", EXIT_FWD_CM, "回启停区：倒退进入车位"))

    # ---- ④ 左右旋次数直接从生成结果数（自动包含扫码处多出来的那几次）
    plan.left_spins = sum(1 for a in plan.actions if a.kind == "spin" and a.ccw)
    plan.right_spins = sum(1 for a in plan.actions if a.kind == "spin" and not a.ccw)
    return plan


def _append_scan(plan: Plan, heading: float, nodes: list[int], index: int,
                 use_ccw: bool = True) -> float:
    """到达二维码板后插入扫码动作，返回**扫码结束时的车头朝向**。

    ★2026-09-29 需求方优化：若为对准相机而掉头，**扫完不必原路掉回**，
      而是直接转向"下一段要走的方向"——下一段正好同向时，一次多余旋转都不用花。
      （原实现固定掉回来，等于白走一趟往复。）
    """
    turn = qr_base_turn(heading)
    if abs(turn) <= QR_TURN_LIMIT + 0.5:
        plan.actions.append(Action("scan", turn, "到二维码板"))
        return heading

    # 车头朝南 ⇒ 相机朝地图左，要 180°；base 不能转那么多（走线会扯断）
    # ⇒ 底盘原地掉头：车头转到 heading+180 时，龙门架右侧的相机正好朝地图右
    scan_heading = (heading + 180.0) % 360.0
    side = "左" if use_ccw else "右"
    plan.actions.append(Action("spin", 180.0,
                               "扫码前掉头（一次%s转 180°，让相机朝地图右）" % side,
                               ccw=use_ccw))
    plan.actions.append(Action("scan", 0.0, "到二维码板（掉头后 base 不用转）"))

    if index + 2 >= len(nodes) + 1:       # 已是最后一段，没有"下一段"可接
        return scan_heading
    back = (direction_between(nodes[index + 1], nodes[index + 2]) - scan_heading) % 360.0
    if 80.0 < back < 100.0:
        plan.actions.append(Action("spin", 90.0, "扫码后转往下一段（左转）", ccw=True))
    elif 260.0 < back < 280.0:
        plan.actions.append(Action("spin", 90.0, "扫码后转往下一段（右转）", ccw=False))
    elif 170.0 < back < 190.0:
        # 掉头也合并成一次 180°（理由同 build_plan 里的掉头；没陀螺仪时 _dispatch 会拆）
        plan.actions.append(Action("spin", 180.0, "扫码后转往下一段（掉头 180°）", ccw=True))
    # back ≈ 0 时什么都不用做 —— 扫码姿态本来就是下一段要走的方向 ✅
    return direction_between(nodes[index + 1], nodes[index + 2])


def print_plan(plan: Plan) -> None:
    """把计划打到终端（dry-run 时看这个）。"""
    print("=" * 72)
    print("跑图计划：%d 条动作，%d 个节点，预计 %.0f 秒（%.1f 分钟）"
          % (len(plan.actions), len(plan.route_nodes), plan.total_seconds(),
             plan.total_seconds() / 60.0))
    print("  路线节点：%s" % plan.route_nodes)
    print("  %s" % plan.balance_note())
    print("=" * 72)
    for index, action in enumerate(plan.actions, start=1):
        print("  %3d. %s" % (index, action.text()))


class AvoidRunner:
    """按动作序列驱动底盘（UI 的"一键跑图"和以后的比赛流程都复用它）。"""

    def __init__(self, port: str, dry_run: bool = False,
                 log: Callable[[str], None] = print, dry_run_pace: float = 0.3,
                 qr_cam: str = QR_CAM, qr_timeout: float = QR_TIMEOUT_S,
                 qr_fallback: str = QR_FALLBACK,
                 on_qr: Callable[[str, bool], None] | None = None,
                 gyro: Any = None) -> None:
        self.port = port
        self.dry_run = dry_run
        self.log = log
        self.abort = False
        self.car: Any = None
        #: ★陀螺仪（可选，见 `gyro.py`）：给了它，**每次自旋都走闭环** ——
        #:   转完读残差、补转到位，比只依赖 SPIN_GAIN 系数稳得多
        #:   （电池电压下降、地面摩擦变化、夹着物料转，靠系数是追不上的）。
        #:   没给、或读不到角度时**自动退回**原来的 `car.spin()` ——
        #:   绝不能因为一个外设没插/坏了就让整张图跑不起来。
        self.gyro = gyro
        #: 陀螺仪闭环连续失败次数（连续失败几次就自动降级为纯标定，避免一直空转）
        self._gyro_fails = 0
        #: dry-run 时每条动作"假装"花这么久 —— 否则不连车时动作瞬间返回，
        #: 界面上根本看不到进度（0.3s × 46 条 ≈ 14s，够看清流程）
        self.dry_run_pace = dry_run_pace
        #: 自旋取整余数累加器（误差扩散用，见 _spin_value）
        self._spin_carry = 0.0
        #: 扫码（到二维码板那一站才用）；on_qr 是通知界面刷显示的回调
        self.qr_cam = qr_cam
        self.qr_timeout = qr_timeout
        self.qr_fallback = qr_fallback
        self.on_qr = on_qr
        self.qr_text = ""
        self.qr_ok = False

    def _spin_value(self, step: float) -> float:
        """按 SPIN_GAIN 修正要下发的角度（**只用于没陀螺仪的纯标定路径**）。

        ★2026-09-29 起**不再 `round()`**：下位机新命令 0x0E 支持 0.1°，小数能直接发出去，
          所以原来那套"取整 + 误差扩散"（把 round 掉的余数摊给后面几次）已经没必要 ——
          它本质上是为"只能发整度"的 0x03 打的补丁。
        ⚠️ 上限仍是 SPIN_MAX_DEG(127)：这条路最终走 `spin_int()`（0x03 = int8 ±127）。
        """
        return max(-SPIN_MAX_DEG, min(SPIN_MAX_DEG, step * SPIN_GAIN))

    def open(self) -> bool:
        """建连 + 下发底盘档位（底盘接口完全复用 route_car.RouteCar）。"""
        if self.dry_run:
            self.log("[跑图] dry-run：不连车，只打印动作")
            return True
        if not self.port:
            self.log("!! 找不到串口 —— 车没插？（/dev/stm32 / ttyUSB / ttyACM 都没有）")
            return False
        from route_car import RouteCar
        self.car = RouteCar(port=self.port, baud=115200, dry_run=False, log=self.log)
        self.car.setup(chassis_vel=CHASSIS_VEL, chassis_acc=CHASSIS_ACC,
                       chassis_dec=CHASSIS_DEC, base90=BASE_90, ttl_vel=TTL_VEL)
        self.log("[跑图] 串口 %s 已连接，底盘档位已下发" % self.port)
        return True

    def close(self) -> None:
        """收工（停底盘 + 关串口）。"""
        if self.car is None:
            return
        try:
            self.car.stop()
            self.car.close()
        except Exception:  # 收尾失败不值得让上层崩
            pass
        self.car = None

    def run(self, plan: Plan, on_progress: Callable[[int, int, Action], None] | None = None,
            step: bool = False) -> bool:
        """逐条执行；外部把 ``self.abort`` 置 True 可随时停。"""
        if not self.open():
            return False
        total = len(plan.actions)
        try:
            for index, action in enumerate(plan.actions, start=1):
                if self.abort:
                    self.log("[跑图] 收到中止，停在第 %d/%d 条" % (index - 1, total))
                    return False
                if on_progress is not None:
                    on_progress(index, total, action)
                self.log("[%d/%d] %s" % (index, total, action.text()))
                if step and not self.dry_run:
                    try:
                        input("    （回车执行这条动作，q 中止）")
                    except (EOFError, KeyboardInterrupt):
                        self.abort = True
                        continue
                self._dispatch(action)
            self.log("[跑图] 全部 %d 条动作执行完毕" % total)
            return True
        finally:
            self.close()

    def open_qr_camera(self) -> Any:
        """按 camera_map.json 打开扫码相机（打不开返回 None，**绝不打断跑图**）。"""
        import cv2

        path = default_json().parent / "camera_map.json"
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            self.log("[扫码] 没有 %s —— 先跑一次摄像头标号确认" % path.name)
            return None
        device = data.get(self.qr_cam)
        if not device:
            self.log("[扫码] camera_map.json 里 %s 这一路是空的" % self.qr_cam)
            return None
        cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.log("[扫码] 打不开 %s（%s）—— 被别的程序占用了？" % (device, self.qr_cam))
            return None
        cap.set(cv2.CAP_PROP_FOURCC, 0x47504A4D)      # MJPG
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280.0)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720.0)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2.0)
        self.log("[扫码] 相机 %s（%s）已打开" % (device, self.qr_cam))
        return cap

    def _read_qr(self) -> tuple[str, bool]:
        """连续采帧直到"同一个码连续 N 帧一致"；超时返回兜底码。

        做法照抄工程根 `qr_scan.py`：连续一致才采纳，防误读/半张码；
        扫不到也必须给个码，否则后面整条流水都停住。
        """
        import cv2

        cap = self.open_qr_camera()
        if cap is None:
            return self.qr_fallback, False
        detector = cv2.QRCodeDetector()
        last, same, frames = "", 0, 0
        started = time.time()
        try:
            while time.time() - started < self.qr_timeout:
                if self.abort:
                    self.log("[扫码] 收到中止，提前结束")
                    break
                ok, frame = cap.read()
                if not ok or frame is None:
                    time.sleep(0.05)
                    continue
                frames += 1
                try:
                    data, _pts, _ = detector.detectAndDecode(frame)
                    code = (data or "").strip().replace(" ", "")
                except Exception:       # 单帧解码失败很正常（没对准/虚焦），接着采
                    code = ""
                if code:
                    same = same + 1 if code == last else 1
                    last = code
                    if same >= QR_CONSISTENT_N:
                        self.log("[扫码] 采纳 %s（连续 %d 帧一致，共采 %d 帧）"
                                 % (code, same, frames))
                        return code, True
                time.sleep(0.05)
        finally:
            cap.release()
        self.log("[扫码] !! 超时 %.0fs（采了 %d 帧）→ 用兜底码 %s"
                 % (self.qr_timeout, frames, self.qr_fallback))
        return self.qr_fallback, False

    def scan_qr(self, turn_deg: float = 0.0) -> tuple[str, bool]:
        """到二维码板：按需把 base 转到"相机正对地图右侧"→ 读码 → **原路转回**。

        ★2026-09-29 需求方要求：
          ① 转不转、转多少由我这边自己定（目标：**龙门架右侧正对二维码板 = 地图右侧**）；
          ② 扫完必须**原路转回去**（方向相反、同样脉冲）；
          ③ **绝不能超过 180°**（走线会被扯断）—— 这里再硬限一道 90°。
        """
        # ★2026-11-19 保分模式：base 锁死不动 → 改成**整车原地自旋**
        #   原来限 90° 是因为 base 转身会扯断走线；整车自旋没这个限制，
        #   放宽到 180°（qr_base_turn 最大算到 135°）。
        if abs(turn_deg) > 180.5:
            self.log("!! 要转 %.0f° 才对得正 —— 整车自旋无走线限制，照转；"
                     "若想省时间可检查路径" % turn_deg)
        if self.car is None:                      # dry-run
            self.qr_text, self.qr_ok = self.qr_fallback, False
            if self.on_qr is not None:
                self.on_qr(self.qr_text, False)
            time.sleep(self.dry_run_pace)
            return self.qr_text, False

        turned = abs(turn_deg) > 0.5
        if turned:
            self.log("[扫码] 整车%s自旋 %.0f°（base 不动，相机随车一起转）"
                     % ("逆时针/左" if turn_deg > 0 else "顺时针/右", abs(turn_deg)))
            try:
                # ★这里用开环 car.spin()：它在本板旧版 route_car.py 里就有，最保险。
                #   （car.spin 的 ccw=False 是顺时针，所以 turn>0 要传 ccw=True）
                self.car.spin(abs(turn_deg), ccw=(turn_deg > 0))
            except Exception as error:            # 转不动也要继续扫（用兜底码兜住）
                self.log("!! 整车自旋失败：%r" % error)
        else:
            self.log("[扫码] 不用转（车头朝向本来就让相机正对二维码板）")

        code, ok = self._read_qr()
        self.qr_text, self.qr_ok = code, ok
        if self.on_qr is not None:
            self.on_qr(code, ok)

        if turned:                                # ★原路转回
            self.log("[扫码] 整车%s自旋 %.0f° 原路转回"
                     % ("顺时针/右" if turn_deg > 0 else "逆时针/左", abs(turn_deg)))
            try:
                self.car.spin(abs(turn_deg), ccw=(turn_deg < 0))
            except Exception as error:
                self.log("!! 整车回正失败：%r" % error)
        return code, ok

    def _dispatch(self, action: Action) -> None:
        """真正发一条动作（dry-run 时只等一下，让流程看得见）。"""
        if action.kind == "scan":
            self.scan_qr(action.value)      # action.value = base 要转的角度（按车头朝向算好）
            return
        if self.car is None:
            if self.dry_run and self.dry_run_pace > 0:
                time.sleep(self.dry_run_pace)
            return
        if action.kind == "spin":
            # ★拆分上限按"当前走哪条通道"动态定（2026-09-29）：
            #   · 有陀螺仪 → 走 0x0E（int16 大端，±3276.7°）→ **可以整段发**，
            #     掉头 180° 一次到位（少一次停稳、少一次误差累积）；
            #   · 没陀螺仪 → 回退 spin_int 的 0x03（int8 ±127）→ **仍必须拆 ≤90°**，
            #     否则 180 会抛 PackError 把整条跑图打断（实车踩过）。
            #   ⚠️ 上限在**每一轮循环里重算**：闭环连续失败会被降级（self.gyro 置 None），
            #      降级后必须立刻回到 ≤90°。
            left = abs(float(action.value))
            while left > 0.5:
                can_mdeg = self.gyro is not None and self._gyro_fails < GYRO_MAX_FAILS
                step = min(180.0 if can_mdeg else 90.0, left)
                if can_mdeg:
                    # ★有陀螺仪 → 走闭环：转完读残差、补转到位。
                    #   这条路**不需要** SPIN_GAIN 系数修正与误差扩散（陀螺仪直接量结果）。
                    #   delta 的正负：+ = ccw（与 SPIN_SIGN 统一，见 gyro.py）
                    delta = step if action.ccw else -step
                    self.log("     → 陀螺仪闭环自旋 %.1f°（%s）"
                             % (step, "逆时针" if action.ccw else "顺时针"))
                    ok, remain = self.gyro.spin_relative(self.car, delta)
                    if ok:
                        self._gyro_fails = 0
                    else:
                        self._gyro_fails += 1
                        self.log("     ⚠️ 陀螺仪闭环未达标（残差 %+.2f°）；"
                                 "连续失败 %d 次后会退回纯标定" % (remain, self._gyro_fails))
                else:
                    if self.gyro is not None and self._gyro_fails >= GYRO_MAX_FAILS:
                        self.log("     （陀螺仪连续失败，本段起退回纯标定自旋）")
                        self.gyro = None
                    value = self._spin_value(step)      # ★SPIN_GAIN 修正（不取整了）
                    if self.car is None:
                        self.log("     [预演] 目标 %.1f° → 实际下发 %.1f°（系数 %.4f）"
                                 % (step, value, SPIN_GAIN))
                    else:
                        self.log("     → 自旋 %.1f°（下发 %.1f°，系数 %.4f）"
                                 % (step, value, SPIN_GAIN))
                        self.car.spin(value, ccw=action.ccw)
                left -= step
            return
        if action.kind == "fwd":
            self.car.fwd(action.value)
        elif action.kind == "back":
            self.car.back(action.value)
        elif action.kind == "left":
            self.car.left(action.value)
        elif action.kind == "right":
            self.car.right(action.value)


def load_route(path: Path) -> tuple[list[int], int]:
    """从 avoid_setup.json 读节点序列与启停区。"""
    data = json.loads(path.read_text(encoding="utf-8"))
    return list(data.get("route_nodes") or []), int(data.get("start_zone") or 0)


def default_json() -> Path:
    """默认的 avoid_setup.json（跟着脚本所在工程走）。"""
    here = Path(__file__).resolve().parent
    root = here if (here / "models").is_dir() or (here / "avoid_main.py").exists() else here.parent
    return root / "avoid_setup.json"


def main() -> int:
    """命令行入口：打印/执行一条跑图计划。"""
    parser = argparse.ArgumentParser(description="避障跑图引擎（路径 → 动作）")
    parser.add_argument("--route", default="", help="直接给节点序列，如 2,5,2,1")
    parser.add_argument("--file", default="", help="从 avoid_setup.json 读（默认工程根那个）")
    parser.add_argument("--zone", type=int, default=0, help="启停区 1/2（配 --obs 现算一条路线）")
    parser.add_argument("--obs", default="", help="障碍物编号，如 1,4,13（配 --zone 现算路线）")
    parser.add_argument("--port", default="/dev/stm32")
    parser.add_argument("--dry-run", action="store_true", help="不连车，只打印动作")
    parser.add_argument("--run", action="store_true", help="真的执行（默认只打印）")
    parser.add_argument("--step", action="store_true", help="每条动作前等回车")
    args = parser.parse_args()

    sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))
    zone = args.zone
    if args.obs and args.zone:
        from avoid_setup_ui import plan_route
        nodes, _edges, error = plan_route({int(x) for x in args.obs.replace(",", " ").split()},
                                          args.zone)
        if error:
            print("规划失败：%s" % error)
            return 1
    elif args.route:
        nodes = [int(x) for x in args.route.replace(",", " ").split()]
    else:
        nodes, zone = load_route(Path(args.file) if args.file else default_json())
        if not nodes:
            print("没有路线：先跑 avoid_setup_ui.py 规划一次，或用 --route / --zone+--obs 指定")
            return 1

    plan = build_plan(nodes, zone)
    print_plan(plan)
    if not args.run:
        print("\n（这是预演。要真的动：加 --run；不连车验证：--dry-run --run）")
        return 0
    runner = AvoidRunner(port=args.port, dry_run=args.dry_run)
    return 0 if runner.run(plan, step=args.step) else 1


if __name__ == "__main__":
    sys.exit(main())
