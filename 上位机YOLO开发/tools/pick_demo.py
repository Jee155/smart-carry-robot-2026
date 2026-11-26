#!/usr/bin/env python3
"""pick_demo.py —— 原料区转盘「取料」分步调试器（垂直相机 + 车平移 XY 对中）

和 `grab_demo.py` 的分工::

    grab_demo = 老流程：**前向相机**瞄准（base/arm 脉冲瞄准）→ 取料 → 放物架
    pick_demo = 新流程：**垂直相机**看转盘 → **车平移 XY 对中** → 跳过第一个物料 → 取料

★2026-09-29 需求方要求::

    ① 车头朝原料区 → **前进一小段** → 垂直相机识别物料；
    ② 识别到就**快速 XY 瞄准**（车左右/前后平移，把物料中心怼到画面中心）；
    ③ **第一个识别到的物料不抓** —— 不确定它停了多久、可能马上被转走，等下一个再抓；
    ④ 参数全放**文件头部**；**不做 base 左旋 90°**，正面取料；
    ⑤ 交互式分步界面（菜单里的指令都是**单独一步**，方便逐步确认）；
    ⑥ 暂不接入主程序。

用法::

    cd /root/VisualBot3
    python3 -u tools/pick_demo.py                    # 进交互菜单（推荐）
    python3 -u tools/pick_demo.py --dry-run          # 不连车/不动电机，只验证菜单与计算
    python3 -u tools/pick_demo.py --do init          # 直接跑一条命令后退出（脚本化用）
    python3 -u tools/pick_demo.py --do flow          # 直接跑完整流程后退出
    python3 -u tools/pick_demo.py --cam-dev /dev/video2

菜单::

    ── 初始化 / 姿态 ────────────────────────────────────────────────
    i   上电初始化动作组（伸缩前伸 → 龙门抬升 → base 右转回正）
    h   归位（收臂 + base 回正到正前方）
    ── 就位 ──────────────────────────────────────────────────────
    f   前进 APPROACH_CM（进到垂直相机能看清转盘的位置）
    F   后退 APPROACH_CM（退出来）
    ── 看 / 对中 ──────────────────────────────────────────────────
    v   看一眼：识别并**逐个打印候选明细**（不动车）
    V N 连看 N 帧（默认 5），看识别稳定性
    a   对中：识别 → 车平移 → 再识别（打印每轮的 dx/dy 与实际平移量）
    d   对中**干跑**：只算不发（看该移多少 cm，不动车）
    ── 转盘取料 ────────────────────────────────────────────────────
    s   跳过第一个：等它转走 → 等下一个来（打印等待过程）
    p   取料一遍：先对中，再执行取料动作组
    P   完整流程：前进 → 对中 → 跳过第一个 → 等下一个 → 对中 → 取料
    ── 动作组 / 状态 / 杂项 ────────────────────────────────────────
    b   打印当前取料动作组（可直接粘回参数区）
    t   打印状态总览（参数 / 相机 / 上次识别 / 累计动作）
    m   手动发单个动作（底盘平移 / base / 伸缩 / 龙门 / 夹爪 / 等待）
    r   重开相机（换了相机或相机被别的程序占了之后）
    q   退出

⚠️ 安全：会动底盘 / 伸缩台 / 龙门架 / base / 夹爪，真发动作前先确认周围清空。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "grab_demo.py").exists() else HERE
# ★sys.path 顺序（沿用 grab_demo/place_demo 的做法）：老工程 /root/VisualBot 下有同名旧版
#   car.py / vision.py / aim.py，顺序错了会静默命中旧版。倒序插入 + 先清掉重插。
for _p in ("/root/VisualBot", "/root/VisualBot2", str(ROOT), str(HERE)):
    if not _p or not os.path.isdir(_p):
        continue
    while _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)

os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")

# ==============================================================================
# ★★ 参数区（现场只改这一段；调参风格照 place_demo.py）
# ==============================================================================
APPROACH_CM = 25.0        # 车头朝原料区后**前进**多少 cm（进到垂直相机能看清转盘的位置）
PRE_SPIN_DEG = 0.0        # 到原料区前要不要先原地转（度，正=左转；0=不转，靠路径本身朝向）

# ---- 目标点：物料要被怼到画面的哪个位置（默认正中）----
CENTER_X_FRAC = 0.50
CENTER_Y_FRAC = 0.50

# ---- XY 对中 ----
# ★★对中容差用**厘米**定义，不用像素 —— 像素值跟着分辨率自动换算（见 aim_xy 里的 tol_px）。
#   2026-09-29 的两轮现场教训：
#     ① 容差设 35px（≈0.5cm）时死循环 —— 因为当时只有**整厘米**通道，
#        0.5cm 的修正发下去会被 `abs(int(cm))` 截成 0，车一动不动；
#     ② 现在有了**毫米级通道**（协议 0x05/0x06，`car.xxx_mm`），容差可以收到 0.5cm，
#        配合 MIN_MOVE_MM 一起用。
AIM_TOL_CM = 0.2          # 对中容差（厘米）：**2026-09-29 需求方要求收紧**（原来 0.5 太松）。
                          #   毫米通道打桶后 0.2cm（2mm）是可达到的；@640 档约 14px。
AIM_TOL_PX = 160          # 像素容差的**上限保护**（防 1280 档换算出来太大时失控）
MIN_MOVE_MM = 2.0         # ★单次修正的最小有效量（毫米）：比它小就别发，省得空转。
                          #   必须 ≤ AIM_TOL_CM×10（否则"容差比最小步长还细"又会死循环）
# ★★瞄准前后升降龙门架（需求方 2026-09-29 要求）：**瞄准前升 1000 脉冲，瞄完再降回去**。
#   目的：把夹爪/机械臂抬离垂直相机的视野，顺便让相机离地更高、看得更全。
#   ⚠️ 必须**原样降回**（`_drop_after_aim` 放在 finally 里，成败都降），否则夹取起点高度就变了。
AIM_LIFT_PULSES = 1000
AIM_LIFT_SETTLE_S = 0.4   # 升完等多久再开始拍（等龙门停稳、画面不晃）
# ★★瞄完是否把龙门架降回原位（需求方 2026-09-29 改）：
#   **False = 不降回** —— 就停在抬高后的高度**直接闭合夹爪**（他原话："这个高度直接闭合夹爪就行"）。
#   配套地，取料动作组里那步"下放龙门"必须跳过（见 `PICK_SKIP_LIFT_DOWN`），
#   否则会在同一段高度上重复下降、撞到转盘。
AIM_LIFT_RESTORE = False
#: 取料动作组里是否跳过 `lift_down` 那一步（起点已经是抬高后的高度，不用再下放）
PICK_SKIP_LIFT_DOWN = True
#: ★夹住之后抬多少脉冲（把物料提离转盘）。
#:   ⚠️ 动作组里原来的 `lift_up 4400` 是**配套前面 4400 下放**的（"从料位回到瞄准高度"）；
#:      现在没下放，照搬会变成"在抬高 1000 的基础上再抬 4400" ⇒ 可能顶到限位。
#:      所以默认收到 1000（提一点离开转盘就够）；设 `None` 表示沿用动作组原值。
PICK_LIFT_AFTER_GRIP: int | None = 1000
AIM_MAX_ROUNDS = 6        # 最多瞄几轮（防来回震荡）
AIM_STEP_MAX_CM = 2.0     # 单次平移上限（cm）：小一点稳、大一点快
AIM_SETTLE_S = 0.9        # ★每次平移后等画面稳定多久（相机 + 颜色滤波 + **等车停住**）
                          #   2026-09-29 现场：0.45s 太短，车还在动就抓帧 → 读到中间态 → 过冲。
                          #   但**光加延时治不了过冲**，系数不对照样来回晃（见下面的自适应）。
# ★★像素↔厘米（**1280 宽基准**，`pick_stream.PX2CM_REF_WIDTH` 会按当前分辨率自动换算）
#   现场实测反推：640 宽时 3.00cm ↔ 209px ⇒ 0.0144 cm/px（640 口径）
#   ⇒ 折算到 1280 基准 = 0.0144 / 2 = **0.0072**（原先估算的 0.020 偏大近 3 倍，就是过冲的根因）
PX2CM_X = 0.0072
PX2CM_Y = 0.0072
# ★自适应标定（强烈建议开）：每轮用"实际移动了多少 cm"与"偏差变了多少像素"反推真实系数，
#   按 50% 权重平滑更新 —— 现场不必手标，2~3 轮自己就收敛了。
PX2CM_ADAPT = True
PX2CM_ADAPT_GAIN = 0.5    # 学习率：越大收敛越快、越容易抖；0.5 比较稳
# ★★方向（2026-09-29 需求方实车实测，别凭感觉改）：
#     车**向右**移 → 物料在画面里**左移** ⇒ 物料偏右(dx>0) 就该**右移车** ⇒ SIGNS_X = +1
#     车**前进**   → 物料在画面里**下移** ⇒ 物料偏下(dy>0) 就该**后退车** ⇒ SIGNS_Y = -1
#   （纵向这条最反直觉：一开始按"前进=上移"写会越瞄越偏。）
AIM_SIGN_X = 1
AIM_SIGN_Y = -1

# ---- 跳过第一个物料 ----
SKIP_FIRST = True         # 第一个识别到的不抓（等它被转盘转走）
GONE_FRAMES = 12          # 连续多少帧检测不到它，就算"它走了"
GONE_TIMEOUT_S = 25.0     # 等它走最多等多久（防卡死）
NEXT_TIMEOUT_S = 30.0     # 等下一个物料最多等多久（秒）
NEXT_STABLE_FRAMES = 3    # 新物料连续 N 帧都检到才认（防一闪而过）

# ---- 物料检测（颜色识别，复用 color_id_stream）----
MIN_AREA_FRAC = 0.004
MAX_AREA_FRAC = 0.45
CIRC_MIN = 0.40
W_H, W_S, W_V = 2.5, 0.35, 0.25     # 判色权重（与 color_id_stream 默认一致）
ROI_FRAC = 0.80           # ★只在画面中间这块找物料（滤掉垂直相机四角的暗角/遮挡）
EDGE_MARGIN_PX = 28       # 块边缘离画面边框小于它就直接丢掉（贴边的多半是假阳性）

# ---- 相机 ----
CAM_KIND = "vertical"     # 用 camera_map.json 里的哪颗（vertical = 垂直相机）
CAM_DEV = ""              # 直接给设备路径（如 /dev/video2）就覆盖 CAM_KIND
CAM_WIDTH = 1280
CAM_HEIGHT = 720
CAM_EXPOSURE: float | None = None

# ---- 底盘 / 夹爪参数（从 grab_demo 复用同一批现场值，避免两套数打架）----
USE_BASE_STEPS = False    # ★False = 跳过取料动作组里所有 base 动作（需求方：正面取料，不转 90°）
PICK_STEPS_NAME = "PICK_STEPS"

# ==============================================================================
# 下面是实现
# ==============================================================================

#: 运行期状态（打印状态总览、给菜单显示用）
STATE: dict[str, Any] = {
    "base_deg": 0.0,          # base 软跟踪角度（初始化做完 = 0°，正前方）
    "moves": 0,               # 累计发了多少条动作
    "last_items": [],         # 上一次识别到的物料明细
    "last_frame_shape": (0, 0),
    "init_done": False,
    "aim_history": [],        # 对中历史（轮次, dx, dy, 平移 cm）
    "cam_dev": "",
}


def log(message: str) -> None:
    """带时间戳的日志（现场排查时要能对时间）。"""
    print("[%s] %s" % (time.strftime("%H:%M:%S"), message), flush=True)


def count_move() -> None:
    """记一条动作（给状态总览用）。"""
    STATE["moves"] = int(STATE["moves"]) + 1


def describe_items(items: list[dict[str, Any]], frame: Any) -> str:
    """把识别结果排成一行行明细（颜色/编号/置信度/中心/面积/次选）。"""
    if not items:
        return "      （没有检到物料）"
    lines = []
    height, width = frame.shape[:2]
    cx0, cy0 = width * CENTER_X_FRAC, height * CENTER_Y_FRAC
    for item in items:
        dx, dy = item["cx"] - cx0, item["cy"] - cy0
        lines.append("      #%d %s(%d) 置信%.0f%%  中心(%4d,%4d)  偏(%+5.0f,%+5.0f)px  "
                     "面积%6d  HSV(%3.0f,%3.0f,%3.0f)  次选%s"
                     % (item["index"], item["cn"], item["num"], item["conf"] * 100,
                        item["cx"], item["cy"], dx, dy, item["area"],
                        item["hsv"][0], item["hsv"][1], item["hsv"][2],
                        item.get("runner_up") or "-"))
    return "\n".join(lines)


# ---------------------------------------------------------------- 相机
def _resolve_dev() -> str:
    """定相机设备：CAM_DEV > camera_map.json[CAM_KIND]。"""
    if CAM_DEV:
        return CAM_DEV
    try:
        data = json.loads((ROOT / "camera_map.json").read_text(encoding="utf-8"))
        return str(data.get(CAM_KIND) or "")
    except (OSError, ValueError):
        return ""


def open_camera(args: argparse.Namespace) -> tuple[Any, str]:
    """打开相机（MJPG + 指定分辨率）。"""
    import cv2

    dev = args.cam_dev or _resolve_dev()
    if not dev:
        log("!! 拿不到相机设备：camera_map.json 里没有 %s，也没给 --cam-dev" % CAM_KIND)
        return None, ""
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        log("!! 打不开 %s（被别的程序占用了？）" % dev)
        return None, dev
    cap.set(cv2.CAP_PROP_FOURCC, 0x47504A4D)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(CAM_WIDTH))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(CAM_HEIGHT))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2.0)
    if CAM_EXPOSURE is not None:
        cap.set(cv2.CAP_PROP_EXPOSURE, float(CAM_EXPOSURE))
    log("相机 %s（%s）已打开，请求 %dx%d"
        % (dev, CAM_KIND, CAM_WIDTH, CAM_HEIGHT))
    return cap, dev


def grab(cap: Any) -> Any:
    """抓一帧（连读两次，丢掉缓冲里的旧帧）。"""
    frame = None
    for _ in range(2):
        ok, got = cap.read()
        if ok and got is not None:
            frame = got
    return frame


def filter_items(items: list[dict[str, Any]], frame: Any) -> list[dict[str, Any]]:
    """滤掉假阳性 —— 垂直相机四角常有暗角/遮挡，会被当成"黑物料"（实测踩过）。

    两条一起上：① 中心 ROI 之外的丢掉；② 贴着画面边框的丢掉。
    """
    height, width = frame.shape[:2]
    margin_x = width * (1.0 - ROI_FRAC) / 2.0
    margin_y = height * (1.0 - ROI_FRAC) / 2.0
    kept: list[dict[str, Any]] = []
    for item in items:
        x, y, bw, bh = item["bbox"]
        if (x <= EDGE_MARGIN_PX or y <= EDGE_MARGIN_PX
                or x + bw >= width - EDGE_MARGIN_PX or y + bh >= height - EDGE_MARGIN_PX):
            continue
        if not (margin_x <= item["cx"] <= width - margin_x
                and margin_y <= item["cy"] <= height - margin_y):
            continue
        kept.append(item)
    return kept


def detect(frame: Any, refs: dict[str, Any]) -> list[dict[str, Any]]:
    """识别 + 过滤的**统一入口**（各处都走它，免得漏掉过滤）。"""
    from color_id_stream import recognize

    items, _mask = recognize(frame, refs, {
        "min_area_frac": MIN_AREA_FRAC, "max_area_frac": MAX_AREA_FRAC,
        "circ_min": CIRC_MIN, "w_h": W_H, "w_s": W_S, "w_v": W_V})
    return filter_items(items, frame)


def pick_target(items: list[dict[str, Any]], frame: Any) -> dict[str, Any]:
    """同时看到多个物料时选哪个：默认选**最靠画面中心**的那个。"""
    cx0, cy0 = frame.shape[1] * CENTER_X_FRAC, frame.shape[0] * CENTER_Y_FRAC
    return min(items, key=lambda it: (it["cx"] - cx0) ** 2 + (it["cy"] - cy0) ** 2)


# ---------------------------------------------------------------- 车与动作
def build_car(args: argparse.Namespace) -> Any:
    """连车 + 下发底盘/夹爪参数（**不装相机** —— 本 demo 的视觉走垂直相机，自己开）。"""
    import grab_demo as gd
    from car import Car

    vehicle = Car(port=args.port, baud=115200, dry_run=args.dry_run)
    if args.dry_run:
        log("dry-run：不连车（动作只打印）")
        return vehicle
    vehicle.setup(chassis_vel=gd.CHASSIS_VEL, chassis_acc=gd.CHASSIS_ACC,
                  chassis_dec=gd.CHASSIS_DEC, base90=gd.BASE_90, ttl_vel=gd.TTL_VEL,
                  grip_close_angle=gd.GRIP_CLOSE_ANGLE, grip_open_angle=gd.GRIP_OPEN_ANGLE)
    log("底盘/夹爪参数已下发（vel %d / acc %d / dec %d，夹爪 %.0f°~%.0f°）"
        % (gd.CHASSIS_VEL, gd.CHASSIS_ACC, gd.CHASSIS_DEC,
           gd.GRIP_OPEN_ANGLE, gd.GRIP_CLOSE_ANGLE))
    return vehicle


def do_init(car: Any) -> None:
    """★上电初始化动作组：伸缩前伸 → 龙门抬升 → base 右转回正（整组交下位机）。"""
    import grab_demo as gd

    steps = list(gd.INIT_STEPS)
    log("初始化动作组 %d 步：" % len(steps))
    for index, step in enumerate(steps, 1):
        names = {1: "伸缩", 2: "龙门", 4: "base"}
        axis = int(step[1])
        log("    %d. %s轴 方向%s %d 脉冲 @%d RPM"
            % (index, names.get(axis, "轴%d" % axis),
               "正" if int(step[2]) == 0 else "反", int(step[3]), int(step[4])))
    if car is None:
        log("    （dry-run：只打印）")
        return
    if not car.init_axes(steps):
        log("!! 初始化没跑成功（下位机没回执？）")
        return
    STATE["init_done"] = True
    STATE["base_deg"] = 0.0
    count_move()
    log("初始化完成 → base 软跟踪归零（当前 ≈0.0°，正前方）")


def do_home(car: Any) -> None:
    """归位：收臂 + base 回正。"""
    log("归位：收臂 + base 回正")
    if car is None:
        log("    （dry-run：只打印）")
        return
    car.home()
    STATE["base_deg"] = 0.0
    count_move()
    log("归位完成")


def do_approach(car: Any, back: bool = False) -> None:
    """前进/后退 APPROACH_CM（进到能看清转盘的位置 / 退出来）。"""
    cm = APPROACH_CM
    what = "后退" if back else "前进"
    log("%s %.1fcm（%s）" % (what, cm, "退出来" if back else "进到垂直相机能看清转盘的位置"))
    if car is None:
        log("    （dry-run：只打印）")
        return
    if PRE_SPIN_DEG and not back:
        car.spin(abs(PRE_SPIN_DEG), ccw=PRE_SPIN_DEG > 0)
        STATE["base_deg"] = 0.0
        count_move()
    (car.back if back else car.fwd)(cm)
    count_move()
    log("%s完成" % what)


def _clamp(value: float, limit: float) -> float:
    """把平移量限幅到 ±limit。"""
    return max(-limit, min(limit, value))


def _plan_move(dx: float, dy: float) -> tuple[float, float, str, str]:
    """按像素偏差算出该往哪边平移多少，返回 (mm_x, mm_y, 横向说明, 纵向说明)。

    ★单位是**毫米**，走协议 0x05/0x06 的毫米级通道（`car.xxx_mm`）。
      厘米版一路到底层是 `abs(int(cm))`，0.5cm 会被截断成 0 → **车一动不动**（现场实测踩过）。
      毫米级量程 ±127mm，对中这种微调完全够。
    """
    mm_x = _clamp(dx * PX2CM_X * AIM_SIGN_X * 10.0, AIM_STEP_MAX_CM * 10.0)
    mm_y = _clamp(dy * PX2CM_Y * AIM_SIGN_Y * 10.0, AIM_STEP_MAX_CM * 10.0)
    mm_x = float(round(mm_x))           # 毫米也是整数字段（int8）
    mm_y = float(round(mm_y))
    side = "右移" if mm_x > 0 else "左移"
    fwd = "前进" if mm_y > 0 else "后退"
    return mm_x, mm_y, "%s %.0fmm" % (side, abs(mm_x)), "%s %.0fmm" % (fwd, abs(mm_y))


def _learn_px2cm(prev_px: float, moved_cm: float, now_px: float) -> float | None:
    """用"上一轮实际移动了多少 cm"与"偏差变了多少像素"反推真实的 cm/px。

    这是**唯一的真标定**：估算值可能差好几倍（现场实测偏大 2.8 倍，导致每轮大幅过冲、
    在 +85 与 -128px 之间来回乱晃），而反推只要一轮就得到真值。
    返回 None 表示这一轮的数据不可信（没动 / 像素变化太小）。
    """
    if abs(moved_cm) < 0.05:
        return None
    delta = abs(now_px - prev_px)
    if delta < 8.0:                     # 变化太小，除出来误差极大
        return None
    return abs(moved_cm) / delta


def _lift_for_aim(car: Any, dry_run: bool, apply: bool) -> int:
    """瞄准前把龙门架升高（返回实际抬了多少脉冲；0 = 没抬）。

    ★需求方 2026-09-29：**瞄准前升 1000 脉冲，瞄完再降回去** —— 把夹爪/机械臂抬离
    垂直相机视野，顺便让相机离地更高、看得更全（视野变大，对中更容易一次到位）。
    """
    if not apply or dry_run or car is None or AIM_LIFT_PULSES <= 0:
        return 0
    log("  [对中] 瞄准前升龙门架 %d 脉冲（抬开夹爪、扩大视野）" % AIM_LIFT_PULSES)
    car.lift_up(AIM_LIFT_PULSES)
    time.sleep(AIM_LIFT_SETTLE_S)
    return AIM_LIFT_PULSES


def _drop_after_aim(car: Any, lifted: int) -> None:
    """瞄准完之后龙门架怎么处理。

    ★需求方 2026-09-29 定稿：**不降回** —— 就停在抬高后的高度直接闭合夹爪
      （"对正瞄准完龙门架之后不用再下放龙门架了，这个高度直接闭合夹爪就行"）。
      想恢复成"降回原位"就把 `AIM_LIFT_RESTORE` 改成 True。
    """
    if lifted <= 0 or car is None:
        return
    if not AIM_LIFT_RESTORE:
        log("  [对中] 保持抬高状态（%d 脉冲）—— 按需求不再下放，就在这个高度夹取" % lifted)
        return
    log("  [对中] 瞄准完，龙门架降回 %d 脉冲" % lifted)
    car.lift_down(lifted)
    time.sleep(0.2)


def aim_xy(car: Any, cap: Any, refs: dict[str, Any], dry_run: bool,
           max_rounds: int = AIM_MAX_ROUNDS, apply: bool = True) -> tuple[bool, Any, Any]:
    """XY 对中（外面这层只负责**瞄准前后升降龙门架**，真正的循环在 `_aim_loop`）。

    用 `try/finally` 保证：不管对中成功、失败还是中途抛异常，龙门架都会**原样降回** ——
    否则夹取的起点高度就变了，后面整套动作都会偏。
    """
    lifted = _lift_for_aim(car, dry_run, apply)
    try:
        return _aim_loop(car, cap, refs, dry_run, max_rounds, apply)
    finally:
        _drop_after_aim(car, lifted)


def _aim_loop(car: Any, cap: Any, refs: dict[str, Any], dry_run: bool,
              max_rounds: int, apply: bool) -> tuple[bool, Any, Any]:
    """对中主循环：识别 → 算偏差 → 毫米级平移 → 再识别，直到进容差。"""
    global PX2CM_X, PX2CM_Y           # 自适应要改模块里的系数

    frame, target = None, None
    prev_dx: float | None = None
    prev_dy: float | None = None
    prev_move_x = 0.0
    prev_move_y = 0.0
    STATE["aim_history"] = []
    #: 像素容差按"厘米容差"换算（分辨率变了自动跟着变），再受 AIM_TOL_PX 上限保护
    tol_px = max(8.0, min(float(AIM_TOL_PX), AIM_TOL_CM / max(PX2CM_X, 1e-6)))
    log("  [对中] 容差 %.2fcm ≈ %.0fpx；单次最小有效量 %.0fmm（走毫米级协议 0x05/0x06）"
        % (AIM_TOL_CM, tol_px, MIN_MOVE_MM))
    for round_index in range(1, max_rounds + 1):
        frame = grab(cap)
        if frame is None:
            log("  [对中] 第 %d 轮：读不到图" % round_index)
            return False, None, None
        items = detect(frame, refs)
        STATE["last_items"] = items
        STATE["last_frame_shape"] = frame.shape[:2]
        if not items:
            log("  [对中] 第 %d 轮：没看到物料" % round_index)
            return False, frame, None
        target = pick_target(items, frame)
        dx = target["cx"] - frame.shape[1] * CENTER_X_FRAC
        dy = target["cy"] - frame.shape[0] * CENTER_Y_FRAC

        # ★自适应标定：拿上一轮"实际移动了多少"对照"偏差变了多少"来修系数
        if PX2CM_ADAPT and prev_dx is not None:
            learned_x = _learn_px2cm(prev_dx, prev_move_x, dx)
            learned_y = _learn_px2cm(prev_dy if prev_dy is not None else 0.0,
                                     prev_move_y, dy)
            if learned_x and 0.0005 < learned_x < 0.5:
                PX2CM_X = (1 - PX2CM_ADAPT_GAIN) * PX2CM_X + PX2CM_ADAPT_GAIN * learned_x
                log("  [对中] 自适应 X：实测 %.4f cm/px → PX2CM_X 修正为 %.4f"
                    % (learned_x, PX2CM_X))
            if learned_y and 0.0005 < learned_y < 0.5:
                PX2CM_Y = (1 - PX2CM_ADAPT_GAIN) * PX2CM_Y + PX2CM_ADAPT_GAIN * learned_y
                log("  [对中] 自适应 Y：实测 %.4f cm/px → PX2CM_Y 修正为 %.4f"
                    % (learned_y, PX2CM_Y))

        cm_x, cm_y, note_x, note_y = _plan_move(dx, dy)
        log("  [对中] 第 %d/%d 轮：锁定 #%d %s(%d) 中心(%d,%d) 偏(%+.0f,%+.0f)px "
            "容差±%.0fpx" % (round_index, max_rounds, target["index"], target["cn"],
                             target["num"], target["cx"], target["cy"], dx, dy, tol_px))
        if abs(dx) <= tol_px and abs(dy) <= tol_px:
            log("  [对中] ✓ 已居中（偏 %+.0f,%+.0f px）" % (dx, dy))
            STATE["aim_history"].append((round_index, dx, dy, 0.0, 0.0))
            return True, frame, target
        # ★算出来的修正不足最小有效量 → 认为到位（别死循环；毫米通道下这是真到位）
        if abs(cm_x) < MIN_MOVE_MM and abs(cm_y) < MIN_MOVE_MM:
            log("  [对中] ✓ 认为到位：剩余 (%+.0f,%+.0f)px ≈ (%.0f,%.0f)mm，"
                "不足最小有效量 %.0fmm（再修就是空转）"
                % (dx, dy, abs(dx * PX2CM_X * 10), abs(dy * PX2CM_Y * 10), MIN_MOVE_MM))
            STATE["aim_history"].append((round_index, dx, dy, 0.0, 0.0))
            return True, frame, target
        log("  [对中] → 该 %s、%s%s"
            % (note_x, note_y, "" if apply else "　（干跑，不动车）"))
        STATE["aim_history"].append((round_index, dx, dy, cm_x, cm_y))
        if apply and not dry_run and car is not None:
            # ★走**毫米级**通道（car.xxx_mm → 协议 0x05/0x06）：厘米级会把 <1cm 的命令
            #   截断成 0，车一动不动（2026-09-29 现场踩过，6 轮偏差纹丝不动）
            (car.right_mm if cm_x > 0 else car.left_mm)(abs(cm_x))
            (car.fwd_mm if cm_y > 0 else car.back_mm)(abs(cm_y))
            count_move()
            prev_dx, prev_dy = dx, dy
            prev_move_x, prev_move_y = cm_x / 10.0, cm_y / 10.0   # 自适应按 cm 口径算
            log("  [对中] 等车停稳 + 画面稳定 %.2fs …" % AIM_SETTLE_S)
            time.sleep(AIM_SETTLE_S)
    log("  [对中] ✗ %d 轮还没进容差 —— 过冲就把 PX2CM_* 或 AIM_STEP_MAX_CM 调小，太慢就反过来；"
        "自适应开着的话通常两三**轮就收敛了" % max_rounds)
    return False, frame, target


def wait_material_gone(cap: Any, refs: dict[str, Any], timeout: float = GONE_TIMEOUT_S) -> bool:
    """等画面里的物料被转盘转走（连续 GONE_FRAMES 帧检测不到）。"""
    started = time.time()
    blank, seen, frames = 0, 0, 0
    while blank < GONE_FRAMES:
        if time.time() - started > timeout:
            log("  [转盘] 等它走超时（%.0fs，%d 帧里最后连续 %d 帧看不到）"
                % (timeout, frames, blank))
            return False
        frame = grab(cap)
        if frame is None:
            time.sleep(0.05)
            continue
        frames += 1
        items = detect(frame, refs)
        if items:
            seen += 1
            blank = 0
        else:
            blank += 1
        time.sleep(0.05)
    log("  [转盘] ✓ 第一个物料已转走（共看 %d 帧，其中检到 %d 次，连续 %d 帧空）"
        % (frames, seen, blank))
    return True


def wait_material_come(cap: Any, refs: dict[str, Any],
                       timeout: float = NEXT_TIMEOUT_S) -> tuple[bool, Any, Any]:
    """等下一个物料转到视野里（要求连续 NEXT_STABLE_FRAMES 帧都检到，防一闪而过）。"""
    started = time.time()
    stable, frames = 0, 0
    last: Any = None
    while time.time() - started < timeout:
        frame = grab(cap)
        if frame is None:
            time.sleep(0.05)
            continue
        frames += 1
        items = detect(frame, refs)
        if items:
            stable += 1
            last = (frame, pick_target(items, frame))
            if stable >= NEXT_STABLE_FRAMES:
                target = last[1]
                log("  [转盘] ✓ 来了：#%d %s(%d) 中心(%d,%d)（连续 %d 帧稳定，共看 %d 帧）"
                    % (target["index"], target["cn"], target["num"],
                       target["cx"], target["cy"], stable, frames))
                return True, last[0], target
        else:
            stable = 0
        time.sleep(0.05)
    log("  [转盘] ✗ 等了 %.0fs 也没等到下一个物料" % timeout)
    return False, None, None


def load_pick_steps() -> list[Any]:
    """取 grab_demo 里的取料动作组，按参数做两处裁剪：

    ① `USE_BASE_STEPS=False` → 剔掉所有 base 动作（正面取料，不转 90°）；
    ② `PICK_SKIP_LIFT_DOWN=True` → **剔掉 `lift_down`** —— 因为对中时已经把龙门架抬高了
       （`AIM_LIFT_PULSES`）且**不再降回**，起点就在那个高度，动作组里再下放一次
       会重复下降、撞到转盘（需求方 2026-09-29 明确"这个高度直接闭合夹爪就行"）。
    """
    import grab_demo as gd

    steps = list(getattr(gd, PICK_STEPS_NAME, []) or [])
    if not USE_BASE_STEPS:
        base_keys = {str(k).strip().lower() for k in getattr(gd, "RACK_BASE_KEYS", ())}
        kept = [s for s in steps if str(next(iter(s))).strip().lower() not in base_keys]
        if len(kept) != len(steps):
            log("  动作组 %s 共 %d 步，按需求跳过 %d 步 base 动作（正面取料，不转 90°）"
                % (PICK_STEPS_NAME, len(steps), len(steps) - len(kept)))
        steps = kept
    if PICK_SKIP_LIFT_DOWN:
        kept = [s for s in steps if str(next(iter(s))).strip().lower() != "lift_down"]
        if len(kept) != len(steps):
            log("  按需求跳过 %d 步 lift_down（对中时已抬高、且不再降回 → 直接闭合夹爪）"
                % (len(steps) - len(kept)))
        steps = kept
    if PICK_LIFT_AFTER_GRIP is not None:
        fixed: list[Any] = []
        for step in steps:
            row = list(step)
            if str(row[0]).strip().lower() == "lift_up":
                log("  夹住后抬升改成 %d 脉冲（动作组原值 %s；因为没下放，照搬会多抬一截）"
                    % (PICK_LIFT_AFTER_GRIP, step))
                row = ["lift_up", int(PICK_LIFT_AFTER_GRIP), *row[2:]]
            fixed.append(tuple(row))
        steps = fixed
    return steps


def show_steps(steps: list[Any], title: str = "取料动作组") -> None:
    """打印动作组（可直接粘回参数区）。"""
    log("%s（%d 步）：" % (title, len(steps)))
    for index, step in enumerate(steps, 1):
        print("      %2d. %s" % (index, step))
    print("      ── 可直接粘回 pick_demo.py 参数区 ──")
    print("      PICK_STEPS_OVERRIDE = [")
    for step in steps:
        print("          %r," % (tuple(step),))
    print("      ]")


def do_pick(car: Any, dry_run: bool) -> bool:
    """执行取料动作组（沿用 grab_demo 的 PICK_STEPS，按参数剔掉 base 步）。"""
    steps = load_pick_steps()
    if not steps:
        log("  !! 取料动作组是空的（grab_demo.%s）" % PICK_STEPS_NAME)
        return False
    log("[取料] 开始执行 %d 步" % len(steps))
    if dry_run or car is None:
        for index, step in enumerate(steps, 1):
            print("      %2d. %s" % (index, step))
        log("[取料] dry-run：只打印，不动电机")
        return True
    ok = car.run_steps(steps)
    count_move()
    log("[取料] %s" % ("完成" if ok else "有步骤失败（看上面的下位机日志）"))
    return bool(ok)


# ---------------------------------------------------------------- 状态总览
def print_status(car: Any, cap: Any, refs: dict[str, Any], args: argparse.Namespace) -> None:
    """打印状态总览：参数 / 相机 / 上次识别 / 对中历史 / 累计动作。"""
    import grab_demo as gd

    print("─" * 74)
    print("【状态总览】%s" % time.strftime("%Y-%m-%d %H:%M:%S"))
    print("─" * 74)
    print("  车      : port=%s  dry_run=%s  串口%s"
          % (args.port, args.dry_run, "已连" if car is not None else "未连"))
    print("  base    : 软跟踪 ≈ %.1f°（初始化后应为 0°= 正前方）  初始化%s"
          % (STATE["base_deg"], "已完成" if STATE["init_done"] else "未做"))
    print("  动作数  : 本次会话累计 %d 条" % STATE["moves"])
    print("  相机    : %s（%s）  画面 %s"
          % (STATE["cam_dev"] or "未开", CAM_KIND,
             "x".join(str(v) for v in STATE["last_frame_shape"]) if STATE["last_frame_shape"]
             else "未知"))
    print("  检测参数: ROI %.0f%% 边距 %dpx  面积 %.3f~%.2f  圆度≥%.2f"
          % (ROI_FRAC * 100, EDGE_MARGIN_PX, MIN_AREA_FRAC, MAX_AREA_FRAC, CIRC_MIN))
    print("  对中参数: 容差 %.2fcm  最小有效量 %.0fmm  最多 %d 轮  单次≤%.1fcm  "
          "PX2CM_X=%.4f PX2CM_Y=%.4f  符号 X=%+d Y=%+d  自适应=%s"
          % (AIM_TOL_CM, MIN_MOVE_MM, AIM_MAX_ROUNDS, AIM_STEP_MAX_CM,
             PX2CM_X, PX2CM_Y, AIM_SIGN_X, AIM_SIGN_Y,
             "开" if PX2CM_ADAPT else "关"))
    print("  瞄准升降: 升 %d 脉冲 → 瞄 → %s（%.1fs 稳定）"
          % (AIM_LIFT_PULSES,
             "**保持抬高**、直接夹取" if not AIM_LIFT_RESTORE else "原样降回",
             AIM_LIFT_SETTLE_S))
    print("  取料裁剪: 跳 base 步=%s  跳 lift_down=%s  实际 %d 步"
          % (not USE_BASE_STEPS, PICK_SKIP_LIFT_DOWN, len(load_pick_steps())))
    print("  就位    : 前进 %.1fcm  %s"
          % (APPROACH_CM, "跳过第一个物料" if SKIP_FIRST else "不跳过"))
    print("  取料组  : grab_demo.%s  跳 base 步=%s  共 %d 步（剔 base 后 %d 步）"
          % (PICK_STEPS_NAME, not USE_BASE_STEPS,
             len(getattr(gd, PICK_STEPS_NAME, []) or []), len(load_pick_steps())))
    print("  底盘档  : vel %d / acc %d / dec %d（来自 grab_demo）"
          % (gd.CHASSIS_VEL, gd.CHASSIS_ACC, gd.CHASSIS_DEC))
    print("  颜色库  : %s（%d 色）"
          % (args.refs or "默认", len(refs)))
    print("  上次识别: %d 个" % len(STATE["last_items"]))
    if STATE["last_items"] and STATE["last_frame_shape"]:
        class _F:                                   # describe_items 只用到 shape
            shape = STATE["last_frame_shape"]
        print(describe_items(STATE["last_items"], _F))
    if STATE["aim_history"]:
        print("  对中历史:")
        for row in STATE["aim_history"]:
            print("      第%d轮  偏(%+5.0f,%+5.0f)px  →  平移(%+.2f,%+.2f)cm" % row)
    print("─" * 74)


# ---------------------------------------------------------------- 交互菜单
def menu_text() -> str:
    """菜单文本（带实时状态，每轮重打印 —— 现场一眼看到现在处于什么状态）。"""
    return """
════════════════════════ 原料区转盘取料 · 分步调试 ════════════════════════
  ── 初始化 / 姿态 ──
   i  上电初始化动作组（伸缩前伸 → 龙门抬升 → base 右转回正）
   h  归位（收臂 + base 回正到正前方）
  ── 就位 ──
   f  前进 %.1fcm（进到垂直相机能看清转盘的位置）      F  后退 %.1fcm
  ── 看 / 对中 ──
   v  看一眼：识别并逐个打印候选明细（不动车）
   V N 连看 N 帧（默认 5），看识别稳不稳
   a  对中：识别 → 平移 → 再识别（打印每轮 dx/dy 与实际平移）
   d  对中干跑：只算不发（看该移多少 cm，不动车）
  ── 转盘取料 ──
   s  跳过第一个：等它转走 → 等下一个来
   p  取料一遍：先对中，再执行取料动作组
   P  完整流程：前进 → 对中 → 跳过第一个 → 等下一个 → 对中 → 取料
  ── 动作组 / 状态 / 杂项 ──
   b  打印取料动作组（可直接粘回参数区）        t  状态总览
   m  手动发单个动作                              r  重开相机
   q  退出
──────────────────────────────────────────────────────────────────────────
  当前：base≈%.1f°　累计动作 %d 条　相机 %s　上次识别 %d 个　%s
══════════════════════════════════════════════════════════════════════════
""" % (APPROACH_CM, APPROACH_CM, STATE["base_deg"], STATE["moves"],
       STATE["cam_dev"] or "未开", len(STATE["last_items"]),
       "初始化已完成" if STATE["init_done"] else "还未初始化（建议先按 i）")


def status_line() -> str:
    """一行状态（每条命令执行完打一次，看得到改动）。"""
    return ("  · base≈%.1f°　累计动作 %d 条　上次识别 %d 个　%s"
            % (STATE["base_deg"], STATE["moves"], len(STATE["last_items"]),
               "已初始化" if STATE["init_done"] else "未初始化"))


def manual(car: Any) -> None:
    """手动发单个动作（不确定动作组怎么写时，先用它试出单个轴该走多少）。"""
    import grab_demo as gd

    print("      底盘：w 前进 / s 后退 / a 左移 / d 右移（cm）")
    print("      base：l 左转 / r 右转（脉冲，默认 4800=90°）")
    print("      伸缩：o 伸出 / i 收回（脉冲，默认 6500）")
    print("      龙门：u 抬起 / n 下放（脉冲，默认 2800）")
    print("      夹爪：g 开 / c 关 / 角度(0-255)      等待：t 毫秒")
    key = (input("      选哪个 > ").strip().lower() or "")[:1]
    if not key:
        return
    if car is None:
        log("dry-run：只打印，不发动作")
        return
    try:
        if key in "wsad":
            cm = float(input("      多少 cm > ").strip() or "5")
            {"w": car.fwd, "s": car.back, "a": car.left, "d": car.right}[key](cm)
            log("底盘 %s %.1fcm" % (key, cm))
        elif key in ("l", "r"):
            pulses = int(input("      脉冲 > ").strip() or str(gd.BASE_90))
            (car.base_left if key == "l" else car.base_right)(pulses, gd.TTL_VEL)
            delta = pulses / gd.BASE_90 * 90.0 * (1 if key == "l" else -1)
            STATE["base_deg"] = float(STATE["base_deg"]) + delta
            log("base %s %d 脉冲 → 软跟踪 ≈%.1f°"
                % ("左转" if key == "l" else "右转", pulses, STATE["base_deg"]))
        elif key in ("o", "i"):
            pulses = int(input("      脉冲 > ").strip() or "6500")
            (car.arm_out if key == "o" else car.arm_in)(pulses)
            log("伸缩 %s %d 脉冲" % ("伸出" if key == "o" else "收回", pulses))
        elif key in ("u", "n"):
            pulses = int(input("      脉冲 > ").strip() or "2800")
            (car.lift_up if key == "u" else car.lift_down)(pulses)
            log("龙门 %s %d 脉冲" % ("抬起" if key == "u" else "下放", pulses))
        elif key == "g":
            what = (input("      开/关/角度(0-255) > ").strip().lower() or "o")[:1]
            if what == "o":
                car.grip_open()
            elif what == "c":
                car.grip_close()
            else:
                car.grip_angle(max(0, min(255, int(what))))
            log("夹爪 %s" % what)
        elif key == "t":
            ms = int(input("      毫秒 > ").strip() or "500")
            car.wait(ms)
            log("等待 %d ms" % ms)
        count_move()
    except (ValueError, TypeError) as error:
        log("!! 输入不对：%r" % error)


def interactive(car: Any, cap: Any, refs: dict[str, Any], args: argparse.Namespace) -> int:
    """交互式分步界面（每条命令只做一件事，方便逐步确认）。"""
    print(menu_text())
    while True:
        try:
            raw = input("pick> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not raw:
            continue
        parts = raw.split()
        cmd = parts[0]
        low = cmd.lower()
        try:
            if low in ("q", "quit", "exit"):
                break
            if low == "i":
                do_init(car)
            elif low == "h":
                do_home(car)
            elif cmd == "f":
                do_approach(car, back=False)
            elif cmd == "F":
                do_approach(car, back=True)
            elif low == "v":
                frame = grab(cap)
                if frame is None:
                    log("读不到图")
                    continue
                items = detect(frame, refs)
                STATE["last_items"] = items
                STATE["last_frame_shape"] = frame.shape[:2]
                log("识别到 %d 个候选（画面 %dx%d，ROI %.0f%%）："
                    % (len(items), frame.shape[1], frame.shape[0], ROI_FRAC * 100))
                print(describe_items(items, frame))
            elif cmd == "V":
                rounds = int(parts[1]) if len(parts) > 1 else 5
                for index in range(1, rounds + 1):
                    frame = grab(cap)
                    if frame is None:
                        continue
                    items = detect(frame, refs)
                    STATE["last_items"] = items
                    log("  [%d/%d] %d 个：%s" % (index, rounds, len(items),
                                                ", ".join("%s(%d)@(%d,%d)"
                                                          % (i["cn"], i["num"], i["cx"], i["cy"])
                                                          for i in items) or "无"))
                    time.sleep(0.25)
            elif low == "a":
                ok, _frame, target = aim_xy(car, cap, refs, args.dry_run, apply=True)
                if ok and target is not None:
                    log("对中成功：%s(%d)" % (target["cn"], target["num"]))
                else:
                    log("对中未成功")
            elif low == "d":
                ok, _frame, target = aim_xy(car, cap, refs, args.dry_run, apply=False)
                log("干跑结束：%s" % ("已在容差内" if ok else "还要挪（见上面的平移量）"))
            elif low == "s":
                wait_material_gone(cap, refs)
                ok, _frame, target = wait_material_come(cap, refs)
                if ok and target is not None:
                    log("下一个物料：%s(%d)" % (target["cn"], target["num"]))
            elif low == "p":
                ok, _frame, target = aim_xy(car, cap, refs, args.dry_run, apply=True)
                if not ok:
                    log("!! 没对中，不取料（避免抓空）；可以先按 d 看该移多少")
                    continue
                do_pick(car, args.dry_run)
            elif cmd == "P":
                run_flow(car, cap, refs, args)
            elif low == "b":
                show_steps(load_pick_steps())
            elif low == "t":
                print_status(car, cap, refs, args)
            elif low == "m":
                manual(car)
            elif low == "r":
                if cap is not None:
                    cap.release()
                cap, dev = open_camera(args)
                STATE["cam_dev"] = dev
            else:
                print("      不认识的命令 %r（按 t 看状态，q 退出）" % cmd)
        except (ValueError, TypeError) as error:
            log("!! 输入不对：%r" % error)
        except Exception as error:                      # 单条命令失败不该退出菜单
            log("!! 这条命令出错：%r" % error)
        print(status_line())                            # ★每条命令后回一行状态
    return 0


# ---------------------------------------------------------------- 流程
def run_flow(car: Any, cap: Any, refs: dict[str, Any], args: argparse.Namespace) -> int:
    """完整流程：朝原料区 → 前进 → 对中 → 跳过第一个 → 等下一个 → 对中 → 取料。"""
    print("=" * 74)
    print("原料区取料流程：前进 %.0fcm → 垂直相机识别 → XY 对中 → %s → 取料"
          % (APPROACH_CM, "跳过第一个物料" if SKIP_FIRST else "直接取"))
    print("=" * 74)
    if SKIP_FIRST:
        ok, _frame, target = aim_xy(car, cap, refs, args.dry_run, apply=True)
        if not ok:
            log("第一个物料没对中，仍按流程等它转走")
        wait_material_gone(cap, refs)
        ok, _frame, target = wait_material_come(cap, refs)
        if not ok:
            return 1
    ok, _frame, target = aim_xy(car, cap, refs, args.dry_run, apply=True)
    if not ok:
        log("!! 没对中，不取料（避免抓空）")
        return 1
    log("[取料] 已对准 %s(%d) → 执行动作组"
        % (target["cn"] if target else "?", target["num"] if target else 0))
    do_pick(car, args.dry_run)
    return 0


def main() -> int:
    """入口：连车 → 开相机 → 交互菜单（或 --do 直接跑一条）。"""
    parser = argparse.ArgumentParser(description="原料区转盘取料调试器（交互式分步）")
    parser.add_argument("--port", default="/dev/stm32")
    parser.add_argument("--dry-run", action="store_true", help="不连车/不动电机，只验证菜单与计算")
    parser.add_argument("--cam-dev", default="", help="相机设备路径（默认取 camera_map 的 vertical）")
    parser.add_argument("--refs", default="", help="颜色参考库路径")
    parser.add_argument("--do", default="", help="不进菜单，直接跑一条命令（如 init/flow/aim/v）")
    parser.add_argument("--shots", type=int, default=0, help="只抓 N 帧看识别效果，不动车")
    args = parser.parse_args()

    from color_id_stream import default_refs_path, load_refs

    refs_path = Path(args.refs) if args.refs else default_refs_path()
    refs = load_refs(refs_path, ROOT / "color_profile.json")
    log("颜色参考库：%s（%d 色）" % (refs_path, len(refs)))
    cap, dev = open_camera(args)
    STATE["cam_dev"] = dev
    if cap is None:
        return 1

    if args.shots:                                  # 只看识别，不动车
        for index in range(1, args.shots + 1):
            frame = grab(cap)
            if frame is None:
                continue
            items = detect(frame, refs)
            log("[%d/%d] %d 个：" % (index, args.shots, len(items)))
            print(describe_items(items, frame))
            time.sleep(0.3)
        cap.release()
        return 0

    car = build_car(args)
    STATE["cam_dev"] = dev
    try:
        if args.do:
            log("--do %s" % args.do)
            if args.do == "init":
                do_init(car)
            elif args.do == "flow":
                return run_flow(car, cap, refs, args)
            elif args.do == "aim":
                ok, _frame, _target = aim_xy(car, cap, refs, args.dry_run, apply=True)
                return 0 if ok else 1
            elif args.do == "pick":
                do_pick(car, args.dry_run)
            elif args.do == "v":
                frame = grab(cap)
                if frame is not None:
                    items = detect(frame, refs)
                    STATE["last_items"] = items
                    log("识别到 %d 个：" % len(items))
                    print(describe_items(items, frame))
            elif args.do == "t":
                print_status(car, cap, refs, args)
            else:
                log("不认识的 --do 命令 %r" % args.do)
                return 2
            return 0
        if not args.dry_run:
            do_init(car)                            # 进菜单前先把臂摆到起始位（同 grab_demo）
        return interactive(car, cap, refs, args)
    finally:
        cap.release()
        if car is not None:
            car.close()
        log("收工")


if __name__ == "__main__":
    sys.exit(main())
