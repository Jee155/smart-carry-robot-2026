#!/usr/bin/env python3
"""avoid_main.py —— 避障赛主程序（全屏触摸，三幕串行）

三幕流程::

    幕1【本进程】 开始程序 → 初始化（连串口 / 下发底盘参数 / 初始化动作组）
    幕2【子进程】 tools/camera_setup_ui.py   摄像头标号确认（侧装 / 垂直）
    幕3【子进程】 tools/avoid_setup_ui.py    障碍物 + 启停区设置 → 路径规划 → 一键跑图

为什么用子进程串：那两个界面已经是**独立全屏程序**（自己会补 DISPLAY、自己管相机），
改界面不会碰坏主程序；主程序只负责"什么时候该跑哪一幕"。

用法::

    cd /root/VisualBot3
    python3 -u avoid_main.py                     # 正常（全屏，逐幕走）
    python3 -u avoid_main.py --dry-run           # 不连车：桌面/无串口时调流程用
    python3 -u avoid_main.py --skip-init         # 跳过初始化动作组（臂已在起始位）
    python3 -u avoid_main.py --only 3            # 只跑第 3 幕（调试用）
    python3 -u avoid_main.py --windowed          # 窗口化（默认全屏）

⚠️ 与 `route_main.py` 的关系：那个是**校赛 7 段流水**的跑图程序；本文件是**避障赛**的，
   路线由 `avoid_setup.json` 里的规划结果决定（拓扑路径，不是固定里程）。
   底盘/动作接口完全复用 `route_car.RouteCar`（`fwd/left/spin` 都是按 cm / 度下发）。
"""

from __future__ import annotations

import argparse
import contextlib
import os
import subprocess
import sys
import threading
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
TOOLS = HERE / "tools"

# ★ sys.path 顺序照抄 route_main.py 的做法（2026-09-18 的坑）：老工程 /root/VisualBot 下
#   有**同名的旧版 car.py / aim.py / vision.py**，顺序错了会静默用旧版。
#   倒序插入 + 先清掉重插，保证本项目目录最终排在最前。
for _p in (HERE.parent / "VisualBot2", HERE.parent / "VisualBot", HERE, TOOLS):
    _s = str(_p)
    if not os.path.isdir(_s):
        continue
    while _s in sys.path:
        sys.path.remove(_s)
    sys.path.insert(0, _s)

from avoid_setup_ui import Painter, ensure_display  # noqa: E402  （复用中文绘制 + DISPLAY 自动补）

from avoid_runner import find_serial  # noqa: E402  （串口自动查找，跑图引擎里也用它）

# ---------------------------------------------------------------- 画布与配色
WIDTH, HEIGHT = 1024, 600
BAR_H = 44
BG_PANEL = (247, 247, 247)
INK = (0, 0, 0)
GREY = (236, 236, 236)
BTN_IDLE = (26, 82, 214)      # 待机：蓝
BTN_BUSY = (110, 110, 110)    # 进行中：灰
BTN_DONE = (32, 176, 80)      # 可继续：绿
BTN_FAIL = (208, 32, 32)      # 失败：红
OK_GREEN = (32, 150, 70)
WARN = (208, 16, 16)
DIM = (140, 140, 140)

BTN_W, BTN_H = 340, 120
BTN_CX, BTN_CY = WIDTH // 2, 250
LOG_X, LOG_Y, LOG_STEP = 120, 334, 32

#: 初始化动作组 —— ★★★ 2026-11-19 赛前保分：**已清空，整段跳过** ★★★
#: 原因：上部四个 TTL 步进电机（伸缩 id1 / 龙门 id2,3 / base id4）当前不可用，
#:       上电时发这组动作会**卡死在这里**（下位机不回执 → `car.init_axes()` 抛 RuntimeError）。
#: 保分方案要求上部电机**全程保持初始姿态、不参与任何动作**，
#: 所以留空：`run_init` 走 else 分支，打印"无初始化动作组"后直接进入就绪。
#: 想恢复原来的 3 步（伸缩前伸 / 龙门抬升 / base 右转回正）：把下面注释掉的列表放回来即可。
INIT_STEPS: list[tuple[Any, ...]] = []
# INIT_STEPS: list[tuple[Any, ...]] = [
#     ("axis", 1, 0, 2000, 250),   # 伸缩前伸到机械零点
#     ("axis", 2, 1, 5000, 80),    # 龙门抬升到机械零点
#     ("axis", 4, 1, 4800, 200),   # base 右转回正
# ]

# ---- 底盘档位（与 route_main.py 的现场参数区保持一致，避免两套值打架）----
CHASSIS_VEL, CHASSIS_ACC, CHASSIS_DEC = 7, 6, 3
BASE_90, TTL_VEL = 4800, 80

#: 陀螺仪串口：RDK X5 40PIN 的 **UART1**（物理脚 8/10）。
#: ⚠️ 和车的 `/dev/stm32`（USB 串口）是**两路**，绝不能混 —— 一路串口被两个对象打开时，
#:    下位机会 ACK 全超时（2026-09-29 现场踩过）。
GYRO_PORT = "/dev/ttyS1"

#: 幕间顺序（脚本, 说明）
STAGES: tuple[tuple[str, str], ...] = (
    ("camera_setup_ui.py", "摄像头标号确认"),
    ("avoid_setup_ui.py", "障碍物 / 启停区设置 + 路径规划"),
)


def new_state(args: argparse.Namespace) -> dict[str, Any]:
    """第一幕的状态。"""
    return {
        "phase": "idle",          # idle / running / done / calibrating / calibrated / failed
        "log": [],                # [(文本, 颜色)] 初始化进度
        "error": "",
        "car": None,
        "port": args.port or find_serial(),
        "dry_run": bool(args.dry_run),
        "skip_init": bool(args.skip_init),
        "action": "",
        "dirty": True,
        "quit": False,
        # ---- 陀螺仪（零位标定）----
        "gyro_port": getattr(args, "gyro_port", "") or GYRO_PORT,
        "gyro": None,             # 标定成功后的 Gyro 实例
        "gyro_note": "",          # 状态说明（显示在界面上）
        "gyro_zero": None,        # 标定得到的零点（度），仅用于显示/记录
        "skip_gyro": bool(getattr(args, "skip_gyro", False)),
    }


def log_line(state: dict[str, Any], text: str, color: tuple[int, int, int] = INK) -> None:
    """往初始化进度里加一行（后台线程写、UI 线程读，追加是原子的）。"""
    state["log"].append((text, color))
    print("[初始化] %s" % text, flush=True)
    state["dirty"] = True


def run_init(state: dict[str, Any]) -> None:
    """后台线程：连串口 → 下发参数 → 初始化动作组。"""
    from route_car import RouteCar

    try:
        if state["dry_run"]:
            log_line(state, "[1/3] dry-run：跳过串口连接", DIM)
        else:
            if not state["port"]:
                raise RuntimeError("找不到串口（/dev/stm32 与 ttyUSB/ttyACM 都没有）——"
                                   "车没插？或者用 --dry-run 只调流程")
            log_line(state, "[1/3] 连接串口 %s ..." % state["port"])
            car = RouteCar(port=state["port"], baud=115200, dry_run=False, log=print)
            state["car"] = car
            log_line(state, "      串口已连接", OK_GREEN)

        car = state["car"]
        if car is not None:
            log_line(state, "[2/3] 下发底盘参数（vel %d / acc %d / dec %d）..."
                     % (CHASSIS_VEL, CHASSIS_ACC, CHASSIS_DEC))
            car.setup(chassis_vel=CHASSIS_VEL, chassis_acc=CHASSIS_ACC,
                      chassis_dec=CHASSIS_DEC, base90=BASE_90, ttl_vel=TTL_VEL)
            log_line(state, "      底盘参数已下发", OK_GREEN)

            if state["skip_init"]:
                log_line(state, "[3/3] 跳过初始化动作组（--skip-init）", DIM)
            elif INIT_STEPS:
                log_line(state, "[3/3] 初始化动作组 %d 步 ..." % len(INIT_STEPS))
                ok = car.init_axes(INIT_STEPS)
                if not ok:
                    raise RuntimeError("初始化动作组没跑成功（下位机没回执？）")
                log_line(state, "      动作组完成", OK_GREEN)
            else:
                log_line(state, "[3/3] 无初始化动作组", DIM)
        else:
            log_line(state, "[2/3] dry-run：跳过参数下发与动作组", DIM)

        log_line(state, "就绪 —— 请点【零位标定】（把车摆正到发车姿态再点）", OK_GREEN)
        state["phase"] = "done"
    except Exception as error:  # 初始化失败要让界面上看得见，别崩
        state["error"] = str(error)
        log_line(state, "失败：%s" % error, WARN)
        state["phase"] = "failed"
    state["dirty"] = True


def run_calibrate(state: dict[str, Any]) -> None:
    """后台线程：**陀螺仪零位标定**（发车前把当前朝向记为零点）。

    为什么单独一步、还要人点：模块是**魔术贴**贴在车底的，每次装的朝向都可能不同，
    绝对航向角没意义，所以**每次发车前都要重标**。这一步必须由人确认"车已经摆正、
    手离开车"再触发，自动采样万一车还在晃就白标了。

    ★**陀螺仪不可用时不阻塞流程**：连不上/读不到就记一笔、直接放行（跑图会自动退回
      原来的 `car.spin()`），绝不能因为一个外设没插就让整个主程序卡住。
    """
    if state["skip_gyro"]:
        log_line(state, "[陀螺仪] --skip-gyro：跳过零位标定", DIM)
        state["gyro_note"] = "已跳过"
        state["phase"] = "calibrated"
        state["dirty"] = True
        return
    try:
        from gyro import Gyro

        port = state["gyro_port"]
        log_line(state, "[陀螺仪] 打开 %s ..." % port)
        gyro = Gyro(port, verbose=False)
        if not gyro.open():
            # ★打不开就是失败 —— **停在幕1**，让现场检查接线后重来，不静默放行。
            #   （确实不想用陀螺仪就加 --skip-gyro，那是显式的选择。）
            state["error"] = "陀螺仪打不开（%s）" % port
            state["gyro_note"] = "打不开 %s" % port
            log_line(state, "[陀螺仪] 打不开 %s —— 检查接线/是否被占用，然后点【重新标定】"
                     % port, WARN)
            state["phase"] = "calib_failed"
            state["dirty"] = True
            return
        log_line(state, "[陀螺仪] 采样中（1.2s，请保持车静止）...")
        state["gyro"] = gyro
        if not gyro.calibrate():
            state["error"] = "陀螺仪标定失败（读不到角度）"
            state["gyro_note"] = "标定失败（读不到角度）"
            log_line(state, "[陀螺仪] 标定失败 —— 检查接线/波特率，然后点【重新标定】", WARN)
            gyro.close()
            state["gyro"] = None
            state["phase"] = "calib_failed"
            state["dirty"] = True
            return
        zero = gyro.raw_yaw()
        state["gyro_zero"] = zero
        state["gyro_note"] = "零点 = %s　零偏 = %+.3f°/s" % (
            ("%.2f°" % zero) if zero is not None else "—", gyro.rate())
        log_line(state, "[陀螺仪] 零位标定完成：%s" % state["gyro_note"], OK_GREEN)
        log_line(state, "就绪 —— 请点【进入摄像头配置】", OK_GREEN)
        state["phase"] = "calibrated"
    except Exception as error:  # 陀螺仪出任何问题都不该卡住主流程
        state["error"] = "陀螺仪异常：%s" % error
        state["gyro_note"] = "异常：%s" % error
        log_line(state, "[陀螺仪] 异常：%s —— 修好后点【重新标定】" % error, WARN)
        state["phase"] = "calib_failed"
    state["dirty"] = True


def button_rect() -> tuple[float, float, float, float]:
    """中央大按钮的矩形。"""
    return (BTN_CX - BTN_W / 2, BTN_CY - BTN_H / 2, BTN_CX + BTN_W / 2, BTN_CY + BTN_H / 2)


def render(state: dict[str, Any], painter: Painter) -> np.ndarray:
    """画第一幕。"""
    painter.reset()
    draw = painter.draw
    draw.rectangle([0, BAR_H, WIDTH, HEIGHT], fill=BG_PANEL)

    x0, y0, x1, y1 = button_rect()
    phase = state["phase"]
    label, color = {
        "idle": ("开始程序", BTN_IDLE),
        "running": ("初始化中 ...", BTN_BUSY),
        "done": ("零位标定", BTN_DONE),
        "calibrating": ("标定中 ...", BTN_BUSY),
        "calibrated": ("进入摄像头配置", BTN_DONE),
        "calib_failed": ("重新标定", BTN_FAIL),
        "failed": ("重试", BTN_FAIL),
    }[phase]
    draw.rectangle([x0, y0, x1, y1], fill=color)
    painter.text((BTN_CX, BTN_CY + 2), label, 40, (255, 255, 255))

    for index, (text, line_color) in enumerate(state["log"][-7:]):
        painter.text_left((LOG_X, LOG_Y + index * LOG_STEP), text, 20, line_color)

    # 底部提示：跟着 phase 走，告诉现场"现在该干什么"
    tip = {
        "idle": "点【开始程序】做初始化；之后 零位标定 → 摄像头确认 → 避障设置 → 跑图",
        "running": "初始化中，进度见上方",
        "done": "★把车摆正到【发车姿态】、手离开车，再点【零位标定】",
        "calibrating": "标定中：1.2 秒内请保持车静止，别碰车",
        "calibrated": "标定完成，点【进入摄像头配置】继续",
        "calib_failed": "★零位标定失败：%s —— 修好后点【重新标定】"
                        % ((state.get("error") or "见上方日志")[:40]),
        "failed": "初始化失败，修好后点【重试】",
    }[phase]
    painter.text_left((20, HEIGHT - 26), tip, 18, WARN if phase.endswith("failed") else DIM)
    if state.get("gyro_note"):
        painter.text_left((20, HEIGHT - 52), "陀螺仪：%s" % state["gyro_note"], 18, DIM)
    draw.rectangle([0, 0, WIDTH, BAR_H], fill=GREY)
    draw.line([(0, BAR_H), (WIDTH, BAR_H)], fill=INK, width=1)
    painter.text_left((14, BAR_H / 2 + 1), "避障赛 · 主控", 22, INK)
    painter.text_left((220, BAR_H / 2 + 1),
                      "串口 %s%s" % (state["port"] or "（未找到）",
                                    "　[DRY-RUN]" if state["dry_run"] else ""),
                      17, DIM if state["dry_run"] else INK)
    if state["phase"] in ("failed", "calib_failed"):
        painter.text_left((620, BAR_H / 2 + 1), state["error"][:34], 17, WARN)
    rgb = np.array(painter.image)
    return rgb[:, :, ::-1].copy()


def on_touch(event: int, x: int, y: int, flags: int, param: Any) -> None:
    """第一幕的触摸回调：只认中央那个大按钮（按 phase 决定这一步做什么）。"""
    state: dict[str, Any] = param if isinstance(param, dict) else {}
    if event != 1:  # cv2.EVENT_LBUTTONDOWN
        return
    x0, y0, x1, y1 = button_rect()
    if not (x0 <= x <= x1 and y0 <= y <= y1):
        return
    phase = state["phase"]
    if phase in ("idle", "failed"):
        # 第一步：初始化（连串口 → 下发参数 → 初始化动作组）
        state["phase"] = "running"
        state["log"] = []
        state["error"] = ""
        state["dirty"] = True
        threading.Thread(target=run_init, args=(state,), daemon=True).start()
    elif phase in ("done", "calib_failed"):
        # 第二步：★陀螺仪零位标定（失败后也走这里 = 重新标定）
        state["phase"] = "calibrating"
        state["dirty"] = True
        threading.Thread(target=run_calibrate, args=(state,), daemon=True).start()
    elif phase == "calibrated":
        # 第三步：放行，交给 main 去起第二幕
        state["quit"] = True


def run_stage(script: Path, extra: list[str]) -> int:
    """起一幕（子进程全屏界面），等它退出。"""
    if not script.exists():
        print("!! 找不到 %s" % script, flush=True)
        return 1
    cmd = [sys.executable, str(script), *extra]
    print("\n[幕] 启动 %s …" % script.name, flush=True)
    code = subprocess.run(cmd, check=False).returncode
    print("[幕] %s 退出（code=%d）" % (script.name, code), flush=True)
    return code


def main() -> int:
    """入口：第一幕自绘，第二/三幕开子进程。"""
    import cv2

    parser = argparse.ArgumentParser(description="避障赛主程序（三幕）")
    parser.add_argument("--port", default="", help="串口（默认自动找 /dev/stm32 → ttyUSB/ACM）")
    parser.add_argument("--dry-run", action="store_true", help="不连车，只调界面/流程")
    parser.add_argument("--skip-init", action="store_true", help="跳过初始化动作组")
    parser.add_argument("--gyro-port", default=GYRO_PORT,
                        help="陀螺仪串口（默认 40PIN 的 UART1 = /dev/ttyS1）")
    parser.add_argument("--skip-gyro", action="store_true", help="跳陀螺仪零位标定")
    parser.add_argument("--only", type=int, default=0,
                        help="只跑第 N 幕（2=摄像头确认 3=避障设置），跳过第一幕")
    parser.add_argument("--windowed", action="store_true", help="窗口化（默认全屏）")
    parser.add_argument("--dump", default="", help="不开窗口，导出第一幕预览 PNG")
    parser.add_argument("--dump-phase", default="calibrated",
                        choices=("idle", "done", "calibrated", "calib_failed"),
                        help="--dump 导出哪个阶段（默认 calibrated=标定完成）")
    args = parser.parse_args()

    stage_extra = ["--windowed"] if args.windowed else []

    if args.dump:      # 导出第一幕（带一段示例进度，方便看排版）
        state = new_state(args)
        phase = args.dump_phase
        state["phase"] = phase
        if phase == "calib_failed":
            # ★标定失败那一屏：停在幕1、按钮变【重新标定】、顶部红字给出原因
            state["error"] = "陀螺仪打不开（/dev/ttyS1）"
            state["gyro_note"] = "打不开 /dev/ttyS1"
            state["log"] = [
                ("[1/3] 连接串口 /dev/stm32 ...", INK),
                ("      串口已连接", OK_GREEN),
                ("[2/3] 下发底盘参数（vel 7 / acc 6 / dec 3）...", INK),
                ("      底盘参数已下发", OK_GREEN),
                ("[3/3] 初始化动作组 3 步 ...", INK),
                ("      动作组完成", OK_GREEN),
                ("就绪 —— 请点【零位标定】（把车摆正到发车姿态再点）", OK_GREEN),
                ("[陀螺仪] 打开 /dev/ttyS1 ...", INK),
                ("[陀螺仪] 打不开 /dev/ttyS1 —— 检查接线/是否被占用，然后点【重新标定】", WARN),
            ]
        elif phase == "idle":
            state["log"] = []
        else:
            state["gyro_note"] = "零点 = -78.37°　零偏 = +0.000°/s"
            state["log"] = [
                ("[1/3] 连接串口 %s ..." % (state["port"] or "/dev/stm32"), INK),
                ("      串口已连接", OK_GREEN),
                ("[2/3] 下发底盘参数（vel 7 / acc 6 / dec 3）...", INK),
                ("      底盘参数已下发", OK_GREEN),
                ("[3/3] 初始化动作组 3 步 ...", INK),
                ("      动作组完成", OK_GREEN),
                ("就绪 —— 请点【零位标定】（把车摆正到发车姿态再点）", OK_GREEN),
                ("[陀螺仪] 采样中（1.2s，请保持车静止）...", INK),
                ("[陀螺仪] 零位标定完成：零点 = -78.37°　零偏 = +0.000°/s", OK_GREEN),
                ("就绪 —— 请点【进入摄像头配置】", OK_GREEN),
            ]
        target = Path(args.dump)
        target.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(target), render(state, Painter()))
        print("已导出第一幕预览：%s" % target)
        return 0

    # 只跑某一幕（调试）：不建窗口，直接转发
    if args.only:
        index = args.only - 2
        if not 0 <= index < len(STAGES):
            print("--only 只能是 2 或 3（第 1 幕就是本程序自己）")
            return 2
        script, label = STAGES[index]
        print("只跑第 %d 幕：%s" % (args.only, label))
        return run_stage(TOOLS / script, stage_extra)

    if not ensure_display():
        return 1

    state = new_state(args)
    painter = Painter()
    win = "avoid_main"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    if not args.windowed:
        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(win, on_touch, state)

    print("=" * 70)
    print("避障赛主程序 —— 幕1 初始化（串口 %s%s）"
          % (state["port"] or "未找到", "，dry-run" if state["dry_run"] else ""))
    print("  点屏幕中央【开始程序】→ 初始化 → 【零位标定】→ 摄像头确认 → 避障设置")
    print("=" * 70, flush=True)

    try:
        while not state["quit"]:
            if state["dirty"]:
                # ★先清标记、再重绘（2026-11-19 修 UI 刷新竞态）。
                #   原顺序是"先 imshow 再清 dirty"，而 imshow 是几十毫秒的慢操作；
                #   这期间后台线程（run_init / run_calibrate）通过 log_line 设了
                #   dirty=True，紧接的 dirty=False 会把它**覆盖掉** → 那次刷新丢失。
                #   症状：日志已打印到"就绪"，屏幕却停在"底盘参数已下发"。
                state["dirty"] = False
                cv2.imshow(win, render(state, painter))
            cv2.waitKey(30)
            if state["phase"] == "calibrated":
                break
    except KeyboardInterrupt:
        print("\nCtrl-C：退出主程序")
        return 130

    cv2.destroyAllWindows()
    cv2.waitKey(1)

    if state["phase"] != "calibrated":
        print("初始化/零位标定没完成，主程序停在第一幕。")
        return 1
    car = state["car"]
    if car is not None:
        with contextlib.suppress(Exception):  # 关串口失败不值得让主程序崩
            car.close()
    # ★陀螺仪也必须在这里关掉：跑图是**子进程**，它要自己打开 /dev/ttyS1 ——
    #   同一路串口被父进程占着的话，子进程会打不开（一路串口不能被两个打开者共享）。
    gyro_obj = state.get("gyro")
    if gyro_obj is not None:
        with contextlib.suppress(Exception):
            gyro_obj.close()
        state["gyro"] = None

    try:
        # ---- 第二幕、第三幕 ----
        for script, label in STAGES:
            print("\n===== %s =====" % label)
            code = run_stage(TOOLS / script, stage_extra)
            if code != 0:
                print("（%s 退出码 %d）" % (label, code))

        # ---- 第四步：跑图（读第三幕存的路线；只跑底盘，不做任务动作组）----
        route_file = HERE / "avoid_setup.json"
        if not route_file.exists():
            print("\n没有 %s —— 第三幕没有规划路线，跳过跑图。" % route_file.name)
            return 0
        print("\n===== 一键跑图（只跑底盘）=====")
        run_stage(TOOLS / "avoid_run_ui.py", [*stage_extra, "--file", str(route_file)])
    except KeyboardInterrupt:
        # Ctrl-C 会打到子进程（subprocess.run 等它退出后抛这里），别让它吐一屏 traceback
        print("\nCtrl-C：主程序退出", flush=True)
        return 130

    print("\n全部走完。路线配置 avoid_setup.json、摄像头映射 camera_map.json。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
