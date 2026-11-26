#!/usr/bin/env python3
"""avoid_run_ui.py —— 避障跑图界面（全屏触摸：进度 + 急停）

跑什么：读 `avoid_setup.json`（或命令行直接给路线），用 `avoid_runner` 生成动作序列，
        然后**只跑底盘**（不执行任何任务动作组）—— 就是"把图跑一跑看路线"。

安全设计：打开界面先**倒计时 3 秒**才发第一条动作（期间点【急停】取消），
         跑图过程中【急停】随时生效（`AvoidRunner.abort`）。

用法::

    cd /root/VisualBot3
    python3 tools/avoid_run_ui.py                    # 跑 avoid_setup.json 里规划好的路线
    python3 tools/avoid_run_ui.py --legs 2           # 只跑前 2 段（先验证方向/里程）
    python3 tools/avoid_run_ui.py --dry-run          # 不连车，空跑一遍界面流程
    python3 tools/avoid_run_ui.py --route 2,5,2,1    # 直接给节点序列
    python3 tools/avoid_run_ui.py --dump /tmp/x.png  # 只导一张界面预览
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent if (HERE.parent / "avoid_main.py").exists() else HERE
for _p in (str(ROOT), str(HERE)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from avoid_setup_ui import Painter, ensure_display  # noqa: E402

from avoid_runner import (  # noqa: E402
    QR_FALLBACK,  # ★兜底码只在这里定义一处（avoid_runner），别在本文件另写一份
    QR_TIMEOUT_S,
    AvoidRunner,
    build_plan,
    find_serial,
)

WIDTH, HEIGHT = 1024, 600
BAR_H = 44
PANEL = (247, 247, 247)
INK = (0, 0, 0)
GREY = (236, 236, 236)
DIM = (140, 140, 140)
OK_GREEN = (32, 150, 70)
BAR_BG = (222, 222, 222)
BAR_FG = (0, 170, 160)
WARN = (208, 16, 16)
STOP_BTN = (208, 32, 32)
BTN_BG = (70, 70, 70)
QR_EDGE = (40, 40, 40)

# ---- 布局（2026-09-29 需求方定稿）：上侧=进度条+日志（小字两列），中部=当前动作，
#      底部=**通栏居中大字**显示二维码内容（国赛的码是 XXX+XXX+XXX+XXX 这种长串）
BAR = (40.0, 58.0, WIDTH - 40, 90.0)          # 进度条（顶部通栏）
BAR_TEXT_Y = 112
LOG_Y = 142                                   # 日志（两列、缩小字号）
LOG_STEP = 24
LOG_FONT = 16
LOG_ROWS = 9                                  # 每列行数（两列共 18 行）
LOG_COL_X = (40, 522)
ACTION_Y = 402                                # 中部：第几条 + 当前动作
QR_BOX = (52.0, 434.0, WIDTH - 52, 572.0)     # ★底部二维码框（通栏居中）
QR_MAX_FONT, QR_MIN_FONT = 100, 24            # 二维码大字号上下限（按长度自适应）

COUNTDOWN = 3.0          # 打开后几秒开始动

#: 陀螺仪串口：RDK X5 40PIN 的 **UART1**（与车的 /dev/stm32 是两路，别混）
#: 跑图默认启用转向闭环；打不开/读不到会自动退回纯标定自旋（见 main）。
GYRO_PORT = "/dev/ttyS1"
BTN_STOP = (WIDTH - 8 - 130, 6, WIDTH - 8, 6 + 32)   # 右上角【急停】
BTN_QUIT = (WIDTH - 8 - 130 - 8 - 96, 6, WIDTH - 8 - 130 - 8, 6 + 32)  # 【关闭】

# ---- 扫码：★参数与做法都在 avoid_runner 里（单一来源），这里只负责显示 ----
#   QR_FALLBACK / QR_TIMEOUT_S / QR_CONSISTENT_N 都从 avoid_runner 导入
QR_CAM = "side"              # 默认用侧装相机（与 avoid_runner.QR_CAM 一致）
QR_MAX_FONT, QR_MIN_FONT = 100, 24            # 二维码大字号上下限（按长度自适应）


def find_json(name: str) -> Path:
    """在工程根/工程的工具目录下找一个 json。"""
    for base in (ROOT, HERE):
        path = base / name
        if path.exists():
            return path
    return ROOT / name


def new_state(args: argparse.Namespace, nodes: list[int], zone: int) -> dict[str, Any]:
    """界面状态。"""
    plan = build_plan(nodes, zone)
    return {
        "plan": plan,
        "total": len(plan.actions),
        "index": 0,
        "current": "",
        "logs": [],
        "qr_text": "",            # 底部大字显示的二维码内容（扫到就有，超时后是兜底码）
        "qr_state": "wait",       # wait=还没到二维码板 / ok=扫到 / timeout=超时用兜底
        "qr_seen": 0,             # 采纳时"连续一致"的帧数
        "qr_cam": args.qr_cam,            # 扫码用哪颗相机（传给 runner）
        "qr_timeout": args.qr_timeout,    # 扫码超时秒数
        "qr_code": args.qr_code,          # 兜底码
        "gyro": None,                     # 陀螺仪（跑图前 arm 成功后填入，传给 runner）
        "countdown": COUNTDOWN,
        "started": 0.0,
        "elapsed": 0.0,
        "running": False,
        "finished": False,
        "aborted": False,
        "error": "",
        "done_at": 0.0,
        "runner": None,
        "port": args.port or find_serial(),
        "dry_run": bool(args.dry_run),
        "action": "",
        "dirty": True,
    }


def on_progress(state: dict[str, Any], index: int, total: int, action: Any) -> None:
    """跑图线程回调：更新进度（只改几个字段，UI 线程照着画）。"""
    state["index"] = index
    state["total"] = total
    state["current"] = action.text()
    state["logs"].append("%d. %s" % (index, action.text()))
    state["dirty"] = True


def worker(state: dict[str, Any]) -> None:
    """后台线程：真正驱动底盘。

    ★扫码不再由界面常驻线程做 —— 它是**跑图流程里的一个动作**（到二维码板那一站，
      runner 自己 base 左旋 90° → 读码 → 回正），扫到的结果通过 on_qr 回调刷到界面上。
    """
    def on_qr(code: str, ok: bool) -> None:
        state["qr_text"] = code
        state["qr_state"] = "ok" if ok else "timeout"
        state["dirty"] = True

    # ★日志必须留着（打到终端）——2026-09-29 因为把它吞掉，实车中止时终端一片空白、
    #   只能靠猜；现在每条动作、每次下位机回执都会打出来，出问题直接看终端。
    runner = AvoidRunner(port=state["port"], dry_run=state["dry_run"],
                         log=lambda message: print(message, flush=True),
                         qr_cam=state["qr_cam"], qr_timeout=state["qr_timeout"],
                         qr_fallback=state["qr_code"], on_qr=on_qr,
                         gyro=state.get("gyro"))       # ★转向闭环（None 则退回纯标定）
    state["runner"] = runner
    state["started"] = time.time()
    try:
        ok = runner.run(state["plan"],
                        on_progress=lambda i, t, a: on_progress(state, i, t, a))
        state["aborted"] = not ok
    except Exception as error:  # 跑图线程不能把界面带崩
        state["error"] = str(error)
        state["logs"].append("!! 出错：%s" % error)
        print("!! 跑图中止：%s" % error, flush=True)
        state["aborted"] = True
    state["running"] = False
    state["finished"] = True
    state["done_at"] = time.time()
    state["dirty"] = True


def start_worker(state: dict[str, Any]) -> None:
    """开始跑图（起线程）。"""
    if state["running"] or not state["plan"].actions:
        return
    state["running"] = True
    state["finished"] = False
    state["aborted"] = False
    state["dirty"] = True
    threading.Thread(target=worker, args=(state,), daemon=True).start()


def stop_run(state: dict[str, Any]) -> None:
    """急停：让 runner 停止发后续动作（当前这条会走完）。"""
    if state["runner"] is not None:
        state["runner"].abort = True
    state["logs"].append("!! 收到急停，不再发后续动作")
    state["dirty"] = True


def qr_font_size(text: str) -> int:
    """按字符串长度挑字号。

    国赛的码是 `XXX+XXX+XXX+XXX`（15 字符），要够大气；但也不能溢出通栏框
    （框内可用宽度约 880px，数字与 '+' 的平均字宽 ≈ 0.58 × 字号）。
    """
    length = max(1, len(text))
    fit = int(880 / (0.58 * length))
    return max(QR_MIN_FONT, min(QR_MAX_FONT, fit))


def render(state: dict[str, Any], painter: Painter) -> np.ndarray:
    """画跑图界面。

    布局（2026-09-29 需求方定稿）：**上侧**进度条 + 动作日志（两列小字）；
    **中部**一行"第几条 + 当前动作"；**底部通栏居中大字**显示二维码内容。
    """
    painter.reset()
    draw = painter.draw
    draw.rectangle([0, BAR_H, WIDTH, HEIGHT], fill=PANEL)

    total = max(1, state["total"])
    done = state["index"]

    # ---- 上侧：进度条 + 时间
    bx0, by0, bx1, by1 = BAR
    draw.rectangle([bx0, by0, bx1, by1], fill=BAR_BG)
    width = (bx1 - bx0) * min(1.0, done / total)
    if width > 1:
        draw.rectangle([bx0, by0, bx0 + width, by1], fill=BAR_FG)
    estimate = state["plan"].total_seconds()
    if state["running"] and done:
        spent = time.time() - state["started"]
        info = "%.0f%%　已用 %.0fs／剩余约 %.0fs（总估 %.0fs）" % (
            done / total * 100, spent, max(0.0, estimate - spent), estimate)
    else:
        info = "%.0f%%　预计总时长 %.0fs（%.1f 分钟）" % (
            done / total * 100, estimate, estimate / 60.0)
    painter.text((WIDTH / 2, BAR_TEXT_Y), info, 18, INK)

    # ---- 上侧：动作日志（两列，先填左列再填右列）
    for index, line in enumerate(state["logs"][-(LOG_ROWS * 2):]):
        painter.text_left((LOG_COL_X[index // LOG_ROWS], LOG_Y + (index % LOG_ROWS) * LOG_STEP),
                          line, LOG_FONT, INK)

    # ---- 中部：第几条 + 当前动作
    if state["finished"]:
        painter.text((WIDTH / 2, ACTION_Y),
                     "已中止 —— 点【关闭】退出" if state["aborted"] else "跑图完成", 28,
                     WARN if state["aborted"] else OK_GREEN)
    else:
        painter.text((WIDTH / 2, ACTION_Y),
                     "第 %d / %d 条　%s" % (done, total, state["current"] or "（准备中）"), 30,
                     OK_GREEN if state["running"] else INK)
    if not state["running"] and not state["finished"] and state["countdown"] > 0:
        painter.text((WIDTH / 2, 370), "%.0f 秒后开始（点右上角【急停】可取消）"
                     % state["countdown"], 24, WARN)

    # ---- 底部通栏：二维码内容（★2026-11-19 改：黑底白字 + 加粗 + 大字号，拉满对比度）
    qx0, qy0, qx1, qy1 = QR_BOX
    draw.rectangle([qx0, qy0, qx1, qy1], fill=(0, 0, 0), outline=QR_EDGE, width=3)
    painter.text_left((qx0 + 18, qy0 + 22), "二维码内容", 18, (210, 210, 210))
    tag, tag_color = {
        "wait": ("", DIM), "ok": ("已扫到", (60, 230, 120)),
        "timeout": ("超时 → 用兜底码", (255, 90, 90)),
        "off": ("相机没开 → 用兜底码", (255, 90, 90)),
    }.get(str(state["qr_state"]), ("", DIM))
    if tag:
        painter.text_left((qx1 - 190, qy0 + 22), tag, 17, tag_color)
    text = state["qr_text"]
    if text:
        size = qr_font_size(text)
        cx, cy = (qx0 + qx1) / 2, (qy0 + qy1) / 2 + 16
        # ★加粗：同一位置按 4 个方向各偏 1px 重描一遍（伪粗体，不依赖单独字体文件）
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            painter.text((cx + dx, cy + dy), text, size, (255, 255, 255))
        painter.text((cx, cy), text, size, (255, 255, 255))
    else:
        painter.text(((qx0 + qx1) / 2, (qy0 + qy1) / 2 + 16), "扫描中 …", 32, (210, 210, 210))

    # ---- 顶部状态栏 + 按钮
    draw.rectangle([0, 0, WIDTH, BAR_H], fill=GREY)
    draw.line([(0, BAR_H), (WIDTH, BAR_H)], fill=INK, width=1)
    painter.text_left((14, BAR_H / 2 + 1), "避障跑图（只跑底盘，不做任务动作组）", 20, INK)
    painter.text_left((470, BAR_H / 2 + 1),
                      "%s%s" % (state["port"] or "无串口",
                                "　[DRY-RUN]" if state["dry_run"] else ""), 16,
                      DIM if state["dry_run"] else INK)
    painter_text_on(painter, BTN_STOP, "急停", STOP_BTN)
    painter_text_on(painter, BTN_QUIT, "关闭", BTN_BG)

    if state.get("error"):
        painter.text_left((LOG_COL_X[0], 588), "错误：%s" % str(state["error"])[:64], 14, WARN)
    rgb = np.array(painter.image)
    return rgb[:, :, ::-1].copy()


def painter_text_on(painter: Painter, rect: tuple[float, float, float, float],
                    text: str, color: tuple[int, int, int]) -> None:
    """画一个按钮。"""
    painter.draw.rectangle(list(rect), fill=color)
    painter.text(((rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2 + 1), text, 18, (255, 255, 255))


def in_rect(rect: tuple[float, float, float, float], x: int, y: int) -> bool:
    """点是否落在矩形里。"""
    return rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]


def on_touch(event: int, x: int, y: int, flags: int, param: Any) -> None:
    """触摸回调：急停 / 关闭。"""
    state: dict[str, Any] = param if isinstance(param, dict) else {}
    if event != 1:
        return
    if in_rect(BTN_STOP, x, y):
        stop_run(state)
    elif in_rect(BTN_QUIT, x, y):
        stop_run(state)
        state["action"] = "quit"


def load_nodes(args: argparse.Namespace) -> tuple[list[int], int]:
    """取要跑的节点序列。

    ⚠️ 从 ``avoid_setup.json`` 读时是**拿障碍物+启停区重新规划一遍**（而不是直接用
    json 里那份 route_nodes）—— 因为"只跑前 N 段"必须重新分段求最短路，
    而 json 里存的是拼好的整条序列，看不出段边界。
    """
    if args.route:
        return [int(v) for v in args.route.replace(",", " ").split()], args.zone or 1

    if args.zone and args.obs:
        obstacles = {int(v) for v in args.obs.replace(",", " ").split()}
        zone = args.zone
    else:
        path = Path(args.file) if args.file else find_json("avoid_setup.json")
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            print("读不到路线配置：%s（先用 avoid_setup_ui.py 规划一次）" % path)
            return [], 0
        obstacles = {int(v) for v in (data.get("obstacles") or [])}
        zone = int(data.get("start_zone") or 0)

    if not zone:
        print("配置里没有启停区 —— 先规划一次")
        return [], 0
    from avoid_setup_ui import plan_route
    nodes, _edges, error = plan_route(obstacles, zone, args.legs)
    if error:
        print("规划失败：%s" % error)
        return [], 0
    return nodes, zone


def main() -> int:
    """入口。"""
    import cv2

    parser = argparse.ArgumentParser(description="避障跑图界面（进度 + 急停）")
    parser.add_argument("--file", default="", help="avoid_setup.json 路径")
    parser.add_argument("--route", default="", help="直接给节点序列，如 2,5,2,1")
    parser.add_argument("--zone", type=int, default=0, help="启停区 1/2（配 --obs）")
    parser.add_argument("--obs", default="", help="障碍物编号（配 --zone）")
    parser.add_argument("--legs", type=int, default=0, help="只跑前 N 段（0=全部）")
    parser.add_argument("--port", default="")
    parser.add_argument("--dry-run", action="store_true", help="不连车")
    parser.add_argument("--dump", default="", help="只导界面预览 PNG")
    parser.add_argument("--windowed", action="store_true", help="窗口化（默认全屏）")
    parser.add_argument("--qr-cam", default=QR_CAM, choices=("side", "vertical", "off"),
                        help="扫码用哪颗相机（取自 camera_map.json；off=不扫，直接显示兜底码）")
    parser.add_argument("--qr-timeout", type=float, default=QR_TIMEOUT_S,
                        help="扫码超时秒数，超了就用兜底码（默认 %.0fs）" % QR_TIMEOUT_S)
    parser.add_argument("--qr-code", default=QR_FALLBACK, help="兜底码（扫不到时打印它）")
    parser.add_argument("--no-gyro", action="store_true",
                        help="关掉陀螺仪转向闭环（默认开；陀螺仪打不开时本来也会自动退回）")
    parser.add_argument("--gyro-port", default=GYRO_PORT,
                        help="陀螺仪串口（默认 40PIN 的 UART1 = /dev/ttyS1）")
    args = parser.parse_args()

    nodes, zone = load_nodes(args)
    if not nodes:
        print("没有可跑的路线 —— 先用 avoid_setup_ui.py 规划，或用 --route/--zone --obs 指定")
        return 1

    state = new_state(args, nodes, zone)
    if not state["plan"].actions:
        print("动作序列为空，检查路线与启停区")
        return 1

    # ★陀螺仪（可选，默认启用；`--no-gyro` 关掉）：跑图前 **arm** 一下就够 ——
    #   `spin_relative()` 每轮自旋都会 `reset_accum()`，所以这里**不需要零点标定**，
    #   也不要求车在发车姿态（真正的零点标定在幕1 做，是给人确认"车摆正了"用的）。
    #   打不开/读不到就退回纯标定自旋 —— 绝不因为外设问题让整张图跑不起来。
    if not args.no_gyro:
        try:
            from gyro import Gyro

            # ★verbose=True：把闭环过程打进终端（"第 N 轮 / 实际转到 / 残差"）——
            #   这是判断"陀螺仪到底有没有生效、误差出在哪"的唯一依据；
            #   之前写 False 把日志吞了，现场只看到一个孤零零的补转数字，没法诊断。
            gyro = Gyro(args.gyro_port, verbose=True)
            if gyro.open() and gyro.arm():
                state["gyro"] = gyro
                print("[陀螺仪] %s 已就绪（相对角闭环模式）" % args.gyro_port, flush=True)
            else:
                gyro.close()
                print("[陀螺仪] %s 不可用 —— 本次跑图退回纯标定自旋"
                      % args.gyro_port, flush=True)
        except Exception as error:
            print("[陀螺仪] 初始化失败：%r —— 退回纯标定自旋" % error, flush=True)

    painter = Painter()
    if args.dump:
        state["current"] = "前进 85cm（直行一段）"
        state["index"] = 12
        state["qr_text"] = args.qr_code       # 预览就用兜底码（国赛格式的长串）
        state["qr_state"] = "ok"
        state["logs"] = ["%d. %s" % (i, a.text())
                         for i, a in enumerate(state["plan"].actions[:20], start=1)]
        state["countdown"] = 0.0
        target = Path(args.dump)
        target.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(target), render(state, painter))
        print("已导出跑图界面预览：%s" % target)
        return 0

    if not ensure_display():
        return 1

    win = "avoid_run"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    if not args.windowed:
        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(win, on_touch, state)

    print("=" * 70)
    print("避障跑图：%d 条动作，预计 %.0f 秒；%.0f 秒后开始（急停可取消）"
          % (state["total"], state["plan"].total_seconds(), COUNTDOWN))
    print("=" * 70, flush=True)

    last = time.time()
    try:
        while True:
            now = time.time()
            dt = now - last
            last = now
            if not state["running"] and not state["finished"] and state["countdown"] > 0:
                state["countdown"] -= dt
                state["dirty"] = True
                if state["countdown"] <= 0:
                    print("[跑图] 开始", flush=True)
                    start_worker(state)
            if state["dirty"]:
                cv2.imshow(win, render(state, painter))
                state["dirty"] = False
            cv2.waitKey(30)
            if state["action"] == "quit":
                break
            if state["finished"] and not state["running"]:
                if state["aborted"]:
                    pass          # 出错/急停 → **停住不自动退**，让人看清错误再点【关闭】
                elif now - float(state.get("done_at") or now) > 2.5:
                    break         # 正常跑完 → 2.5 秒后自动退出
    except KeyboardInterrupt:
        print("\nCtrl-C：急停退出", flush=True)
        stop_run(state)
    finally:
        stop_run(state)
        cv2.destroyAllWindows()
        cv2.waitKey(1)
    print("[跑图] 界面退出", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
