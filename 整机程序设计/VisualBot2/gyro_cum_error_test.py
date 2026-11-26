#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gyro_cum_error_test.py —— 陀螺仪累计误差测试（转 N 圈，每圈停 0.5s）
================================================================================
目标：让车原地连续自旋 20 圈（20×360°），每圈之间停 0.5s，用陀螺仪读回每圈
      实际转过的角度，统计**累计误差**。

部署位置（按你的要求）：板子上 `/root/VisualBot3/gyro_cum_error_test.py`

前提
----
1. **陀螺仪必须接在板子的 USB 串口上**（USB-TTL 模块 → /dev/ttyUSB* / /dev/ttyACM*）。
   接在 STM32 的 PD5/PD6 是不行的：现役固件 `26091601TEST` 里 USART2 只做串口屏输出
   （`u2_printf`），**没有 0x55 帧解析**，读不到 yaw。
2. 下位机串口用 `/dev/stm32`（udev 固定名）或 `/dev/ttyUSB0`。
3. ⚠️ 开始前把车**架空或清空周围 1 m**：20 圈原地自旋，别让线束/机械臂扫到东西。

用法
----
    # ① 只验证陀螺仪接线/波特率（不动车）：连读 5 秒打印 yaw
    python3 -u gyro_cum_error_test.py --gyro-only --seconds 5

    # ② 真跑：20 圈，每圈 4×90°（因为 0x03 是 int8，单条最大 ±127°），圈间停 0.5s
    python3 -u gyro_cum_error_test.py --turns 20 --pause 0.5 --dir cw

    # ③ 不连车、只跑 gyro（确认脚本逻辑）
    python3 -u gyro_cum_error_test.py --dry-run --turns 2

    # ④ 结果存 CSV
    python3 -u gyro_cum_error_test.py --turns 20 --csv /root/VisualBot3/gyro_cum.csv

参数
----
    --gyro-port auto         自动探测（排除 /dev/stm32、/dev/ttyUSB0 若是下位机）
    --gyro-baud auto         9600 / 115200 都试（HWT101CT 出厂 9600）
    --yaw-offset 6           yaw 在 11 字节帧里的偏移（HWT101/JY901 通用是 6）
    --port /dev/stm32        下位机串口
    --turns 20               圈数
    --deg-per-cmd 90         每条旋转命令的度数（int8 ≤127）
    --pause 0.5              每圈之间的停顿（秒）
    --dir cw|ccw             旋转方向（固件：cw=-、ccw=+）
    --settle 0.3             每圈转完、读角度前的稳定等待
    --yes                    跳过"确认开始"的交互

输出
----
    每圈一行：圈号 / 期望 360° / 实测 360+ε / 该圈误差 ε / 累计误差 Σε
    末尾：总期望 7200°、总实测、累计误差、每圈平均误差、最大单圈误差
"""
from __future__ import annotations

import argparse
import glob
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
# 与工程保持一致：本目录优先（避免 import 到 /root/VisualBot 里的旧版）
for _p in ("/root/VisualBot", "/root/VisualBot3", "/root/VisualBot2", HERE):
    if not _p or not os.path.isdir(_p):
        continue
    while _p in sys.path:
        sys.path.remove(_p)
    sys.path.insert(0, _p)

FRAME_LEN = 11          # 0x55 TYPE d0..d7 SUM
TYPE_ANGLE = 0x53       # 角度帧
TYPE_GYRO = 0x52        # 角速度帧（这里只用来判断"设备在说话"）


# ============================================================ 陀螺仪串口
class Gyro:
    """WitMotion 0x55 帧读取：只取 0x53（角度帧）里的 yaw。"""

    def __init__(self, port: str, baud: int, yaw_offset: int = 6, verbose=True):
        import serial  # 延迟导入，报错更清楚
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.ser.reset_input_buffer()
        self.yaw_offset = int(yaw_offset)
        self.port = port
        self.baud = baud
        self.buf = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0
        self.last_yaw = 0.0
        self.last_ts = 0.0
        if verbose:
            print("[gyro] 已打开 %s @ %d，yaw 偏移=%d" % (port, baud, self.yaw_offset))

    # ---- 底层：喂字节，凑齐 11 字节有效帧就返回 (type, data8) ----
    def _feed(self, byte: int):
        self.buf.append(byte)
        while True:
            # 找帧头
            if not self.buf:
                return None
            if self.buf[0] != 0x55:
                del self.buf[0]
                continue
            if len(self.buf) < FRAME_LEN:
                return None
            frame = bytes(self.buf[:FRAME_LEN])
            del self.buf[:FRAME_LEN]
            if (sum(frame[:10]) & 0xFF) != frame[10]:
                self.frames_bad += 1
                continue
            self.frames_ok += 1
            return frame[1], frame[2:10]

    @staticmethod
    def _yaw_from(data8: bytes, offset: int) -> float:
        lo = data8[offset - 2]
        hi = data8[offset - 1]
        raw = (hi << 8) | lo
        if raw >= 0x8000:
            raw -= 0x10000
        return raw / 32768.0 * 180.0

    def read_yaw(self, timeout=1.0, need_fresh=True):
        """读一个 yaw（度）。返回 (yaw, 是否成功)。

        need_fresh=True 时先抽干旧数据，保证拿到的是"当前"角度（10Hz 流式设备，
        不抽干会读到 100ms 前的帧）。"""
        if need_fresh:
            try:
                self.ser.reset_input_buffer()
            except Exception:
                pass
        deadline = time.time() + timeout
        while time.time() < deadline:
            chunk = self.ser.read(1)
            if not chunk:
                continue
            got = self._feed(chunk[0])
            if got is None:
                continue
            ftype, data8 = got
            if ftype == TYPE_ANGLE:
                yaw = self._yaw_from(data8, self.yaw_offset)
                self.last_yaw = yaw
                self.last_ts = time.time()
                return yaw, True
        return self.last_yaw, False

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def _probe_gyro(port: str, baud: int, yaw_offset: int, seconds=1.0):
    """试打开并等一帧 0x53；成功返回 Gyro 对象，失败返回 None。"""
    try:
        g = Gyro(port, baud, yaw_offset, verbose=False)
    except Exception:
        return None
    yaw, ok = g.read_yaw(timeout=seconds)
    if ok:
        return g
    g.close()
    return None


def autodetect_gyro(baud_pref: str, yaw_offset: int, stm32_port: str):
    """在 /dev/ttyUSB*、/dev/ttyACM* 里找那个在说 0x55 的设备。"""
    skip = set()
    try:
        skip.add(os.path.realpath(stm32_port))
    except Exception:
        pass
    cands = []
    for pat in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        for p in sorted(glob.glob(pat)):
            rp = os.path.realpath(p)
            if rp in skip or p in skip:
                continue
            cands.append(p)
    if not cands:
        print("!! 没找到任何候选串口（/dev/ttyUSB* /dev/ttyACM* 都为空）")
        return None
    bauds = [9600, 115200] if baud_pref == "auto" else [int(baud_pref)]
    print("[gyro] 候选口：%s；波特率：%s" % (cands, bauds))
    for p in cands:
        for b in bauds:
            g = _probe_gyro(p, b, yaw_offset)
            if g is not None:
                print("[gyro] ✅ 命中 %s @ %d（yaw=%.2f°）" % (p, b, g.last_yaw))
                return g
            print("[gyro]    %s @ %d 无有效帧" % (p, b))
    print("!! 所有候选口都没收到合法 0x55 帧。检查：TX/RX 是否交叉、是否共地、模块是否上电（5V）")
    return None


# ============================================================ 角度工具
def wrap180(d: float) -> float:
    """把角度差折到 (-180, 180]。"""
    d = (d + 180.0) % 360.0 - 180.0
    return d


def confirm(question: str, auto_yes: bool) -> bool:
    if auto_yes:
        return True
    try:
        ans = input(question + "  [回车=继续 / 输入 n 取消] ").strip().lower()
    except EOFError:
        return True
    return ans not in ("n", "no", "q")


# ============================================================ 主流程
def main() -> int:
    ap = argparse.ArgumentParser(
        description="陀螺仪累计误差测试：转 N 圈、每圈停 0.5s、读回每圈实际角度")
    ap.add_argument("--gyro-port", default="auto", help="陀螺仪串口（auto=自动探测）")
    ap.add_argument("--gyro-baud", default="auto", help="auto / 9600 / 115200")
    ap.add_argument("--yaw-offset", type=int, default=6, help="yaw 在帧内的偏移（默认 6）")
    ap.add_argument("--gyro-only", action="store_true", help="只读陀螺仪，不动车")
    ap.add_argument("--seconds", type=float, default=5.0, help="--gyro-only 时读多少秒")
    ap.add_argument("--port", default="/dev/stm32", help="下位机串口")
    ap.add_argument("--turns", type=int, default=20, help="转几圈（默认 20）")
    ap.add_argument("--deg-per-cmd", type=int, default=90, help="每条旋转命令的度数（≤127）")
    ap.add_argument("--pause", type=float, default=0.5, help="每圈之间停顿（秒，默认 0.5）")
    ap.add_argument("--settle", type=float, default=0.3, help="每圈转完到读角度前的稳定等待")
    ap.add_argument("--dir", choices=("cw", "ccw"), default="cw", help="旋转方向")
    ap.add_argument("--dry-run", action="store_true", help="不连车，只跑陀螺仪")
    ap.add_argument("--csv", default="", help="把逐圈结果存 CSV")
    ap.add_argument("--yes", action="store_true", help="跳过确认")
    args = ap.parse_args()

    if not 1 <= args.deg_per_cmd <= 127:
        print("!! --deg-per-cmd 必须在 1..127（协议是 int8）")
        return 2

    # ---------- 1) 陀螺仪 ----------
    if args.gyro_port == "auto":
        gyro = autodetect_gyro(args.gyro_baud, args.yaw_offset, args.port)
    else:
        bauds = [9600, 115200] if args.gyro_baud == "auto" else [int(args.gyro_baud)]
        gyro = None
        for b in bauds:
            gyro = _probe_gyro(args.gyro_port, b, args.yaw_offset)
            if gyro:
                print("[gyro] ✅ %s @ %d" % (args.gyro_port, b))
                break
    if gyro is None:
        print("!! 陀螺仪没连上，退出。先用 --gyro-only 单独排查接线。")
        return 1

    # ---------- 2) 只读模式 ----------
    if args.gyro_only:
        print("\n[gyro-only] 连续读 %.1fs（车不动）—— 看数值是否稳定、转动时是否跟着变\n" % args.seconds)
        t0 = time.time()
        last = None
        try:
            while time.time() - t0 < args.seconds:
                yaw, ok = gyro.read_yaw(timeout=0.6)
                if ok:
                    mark = ""
                    if last is not None:
                        mark = "  Δ=%+.2f°" % wrap180(yaw - last)
                    last = yaw
                    print("  t=%5.2fs  yaw=%8.2f°%s  (ok=%d/bad=%d)"
                          % (time.time() - t0, yaw, mark, gyro.frames_ok, gyro.frames_bad))
                time.sleep(0.2)
        except KeyboardInterrupt:
            print("\n中断")
        gyro.close()
        return 0

    # ---------- 3) 连下位机 ----------
    lower = None
    if not args.dry_run:
        try:
            import lower_api as LA
        except Exception as e:
            print("!! 导入 lower_api 失败（需要在 VisualBot3 目录里跑，且装了 pyserial）：%r" % e)
            gyro.close()
            return 1
        try:
            lower = LA.SerialLower(args.port)
        except Exception as e:
            print("!! 下位机串口 %s 打不开：%r" % (args.port, e))
            gyro.close()
            return 1

    cmds_per_turn = max(1, int(round(360.0 / args.deg_per_cmd)))
    print("\n" + "=" * 78)
    print("陀螺仪累计误差测试")
    print("  陀螺仪 : %s @ %d   (yaw 偏移 %d)" % (gyro.port, gyro.baud, args.yaw_offset))
    print("  下位机 : %s" % ("(dry-run 不连)" if args.dry_run else args.port))
    print("  计划   : %d 圈 × (%d 条 × %d°) = 期望 %.0f°，圈间停 %.2fs，方向 %s"
          % (args.turns, cmds_per_turn, args.deg_per_cmd,
             args.turns * 360.0, args.pause, args.dir))
    print("  预计   : 每圈约 %.1fs（4×90° 时）→ 总计约 %.0fs"
          % (cmds_per_turn * 1.5 + args.pause + args.settle,
             args.turns * (cmds_per_turn * 1.5 + args.pause + args.settle)))
    print("=" * 78 + "\n")

    yaw0, ok0 = gyro.read_yaw(timeout=1.5)
    if not ok0:
        print("!! 读初始 yaw 失败")
        gyro.close()
        return 1
    print("[基线] 起始 yaw = %.2f°\n" % yaw0)

    if not confirm("确认车已架空/清空周围 1m，开始转 %d 圈？" % args.turns, args.yes):
        print("已取消")
        gyro.close()
        return 0

    rows = []
    prev = yaw0
    cum_err = 0.0
    t_start = time.time()
    try:
        for turn in range(1, args.turns + 1):
            # --- 转一圈 ---
            for k in range(cmds_per_turn):
                if lower is not None:
                    ok = lower.spin(args.dir, args.deg_per_cmd)
                    if not ok:
                        print("   !! 第 %d 圈第 %d 条命令无 ACK（继续）" % (turn, k + 1))
                else:
                    time.sleep(1.5)      # dry-run：假装转了
            # --- 按要求停 0.5s ---
            time.sleep(args.pause)
            time.sleep(args.settle)      # 再等画面/机械稳定（默认 0.3s）
            # --- 读角度 ---
            cur, ok = gyro.read_yaw(timeout=1.2)
            if not ok:
                print("   !! 第 %d 圈读 yaw 失败，用上一帧 %.2f° 顶替" % (turn, cur))
            # 每圈期望 360°：用"最接近 360 的那个等价角"算误差
            err = wrap180(cur - prev)      # 落在 (-180,180]
            measured = 360.0 + err         # 实测该圈 = 360 + ε
            cum_err += err
            prev = cur
            rows.append((turn, 360.0, measured, err, cum_err, cur))
            print("  圈 %2d/%d  期望 360.00°  实测 %8.2f°  本圈 ε=%+7.2f°  累计 Σε=%+8.2f°  (yaw=%7.2f°)"
                  % (turn, args.turns, measured, err, cum_err, cur))
    except KeyboardInterrupt:
        print("\n!! 收到 Ctrl-C，提前结束（已跑 %d 圈）" % len(rows))
    finally:
        gyro.close()
        try:
            if lower is not None:
                lower.close()
        except Exception:
            pass

    # ---------- 4) 汇总 ----------
    if not rows:
        print("没有数据")
        return 1
    dt = time.time() - t_start
    exp_total = 360.0 * len(rows)
    meas_total = exp_total + cum_err
    errs = [r[3] for r in rows]
    print("\n" + "=" * 78)
    print("汇总（%d 圈，用时 %.1fs）" % (len(rows), dt))
    print("  期望总角度 : %8.2f°" % exp_total)
    print("  实测总角度 : %8.2f°" % meas_total)
    print("  累计误差   : %+8.2f°   （每圈平均 %+.3f°）" % (cum_err, cum_err / len(rows)))
    print("  单圈误差   : 最大 %+.2f° / 最小 %+.2f°" % (max(errs), min(errs)))
    print("  帧统计     : ok=%d  bad=%d" % (gyro.frames_ok, gyro.frames_bad))
    print("=" * 78)
    print("判读参考：HWT101CT 静态 0.05°。20 圈累计 <±3° 属正常；")
    print("          每圈都同号偏大 → 固件 STEPS_PER_DEGREE 偏；")
    print("          单圈忽大忽小 → 打滑/丢步（降速或加加速段）。")

    if args.csv:
        try:
            with open(args.csv, "w", encoding="utf-8") as f:
                f.write("turn,expect_deg,measured_deg,turn_error_deg,cum_error_deg,yaw_deg\n")
                for r in rows:
                    f.write("%d,%.2f,%.2f,%.3f,%.3f,%.2f\n" % r)
            print("CSV 已保存：%s" % args.csv)
        except Exception as e:
            print("!! CSV 写入失败：%r" % e)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
