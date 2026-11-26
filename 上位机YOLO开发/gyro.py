#!/usr/bin/env python3
"""gyro.py —— HWT101CT 单轴陀螺仪驱动（**零位标定 + 相对角度 + 转向闭环**）

★为什么只做"相对角度"（需求方 2026-09-29 定的前提）：
  模块用**魔术贴**粘在车底板上，每次贴上去 Z 轴的朝向都可能不一样，每次上电的
  Yaw 起点也不同 ⇒ **绝对航向角没有意义**。我们只关心"从当前朝向转了多少度"。
  用法就两步::

      g = Gyro().open()
      g.calibrate()            # ① 发车前（车头摆正后）标一次零点
      ...
      d = g.relative()         # ② 之后随时读"相对零点转了多少度"

接线与协议（图见 `doc/rdk_x5_40pin.png`）：
  · 串口 **/dev/ttyS1 @9600**（RDK X5 40PIN 的 UART1，物理脚 8/10，IO 3.3V）
  · 角度包 `0x53`：**Yaw 在 byte[6:8]**（现场实测定案；官方文档那一页自相矛盾，
    回归测试见 `tests/test_gyro_parse.py`）
  · 角速度包 `0x52`：**wz 在 byte[6:8]**（单位 °/s，÷32768×2000）

⚠️ 本模块**只读不写**，不会去改模块寄存器；零位标定纯粹是软件记一个偏移，不动硬件。
"""

from __future__ import annotations

import threading
import time
from typing import Any

# ==============================================================================
# ★★ 参数区（现场只改这一段）
# ==============================================================================
PORT = "/dev/ttyS1"        # RDK X5 40PIN 的 UART1
BAUD = 9600
CALIB_SECONDS = 1.2        # 零位标定采样时长（这段时间车必须静止、车头已摆正）
CALIB_MIN_FRAMES = 6       # 至少采到几帧才算标定成功（太少说明没通信上）
YAW_TIMEOUT_S = 0.6        # 等一帧角度最多等多久
# ★★方向：陀螺仪角度增大 ↔ 车往哪边转？
#   维特模块按右手定则（Z 轴向上时逆时针为正），但**装到车底后 Z 轴可能朝下**，
#   符号就反了 —— 所以这里留一个开关，现场用 `tools/gyro_calib.py --check-sign` 一测便知。
#   +1 = 角度增大对应 car.spin(ccw=True)；-1 = 对应 car.spin(ccw=False)。
SPIN_SIGN = +1
SPIN_TOL_DEG = 0.3         # 闭环残差容差（度）。
                           # ★2026-09-29 由 1.0 收到 0.3：下位机新增 0x0E（0.1° 精度）
                           #   之后才可能做到 —— 老命令 0x03 是 int8 整度、`abs(int(deg))`
                           #   还会截断，0.6° 直接变 0（车不动），所以那时只能卡在 ±1°。
                           #   ⚠️ 这个文件（gyro.py）与板的固件版本要配套：固件没烧 0x0E
                           #   之前请把它改回 1.0，否则每轮都会试图补一个发不出去的小角度。
SPIN_MAX_ROUNDS = 3        # 最多补转几轮（防来回抖）
SPIN_SETTLE_S = 0.8        # 每轮转完等多久再读角度。
                           # ★2026-09-29 由 0.4 加到 0.8：跑图第 33 条出现过**单次 9.1°**
                           #   的偶发大残差（同一命令在 --check-sign 里只差 0.65°），
                           #   最可能就是"车还在惯性晃动就读角度"—— 先把这个变量排掉。
DEBUG = False              # True 时打印每一帧原始角度（排查用）

FRAME_HEAD = 0x55
TYPE_ANGLE = 0x53
TYPE_GYRO = 0x52


def _wrap180(deg: float) -> float:
    """把角度归一到 (-180, 180]。"""
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


class Gyro:
    """HWT101CT 角度读取 + 零位标定 + 转向闭环。

    线程安全（内部有锁）：可以在后台线程里持续 `poll()`，主线程随时 `relative()`。

    ★相对角度是**增量累积**出来的（而不是每次拿 `yaw - zero` 直接减）：
      因为绝对 Yaw 会在 ±180° 处跳变，直接减在"转过 180° 以上"时会得到错误结果。
      累积法把每一小步的增量 unwrap 到 (-180,180] 再累加，可以跟踪任意大的转角
      （按 10~50Hz 采样，单步永远不会超过 180°，所以不会漏）。
    """

    def __init__(self, port: str = PORT, baud: int = BAUD, verbose: bool = True) -> None:
        self.port = port
        self.baud = baud
        self.verbose = verbose
        self._ser: Any = None
        self._lock = threading.Lock()
        self._buf = bytearray()
        self._yaw: float | None = None          # 最近一次绝对 Yaw（度）
        self._rate = 0.0                        # 最近一次 Z 角速度（°/s）
        self._last_yaw: float | None = None     # 用于增量累积
        self._accum = 0.0                       # 相对标定点的累积角度（度）
        self._zero = 0.0                        # 标定得到的零点（绝对 Yaw）
        self._calibrated = False
        self._frames = 0
        self._last_stamp = 0.0
        self._bias = 0.0                        # Z 轴零偏（°/s），标定时顺便估
        self._poller: threading.Thread | None = None
        self._running = False
        #: 串口读写锁：后台轮询线程与主动 poll() 不能同时 read 同一个口
        self._io_lock = threading.Lock()

    # ------------------------------------------------------------------ 生命周期
    def log(self, message: str) -> None:
        """按需打印。"""
        if self.verbose:
            print("[陀螺仪 %s] %s" % (time.strftime("%H:%M:%S"), message), flush=True)

    def open(self) -> bool:
        """打开串口。"""
        try:
            import serial
        except ImportError:
            self.log("!! 缺 pyserial：pip3 install pyserial")
            return False
        try:
            self._ser = serial.Serial(self.port, self.baud, timeout=0.05)
        except Exception as error:
            self.log("!! 打不开 %s @%d：%r（接线见 doc/rdk_x5_40pin.png）"
                     % (self.port, self.baud, error))
            return False
        time.sleep(0.2)
        self._ser.reset_input_buffer()
        self.log("已打开 %s @%d" % (self.port, self.baud))
        # ★★打开就起后台轮询 —— 这一步是**必须的**，不是优化：
        #   `car.spin()` 是**阻塞**的（现场实测转 90° 要 3.3 秒），这期间如果没人读串口，
        #   数据全堆在驱动缓冲区里；等转完再读，角度变化就丢了。
        #   2026-09-29 现场踩过：转完只读到 1 帧，`原始累积变化 = +0.01°`（实际转了 90°）。
        self.start_polling()
        return True

    def close(self) -> None:
        """停止轮询并关闭串口。"""
        self._running = False
        if self._poller is not None:
            self._poller.join(timeout=1.0)
            self._poller = None
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    # ------------------------------------------------------------------ 读取
    def poll(self, timeout: float = YAW_TIMEOUT_S, stop_on_frame: bool = True) -> bool:
        """读一批数据、解帧、更新内部状态。

        `stop_on_frame=True`（默认）：拿到一帧就返回（省时间）。
        `stop_on_frame=False`：一直读到 `timeout` 用尽 —— **排空缓冲区**时用
          （比如某个阻塞动作刚结束、要把积压的数据全消化掉）。

        ⚠️ `open()` 已经会自动起后台轮询线程，所以主线程一般**不需要**调这个，
          直接读 `relative()` 就行。一次 `_parse()` 会把缓冲里所有完整帧都处理掉。
        """
        if self._ser is None:
            return False
        deadline = time.time() + timeout
        got = False
        while time.time() < deadline:
            with self._io_lock:                 # 后台线程与主动 poll 不能同时 read
                try:
                    data = self._ser.read(512)
                except Exception:
                    break
            if not data:
                continue
            with self._lock:
                self._buf.extend(data)
                got = self._parse() or got
            if got and stop_on_frame:
                break
        return got

    def _parse(self) -> bool:
        """从缓冲里切帧（调用者需持锁）。"""
        fresh = False
        while len(self._buf) >= 11:
            if self._buf[0] != FRAME_HEAD:
                self._buf.pop(0)
                continue
            frame = bytes(self._buf[:11])
            if (sum(frame[:10]) & 0xFF) != frame[10]:
                self._buf.pop(0)
                continue
            del self._buf[:11]
            kind = frame[1]
            if kind == TYPE_ANGLE:
                # ★Yaw 在 byte[6:8]（现场定案，见 tests/test_gyro_parse.py）
                yaw = int.from_bytes(frame[6:8], "little", signed=True) / 32768.0 * 180.0
                self._feed_yaw(yaw)
                fresh = True
            elif kind == TYPE_GYRO:
                self._rate = int.from_bytes(frame[6:8], "little", signed=True) / 32768.0 * 2000.0
                fresh = True
        if len(self._buf) > 4096:
            del self._buf[:-64]
        return fresh

    def _feed_yaw(self, yaw: float) -> None:
        """吃进一个新的绝对 Yaw：更新增量累积。"""
        if self._last_yaw is not None:
            step = _wrap180(yaw - self._last_yaw)       # 单步增量（unwrap）
            if self._frames >= CALIB_MIN_FRAMES:        # 标定完成前不累积
                self._accum += step
        self._last_yaw = yaw
        self._yaw = yaw
        self._frames += 1
        self._last_stamp = time.time()
        if DEBUG:
            print("    yaw=%.2f step_accum=%.2f" % (yaw, self._accum), flush=True)

    def start_polling(self) -> None:
        """开一个后台线程持续 poll（主程序里想随时读角度时用）。"""
        if self._poller is not None:
            return
        self._running = True

        def _loop() -> None:
            while self._running:
                self.poll(0.2)

        self._poller = threading.Thread(target=_loop, daemon=True)
        self._poller.start()
        self.log("后台轮询已启动")

    # ------------------------------------------------------------------ 零位标定
    def calibrate(self, seconds: float = CALIB_SECONDS, expect_still: bool = True) -> bool:
        """★把**当前朝向**记为零点（发车前调一次）。

        `seconds` 秒内采样求平均（顺带估 Z 轴零偏）。要求这段时间**车静止**，
        所以默认会先检查读数是否稳定（`expect_still=True`），不稳定就给出警告。
        """
        self.log("零位标定开始：%.1fs 内请**保持车静止、车头摆正**…" % seconds)
        with self._lock:
            self._accum = 0.0
            self._last_yaw = None
            self._frames = 0
            self._yaw = None
        samples: list[float] = []
        rates: list[float] = []
        deadline = time.time() + seconds
        while time.time() < deadline:
            time.sleep(0.05)                            # 数据由后台轮询线程持续喂进来
            with self._lock:
                if self._yaw is not None:
                    samples.append(self._yaw)
                    self._yaw = None                    # 每帧只取一次
                rates.append(self._rate)
        if len(samples) < CALIB_MIN_FRAMES:
            self.log("!! 标定失败：只采到 %d 帧（至少 %d）—— 检查接线/波特率"
                     % (len(samples), CALIB_MIN_FRAMES))
            return False
        zero = sum(samples) / len(samples)
        spread = max(samples) - min(samples)
        self._bias = (sum(rates) / len(rates)) if rates else 0.0
        with self._lock:
            self._zero = zero
            self._calibrated = True
            self._accum = 0.0
            self._last_yaw = samples[-1]
            self._frames = CALIB_MIN_FRAMES           # 允许开始累积
        self.log("零点 = %.2f°（%d 帧，极差 %.2f°）  零偏 = %+.3f°/s"
                 % (zero, len(samples), spread, self._bias))
        if expect_still and spread > 3.0:
            self.log("⚠️ 标定时读数极差 %.2f° 偏大 —— 车可能没停稳，建议重标" % spread)
        return True

    def reset_accum(self) -> None:
        """把"相对角度"清零（不动零点）。转向闭环前调它。"""
        with self._lock:
            self._accum = 0.0

    def arm(self) -> bool:
        """**跳过零点标定**，只把模块标记为"可用"（开始累积角度）。

        用途：跑图**子进程**里只想用 `spin_relative()` —— 它每轮转向都会 `reset_accum()`，
        **不需要绝对零点**，只要模块能读出角度就行。所以子进程不必再花 1.2 秒标定，
        也不要求车当时处在发车姿态。
        （幕1 的零点标定仍然要做 —— 那是给"人"确认车摆正用的，也顺便估零偏。）
        """
        if self._ser is None:
            return False
        self.poll(0.3, stop_on_frame=False)
        with self._lock:
            if self._last_yaw is None:
                self.log("!! arm 失败：读不到角度（接线/波特率？）")
                return False
            self._accum = 0.0
            self._frames = CALIB_MIN_FRAMES           # 允许开始累积
            self._calibrated = True
        self.log("已就绪（未做零点标定，只用相对角）")
        return True

    # ------------------------------------------------------------------ 读取接口
    @property
    def calibrated(self) -> bool:
        """标定过没有。"""
        return self._calibrated

    def raw_yaw(self) -> float | None:
        """绝对 Yaw（度）——**仅用于排查**，别拿它做判断（魔术贴安装导致它没意义）。"""
        with self._lock:
            return self._last_yaw

    def relative(self) -> float:
        """★相对零点的角度（度）：从标定姿态转了多少。正负含义由 `SPIN_SIGN` 统一。"""
        with self._lock:
            return self._accum * SPIN_SIGN

    def raw_accum(self) -> float:
        """**未经 `SPIN_SIGN` 换算**的累积角度 —— 专门用来现场测方向符号（见下）。"""
        with self._lock:
            return self._accum

    def rate(self) -> float:
        """Z 轴角速度（°/s），已按标定估的零偏扣掉。"""
        with self._lock:
            return self._rate - self._bias

    def wait_frame(self, timeout: float = YAW_TIMEOUT_S) -> bool:
        """等一帧新数据（自检用）。"""
        return self.poll(timeout)

    # ------------------------------------------------------------------ 转向闭环
    def spin_relative(self, car: Any, delta_deg: float, tol: float = SPIN_TOL_DEG,
                      max_rounds: int = SPIN_MAX_ROUNDS,
                      settle: float = SPIN_SETTLE_S) -> tuple[bool, float]:
        """★转到「相对当前位置 + `delta_deg`」的姿态（正 = `SPIN_SIGN` 那一侧）。

        做法（事后修正型闭环）：按车自己的标定值**粗转**一次 → 停稳后读陀螺仪 →
        用残差**补转**，最多 `max_rounds` 轮。

        ★为什么比"只信 STEPS_PER_DEGREE 标定"稳：电机会受电池电压、地面摩擦、
        载荷、轮子打滑影响，同一个脉冲数每次转出来的角度并不一样；陀螺仪是**直接
        量结果**，残差补一次就能压到 ±1°。
        """
        if not self._calibrated:
            self.log("!! 还没零位标定，拒绝闭环转向（先调 calibrate()）")
            return False, 0.0
        self.reset_accum()
        time.sleep(0.15)                 # 让后台轮询把累积清零后的数据吃进来
        remain = float(delta_deg)
        for round_index in range(1, max_rounds + 1):
            if abs(remain) < tol:
                break
            self.log("  第 %d/%d 轮：还需转 %+.2f°（容差 ±%.1f°）"
                     % (round_index, max_rounds, remain, tol))
            # ★不再 round：固件新增的 0x0E 支持 0.1°，小数能直接发出去。
            #   （老命令 0x03 才需要取整，否则 `abs(int(deg))` 会把 0.6° 截成 0。）
            car.spin(abs(remain), ccw=(remain * SPIN_SIGN > 0))
            time.sleep(settle)           # 等车停稳（后台轮询一直在读角度，不会丢数据）
            done = self.relative()
            remain = float(delta_deg) - done
            self.log("  实际转到 %+.2f°（残差 %+.2f°）" % (done, remain))
        ok = abs(remain) < tol
        self.log("%s 闭环转向结束：目标 %+.2f°，实际 %+.2f°，残差 %+.2f°"
                 % ("✓" if ok else "✗", delta_deg, delta_deg - remain, remain))
        return ok, remain


def main() -> int:
    """直接跑本文件时的自检：连着读 10 秒角度，方便快速确认模块能用。"""
    import argparse

    parser = argparse.ArgumentParser(description="陀螺仪自检（读相对角度）")
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--baud", type=int, default=BAUD)
    parser.add_argument("--seconds", type=float, default=10.0)
    args = parser.parse_args()

    gyro = Gyro(args.port, args.baud)
    if not gyro.open():
        return 1
    try:
        if not gyro.calibrate():
            return 1
        print("─" * 60)
        print("开始读相对角度（转一下模块看看）：")
        end = time.time() + args.seconds
        while time.time() < end:
            time.sleep(0.2)                  # 数据由后台轮询线程喂
            raw = gyro.raw_yaw()
            print("  相对 %+8.2f°   角速度 %+8.2f°/s   绝对Yaw %s"
                  % (gyro.relative(), gyro.rate(),
                     ("%.2f°" % raw) if raw is not None else "—"))
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        gyro.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
