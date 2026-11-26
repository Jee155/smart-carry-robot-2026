#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
imu.py —— 维特 HWT101 / HWT101CT 单轴陀螺仪读取模块（RDK 上跑）
===============================================================================
用途：把陀螺仪的串口字节流变成"当前航向角（度）"，供 spin_closed() 之类的
      闭环逻辑使用。

协议（11 字节定长帧，多字节小端）：
    角度帧   55 53 | b2 b3 | b4 b5 | YawL YawH | VL VH | SUM
    角速度帧 55 52 | b2 b3 | WyL WyH | WzL WzH | b8 b9 | SUM

    yaw(°) = int16((YawH<<8)|YawL) / 32768 × 180          范围 ±180
    Wz(°/s)= int16((WzH<<8)|WzL)  / 32768 × 2000
    SUM    = 低8位(前 10 个字节之和)

★本车实测参数（2026-11-16）
    端口 /dev/ttyS1   波特率 9600   输出约 25 Hz   坏帧 0
    静态精度 0.0055°（1 个原始计数）
    方向：逆时针 → yaw 增大（与 odom.h 的"逆时针为正"一致）

用法
----
    from imu import WitImu
    imu = WitImu('/dev/ttyS1', 9600)
    imu.poll()
    y = imu.yaw()          # None = 还没收到帧
    if y is not None:
        print("航向 %.2f°" % y)
    imu.close()

不需要 pyserial 也能导入（只有真正 open 时才要求）。
===============================================================================
"""
from __future__ import annotations

import math
import time

try:
    import serial
except ImportError:                                   # 允许 import 而不报错
    serial = None


HEAD = 0x55
T_ACC = 0x51
T_GYRO = 0x52
T_ANGLE = 0x53
FRAME_LEN = 11


def wrap180(a: float) -> float:
    """把角度归一到 [-180, 180)"""
    return (a + 180.0) % 360.0 - 180.0


def i16(lo: int, hi: int) -> int:
    """小端 int16"""
    v = (hi << 8) | lo
    return v - 65536 if v >= 32768 else v


class WitImu:
    """非阻塞读取；每次 poll() 把串口里已有的字节全部解析掉。"""

    def __init__(self, port="/dev/ttyS1", baud=9600, timeout=0.05):
        if serial is None:
            raise RuntimeError("缺少 pyserial：sudo apt install -y python3-serial")
        self.port = port
        self.baud = baud
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N",
                                 stopbits=1, timeout=timeout)
        self.buf = bytearray()
        self._yaw = None
        self._wz = None
        self._stamp = 0.0
        self.good = 0
        self.bad = 0
        self.t_open = time.time()
        # 丢掉上电残留的半帧
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    # ---------------- 核心：解析 ----------------
    def poll(self) -> int:
        """读串口并解析，返回本次解出的帧数"""
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        got = 0
        while True:
            i = self.buf.find(bytes([HEAD]))
            if i < 0:
                self.buf.clear()
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                break
            f = bytes(self.buf[:FRAME_LEN])
            if (sum(f[:10]) & 0xFF) != f[10]:
                self.bad += 1
                del self.buf[:1]              # 滑 1 字节重新同步
                continue
            t = f[1]
            if t == T_ANGLE:
                self._yaw = i16(f[6], f[7]) / 32768.0 * 180.0
                self._stamp = time.time()
                self.good += 1
                got += 1
            elif t == T_GYRO:
                self._wz = i16(f[6], f[7]) / 32768.0 * 2000.0
                got += 1
            del self.buf[:FRAME_LEN]
        return got

    # ---------------- 查询 ----------------
    def yaw(self):
        """最新航向（度）；还没收到帧返回 None"""
        return self._yaw

    def wz(self):
        return self._wz

    def age(self) -> float:
        """距上一帧角度的时间（秒）；从没收到返回 inf"""
        return (time.time() - self._stamp) if self._yaw is not None else float("inf")

    def alive(self, max_age=0.5) -> bool:
        return self.age() <= max_age

    def wait_yaw(self, timeout=1.0):
        """阻塞等到有新鲜的角度帧；超时返回 None"""
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.poll()
            y = self.yaw()
            if y is not None and self.age() < 0.3:
                return y
            time.sleep(0.005)
        return self.yaw()

    def reset_origin(self):
        """把当前航向记为"逻辑零点"（不改模块，只在调用者侧用）。
        spin_closed 里我们直接用绝对角差分，不需要它 —— 留着备用。"""
        self._origin = self.yaw() or 0.0

    def close(self):
        try:
            self.ser.close()
        except Exception:                                  # noqa: BLE001
            pass

    def __repr__(self):
        y = "None" if self._yaw is None else "%.2f°" % self._yaw
        return "<WitImu %s@%d yaw=%s good=%d bad=%d>" % (
            self.port, self.baud, y, self.good, self.bad)


# ---------------------------------------------------------------------------
# 独立自检：python3 imu.py [端口] [波特率]
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    import sys
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyS1"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
    print("打开 %s @ %d …" % (port, baud))
    im = WitImu(port, baud)
    print(im)
    t0 = last = time.time()
    try:
        while True:
            im.poll()
            now = time.time()
            if now - last >= 0.5:
                last = now
                y = im.yaw()
                print("t=%5.1fs  yaw=%s  wz=%s  good=%d bad=%d age=%.2fs"
                      % (now - t0,
                         "%.3f" % y if y is not None else "nan",
                         "%.2f" % im.wz() if im.wz() is not None else "nan",
                         im.good, im.bad,
                         min(im.age(), 99)))
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        im.close()
