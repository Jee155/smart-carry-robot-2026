#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
serial_check.py —— 上位机 ↔ STM32 串口分层自检
===============================================================================
"车跑不起来" 有 5 个完全不同的层，混在一起查会浪费几小时。这个工具按层往下剥：

    第 1 层  设备节点在不在        /dev/stm32、/dev/ttyUSB*    ← USB/udev
    第 2 层  能不能打开            权限 / 被占用               ← Linux 权限
    第 3 层  固件应不应答          0x22 读参数（纯只读，最安全）← 协议循环
    第 4 层  命令受理              0x01 前进 0cm（不会动）     ← 命令分发
    第 5 层  是不是新固件          0x25 精细自旋（★会动，需 --move）

★默认绝不发任何会动车的命令。第 5 层必须显式加 --move。

--------------------------------------------------------------------------
用法（在 RDK 上）
--------------------------------------------------------------------------
    cd /root/VisualBot2

    # 自动扫描 + 测试（最安全，车不会动）
    python3 serial_check.py

    # 指定端口
    python3 serial_check.py --port /dev/ttyUSB0

    # ★允许动一下车，验证新固件 0x25（车轮务必架空！）
    python3 serial_check.py --move

--------------------------------------------------------------------------
协议速查
--------------------------------------------------------------------------
    上行（电脑→板子）： FF cmd p1 p2 p3 p4 p5 p6 p7 FE   （10 字节）
    普通 ACK        ： FF 01 FE                          （3 字节）
    0x22 读参数回帧 ： FF 22 idH idL v3 v2 v1 v0 FE      （10 字节）
===============================================================================
"""
from __future__ import annotations

import argparse
import glob
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("缺少 pyserial：sudo apt install -y python3-serial")

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:                                          # noqa: BLE001
    pass

BAR = "=" * 70
SUB = "-" * 70

CANDIDATES = ["/dev/stm32", "/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyUSB2",
              "/dev/ttyACM0", "/dev/ttyACM1"]

OK, BAD, WARN = "[OK]", "[!!]", "[??]"


def log(msg=""):
    print(msg, flush=True)


def frame(cmd, p=None):
    """构造 10 字节帧 FF cmd p1..p7 FE"""
    p = list(p or [])
    p += [0] * (7 - len(p))
    return bytes([0xFF, cmd & 0xFF] + [b & 0xFF for b in p[:7]] + [0xFE])


def hexs(b):
    return " ".join("%02x" % x for x in b) if b else "(空)"


# ---------------------------------------------------------------------------
# 第 1 层：设备节点
# ---------------------------------------------------------------------------
def layer1_scan():
    log(BAR)
    log("【第 1 层】设备节点扫描")
    log(BAR)
    found = []
    for p in CANDIDATES:
        if os.path.exists(p):
            real = os.path.realpath(p)
            try:
                st = os.stat(real)
                perm = oct(st.st_mode)[-4:]
                link = ("  -> %s" % real) if real != p else ""
                log("  %-18s %s 存在%s  perm=%s  %d 字节设备"
                    % (p, OK, link, perm, st.st_rdev))
            except OSError as e:
                log("  %-18s %s 存在但 stat 失败: %r" % (p, WARN, e))
            found.append(p)
        else:
            log("  %-18s %s 不存在" % (p, "--"))

    byid = glob.glob("/dev/serial/by-id/*")
    if byid:
        log("  稳定名(/dev/serial/by-id):")
        for b in byid:
            log("     %s -> %s" % (os.path.basename(b), os.path.realpath(b)))
    else:
        log("  /dev/serial/by-id/  (空)")

    if not found:
        log("")
        log("  %s 一个串口都没有 —— 这是 **USB 层** 的问题，不是固件问题。" % BAD)
        log("     ① 换一根能传数据的 USB 线（有些线只能充电！）")
        log("     ② 换 RDK 上另一个 USB 口")
        log("     ③ 看内核有没有认到：dmesg | tail -20")
        log("     ④ 板子要在通电状态（USB 转串口芯片由 USB 供电，不用外部电源也能枚举）")
    return found


# ---------------------------------------------------------------------------
# 第 2 层：打开
# ---------------------------------------------------------------------------
def layer2_open(ports, baud):
    log("")
    log(BAR)
    log("【第 2 层】尝试打开  (%d baud)" % baud)
    log(BAR)
    for p in ports:
        try:
            s = serial.Serial(p, baud, timeout=0.4)
            log("  %-18s %s 打开成功" % (p, OK))
            return s, p
        except serial.SerialException as e:
            msg = str(e)
            if "Permission denied" in msg:
                log("  %-18s %s 权限不足" % (p, BAD))
                log("       → sudo python3 serial_check.py  或  sudo usermod -aG dialout $USER")
            elif "busy" in msg.lower() or "Device or resource busy" in msg:
                log("  %-18s %s 被占用" % (p, BAD))
                log("       → pgrep -af python3   看谁占着，pkill -f <名字>")
            else:
                log("  %-18s %s 打不开: %s" % (p, BAD, msg))
    log("")
    log("  %s 所有端口都打不开 → 第 2 层就断了，往下测没有意义。" % BAD)
    return None, None


# ---------------------------------------------------------------------------
# 收发：发一帧，收 N 字节（带超时）
# ---------------------------------------------------------------------------
def xfer(ser, pkt, want, timeout=1.5, settle=0.02):
    ser.reset_input_buffer()
    ser.write(pkt)
    ser.flush()
    buf = bytearray()
    t0 = time.time()
    while time.time() - t0 < timeout:
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
            if want and len(buf) >= want:
                break
        time.sleep(settle)
    return bytes(buf)


# ---------------------------------------------------------------------------
# 第 3 层：0x22 读参数（纯只读）
# ---------------------------------------------------------------------------
def layer3_query(ser):
    log("")
    log(BAR)
    log("【第 3 层】固件应答测试：0x22 读参数 ID=0x0001（纯只读，最安全）")
    log(BAR)
    pkt = frame(0x22, [0x00, 0x01])
    log("  发送  %s" % hexs(pkt))
    rsp = xfer(ser, pkt, want=10)
    log("  收到  %s   (%d 字节)" % (hexs(rsp), len(rsp)))

    if not rsp:
        log("")
        log("  %s 一个字节都没回来。" % BAD)
        log("     说明：串口开着，但**固件没在协议循环里回应**。可能：")
        log("       · 板子里没有固件 / 固件跑飞了（HardFault）")
        log("       · 板子还没初始化完（等 2 秒再试）")
        log("       · 波特率不对（现有固件固定 115200；试 --baud 9600 排除）")
        log("       · TX/RX 接反了（USB 转串口的 TX 要接 MCU 的 RX）")
        return False

    if len(rsp) >= 10 and rsp[0] == 0xFF and rsp[1] == 0x22 and rsp[-1] == 0xFE:
        pid = (rsp[2] << 8) | rsp[3]
        val = (rsp[4] << 24) | (rsp[5] << 16) | (rsp[6] << 8) | rsp[7]
        log("")
        log("  %s 收到合法的 10 字节值帧：参数 0x%04X = %d" % (OK, pid, val))
        log("     ⇒ 固件在跑、协议解析正常、USART 双向都通")
        return True

    log("")
    log("  %s 收到字节了，但不是预期的 10 字节值帧。" % WARN)
    log("     可能是波特率不匹配（乱码）→ 试 --baud 9600 / 57600")
    return False


# ---------------------------------------------------------------------------
# 第 4 层：0x01 前进 0 cm（不会动）
# ---------------------------------------------------------------------------
def layer4_ping(ser):
    log("")
    log(BAR)
    log("【第 4 层】命令受理测试：0x01 前进 0cm（位移为 0，车不会动）")
    log(BAR)
    pkt = frame(0x01, [0x00])
    log("  发送  %s" % hexs(pkt))
    rsp = xfer(ser, pkt, want=3, timeout=2.0)
    log("  收到  %s   (%d 字节)" % (hexs(rsp), len(rsp)))

    if rsp == b"\xFF\x01\xFE":
        log("  %s 收到标准 ACK：FF 01 FE —— 命令已被受理" % OK)
        return True
    if rsp:
        log("  %s 有回应但不是标准 ACK（可能是残留帧）" % WARN)
        return True
    log("  %s 没收到 ACK —— 命令没被处理" % BAD)
    return False


# ---------------------------------------------------------------------------
# 第 5 层：0x25 新固件探测（会动车！）
# ---------------------------------------------------------------------------
def layer5_newfw(ser, allow_move):
    log("")
    log(BAR)
    log("【第 5 层】新固件探测：0x25 精细自旋（1/100 度）")
    log(BAR)
    if not allow_move:
        log("  %s 已跳过 —— 这一层会让车转动，需要显式加 --move" % "--")
        log("     验证方法：加 --move 跑一次（★车轮务必架空）")
        log("     期望：先逆时针转约 5°，再顺时针转约 10°")
        return None

    log("  ★会动车！先确认车轮已架空或周围清空…")
    log("  ① 发送 0x25 +500 (= 逆时针 5.00°)")
    log("     发送  %s" % hexs(frame(0x25, [0, 0, 0x00, 0x00, 0x01, 0xF4])))
    r1 = xfer(ser, frame(0x25, [0, 0, 0x00, 0x00, 0x01, 0xF4]), want=3, timeout=6.0)
    log("     收到  %s" % hexs(r1))
    time.sleep(0.8)

    log("  ② 发送 0x03 -10 (= 顺时针 10°，老命令做对照)")
    log("     发送  %s" % hexs(frame(0x03, [0, 0, 0xF6])))
    r2 = xfer(ser, frame(0x03, [0, 0, 0xF6]), want=3, timeout=12.0)
    log("     收到  %s" % hexs(r2))

    log("")
    log("  请回答：车一共转了几次？")
    log("     · 转了 5° 又转了 10°  → %s 新固件（0x25 生效）" % OK)
    log("     · 只转了 10°          → %s 旧固件（0x25 被忽略，需要重新烧录）" % BAD)
    return True


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description="上位机 ↔ STM32 串口分层自检",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="指定端口（默认自动扫描）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--move", action="store_true",
                    help="★允许发送会转动的命令（验证 0x25 新固件），车轮需架空")
    a = ap.parse_args()

    log(BAR)
    log(" 上位机 ↔ STM32 串口分层自检")
    log(" python=%s  cwd=%s" % (sys.version.split()[0], os.getcwd()))
    log(BAR)

    ports = layer1_scan()
    if a.port:
        if not os.path.exists(a.port):
            log("")
            log("  %s 指定的 %s 不存在" % (BAD, a.port))
            return 2
        ports = [a.port]

    if not ports:
        log("")
        log("【结论】%s 卡在第 1 层：找不到串口设备。"
            "先解决 USB（换线/换口），烧固件解决不了这一层。" % BAD)
        return 2

    ser, used = layer2_open(ports, a.baud)
    if ser is None:
        log("")
        log("【结论】%s 卡在第 2 层：端口打不开（权限或占用）。" % BAD)
        return 2

    try:
        time.sleep(0.2)                       # 给板子一点缓冲
        ok3 = layer3_query(ser)
        ok4 = layer4_ping(ser) if ok3 else False
        layer5_newfw(ser, a.move)
    finally:
        try:
            ser.close()
        except Exception:                                      # noqa: BLE001
            pass

    log("")
    log(BAR)
    log("【结论】")
    log(BAR)
    log("  第 1 层 设备节点      %s  %s" % (OK, used))
    log("  第 2 层 打开串口      %s" % OK)
    log("  第 3 层 固件应答      %s" % (OK if ok3 else BAD))
    log("  第 4 层 命令受理      %s" % (OK if ok4 else (BAD if ok3 else "--")))
    log("  第 5 层 新固件 0x25   %s"
        % ("见上面的手动判断" if a.move else "未测（加 --move）"))

    if ok3 and ok4:
        log("")
        log("  ⇒ 上位机 → STM32 这条链路是通的，可以往下做陀螺闭环了。")
        return 0

    if not ok3:
        log("")
        log("  ⇒ 串口能开但固件不回话。先确认：板子通电了吗？固件烧了吗？")
        log("    烧录后 hex 时间戳应该是新的（%s）"
            % "OBJ/26091601TEST.hex")
        return 3

    return 0


if __name__ == "__main__":
    sys.exit(main())
