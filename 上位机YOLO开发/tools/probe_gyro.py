#!/usr/bin/env python3
"""probe_gyro.py —— HWT101CT 单轴陀螺仪串口验证（接在 RDK X5 的 40PIN UART1 上）

接线（图见 `doc/rdk_x5_40pin.png`，由 `tools/draw_rdk_40pin.py` 生成）::

    陀螺仪 VCC  →  Pin 2 （**5V**，按官网说明用 5V 供电）
    陀螺仪 GND  →  Pin 14（6/9/20/25/30/34/39 也都是 GND）
    陀螺仪 TXD  →  Pin 10（UART1_RXD）    ← 交叉！
    陀螺仪 RXD  →  Pin 8 （UART1_TXD）    ← 交叉！

⚠️ **插 TX 之前先量一次电平**：万用表量「模块 TX 对 GND」的电压。
    ≤3.5V → 直连没问题；≈5V → **必须先加电平转换**（RDK X5 的 IO 最大耐压只有 3.46V，
    <https://developer.d-robotics.cc/rdk_x_doc/Basic_Application/01_40pin_user_sample/40pin_define>）。
   维特模块内部通常跑 3.3V 的 MCU，TX 多为 3.3V，但批次有差异，量一下最稳妥。

设备名：**UART1 = `/dev/ttyS1`**（官方文档：RDK X5 的 40PIN 默认使能 UART1，物理脚 8/10，IO 3.3V）。
⚠️ `/dev/ttyS0` 是系统调试口（本板 cmdline 里 `console=ttyS0,115200`），别动它。

用法::

    cd /root/VisualBot3
    sudo python3 tools/probe_gyro.py                  # 默认 /dev/ttyS1 @9600，打印 Yaw 与 Z 角速度
    sudo python3 tools/probe_gyro.py --raw            # ★只打原始 hex —— 读不到数据时先用它确认波特率
    sudo python3 tools/probe_gyro.py --baud 115200    # 换波特率
    sudo python3 tools/probe_gyro.py --scan-baud      # 自动试常见波特率，看哪个能出 0x55 帧
    sudo python3 tools/probe_gyro.py --calib          # 把当前朝向记为零点，之后显示相对角

协议（维特智能 WIT 标准帧）：`0x55` 帧头 + 类型 + 数据 + 校验和（前 10 字节求和取低 8 位）

    · `0x53` **角度**：Roll / **Yaw** / Pitch（°，÷32768×180）—— 顺序是 Roll-Yaw-Pitch
    · `0x52` **角速度**：wx / wy / wz（°/s，÷32768×2000）
    · `0x51` 加速度：ax / ay / az（g）—— 本脚本不用

★HWT101CT 是**单轴（Z 轴）**：只有 **Yaw** 和 **Z 角速度** 是真实测量值，其余轴是固定值/噪声。
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import Any

#: 常见波特率（自动扫描用）
BAUDS = (9600, 115200, 19200, 38400, 57600, 230400, 460800, 921600)
FRAME_HEAD = 0x55
TYPE_ANGLE = 0x53
TYPE_GYRO = 0x52

#: 帧类型名（诊断用：一眼看出模块到底在发哪几种包）
FRAME_NAMES: dict[int, str] = {
    0x50: "时间", 0x51: "加速度", 0x52: "角速度", 0x53: "角度", 0x54: "磁场",
    0x55: "端口", 0x56: "气压", 0x57: "经纬度", 0x58: "地速", 0x59: "四元数",
    0x5A: "GPS", 0x5F: "寄存器回读", 0x60: "电池",
}

#: ★官方 HWT101 协议里的**寄存器直读**接口（绕开 0x53 数据包，直接问模块要值）
#:   写法：`FF AA 27 <ADDR低> <ADDR高>`（0x27 = READADDR），返回 `55 5F ...`
#:   这条路的用处：**把"模块没算角度"和"0x53 字段没找对"一刀切开**。
REGS: tuple[tuple[int, str, str], ...] = (
    (0x2E, "VERSION", "固件版本号"),
    (0x3F, "Yaw", "★航向角（Z）—— 这个在变就说明模块有角度"),
    (0x39, "GZ", "Z 轴角速度原始值"),
    (0x4C, "GYROBAIS", "Z 轴零偏值"),
    (0x48, "WORKMODE", "工作模式"),
    (0x03, "RRATE", "输出速率档位"),
    (0x04, "BAUD", "波特率档位"),
)


def _open(port: str, baud: int, timeout: float = 0.5) -> Any:
    """打开串口（pyserial）；返回 serial.Serial（这里标 Any 免得为类型引入依赖）。"""
    import serial

    return serial.Serial(port, baud, timeout=timeout)


def scan_baud(port: str) -> None:
    """逐个波特率试，看哪一档能稳定收到 0x55 帧头 —— 读不到数据时先跑这个。"""
    print("扫描波特率（每个试 1.5s，看能不能收到 0x55 帧头）…")
    for baud in BAUDS:
        try:
            ser = _open(port, baud, timeout=0.3)
        except Exception as error:
            print("  %-7d 打不开：%r" % (baud, error))
            continue
        hits, total = 0, 0
        deadline = time.time() + 1.5
        try:
            while time.time() < deadline:
                data = ser.read(256)
                total += len(data)
                hits += data.count(FRAME_HEAD)
        finally:
            ser.close()
        flag = "  ← 很可能是它" if hits >= 5 else ""
        print("  %-7d 收到 %4d 字节，其中 0x55 帧头 %3d 个%s" % (baud, total, hits, flag))


def parse_frames(buf: bytearray) -> list[dict[str, Any]]:
    """从缓冲里切出完整的 WIT 数据帧，返回解析后的字典列表。

    帧长固定 11 字节：`55 TYPE d0 d1 d2 d3 d4 d5 d6 d7 SUM`；校验 = 前 10 字节求和取低 8 位。

    ★★**不同包的字段含义完全不同，不能混着解析**（上一版就犯了这个错：把角速度包
       当成 Roll/Yaw/Pitch 打印出来，三行数全是垃圾）：
         · `0x52` **角速度**：wx / wy / wz   （°/s，÷32768×2000）
         · `0x53` **角度**：  Roll / **Yaw** / Pitch（°，÷32768×180）
           ⚠️ 顺序确实是 **Roll-Yaw-Pitch**，不是 Roll-Pitch-Yaw（维特协议特有的排法）
         · `0x51` 加速度：ax / ay / az（g，÷32768×16）——本脚本用不到

    ★HWT101CT 是**单轴（Z 轴）**传感器：角速度里只有 **wz**、角度里只有 **Yaw** 是真实测量，
      另外两路是芯片固定值/噪声，**别拿去做控制**。

    每条都带 `raw`（原始 hex）和 `vals`（三个原始整数）—— **角度一直是 0 时靠它们定位**
    （是"包没发"还是"发了但数据全 0"，看这两个字段立刻分清）。
    """
    out: list[dict[str, Any]] = []
    while len(buf) >= 11:
        if buf[0] != FRAME_HEAD:
            buf.pop(0)                                  # 没对齐就往前挪
            continue
        frame = bytes(buf[:11])
        if (sum(frame[:10]) & 0xFF) != frame[10]:
            buf.pop(0)                                  # 校验不过 → 丢掉这一个字节重找
            continue
        del buf[:11]
        kind = frame[1]
        d0 = int.from_bytes(frame[2:4], "little", signed=True)
        d1 = int.from_bytes(frame[4:6], "little", signed=True)
        d2 = int.from_bytes(frame[6:8], "little", signed=True)
        d3 = int.from_bytes(frame[8:10], "little", signed=True)
        item: dict[str, Any] = {"type": int(kind), "raw": frame.hex(" ").upper(),
                                "vals": (d0, d1, d2, d3)}
        if kind == TYPE_ANGLE:
            # ★★ Yaw 在 **byte[6:8]**（第三个 int16 字段）—— 2026-09-29 **现场字段统计定案**：
            #     byte[2:4] 变化=0 ｜ byte[4:6] 变化=0 ｜ **byte[6:8] min=229 max=19314 变化=19085**
            #     ｜ byte[8:10] 变化=0
            #     19314/32768×180 = 106.1°，与"手转一百多度"完全吻合。
            #   ⚠️ 我先后试过 byte[4:6]（按维特**通用**协议 WT61）和 byte[2:4]（按官方 HWT101
            #      文档的文字说明）—— **都错**；官方那一页表头与校验和公式自相矛盾，
            #      根本没写清 Yaw 的偏移，只能靠实测字段范围定案。
            #   ⚠️ 另注：上一版改了这里的注释却**漏改 `yaw` 的绑定**（仍指向 d0），所以显示还是 0
            #      —— 这次把绑定钉死在 d2。
            item.update({"yaw": d2 / 32768.0 * 180.0, "r2": float(d0),
                         "r4": float(d1), "r8": float(d3)})
        elif kind == TYPE_GYRO:
            item.update({"wx": d0 / 32768.0 * 2000.0, "wy": d1 / 32768.0 * 2000.0,
                         "wz": d2 / 32768.0 * 2000.0, "w4": d3 / 32768.0 * 2000.0})
        out.append(item)
    if len(buf) > 4096:                                 # 防内存涨
        del buf[:-64]
    return out


def _pick_reg_frame(data: bytes) -> bytes | None:
    """从混杂流里挑出 `55 5F` 寄存器回读帧。

    ⚠️ 模块在**持续主动上报** 0x52/0x53，所以读寄存器时返回的 64 字节里往往混着一堆数据包 ——
    直接取 `data[2:4]` 会取到"下一个上报包"的字节，值就乱了（现场踩过：第 1 轮对、后面全乱）。
    这里改成**先搜帧头再取值**。
    """
    idx = data.find(bytes([0x55, 0x5F]))
    if idx < 0:
        return None
    return data[idx:idx + 11]


def probe_regs(ser: Any, rounds: int = 3) -> None:
    """★读关键寄存器（绕开 0x53 数据包，直接问模块要值）。

    发 `FF AA 27 <ADDR低> <ADDR高>`（0x27 = READADDR），模块回 `55 5F ...`。
    连读几轮、**每轮慢慢转动模块**：看 `0x3F(Yaw)` 那行有没有变 —— 变了就说明模块有角度。
    """
    time.sleep(0.2)
    ser.reset_input_buffer()
    for round_index in range(1, rounds + 1):
        print("  ── 第 %d 轮读寄存器（这一轮请**慢慢转动模块**）──" % round_index)
        for addr, name, note in REGS:
            ser.write(bytes([0xFF, 0xAA, 0x27, addr & 0xFF, (addr >> 8) & 0xFF]))
            time.sleep(0.25)
            data = ser.read(128)
            reg = _pick_reg_frame(data) if data else None
            if reg is None:
                print("    %-9s(0x%02X) → （没抓到 55 5F 回帧）   %s" % (name, addr, note))
                continue
            value = int.from_bytes(reg[2:4], "little", signed=True)
            print("    %-9s(0x%02X) → [%s]  值=%d   %s"
                  % (name, addr, reg.hex(" ").upper(), value, note))
        time.sleep(0.6)


def cali_yaw(ser: Any) -> None:
    """发 CALIYAW（`FF AA 76 00 00`）把 Z 轴航向角**归零**，并保存。

    ⚠️ 会改模块状态（但只是归零，无损）。官方流程是"先解锁 → 改 → 保存"。
    """
    for frame_bytes, what in (
        (bytes([0xFF, 0xAA, 0x69, 0x88, 0xB5]), "解锁(KEY)"),
        (bytes([0xFF, 0xAA, 0x76, 0x00, 0x00]), "Z 轴航向角归零(CALIYAW)"),
        (bytes([0xFF, 0xAA, 0x00, 0x00, 0x00]), "保存(SAVE)"),
    ):
        print("  发 %s：%s" % (what, frame_bytes.hex(" ").upper()))
        ser.write(frame_bytes)
        time.sleep(0.4)
        got = ser.read(64)
        if got:
            print("      回：%s" % got.hex(" ").upper())
    print("  完成：Z 轴角度应已归零。再跑一次不带 --cali-yaw 的验证即可。")


def main() -> int:
    """入口：打开串口，实时打印 Yaw（可零位校准 / 原始 hex / 扫波特率）。"""
    parser = argparse.ArgumentParser(description="HWT101CT 陀螺仪串口验证")
    parser.add_argument("--port", default="/dev/ttyS1",
                        help="串口设备（UART1 = /dev/ttyS1；/dev/ttyS0 是调试口别动）")
    parser.add_argument("--baud", type=int, default=9600, help="波特率（默认 9600）")
    parser.add_argument("--raw", action="store_true", help="只打原始 hex（确认波特率用）")
    parser.add_argument("--scan-baud", action="store_true", help="自动试常见波特率")
    parser.add_argument("--calib", action="store_true", help="把当前朝向记为零点")
    parser.add_argument("--dump", type=int, default=0,
                        help="打印前 N 帧的**原始 hex 与三个数据字段**（角度恒 0 时靠它定位）")
    parser.add_argument("--integrate", action="store_true",
                        help="不用模块的角度包，直接对 **Z 角速度积分**算角度")
    parser.add_argument("--probe-regs", action="store_true",
                        help="★读关键寄存器（含 0x3F Yaw）—— 判断角度恒 0 是模块的锅还是解析的锅")
    parser.add_argument("--cali-yaw", action="store_true",
                        help="发 CALIYAW 指令把 Z 轴航向角归零（会改模块状态，无损）")
    parser.add_argument("--bias-seconds", type=float, default=2.0,
                        help="★启动时**静止**采样几秒来估零偏（默认 2s，0=不估）。"
                             "陀螺仪积分最怕零偏：静止时 wz 若不是 0，角度会一直漂")
    parser.add_argument("--seconds", type=float, default=0, help="跑多久自动退出（0=一直跑）")
    args = parser.parse_args()

    try:
        import serial  # noqa: F401
    except ImportError:
        print("!! 缺 pyserial：pip3 install pyserial（或 apt install python3-serial）")
        return 1

    if args.scan_baud:
        scan_baud(args.port)
        return 0

    if args.probe_regs or args.cali_yaw:
        try:
            ser = _open(args.port, args.baud)
        except Exception as error:
            print("!! 打不开 %s @%d：%r" % (args.port, args.baud, error))
            return 1
        try:
            if args.cali_yaw:
                cali_yaw(ser)
            if args.probe_regs:
                probe_regs(ser)
        finally:
            ser.close()
        return 0

    try:
        ser = _open(args.port, args.baud)
    except Exception as error:
        print("!! 打不开 %s @%d：%r" % (args.port, args.baud, error))
        print("   排查：① 接线对不对（见 doc/rdk_x5_40pin.png）② 是不是被别的程序占了"
              "（RDK 上 40PIN 的 UART1 一般不占）③ 用 --scan-baud 试波特率")
        return 1

    print("=" * 72)
    print("陀螺仪 %s @%d —— Ctrl-C 退出" % (args.port, args.baud))
    print("  接线：VCC→Pin2(5V)  GND→Pin14  TXD→Pin10  RXD→Pin8（详见 doc/rdk_x5_40pin.png）")
    print("  HWT101CT 是**单轴（Z）**：只有 Yaw 和 Z 角速度是真实测量，其余轴是噪声")
    print("=" * 72, flush=True)

    buf = bytearray()
    zero = 0.0
    frames = 0
    last_yaw: float | None = None
    last_wz: float | None = None
    counts: dict[int, int] = {}          # 帧类型分布（一眼看出 0x53 到底有没有在发）
    dumped = 0
    integ = 0.0                          # Z 角速度积分出来的角度
    last_t = time.time()
    calibrated = False                   # ★别用 zero==0.0 判断（Yaw 恒 0 时会无限刷屏）
    #: ★角度包四个 int16 字段的取值范围 —— 转一圈后哪个字段变过，一眼定案
    angle_min: list[int | None] = [None, None, None, None]
    angle_max: list[int | None] = [None, None, None, None]
    # ---- 零偏估计：启动后静止采样一段时间，把 wz 的平均值当作零偏 ----
    bias = 0.0
    bias_sum = 0.0
    bias_n = 0
    bias_done = args.bias_seconds <= 0
    bias_until = time.time() + args.bias_seconds
    if not bias_done:
        print("  [零偏] 接下来 %.1fs 请**别动车**，我在静止采样估计零偏…" % args.bias_seconds,
              flush=True)
    started = time.time()
    last_print = 0.0
    try:
        while True:
            data = ser.read(512)
            if not data:
                continue
            if args.raw:
                print(" ".join("%02X" % b for b in data))
            buf.extend(data)
            for item in parse_frames(buf):
                frames += 1
                counts[item["type"]] = counts.get(item["type"], 0) + 1
                if args.dump and dumped < args.dump:
                    dumped += 1
                    print("  帧#%-3d type=0x%02X(%-4s) raw=[%s] 三个原始字段=%s"
                          % (dumped, item["type"],
                             FRAME_NAMES.get(item["type"], "?"), item["raw"], item["vals"]))
                if item["type"] == TYPE_ANGLE:
                    last_yaw = item["yaw"]
                    for i, val in enumerate(item["vals"]):
                        if angle_min[i] is None or val < angle_min[i]:
                            angle_min[i] = val
                        if angle_max[i] is None or val > angle_max[i]:
                            angle_max[i] = val
                    if args.calib and not calibrated:
                        calibrated = True
                        zero = last_yaw
                        print("  [零点] 当前 Yaw = %.2f° 记为零点（只记一次）" % zero,
                              flush=True)
                elif item["type"] == TYPE_GYRO:
                    last_wz = item["wz"]
                    now_t = time.time()
                    if now_t < bias_until:
                        bias_sum += last_wz                 # 静止采样阶段：只统计，不积分
                        bias_n += 1
                        bias = bias_sum / bias_n if bias_n else 0.0
                    else:
                        if not bias_done:
                            bias_done = True
                            print("  [零偏] 静止采样 %d 帧，wz 平均 %+.3f°/s —— "
                                  "积分时会扣掉它" % (bias_n, bias), flush=True)
                        integ += (last_wz - bias) * (now_t - last_t)
                    last_t = now_t
                now = time.time()
                if not args.raw and now - last_print >= 0.1:     # 10Hz 打印，别刷屏
                    if args.integrate or last_yaw is None:
                        angle, src = integ, "积分"
                    else:
                        angle, src = last_yaw, "模块"
                    last_print = now
                    print("  Yaw %+8.2f°（%s，相对零点 %+8.2f°）   角速度Z %+8.2f°/s"
                          "（零偏%+.2f）   累计帧 %d"
                          % (angle, src, angle - zero, last_wz or 0.0, bias, frames))
            if args.seconds and time.time() - started > args.seconds:
                break
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        ser.close()
    print("共收到 %d 帧（校验不过的坏帧已丢弃）" % frames)
    if counts:
        print("帧类型分布：" + "，".join(
            "%s(0x%02X)×%d" % (FRAME_NAMES.get(k, "未知"), k, v)
            for k, v in sorted(counts.items())))
    # ---- ★0x53 四个字段谁在变？这是"Yaw 恒 0"的最终定案依据 ----
    if counts.get(TYPE_ANGLE) and angle_min[0] is not None:
        names = ("byte[2:4]", "byte[4:6]", "byte[6:8]", "byte[8:10]")
        print("★0x53 四个 int16 字段的取值范围（整段过程中）：")
        moving: list[str] = []
        for i in range(4):
            lo = angle_min[i] or 0
            hi = angle_max[i] or 0
            span = hi - lo
            if span > 3:
                moving.append(names[i])
            print("    %-11s min=%7d  max=%7d  变化=%6d%s"
                  % (names[i], lo, hi, span,
                     "   ← **在变，Yaw 就是它**" if span > 3 else ""))
        if moving:
            print("  ⇒ 有效字段：%s —— 把这一行发我，我把解析改到正确字段上"
                  % "、".join(moving))
        else:
            print("  ⇒ **四个字段全程没变（都是 0）** —— 模块确实没有输出角度数据，"
                  "不是解析问题。")
    if bias_n:
        print("零偏估计：静止 %d 帧，wz 平均 %+.3f°/s" % (bias_n, bias))
    # ---- 诊断：角度一直是 0 的两种情形，分开说 ----
    if frames == 0:
        print("⚠️ 一帧都没解出来 —— 先 `--raw` 看有没有数据、是不是 0x55 开头，"
              "再 `--scan-baud` 找正确波特率")
    elif TYPE_ANGLE not in counts:
        print("⚠️ **从没收到角度包 0x53**（上面分布里没有它）—— 模块只开了角速度输出。")
        print("   ① 用维特官方上位机勾上「角度」输出，或发配置指令打开；")
        print("   ② 或者**直接用 `--integrate`**：对 Z 角速度积分算角度。")
        print("      ⭐ 转向是 1~2 秒的短动作，陀螺仪积分在这个尺度上漂移远小于 1°，")
        print("         做 90°/180° 矫正**完全够用**，不一定非要模块融合出来的角度。")
    elif last_yaw == 0.0:
        print("⚠️ 角度包在发，但 Yaw 一直是 0。**先看上面那张「四个字段取值范围」表**：")
        print("   · 有字段在变 → 是**解析字段选错了**（HWT101 的单轴版布局与多轴型号不同，"
              "官方文档自己也自相矛盾），把那行发我即可；")
        print("   · 四个字段全是 0 → 模块**确实没产出角度**，需要用官方上位机配置/校准；")
        print("   · 无论哪种，**角速度那条路都是通的**（你的 wz 有真实读数）：")
        print("     直接 `--integrate` 对 wz 积分即可 —— 转向是 1~2 秒的短动作，漂移极小。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
