#!/usr/bin/env python3
"""draw_rdk_40pin.py —— 画一张 RDK X5 的 40-pin 排针接线图

为什么要自己画：官方文档里的引脚图是**外链图片**，现场（板子旁边、离线）不一定打得开；
而且我们只需要关心**4 个脚**，图上把它高亮出来、顺手标好"陀螺仪哪根线插哪"，比看整张表快得多。

用法::

    python3 tools/draw_rdk_40pin.py                     # 输出 doc/rdk_x5_40pin.png
    python3 tools/draw_rdk_40pin.py --out /tmp/x.png

依据（2026-09-29 查的官方文档）：
  · RDK X5 在 40PIN 上**默认使能 UART1**，物理管脚 **8 和 10**，IO 电压 **3.3V**
    （<https://developer.d-robotics.cc/rdk_x_doc/Basic_Application/01_40pin_user_sample/uart>）
  · 40PIN 的 GPIO **均为 3.3V 逻辑，最大耐压 3.46V**；3.3V 最大 800mA
    （<https://developer.d-robotics.cc/rdk_x_doc/Basic_Application/01_40pin_user_sample/40pin_define>）
"""

from __future__ import annotations

import argparse
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

#: RDK X5 40-pin 定义（标准兼容）：物理号 -> (功能名, 类型)
#: 类型：pwr=电源 / gnd=地 / uart=串口 / io=普通 GPIO
PINS: dict[int, tuple[str, str]] = {
    1: ("3.3V", "pwr"), 2: ("5V", "pwr"),
    3: ("GPIO2 / SDA1", "io"), 4: ("5V", "pwr"),
    5: ("GPIO3 / SCL1", "io"), 6: ("GND", "gnd"),
    7: ("GPIO4", "io"), 8: ("GPIO14 / UART1_TXD", "uart"),
    9: ("GND", "gnd"), 10: ("GPIO15 / UART1_RXD", "uart"),
    11: ("GPIO17", "io"), 12: ("GPIO18", "io"),
    13: ("GPIO27", "io"), 14: ("GND", "gnd"),
    15: ("GPIO22", "io"), 16: ("GPIO23", "io"),
    17: ("3.3V", "pwr"), 18: ("GPIO24", "io"),
    19: ("GPIO10 / MOSI", "io"), 20: ("GND", "gnd"),
    21: ("GPIO9 / MISO", "io"), 22: ("GPIO25", "io"),
    23: ("GPIO11 / SCLK", "io"), 24: ("GPIO8 / CE0", "io"),
    25: ("GND", "gnd"), 26: ("GPIO7 / CE1", "io"),
    27: ("GPIO0 / ID_SD", "io"), 28: ("GPIO1 / ID_SC", "io"),
    29: ("GPIO5", "io"), 30: ("GND", "gnd"),
    31: ("GPIO6", "io"), 32: ("GPIO12", "io"),
    33: ("GPIO13", "io"), 34: ("GND", "gnd"),
    35: ("GPIO19", "io"), 36: ("GPIO16", "io"),
    37: ("GPIO26", "io"), 38: ("GPIO20", "io"),
    39: ("GND", "gnd"), 40: ("GPIO21", "io"),
}

#: 本次陀螺仪要用的脚：物理号 -> (用它的哪个功能, 简短说明)
#: ★2026-09-29 需求方定的：**VCC 用 Pin 2（5V）**、GND 用 Pin 14（官网说 5V 供电）。
USED: dict[int, tuple[str, str]] = {
    2: ("5V", "→ 陀螺仪 VCC（★先量 TX 电平再插！）"),
    14: ("GND", "→ 陀螺仪 GND"),
    8: ("UART1_TXD", "→ 陀螺仪 RX"),
    10: ("UART1_RXD", "→ 陀螺仪 TX"),
}

COLOR_PWR = (200, 60, 60)
COLOR_GND = (40, 40, 40)
COLOR_UART = (20, 130, 60)
COLOR_IO = (150, 150, 150)
COLOR_HL = (255, 210, 60)          # 高亮底色
COLOR_BG = (255, 255, 255)
COLOR_LINE = (170, 170, 170)


def _font(size: int) -> ImageFont.FreeTypeFont:
    """找一个能画中文的字体。"""
    for path in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf",
                 "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                 "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"):
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def draw(out: Path) -> None:
    """画整张图并保存。"""
    width, height = 1080, 1440
    image = Image.new("RGB", (width, height), COLOR_BG)
    draw = ImageDraw.Draw(image)
    f_title = _font(30)
    f_mid = _font(19)
    f_small = _font(16)

    draw.text((30, 20), "RDK X5 · 40PIN 接线图（HWT101CT 陀螺仪）", font=f_title, fill=(0, 0, 0))
    draw.text((30, 60), "官方依据：40PIN 默认使能 UART1（物理脚 8/10），IO 电压 3.3V，最大耐压 3.46V",
              font=f_small, fill=(90, 90, 90))
    draw.text((30, 82), "★供电用 5V（Pin 2）；但插 TX 前先用万用表量「模块 TX 对 GND」："
                        "≤3.5V 直连，≈5V 必须先加电平转换",
              font=f_small, fill=(200, 40, 40))
    draw.text((30, 104), "   （维特模块内部是 3.3V 的 MCU，TX 通常就是 3.3V，但批次有别，量一下最稳妥）",
              font=f_small, fill=(120, 120, 120))

    # ---- 排针本体：两列，左奇右偶
    top, row_h = 130, 46
    col_left_x, col_right_x = 230, 640
    pin_w, pin_h = 62, 30
    for row in range(20):
        y = top + row * row_h
        odd, even = row * 2 + 1, row * 2 + 2
        # 连接线
        draw.line([(col_left_x + pin_w, y + pin_h // 2),
                   (col_right_x, y + pin_h // 2)], fill=COLOR_LINE, width=1)
        for x, pin in ((col_left_x, odd), (col_right_x, even)):
            name, kind = PINS[pin]
            used = pin in USED
            if used:
                draw.rectangle([x - 4, y - 2, x + pin_w + 250, y + pin_h + 2], fill=COLOR_HL)
            color = {"pwr": COLOR_PWR, "gnd": COLOR_GND, "uart": COLOR_UART}.get(kind, COLOR_IO)
            draw.rectangle([x, y, x + pin_w, y + pin_h], fill=color)
            num_color = (255, 255, 255) if kind != "io" else (30, 30, 30)
            draw.text((x + 12, y + 5), str(pin), font=f_mid, fill=num_color)
            label = name
            if used:
                label += "   ← " + USED[pin][1]
            draw.text((x + pin_w + 10, y + 6), label, font=f_small,
                      fill=(0, 0, 0) if used else (70, 70, 70))

    # ---- 下方接线表
    y = top + 20 * row_h + 26
    draw.text((30, y), "接线表（4 根线，TX/RX 必须交叉）", font=f_title, fill=(0, 0, 0))
    y += 46
    rows = [
        ("陀螺仪引脚", "接到 RDK X5", "物理脚号", "备注"),
        ("VCC", "5V", "Pin 2", "官网说 5V 供电；★插 TX 前先量电平"),
        ("GND", "GND", "Pin 14", "Pin 6/9/20/25/30/34/39 也都是 GND"),
        ("TXD（模块发）", "UART1_RXD", "Pin 10", "模块的 TX 接板子的 RX"),
        ("RXD（模块收）", "UART1_TXD", "Pin 8", "模块的 RX 接板子的 TX"),
    ]
    col_x = (30, 250, 470, 700)
    for index, line in enumerate(rows):
        is_head = index == 0
        if is_head:
            draw.rectangle([20, y - 4, width - 20, y + 30], fill=(235, 235, 235))
        for text, x in zip(line, col_x, strict=False):
            draw.text((x, y), text, font=f_mid if is_head else f_small,
                      fill=(0, 0, 0) if is_head else (40, 40, 40))
        y += 34
    y += 10
    draw.text((30, y), "接好后验证：sudo python3 tools/probe_gyro.py --port /dev/ttyS1 --baud 9600",
              font=f_mid, fill=COLOR_UART)
    y += 30
    draw.text((30, y), "设备名：UART1 = /dev/ttyS1（/dev/ttyS0 是系统调试口，别动它）",
              font=f_small, fill=(90, 90, 90))

    out.parent.mkdir(parents=True, exist_ok=True)
    image.save(out)
    print("已生成引脚图：%s（%dx%d）" % (out, width, height))


def main() -> int:
    """入口。"""
    parser = argparse.ArgumentParser(description="画 RDK X5 40-pin 接线图")
    parser.add_argument("--out", default="", help="输出路径（默认 doc/rdk_x5_40pin.png）")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    root = here.parent if (here.parent / "avoid_main.py").exists() else here
    draw(Path(args.out) if args.out else root / "doc" / "rdk_x5_40pin.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
