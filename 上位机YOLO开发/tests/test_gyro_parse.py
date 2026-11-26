#!/usr/bin/env python3
"""HWT101CT 协议解析回归测试。

★为什么要有这个文件：Yaw 的字段位置我**猜错了两次**
（先按维特通用协议 WT61 找 byte[4:6]、又按官方 HWT101 文档的文字说明找 byte[2:4]，
两次都读到恒 0），最后靠**现场抓到的原始帧 + 字段取值范围统计**才定案是 **byte[6:8]**。
官方那一页文档的表头和校验和公式自相矛盾，根本没写清偏移 —— 所以这里用**真实帧**锁死。

现场数据来源：2026-09-29 `sudo python3 tools/probe_gyro.py --probe-regs` 的输出里，
模块主动上报的 0x53 包（校验和均可反算验证）。
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

from probe_gyro import parse_frames

#: 现场抓到的 0x53 角度帧（原样，含空格便于对照）
ANGLE_FRAMES = (
    "55 53 00 00 00 00 ED 38 00 00 CD",     # 0x38ED = 14573 → 80.06°
    "55 53 00 00 00 00 EE 38 00 00 CE",     # 14574 → 80.07°
    "55 53 00 00 00 00 EF 38 00 00 CF",     # 14575 → 80.08°
    "55 53 00 00 00 00 F0 38 00 00 D0",     # 14576 → 80.09°
    "55 53 00 00 00 00 F2 38 00 00 D2",     # 14578 → 80.10°
)

#: 现场抓到的 0x52 角速度帧（静止时，wz≈0）
GYRO_FRAMES = (
    "55 52 00 00 02 00 00 00 00 00 A9",
)


def _frame(hexs: str) -> bytes:
    """把带空格的 hex 串转成 bytes。"""
    return bytes.fromhex(hexs.replace(" ", ""))


@pytest.mark.parametrize("hexs", ANGLE_FRAMES)
def test_checksum_valid(hexs: str) -> None:
    """这些现场帧的校验和必须能通过（证明我们抓的帧是真的、切帧逻辑没跑偏）。"""
    frame = _frame(hexs)
    assert len(frame) == 11
    assert frame[0] == 0x55
    assert (sum(frame[:10]) & 0xFF) == frame[10]


@pytest.mark.parametrize("hexs", ANGLE_FRAMES)
def test_yaw_is_byte_6_8(hexs: str) -> None:
    """★核心断言：Yaw 落在 **byte[6:8]**，不是 [2:4] 也不是 [4:6]。"""
    frame = _frame(hexs)
    got = parse_frames(bytearray(frame))
    assert len(got) == 1
    item = got[0]
    assert item["type"] == 0x53

    raw = int.from_bytes(frame[6:8], "little", signed=True)
    expect = raw / 32768.0 * 180.0
    assert item["yaw"] == pytest.approx(expect)

    # 另外三个字段对单轴型号恒为 0（Roll/Pitch 无意义）
    assert item["r2"] == 0.0
    assert item["r4"] == 0.0
    assert item["r8"] == 0.0


def test_yaw_first_frame_value() -> None:
    """第一帧的具体角度值 —— 钉死换算系数（÷32768×180）。"""
    got = parse_frames(bytearray(_frame(ANGLE_FRAMES[0])))
    assert got[0]["yaw"] == pytest.approx(14573 / 32768.0 * 180.0)   # ≈80.06°


def test_yaw_increases_across_frames() -> None:
    """现场这几帧 Yaw 是缓慢递增的（静止微动），解析后也要保持这个趋势。"""
    yaws = [parse_frames(bytearray(_frame(h)))[0]["yaw"] for h in ANGLE_FRAMES]
    assert yaws == sorted(yaws)
    assert yaws[-1] > yaws[0]


@pytest.mark.parametrize("hexs", GYRO_FRAMES)
def test_gyro_wz_is_byte_6_8(hexs: str) -> None:
    """角速度包的有效值也落在 byte[6:8]（wz），换算 ÷32768×2000。"""
    frame = _frame(hexs)
    got = parse_frames(bytearray(frame))
    assert len(got) == 1
    assert got[0]["type"] == 0x52
    raw = int.from_bytes(frame[6:8], "little", signed=True)
    assert got[0]["wz"] == pytest.approx(raw / 32768.0 * 2000.0)


def test_split_across_chunks() -> None:
    """跨 read() 边界的半截帧要能正确拼接（现场串口是按块读的）。"""
    whole = _frame(ANGLE_FRAMES[0]) + _frame(ANGLE_FRAMES[1])
    buf = bytearray()
    got: list[dict[str, object]] = []
    for byte in whole:                       # 一个字节一个字节喂
        buf.append(byte)
        got.extend(parse_frames(buf))
    assert len(got) == 2
    assert got[0]["yaw"] == pytest.approx(14573 / 32768.0 * 180.0)
    assert got[1]["yaw"] == pytest.approx(14574 / 32768.0 * 180.0)


def test_garbage_is_skipped() -> None:
    """帧头前的垃圾字节要被跳过，且不产生假帧。"""
    buf = bytearray(b"\x12\x34\x56" + _frame(ANGLE_FRAMES[0]))
    got = parse_frames(buf)
    assert len(got) == 1
    assert got[0]["type"] == 0x53
