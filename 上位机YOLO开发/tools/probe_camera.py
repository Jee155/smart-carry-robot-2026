"""摄像头参数实测工具（在 RDK X5 上运行）。

用途
----
关闭需求文档 doc/proposal.md 第 12 章的 Q-02 / R-12 两项待确认风险：

1. 摄像头实际支持哪些分辨率、像素格式、帧率；
2. 实际能跑多少 FPS（不是"标称值"，而是实测值）；
3. 是否支持**手动（固定）曝光**与固定白平衡——这是测距稳定性的前提；
4. 结合卷尺实测，算出水平视场角与焦距 f_px，并推导各距离的测距精度上限。

运行方法（在 X5 上）
--------------------
::

    python3 tools/probe_camera.py --device 0
    python3 tools/probe_camera.py --device 0 --show            # 有显示器时可看实时画面
    python3 tools/probe_camera.py --device 0 --fov-ruler-mm 780 --fov-distance-mm 1000

结果会打印到终端，同时写入 ``probe_out/camera_report.json`` 与一张样例帧。
把终端输出（或那个 JSON 文件）整段回传，即可确定部署分辨率与精度上限。

注意
----
做"手动曝光"测试时，**不要改变环境光线**，也不要遮挡镜头；脚本靠比较两种曝光设定下
的画面平均亮度来判断手动曝光是否真的生效。
"""

from __future__ import annotations

import argparse
import json
import math
import platform
import shutil
import statistics
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from itertools import pairwise
from pathlib import Path
from typing import Any

import cv2

#: 圆柱真实尺寸（mm），用于把 f_px 换算成"每个距离上的成像高度"
CYLINDER_HEIGHT_MM = 100.0
CYLINDER_DIAMETER_MM = 50.0

#: 精度速查表的距离档（mm），与需求文档 2.3 节一致
DISTANCE_STEPS_MM = (300, 500, 800, 1000, 1200, 1500)

#: 需要从 cv2 读取的属性名（不是所有摄像头都支持，读到 0/-1 属正常）
CONTROL_PROPS = (
    "FRAME_WIDTH",
    "FRAME_HEIGHT",
    "FPS",
    "FOURCC",
    "BRIGHTNESS",
    "CONTRAST",
    "SATURATION",
    "GAIN",
    "EXPOSURE",
    "AUTO_EXPOSURE",
    "AUTO_WB",
    "WB_TEMPERATURE",
    "FOCUS",
    "AUTOFOCUS",
    "BUFFERSIZE",
)


@dataclass
class CaptureAttempt:
    """一次"设置分辨率/格式并读回"的尝试结果。"""

    label: str
    requested_fourcc: str
    requested_size: tuple[int, int]
    opened: bool
    actual_size: tuple[int, int]
    actual_fourcc: str
    reported_fps: float
    measured_fps: float
    frame_interval_jitter_ms: float
    note: str = ""


def parse_args() -> argparse.Namespace:
    """解析命令行参数。"""
    parser = argparse.ArgumentParser(
        description="RDK X5 摄像头参数实测工具（输出分辨率/帧率/曝光能力/视场角）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--device", default="0", help="摄像头索引或设备节点，如 0 或 /dev/video0")
    parser.add_argument("--width", type=int, default=1280, help="首选分辨率宽度")
    parser.add_argument("--height", type=int, default=720, help="首选分辨率高度")
    parser.add_argument("--fourcc", default="MJPG", help="首选像素格式（MJPG / YUYV）")
    parser.add_argument("--frames", type=int, default=120, help="每个配置用于测帧率的帧数")
    parser.add_argument("--outdir", default="probe_out", help="报告与样例帧的输出目录")
    parser.add_argument("--show", action="store_true", help="弹出预览窗口（需要显示器）")
    parser.add_argument(
        "--fov-ruler-mm",
        type=float,
        default=None,
        help="视场角实测：画面左右边缘在直尺上覆盖的宽度（mm）",
    )
    parser.add_argument(
        "--fov-distance-mm",
        type=float,
        default=1000.0,
        help="视场角实测：直尺到镜头的距离（mm）",
    )
    return parser.parse_args()


def fourcc_to_text(value: float) -> str:
    """把 cv2 返回的 FOURCC 数值转成可读的 4 字符串，如 MJPG。"""
    code = int(value)
    chars = [chr((code >> (8 * index)) & 0xFF) for index in range(4)]
    text = "".join(char if 32 <= ord(char) < 127 else "?" for char in chars)
    return text if text.strip("?") else f"<{code}>"


def fourcc_value(text: str) -> int:
    """把 'MJPG' 转成 CAP_PROP_FOURCC 需要的 32 位整数。

    不使用 cv2.VideoWriter_fourcc：该函数在 OpenCV 5.x 中已被移除，手工编码
    可同时兼容本机 5.x 与 X5 板上自带的 4.x（项目编码约定，见 README）。
    """
    value = 0
    for index, char in enumerate(text[:4].ljust(4)):
        value |= ord(char) << (8 * index)
    return value


def open_capture(source: str) -> cv2.VideoCapture:
    """按平台选择后端打开摄像头（Linux 上强制使用 V4L2）。"""
    if platform.system() == "Linux":
        return cv2.VideoCapture(source, cv2.CAP_V4L2)
    return cv2.VideoCapture(int(source) if source.isdigit() else source)


def collect_v4l2_info(device: str) -> dict[str, str]:
    """调用 v4l2-ctl 收集设备能力（未安装 v4l-utils 时给出提示）。"""
    if platform.system() != "Linux":
        return {"available": "否（非 Linux 系统）"}
    if shutil.which("v4l2-ctl") is None:
        return {"available": "否", "hint": "安装命令：sudo apt install -y v4l-utils"}

    commands = {
        "list_devices": ["v4l2-ctl", "--list-devices"],
        "formats": ["v4l2-ctl", "-d", device, "--list-formats-ext"],
        "controls": ["v4l2-ctl", "-d", device, "--list-ctrls"],
    }
    info: dict[str, str] = {"available": "是"}
    for key, command in commands.items():
        try:
            completed = subprocess.run(command, capture_output=True, text=True, timeout=20)
        except (OSError, subprocess.SubprocessError) as error:  # pragma: no cover - 环境相关
            info[key] = f"<执行失败：{error}>"
            continue
        info[key] = (completed.stdout or completed.stderr).strip() or "<无输出>"
    return info


def read_controls(capture: cv2.VideoCapture) -> dict[str, float]:
    """读取一组相机属性；读不到时返回 -1，不代表失败。"""
    values: dict[str, float] = {}
    for name in CONTROL_PROPS:
        prop = getattr(cv2, f"CAP_PROP_{name}", None)
        if prop is None:
            continue
        try:
            values[name] = round(float(capture.get(prop)), 4)
        except cv2.error:  # pragma: no cover - 设备相关
            values[name] = -1.0
    return values


def read_frames(capture: cv2.VideoCapture, count: int) -> list[Any]:
    """连续读取若干帧，返回成功读到的帧列表。"""
    frames: list[Any] = []
    for _ in range(count):
        ok, frame = capture.read()
        if not ok:
            break
        frames.append(frame)
    return frames


def measure_fps(capture: cv2.VideoCapture, frames: int) -> tuple[float, float]:
    """实测帧率，返回 (平均FPS, 帧间隔标准差ms)。"""
    read_frames(capture, 10)  # 预热，丢弃自动曝光收敛阶段
    timestamps: list[float] = []
    for _ in range(frames):
        ok, _frame = capture.read()
        if not ok:
            break
        timestamps.append(time.perf_counter())
    if len(timestamps) < 3:
        return 0.0, 0.0
    intervals = [later - earlier for earlier, later in pairwise(timestamps)]
    mean_interval = statistics.fmean(intervals)
    if mean_interval <= 0:
        return 0.0, 0.0
    return 1.0 / mean_interval, statistics.pstdev(intervals) * 1000.0


def mean_luma(frames: list[Any]) -> float:
    """一组帧的平均亮度（0~255）。"""
    if not frames:
        return -1.0
    values = [float(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).mean()) for frame in frames]
    return round(statistics.fmean(values), 2)


def try_capture(
    source: str,
    fourcc: str,
    width: int,
    height: int,
    frames: int,
) -> CaptureAttempt:
    """尝试一个分辨率/格式组合，返回实际生效的参数与实测帧率。"""
    label = f"{fourcc or '默认'} {width}x{height}"
    capture = open_capture(source)
    if not capture.isOpened():
        capture.release()
        return CaptureAttempt(
            label=label,
            requested_fourcc=fourcc,
            requested_size=(width, height),
            opened=False,
            actual_size=(0, 0),
            actual_fourcc="",
            reported_fps=0.0,
            measured_fps=0.0,
            frame_interval_jitter_ms=0.0,
            note="无法打开该组合",
        )

    if fourcc:
        capture.set(cv2.CAP_PROP_FOURCC, fourcc_value(fourcc))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))

    actual_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fourcc = fourcc_to_text(capture.get(cv2.CAP_PROP_FOURCC))
    reported_fps = round(float(capture.get(cv2.CAP_PROP_FPS)), 2)
    measured_fps, jitter = measure_fps(capture, frames)
    capture.release()

    return CaptureAttempt(
        label=label,
        requested_fourcc=fourcc,
        requested_size=(width, height),
        opened=True,
        actual_size=(actual_width, actual_height),
        actual_fourcc=actual_fourcc,
        reported_fps=reported_fps,
        measured_fps=round(measured_fps, 2),
        frame_interval_jitter_ms=round(jitter, 2),
    )


def probe_manual_exposure(capture: cv2.VideoCapture, frames: int = 20) -> dict[str, Any]:
    """用"两种曝光设定下亮度是否明显不同"来判断手动曝光是否真的生效。

    仅比较亮度，不假设各模组的曝光单位，因此对不同摄像头都适用。
    """
    result: dict[str, Any] = {}
    reading_before = round(float(capture.get(cv2.CAP_PROP_EXPOSURE)), 3)

    # V4L2 后端：1 = 手动，3 = 光圈优先；部分后端用 0.25 / 0.75
    capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1.0)
    manual_flag_readback = round(float(capture.get(cv2.CAP_PROP_AUTO_EXPOSURE)), 3)
    result["auto_exposure_flag_set_to"] = 1.0
    result["auto_exposure_flag_readback"] = manual_flag_readback

    base = float(capture.get(cv2.CAP_PROP_EXPOSURE))
    if base <= 0:
        base = 100.0
    result["exposure_before"] = reading_before
    result["exposure_base_for_test"] = round(base, 3)

    low_target = max(base * 0.25, 1.0)
    high_target = base * 4.0
    capture.set(cv2.CAP_PROP_EXPOSURE, low_target)
    low_readback = round(float(capture.get(cv2.CAP_PROP_EXPOSURE)), 3)
    low_luma = mean_luma(read_frames(capture, frames))

    capture.set(cv2.CAP_PROP_EXPOSURE, high_target)
    high_readback = round(float(capture.get(cv2.CAP_PROP_EXPOSURE)), 3)
    high_luma = mean_luma(read_frames(capture, frames))

    result["low_exposure"] = {
        "target": round(low_target, 3),
        "readback": low_readback,
        "luma": low_luma,
    }
    result["high_exposure"] = {
        "target": round(high_target, 3),
        "readback": high_readback,
        "luma": high_luma,
    }

    if low_luma < 0 or high_luma < 0:
        result["manual_exposure_supported"] = "无法判断（读不到画面）"
    else:
        delta = abs(high_luma - low_luma)
        result["luma_delta"] = round(delta, 2)
        result["manual_exposure_supported"] = "是" if delta >= 15.0 else "否/存疑"
        result["verdict_note"] = (
            "亮度随曝光设定明显变化 → 手动曝光生效"
            if delta >= 15.0
            else "亮度几乎不变 → 可能不支持手动曝光，或环境光过强导致画面饱和"
        )
    return result


def probe_auto_wb(capture: cv2.VideoCapture, frames: int = 15) -> dict[str, Any]:
    """检查自动白平衡能否关闭。"""
    result: dict[str, Any] = {"auto_wb_before": round(float(capture.get(cv2.CAP_PROP_AUTO_WB)), 3)}
    capture.set(cv2.CAP_PROP_AUTO_WB, 0.0)
    result["auto_wb_after_set_0"] = round(float(capture.get(cv2.CAP_PROP_AUTO_WB)), 3)
    result["auto_wb_supported"] = "是" if result["auto_wb_after_set_0"] == 0.0 else "否/存疑"
    read_frames(capture, frames)
    return result


def compute_fov(
    ruler_width_mm: float, ruler_distance_mm: float, image_width_px: int
) -> dict[str, float]:
    """由卷尺实测宽度反算水平视场角与焦距像素值。"""
    fov_rad = 2.0 * math.atan(ruler_width_mm / (2.0 * ruler_distance_mm))
    f_px = (image_width_px / 2.0) / math.tan(fov_rad / 2.0)
    return {
        "ruler_width_mm": ruler_width_mm,
        "ruler_distance_mm": ruler_distance_mm,
        "fov_horizontal_deg": round(math.degrees(fov_rad), 2),
        "f_px": round(f_px, 2),
    }


def compute_fov_with_height(
    ruler_width_mm: float,
    ruler_distance_mm: float,
    image_width_px: int,
    image_height_px: int,
) -> dict[str, float]:
    """在水平视场角基础上补算垂直视场角（假设像素为方形）。"""
    base = compute_fov(ruler_width_mm, ruler_distance_mm, image_width_px)
    f_px = base["f_px"]
    fov_v_rad = 2.0 * math.atan((image_height_px / 2.0) / f_px)
    base["fov_vertical_deg"] = round(math.degrees(fov_v_rad), 2)
    return base


def distance_table(
    f_px: float, real_height_mm: float = CYLINDER_HEIGHT_MM
) -> list[dict[str, float]]:
    """给定 f_px，输出各距离下圆柱的成像高度与 1 像素误差（对应文档 3.2 节）。"""
    rows: list[dict[str, float]] = []
    for distance in DISTANCE_STEPS_MM:
        height_px = f_px * real_height_mm / distance
        mm_per_px = distance * distance / (f_px * real_height_mm)
        rows.append(
            {
                "distance_mm": float(distance),
                "cyl_height_px": round(height_px, 1),
                "cyl_width_px": round(f_px * CYLINDER_DIAMETER_MM / distance, 1),
                "one_pixel_error_mm": round(mm_per_px, 1),
            }
        )
    return rows


def build_candidate_list(fourcc: str, width: int, height: int) -> list[tuple[str, int, int]]:
    """生成待测组合：用户指定的优先，其后是常用回退组合。"""
    candidates: list[tuple[str, int, int]] = [(fourcc, width, height)]
    fallbacks = [("MJPG", 640, 480), ("YUYV", 640, 480), ("", width, height), ("", 640, 480)]
    for item in fallbacks:
        if item not in candidates:
            candidates.append(item)
    return candidates


def force_utf8_output() -> None:
    """避免 Windows 终端下中文输出乱码（在 X5 上无副作用）。"""
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is not None:
            reconfigure(encoding="utf-8", errors="replace")


def print_section(title: str) -> None:
    """打印分节标题。"""
    print()
    print("=" * 72)
    print(title)
    print("=" * 72)


def main() -> int:
    """脚本入口。"""
    force_utf8_output()
    args = parse_args()
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    report: dict[str, Any] = {
        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "host": {
            "platform": platform.platform(),
            "machine": platform.machine(),
            "python": sys.version.split()[0],
            "opencv": cv2.__version__,
        },
        "args": vars(args),
    }

    print_section("1. 主机与 OpenCV 版本")
    print(f"平台      : {report['host']['platform']} ({report['host']['machine']})")
    print(f"Python    : {report['host']['python']}")
    print(f"OpenCV    : {report['host']['opencv']}  (X5 官方镜像通常为 4.x)")

    print_section("2. v4l2 设备信息")
    v4l2_info = collect_v4l2_info(args.device)
    report["v4l2"] = v4l2_info
    if v4l2_info.get("available") == "是":
        print(v4l2_info.get("formats", "<无输出>"))
        print()
        print(
            "--- 可用控制项（重点关注 auto_exposure / exposure_time_absolute / white_balance_automatic）---"
        )
        print(v4l2_info.get("controls", "<无输出>"))
    else:
        print(v4l2_info)

    print_section("3. 分辨率 / 格式 / 实测帧率")
    attempts: list[CaptureAttempt] = []
    for fourcc, width, height in build_candidate_list(args.fourcc, args.width, args.height):
        attempt = try_capture(args.device, fourcc, width, height, args.frames)
        attempts.append(attempt)
        if not attempt.opened:
            print(f"[失败] {attempt.label}：{attempt.note}")
            continue
        print(
            f"[成功] {attempt.label} -> 实际 {attempt.actual_size[0]}x{attempt.actual_size[1]} "
            f"{attempt.actual_fourcc} | 标称 {attempt.reported_fps} FPS | "
            f"实测 {attempt.measured_fps} FPS | 抖动 {attempt.frame_interval_jitter_ms} ms"
        )
    report["attempts"] = [asdict(item) for item in attempts]

    usable = [item for item in attempts if item.opened and item.measured_fps > 0]
    if not usable:
        print()
        print("!! 没有可用的摄像头配置。请检查：设备号是否正确、摄像头是否被占用、线缆是否插好。")
        print("   Linux 上可用 `ls /dev/video*` 与 `v4l2-ctl --list-devices` 确认设备。")
        write_report(outdir, report)
        return 2

    best = max(
        usable, key=lambda item: (item.actual_size[0] * item.actual_size[1], item.measured_fps)
    )
    print()
    print(
        f">> 综合最优配置：{best.actual_size[0]}x{best.actual_size[1]} {best.actual_fourcc} "
        f"实测 {best.measured_fps} FPS"
    )

    print_section("4. 当前属性读数")
    capture = open_capture(args.device)
    if not capture.isOpened():
        print("无法重新打开摄像头，跳过属性与曝光测试。")
        write_report(outdir, report)
        return 2
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, float(best.actual_size[0]))
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(best.actual_size[1]))

    controls = read_controls(capture)
    report["controls"] = controls
    for name, value in controls.items():
        if name == "FOURCC":
            print(f"{name:<16}: {value} ({fourcc_to_text(value)})")
        else:
            print(f"{name:<16}: {value}")

    print_section("5. 手动曝光 / 固定白平衡能力（测距稳定性的关键）")
    exposure_result = probe_manual_exposure(capture)
    wb_result = probe_auto_wb(capture)
    report["manual_exposure"] = exposure_result
    report["auto_wb"] = wb_result
    print(json.dumps(exposure_result, ensure_ascii=False, indent=2))
    print(json.dumps(wb_result, ensure_ascii=False, indent=2))
    if exposure_result.get("manual_exposure_supported") != "是":
        print()
        print(">> 警告：手动曝光可能不生效。测距会因自动曝光而抖动，建议更换支持固定曝光的模组，")
        print("   或改用固定光源 + 传统视觉的相对尺寸判据（需重新评估精度指标）。")

    print_section("6. 样例帧保存")
    frames = read_frames(capture, 5)
    if frames:
        sample_path = outdir / "sample_frame.jpg"
        cv2.imwrite(str(sample_path), frames[-1])
        report["sample_frame"] = str(sample_path)
        print(f"已保存样例帧：{sample_path}（回传时可一并发送，用于判断画质与视场）")

    if args.show:
        print("预览窗口：按 q 退出。")
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            cv2.imshow("probe_camera (press q to quit)", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        cv2.destroyAllWindows()
    capture.release()

    print_section("7. 视场角与焦距（决定测距精度上限）")
    if args.fov_ruler_mm is None:
        print("未提供 --fov-ruler-mm，跳过视场角计算。实测方法：")
        print(f"  1) 把钢卷尺放在镜头正前方 {args.fov_distance_mm:.0f} mm 处，尺面与光轴垂直；")
        print("  2) 拍照，读出画面左右边缘在尺上覆盖的宽度 W（mm）；")
        print(f"  3) 重新运行：--fov-ruler-mm W --fov-distance-mm {args.fov_distance_mm:.0f}")
    else:
        width_px = best.actual_size[0]
        height_px = best.actual_size[1]
        fov = compute_fov_with_height(args.fov_ruler_mm, args.fov_distance_mm, width_px, height_px)
        report["fov"] = fov
        print(json.dumps(fov, ensure_ascii=False, indent=2))
        table = distance_table(fov["f_px"])
        report["distance_table"] = table
        print()
        print(
            f"按 f_px={fov['f_px']:.0f}、圆柱高 {CYLINDER_HEIGHT_MM:.0f} mm 推导的测距精度速查表："
        )
        print(f"{'距离(mm)':>10} {'成像高(px)':>12} {'成像宽(px)':>12} {'1像素误差(mm)':>14}")
        for row in table:
            print(
                f"{row['distance_mm']:>10.0f} {row['cyl_height_px']:>12.1f} "
                f"{row['cyl_width_px']:>12.1f} {row['one_pixel_error_mm']:>14.1f}"
            )

    report_path = write_report(outdir, report)
    print_section("完成")
    print(f"报告文件：{report_path}")
    print("请把终端输出（或该 JSON 文件）整段回传，用于关闭需求文档中的 Q-02 / R-12。")
    return 0


def write_report(outdir: Path, report: dict[str, Any]) -> Path:
    """把报告写入 JSON 文件。"""
    path = outdir / "camera_report.json"
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


if __name__ == "__main__":
    raise SystemExit(main())
