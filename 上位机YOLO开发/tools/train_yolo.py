"""train_yolo.py — 训练黑柱检测模型（单类 ``black_cylinder``）

在**训练专用 venv** 里跑（``.venv-train``，见 ``tools/setup_train_env.ps1``）：

    .venv-train\\Scripts\\python.exe tools\\train_yolo.py --data "capture_data\\障碍物标注数据集1_fixed\\data.yaml" --epochs 200

默认参数（需求方 2026-09-21 指定）：``yolo11n`` / ``imgsz 640`` / ``batch 16`` / ``epochs 200``。

脚本做的事：
  1. 自检数据（数据集体检 + 中文路径能不能读 —— 我们踩过 OpenCV 5 的坑）；
  2. 训练（ultralytics 原生进度条，每轮打印指标）；
  3. 训完**在 test 集上再评估一次**并打印最终指标；
  4. 打印产物位置（best.pt / results.csv / 混淆矩阵）和**下一步命令**（ONNX 导出）。
"""

from __future__ import annotations

import argparse
import glob
import sys
from pathlib import Path

DEFAULT_DATA = "capture_data/障碍物标注数据集1_fixed/data.yaml"


class TeeLog:
    """把 stdout 同时写进 UTF-8 日志文件。

    为什么：PowerShell 的 `Tee-Object` 在 PS 5.1 里按 UTF-16 写文件、还会因为控制台编码
    把中文变成乱码（2026-09-22 实测）。Python 自己写文件最可靠，日志永远是干净 UTF-8。
    """

    def __init__(self, path: Path) -> None:
        self.file = path.open("w", encoding="utf-8")
        self.stdout = sys.stdout

    def write(self, text: str) -> None:
        self.stdout.write(text)
        self.file.write(text)
        self.file.flush()

    def flush(self) -> None:
        self.stdout.flush()
        self.file.flush()


def banner(text: str) -> None:
    """打一条醒目的分隔线（窗口里看进度时好找）。"""
    print()
    print("=" * 74)
    print("  %s" % text)
    print("=" * 74, flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description="训练黑柱检测模型（单类）")
    parser.add_argument("--data", default=DEFAULT_DATA, help="data.yaml 路径")
    parser.add_argument("--model", default="", help="预训练权重；默认用 models/weights/yolo11n.pt")
    parser.add_argument("--epochs", type=int, default=200)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument(
        "--device", default="auto", help="auto=有显卡就用显卡；0=第一块 GPU；cpu=用 CPU"
    )
    parser.add_argument("--name", default="cyl_v1", help="本次训练的名字（产物目录名）")
    parser.add_argument("--project", default="runs/detect")
    parser.add_argument("--no-cache", action="store_true", help="不用内存缓存（默认缓存，264 张很快）")
    parser.add_argument("--patience", type=int, default=50, help="多少轮没提升就早停")
    args = parser.parse_args()

    root = Path(__file__).resolve().parent.parent
    # 日志：stdout 同时写进 doc/train_py.log（UTF-8，不受控制台编码影响）
    tee = TeeLog(root / "doc" / "train_py.log")
    sys.stdout = tee
    data = Path(args.data)
    if not data.is_absolute():
        data = root / args.data
    if not data.exists():
        print("找不到 data.yaml：%s" % data)
        return 1

    banner("训练黑柱检测模型 · 参数一览")
    print("数据      : %s" % data)
    print("模型      : %s" % (args.model or "models/weights/yolo11n.pt（缺失则从零训练）"))
    print("轮数      : %d　imgsz=%d　batch=%d　workers=%d　device=%s" % (
        args.epochs, args.imgsz, args.batch, args.workers, args.device
    ))
    print("产物目录  : %s" % (root / args.project / args.name))

    # ---- 依赖与数据自检 ----
    try:
        import cv2
        import torch
        from ultralytics import YOLO
    except ImportError as error:
        print("\n缺依赖：%s" % error)
        print("请先跑 tools\\setup_train_env.ps1 部署训练环境（.venv-train）")
        return 1

    banner("环境自检")
    print("torch       : %s｜CUDA 可用: %s" % (
        torch.__version__,
        torch.cuda.get_device_name(0) if torch.cuda.is_available() else "否（会用 CPU，慢很多）",
    ))
    print("opencv      : %s" % cv2.__version__)
    if cv2.__version__.split(".")[0] >= "5":
        print("⚠ opencv 5 读不了含中文的绝对路径（本机实测），建议装 opencv-python<5", flush=True)

    # ---- 训练设备：auto 时自己判断，**绝不因为没显卡就直接崩** ----
    device = args.device
    if device == "auto":
        device = "0" if torch.cuda.is_available() else "cpu"
    if device != "cpu" and not torch.cuda.is_available():
        print()
        print("⚠ 指定了 GPU（device=%s）但 CUDA 不可用 —— 自动改用 CPU。" % device)
        print("  想用显卡：跑 tools\\setup_train_env.ps1 装 CUDA 版 torch（PyPI/国内镜像给的是 CPU 版）。")
        print("  CPU 训练 200 epochs 可能要几小时，建议把 --epochs 调小先看效果。", flush=True)
        device = "cpu"
    print("实际设备    : %s" % device)

    image_dir = data.parent / "images" / "train"
    samples = sorted(glob.glob(str(image_dir / "*.jpg")))
    if not samples:
        print("数据集中没有训练图片：%s" % image_dir)
        return 1
    probe = cv2.imread(samples[0])
    print("读中文路径  : %s（%s）" % (
        "OK" if probe is not None else "**失败 —— 训练会读不到图，请检查 opencv 版本**",
        Path(samples[0]).name,
    ))
    if probe is None:
        return 1

    counts = {split: len(glob.glob(str(data.parent / "images" / split / "*.jpg")))
              for split in ("train", "val", "test")}
    print("数据集      : train %d / val %d / test %d" % (
        counts["train"], counts["val"], counts["test"]
    ))

    # ---- 选权重 ----
    model_source = args.model
    if not model_source:
        candidate = root / "models" / "weights" / "yolo11n.pt"
        model_source = str(candidate) if candidate.exists() else "yolo11n.yaml"
        if model_source.endswith(".yaml"):
            print("\n⚠ 没找到 models/weights/yolo11n.pt → **从零训练**，264 张数据下精度会明显差。")
            print("  可以另开一个窗口重下：curl -L -o models\\weights\\yolo11n.pt "
                  "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt", flush=True)

    banner("开始训练（进度条与每轮指标就打在下面）")
    print("日志同时写入：%s（UTF-8，不受控制台编码影响）" % (root / "doc" / "train_py.log"), flush=True)
    model = YOLO(model_source)
    model.train(
        data=str(data),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        workers=args.workers,
        device=device,
        project=str(root / args.project),
        name=args.name,
        exist_ok=True,  # 同名目录直接覆盖；否则 ultralytics 会建 cyl_v12、cyl_v13… 越练越乱
        cache=not args.no_cache,
        patience=args.patience,
        seed=0,
        plots=True,
        val=True,
        verbose=True,
    )

    banner("训练结束 —— 在 test 集上做最终评估")
    metrics = model.val(split="test")
    try:
        map50 = float(metrics.box.map50)
        map5095 = float(metrics.box.map)
        precision = float(metrics.box.mp)
        recall = float(metrics.box.mr)
    except Exception:  # 指标取不到也别让脚本炸掉
        map50 = map5095 = precision = recall = float("nan")
    print("mAP@50      : %.4f" % map50)
    print("mAP@50-95   : %.4f" % map5095)
    print("precision   : %.4f" % precision)
    print("recall      : %.4f" % recall)

    trainer = getattr(model, "trainer", None)
    save_dir_text = getattr(trainer, "save_dir", None) if trainer is not None else None
    save_dir = Path(save_dir_text) if save_dir_text else None
    banner("产物与下一步")
    print("训练产物目录: %s" % (save_dir or (root / args.project / args.name)))
    if save_dir:
        for name in ("weights/best.pt", "weights/last.pt", "results.csv", "confusion_matrix.png", "val_batch0_pred.jpg"):
            path = save_dir / name
            print("   %-28s %s" % (name, "有" if path.exists() else "-"))
    print()
    print("下一步（导出 ONNX → int8 量化 → 上板验证）：")
    print("  .venv-train\\Scripts\\python.exe -c \"from ultralytics import YOLO; "
          "YOLO(r'%s').export(format='onnx', opset=11, imgsz=640)\"" % (
              (save_dir / "weights" / "best.pt") if save_dir else "runs/detect/cyl_v1/weights/best.pt"
          ))
    print("  量化与上板步骤见 doc/toolchain_setup.md 第七章（链路已用官方 yolo11n 验证过）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
