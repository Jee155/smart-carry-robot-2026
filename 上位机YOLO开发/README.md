# obstacle_vision — RDK X5 黑色圆柱障碍物识别与测距

2026 第十五届上海市大学生工程实践与创新能力大赛 暨 2027 第十届国赛 · 智能+工程创新赛道 · **智能搬运**赛项。

赛题规定场地上有**黑色模拟障碍物 φ50×100mm，数量和位置随机抽签放置**。本模块在小车（RDK X5 + 全向轮底盘）
上用摄像头实时发现它，输出**像素中心坐标**、**距离（mm，自相机光心）**与**横向偏移（mm，左正右负）**，
交给路径规划在已标定的田字形灰色车道（宽 400mm）上绕行。

- 需求文档：[`doc/proposal.md`](doc/proposal.md) ← **先读这个**（含赛题原文摘录与既有工程盘点）
- 技术路线：YOLO（BPU 推理，抗干扰检测） + 传统视觉（精确测距）混合方案
- 运行形态：与上位机主程序**同进程**的 Python 模块（**不用 ROS2/TROS**）
- 待确认清单：见需求文档第 13 章

## 与既有工程的关系

| 工程 | 板上路径 | 本机目录 |
| --- | --- | --- |
| 旧版完整工程 | `/root/VisualBot` | `..\整机程序设计\校赛\` |
| 新版（只跑图 + 已嵌入取放料） | `/root/VisualBot2` | `..\整机程序设计\VisualBot2\` |
| **本工程（新）** | `[待定，建议 /root/VisualBot3]` | 本目录 |

需求方决定**只留一套新代码**；但按需求文档 2.5 节的重写边界，串口协议、下位机固件命令集、
相机打开逻辑、圆环/颜色识别库建议**复用而非重写**（重写等于重烧固件，风险极高）。

## 开发环境（本机 Windows，仅用于训练/转换/开发，不参与车上运行）

本机没有系统 Python，环境由 `uv` 在项目内管理（缓存也限制在项目内，不改动系统）。

```powershell
# 激活虚拟环境
.\.venv\Scripts\Activate.ps1

# 已安装：mypy 2.3.1 / ruff 0.16.8 / pytest 9.1.1 / opencv-python / numpy
# 重新安装（如需复现）：
uv pip install --python .\.venv\Scripts\python.exe -r requirements-dev.txt
```

### 代码质量工具

```powershell
# 静态检查 + 自动修复
.\.venv\Scripts\python.exe -m ruff check . --fix

# 格式化
.\.venv\Scripts\python.exe -m ruff format .

# 类型检查
.\.venv\Scripts\python.exe -m mypy .

# 单元测试
.\.venv\Scripts\python.exe -m pytest
```

## 目录规划

```
doc/                 需求文档与标定报告
config/              相机内参/外参、阈值等配置文件
src/                 取流、检测、精测、测距、话题发布
tests/               单元测试
data/raw/            采集的原始图片（不入库）
data/labeled/        标注后的数据集（不入库）
tools/               标定、采集、参数实测等辅助脚本（已含 probe_camera.py）
```

## 现场部署（RDK X5，Ubuntu 22.04 官方镜像）

- 摄像头参数实测：`python3 tools/probe_camera.py --device 0`（详见需求文档附录 B）
- 部署链路：Ultralytics 训练 → ONNX → 地平线 OE 工具链 int8 量化 → `.bin` → BPU 推理
- 模型转换需在 x86 Linux（Windows 上为 WSL2 + Docker）完成

## 编码约定

- **OpenCV 版本差异**：本机 `.venv` 是 OpenCV 5.0，X5 官方镜像自带 4.x。只使用两者都存在的 API，
  例如不要用 `cv2.VideoWriter_fourcc`（5.x 已移除），需要 FOURCC 时用 `tools/probe_camera.py` 里的
  `fourcc_value()` 手工编码。
- 提交前本地必须全绿：`ruff format --check .`、`ruff check .`、`mypy .`、`pytest`（对应需求文档 NFR-09）。
- 注释与文档字符串统一用中文；`pyproject.toml` 已忽略 ruff 的中文全角标点告警（RUF001~RUF003）。

## 摄像头参数实测（部署前第一步）

```bash
python3 tools/probe_camera.py --device 0
python3 tools/probe_camera.py --device 0 --fov-ruler-mm <画面覆盖宽度mm> --fov-distance-mm 1000
```

输出 `probe_out/camera_report.json`（结构化报告）与 `probe_out/sample_frame.jpg`（样例帧），
用于关闭需求文档第 12 章的 Q-02，并判定 R-12（是否支持手动曝光）。
