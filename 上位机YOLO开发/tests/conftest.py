"""pytest 配置：把 tools/ 加进 sys.path。

这样测试文件里可以干净地直接 ``import capture_ui``，
而不必在每个测试文件里写 ``sys.path.insert``（那会触发 E402）。
"""

from __future__ import annotations

import sys
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
