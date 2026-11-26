"""工具链自检：确认静态检查、类型检查、测试与视觉依赖可用。

这个文件只验证"开发环境是通的"，不包含任何业务逻辑。
"""

from __future__ import annotations

from importlib.metadata import version

import pytest

#: 开发工具链与本机开发依赖，缺任何一个都会让本地检查无法运行
REQUIRED_PACKAGES = ("mypy", "ruff", "pytest", "opencv-python", "numpy")


@pytest.mark.parametrize("package", REQUIRED_PACKAGES)
def test_required_package_installed(package: str) -> None:
    """每个必需包都能查到版本号。"""
    assert version(package)


def test_opencv_importable() -> None:
    """OpenCV 能正常导入（后续标定与精测模块都依赖它）。"""
    import cv2

    # 本机为 5.x，X5 官方镜像自带 4.x，因此只要求主版本不低于 4
    assert int(cv2.__version__.split(".")[0]) >= 4
