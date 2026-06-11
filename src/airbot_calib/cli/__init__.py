"""
CLI 子包

把原来的 ``cli.py`` 拆成五个职责模块：

- :mod:`config` —— YAML 加载与字段解析
- :mod:`menu` —— 横幅 / 主菜单 / 产品选择 / 会话目录
- :mod:`prompts` —— 各步骤的多字段问卷
- :mod:`steps` —— step1/2/3/4/5 编排
- :mod:`app` —— argparse + interactive_mode + ``main``

``pyproject.toml`` 的 ``airbot_calib.cli:main`` 通过本文件命中 :func:`main`。
"""

from .app import main

__all__ = ["main"]
