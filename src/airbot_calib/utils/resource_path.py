"""
资源路径定位器和会话管理

提供会话目录管理功能，每次运行可创建新的 calib_日期时间 文件夹存储标定数据。
"""

import os
from datetime import datetime
from pathlib import Path
from typing import Optional, Union, List

# 全局会话目录（在一次运行中保持一致）
_current_session_dir: Optional[Path] = None


def get_results_base_dir() -> Path:
    """获取 results 基础目录"""
    base = Path.cwd() / "results"
    base.mkdir(parents=True, exist_ok=True)
    return base


def list_session_dirs() -> List[Path]:
    """
    列出所有可用的会话目录（calib_* 文件夹）

    Returns:
        会话目录列表，按修改时间降序排列（最新的在前）
    """
    base = get_results_base_dir()
    sessions = [d for d in base.iterdir() if d.is_dir() and d.name.startswith("calib_")]
    # 按修改时间降序排列
    sessions.sort(key=lambda x: x.stat().st_mtime, reverse=True)
    return sessions


def create_new_session() -> Path:
    """
    创建新的会话目录

    Returns:
        新创建的会话目录路径
    """
    global _current_session_dir
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = get_results_base_dir() / f"calib_{timestamp}"
    session_dir.mkdir(parents=True, exist_ok=True)
    _current_session_dir = session_dir
    return session_dir


def set_current_session(session_dir: Union[str, Path]) -> Path:
    """
    设置当前会话目录

    Args:
        session_dir: 会话目录路径

    Returns:
        设置后的会话目录路径
    """
    global _current_session_dir
    session_dir = Path(session_dir)
    if not session_dir.exists():
        raise FileNotFoundError(f"会话目录不存在: {session_dir}")
    _current_session_dir = session_dir
    return _current_session_dir


def get_current_session() -> Optional[Path]:
    """
    获取当前会话目录

    Returns:
        当前会话目录路径，如果未设置则返回 None
    """
    return _current_session_dir


def get_session_dir(subdir: str = "") -> Path:
    """
    获取当前会话中的子目录

    Args:
        subdir: 子目录名（可选）

    Returns:
        子目录的绝对路径（如果不存在会自动创建）
    """
    if _current_session_dir is None:
        raise RuntimeError("未设置会话目录，请先调用 create_new_session() 或 set_current_session()")

    if subdir:
        data_path = _current_session_dir / subdir
    else:
        data_path = _current_session_dir

    data_path.mkdir(parents=True, exist_ok=True)
    return data_path


def clear_session():
    """清除当前会话设置"""
    global _current_session_dir
    _current_session_dir = None
