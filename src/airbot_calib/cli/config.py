"""
配置加载与解析

集中放：
- ``set_config_path`` / ``load_config`` —— 入口
- ``_load_default_config`` —— 包内默认 YAML 回退
- ``_resolve_arm_endpoint`` / ``_resolve_init_joint_pose`` / ``_config_default_product``
  —— 把多形态字段（per-product dict / 旧 list）按当前产品解析、校验。
"""

from __future__ import annotations

import importlib.resources as pkg_resources
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import yaml

from airbot_calib.arm import (
    PRODUCT_CHOICES,
    ProductName,
    get_current_arm_endpoint,
    validate_joint_pose_length,
)

_CONFIG_PATH: str | None = None
_PROJECT_ROOT = Path(__file__).resolve().parents[3]


def set_config_path(config_path: str | None) -> None:
    """设置全局配置路径；为空时使用包内默认配置。"""
    global _CONFIG_PATH
    _CONFIG_PATH = config_path


def _load_default_config() -> dict:
    """加载默认配置：优先包内 default_calib_config.yaml，失败时回退内置字典。"""
    try:
        bundled = pkg_resources.files("airbot_calib").joinpath("default_calib_config.yaml")
        if bundled.is_file():
            with bundled.open("r", encoding="utf-8") as f:
                return yaml.safe_load(f)
    except Exception:
        pass

    # 最终回退（仅在包内默认配置不可用时触发）
    return {
        "arm": {
            "product": "airbot_play",
            "airbot_play": {"host": "localhost", "port": 50051},
            "airbot_p7": {"host": "192.168.25.203", "port": 50071},
        },
        "intrinsic": {
            "pattern_size": [8, 11],
            "square_size": 0.020,
            "board_type": "chessboard",
            "image_format": "png",
            "image_size": [1280, 720],
            "min_images": 50,
            "show_corners": True,
            "init_joint_pose": None,
            "angle_span": 20,
            "trans_span": 0.1,
            "output_dir_hand": "intrinsic_hand",
            "output_dir_out_of_hand": "intrinsic_out_of_hand",
        },
        "extrinsic": {
            "marker_length": 0.078,
            "marker_dict": "DICT_ARUCO_ORIGINAL",
            "hand_in_eye": {
                "marker_dict": "DICT_6X6_250",
                "marker_id": 0,
                "sample_counts": 17,
                "angle_span": 20,
                "trans_span": 0.1,
                "init_joint_pose": None,
                "sample_frames": 60,
                "intrinsic_file": "",
            },
            "hand_out_eye": {
                "marker_length": 0.078,
                "marker_dict": "DICT_6X6_250",
                "marker_id": 0,
                "board_to_end_mm": {
                    "airbot_play": [8, 0, 0],
                    "airbot_p7": [19.53, 0, 0],
                },
                "init_joint_pose": None,
                "dist_recommended_min": 0.2,
                "dist_recommended_max": 0.5,
                "intrinsic_file": "",
                "camera_source": "realsense",
            },
        },
    }


def load_config(config_path: str | None = None) -> dict:
    """加载标定配置文件，文件缺失时回退包内默认。"""
    raw_path = config_path if config_path is not None else _CONFIG_PATH
    if raw_path is None:
        return _load_default_config()

    config_file = Path(raw_path)
    if not config_file.exists():
        print(f"警告: 配置文件不存在: {config_file}")
        print("将使用包内默认配置")
        return _load_default_config()

    with open(config_file, encoding="utf-8") as f:
        return yaml.safe_load(f)


@contextmanager
def config_file_path_context(
    config_path: str | None = None,
    field_name: str = "配置文件",
) -> Iterator[Path]:
    """返回可直接传给子模块的配置文件路径。

    外部 ``config/calib_config.yaml`` 不存在时，CLI 的 ``load_config()`` 会读取包内
    默认配置；抓取模块仍需要一个真实 YAML 文件路径，所以这里把包内默认配置资源
    暴露为临时有效的文件路径。
    """
    raw_path = config_path if config_path is not None else _CONFIG_PATH
    if raw_path is None:
        bundled = pkg_resources.files("airbot_calib").joinpath("default_calib_config.yaml")
        if not bundled.is_file():
            raise FileNotFoundError(f"包内默认配置文件不存在: {bundled}")
        with pkg_resources.as_file(bundled) as bundled_path:
            yield Path(bundled_path)
        return

    resolved = _resolve_path_on_this_machine(raw_path)
    if resolved.is_file():
        yield resolved
        return
    if resolved.exists():
        raise FileNotFoundError(f"{field_name} 不是文件: {resolved}")

    print(f"警告: {field_name} 不存在: {resolved}")
    bundled = pkg_resources.files("airbot_calib").joinpath("default_calib_config.yaml")
    if not bundled.is_file():
        raise FileNotFoundError(f"包内默认配置文件不存在: {bundled}")

    with pkg_resources.as_file(bundled) as bundled_path:
        print(f"将使用包内默认配置文件: {bundled_path}")
        yield Path(bundled_path)


def _resolve_arm_endpoint(
    config: dict,
    product: ProductName,
    prefer_context: bool = True,
) -> tuple[str, int]:
    """读取所选产品的 host / port。

    交互模式选择产品后会把用户确认过的地址写入 arm_context；后续步骤优先使用
    这个会话级地址。需要显示 YAML 默认值时可传 ``prefer_context=False``。
    """
    if prefer_context:
        endpoint = get_current_arm_endpoint(product)
        if endpoint is not None:
            return endpoint

    arm_cfg = (config.get("arm") or {}).get(product) or {}
    host = str(arm_cfg.get("host", "localhost"))
    port = int(arm_cfg.get("port", 50051))
    return host, port


def _resolve_init_joint_pose(
    section: dict,
    product: ProductName,
    field: str = "init_joint_pose",
) -> list[float] | None:
    """从配置节里取出当前产品的 init_joint_pose。

    支持两种写法（向后兼容）：
    - dict 形式：``{airbot_play: [...6...], airbot_p7: [...7...]}``
    - 旧 list 形式：``[...]``

    取到后会按 ``PRODUCT_DOF[product]`` 校验长度，错则抛 ``ValueError``。
    返回 ``None`` 表示未配置（调用方决定要不要拒绝）。
    """
    raw = section.get(field)
    if raw is None:
        return None
    if isinstance(raw, dict):
        per_product = raw.get(product)
        if per_product is None:
            return None
        pose = list(per_product)
    elif isinstance(raw, (list, tuple)):
        pose = list(raw)
    else:
        raise ValueError(f"{field} 应为 list 或 dict，实际为 {type(raw).__name__}")
    validate_joint_pose_length(pose, product, field_name=f"{field}({product})")
    return pose


def _resolve_intrinsic_file(section: dict, field: str = "intrinsic_file") -> str | None:
    """从配置节读取可选的内参文件路径。

    支持绝对路径，也支持相对当前工作目录的路径；
    若字段缺失/空字符串/文件不存在，返回 ``None`` 并打印警告（仅在显式配置但找不到时）。
    """
    raw = section.get(field)
    if raw is None:
        return None
    raw_str = str(raw).strip()
    if not raw_str:
        return None

    path = _resolve_path_on_this_machine(raw_str)

    if not path.exists():
        print(f"警告: 配置中 {field}={raw_str!r} 指向的文件不存在: {path}（将忽略此配置）")
        return None
    return str(path)


def _resolve_existing_file_path(raw: str | None, field_name: str = "文件") -> str | None:
    """解析用户/CLI 输入的文件路径，支持 ``~``、绝对路径和项目内相对路径。"""
    if raw is None:
        return None
    raw_str = str(raw).strip()
    if not raw_str:
        return None

    path = _resolve_path_on_this_machine(raw_str)

    if not path.exists():
        print(f"警告: {field_name} 不存在: {path}")
        return None
    if not path.is_file():
        print(f"警告: {field_name} 不是文件: {path}")
        return None
    return str(path)


def get_config_path() -> str | None:
    """返回当前 CLI 使用的配置路径。"""
    return _CONFIG_PATH


def _resolve_path_on_this_machine(raw_path: str) -> Path:
    """把用户/配置里的路径解析到本机。

    绝对路径按原样展开；相对路径优先按当前运行目录解析，其次按项目根目录解析。
    这样从项目外启动 CLI 时，``results/.../camera_params.txt`` 也能落到本仓库目录。
    """
    path = Path(raw_path).expanduser()
    if path.is_absolute():
        return path

    cwd_candidate = (Path.cwd() / path).resolve()
    if cwd_candidate.exists():
        return cwd_candidate

    project_candidate = (_PROJECT_ROOT / path).resolve()
    if project_candidate.exists():
        return project_candidate

    return project_candidate


def _config_default_product(config: dict) -> ProductName:
    """从 YAML 读取默认产品；未配置或无效时回退 airbot_play。"""
    arm_cfg = config.get("arm") or {}
    product = arm_cfg.get("product", "airbot_play")
    if product not in PRODUCT_CHOICES:
        print(f"警告: 配置中的 arm.product={product!r} 无效，回退到 airbot_play")
        return "airbot_play"
    return product
