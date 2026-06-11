"""
会话内当前机械臂产品选择

单进程内保持当前选中的机械臂产品（airbot_play / airbot_p7），
风格与 :mod:`airbot_calib.utils.resource_path` 的会话目录管理一致。

CLI 进入交互模式时调用 :func:`set_current_product`；
子命令也会在解析 ``--product`` 后写入此处，让下层标定 / 采集模块
统一通过 :func:`get_current_product` 读取，避免到处透传参数。
"""

from __future__ import annotations

from .arm_factory import PRODUCT_CHOICES, ProductName

_current_product: ProductName | None = None
_current_endpoints: dict[ProductName, tuple[str, int]] = {}


def set_current_product(name: ProductName) -> ProductName:
    """设置当前会话使用的机械臂产品"""
    global _current_product
    if name not in PRODUCT_CHOICES:
        raise ValueError(f"未知机械臂产品: {name!r}（支持: {', '.join(PRODUCT_CHOICES)}）")
    _current_product = name
    return _current_product


def get_current_product() -> ProductName | None:
    """获取当前会话产品；尚未设置时返回 ``None``"""
    return _current_product


def require_current_product() -> ProductName:
    """获取当前产品，未设置时抛错（用于必须先选产品的入口）"""
    if _current_product is None:
        raise RuntimeError("尚未选择机械臂产品，请先调用 set_current_product()")
    return _current_product


def clear_current_product() -> None:
    """清除当前产品选择"""
    global _current_product
    _current_product = None


def set_current_arm_endpoint(product: ProductName, host: str, port: int) -> tuple[str, int]:
    """设置当前会话中某个产品的 SDK 服务地址"""
    if product not in PRODUCT_CHOICES:
        raise ValueError(f"未知机械臂产品: {product!r}（支持: {', '.join(PRODUCT_CHOICES)}）")
    endpoint = (host, int(port))
    _current_endpoints[product] = endpoint
    return endpoint


def get_current_arm_endpoint(product: ProductName | None = None) -> tuple[str, int] | None:
    """获取当前会话中某个产品的 SDK 服务地址；未设置时返回 ``None``"""
    selected = product or _current_product
    if selected is None:
        return None
    return _current_endpoints.get(selected)


def clear_current_arm_endpoint(product: ProductName | None = None) -> None:
    """清除当前会话中的 SDK 服务地址"""
    if product is None:
        _current_endpoints.clear()
        return
    _current_endpoints.pop(product, None)
