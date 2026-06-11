"""
机械臂客户端工厂

将 airbot_play（一代臂，6 DOF）与 airbot_p7（二代臂，7 DOF）两种产品的
SDK 客户端通过统一接口暴露给上层标定 / 采集模块，避免硬编码导入。

两个底层实现：
- :class:`airbot_calib.sdk_client.ArmSDKClient` —— airbot_play
- :class:`airbot_calib.p7_sdk_client.ArmP7SDKClient` —— airbot_p7

它们方法名与字段已对齐，所以上层只需通过 :func:`create_arm_client` 拿到
``ArmClient`` 协议对象即可，无需关心具体产品。
"""

from __future__ import annotations

import os
from typing import Any, Literal, Protocol, runtime_checkable

ProductName = Literal["airbot_play", "airbot_p7"]

PRODUCT_DOF: dict[ProductName, int] = {
    "airbot_play": 6,
    "airbot_p7": 7,
}

PRODUCT_LABELS: dict[ProductName, str] = {
    "airbot_play": "airbot_play (6 DOF)",
    "airbot_p7": "airbot_p7 (7 DOF)",
}

PRODUCT_CHOICES: tuple[ProductName, ...] = ("airbot_play", "airbot_p7")


def _append_no_proxy_host(host: str) -> None:
    """确保机械臂 SDK 连接不会被系统代理劫持。

    gRPC 会读取 ``http_proxy`` / ``https_proxy`` / ``no_proxy`` 等环境变量。
    机械臂通常在局域网 IP 上，若未加入 no_proxy，连接可能被发到本机代理后超时。
    """
    host = host.strip()
    if not host:
        return

    additions = [host]
    if host not in {"localhost", "127.0.0.1", "::1"}:
        additions.extend(["localhost", "127.0.0.1"])

    for key in ("NO_PROXY", "no_proxy"):
        existing = os.environ.get(key, "")
        parts = [item.strip() for item in existing.split(",") if item.strip()]
        for item in additions:
            if item not in parts:
                parts.append(item)
        os.environ[key] = ",".join(parts)


@runtime_checkable
class ArmClient(Protocol):
    """统一机械臂客户端协议（airbot_play / airbot_p7 共用）"""

    arm_dof: int

    def connect(self, acquire_control: bool = True) -> bool:
        ...

    def disconnect(self) -> None:
        ...

    def is_connected(self) -> bool:
        ...

    def move_joint(
        self,
        positions: list[float],
        mode: str = "PTP",
        velocities: list[float] | None = None,
        efforts: list[float] | None = None,
        blocking: bool = False,
    ) -> bool:
        ...

    def get_joint_state(self) -> Any:
        ...

    def move_end_pose(
        self,
        position: list[float],
        quaternion: list[float],
        mode: str = "PTP",
        blocking: bool = False,
    ) -> bool:
        ...

    def move_end_pose_linear(
        self,
        position: list[float],
        quaternion: list[float],
        blocking: bool = False,
    ) -> bool:
        ...

    def get_end_pose(self) -> tuple[list[float], list[float]] | None:
        ...

    def enter_gravity_compensation(self) -> bool:
        ...

    def exit_gravity_compensation(self) -> bool:
        ...


def create_arm_client(
    product: ProductName,
    host: str = "localhost",
    port: int = 50051,
) -> ArmClient:
    """根据产品名构造对应的机械臂客户端

    Args:
        product: 产品名，``"airbot_play"`` 或 ``"airbot_p7"``
        host: SDK 服务地址
        port: SDK 服务端口

    Returns:
        实现 :class:`ArmClient` 协议的客户端对象

    Raises:
        ValueError: 未知产品名
        ImportError: 对应底层 SDK 包未安装
    """
    _append_no_proxy_host(host)

    if product == "airbot_play":
        from .sdk_client.airbot_play import ArmSDKClient

        return ArmSDKClient(host=host, port=port)
    if product == "airbot_p7":
        from .sdk_client.airbot_p7 import ArmP7SDKClient

        return ArmP7SDKClient(host=host, port=port)
    raise ValueError(f"未知机械臂产品: {product!r}（支持: {', '.join(PRODUCT_CHOICES)}）")


def validate_joint_pose_length(
    pose: list[float],
    product: ProductName,
    field_name: str = "init_joint_pose",
) -> None:
    """按所选产品 DOF 校验关节位姿长度

    Args:
        pose: 关节角列表
        product: 当前产品
        field_name: 出错时报告的字段名

    Raises:
        ValueError: 长度与 DOF 不一致
    """
    expected = PRODUCT_DOF[product]
    if len(pose) != expected:
        raise ValueError(f"{field_name} 长度与 {product} DOF 不一致：" f"期望 {expected}，实际 {len(pose)}")
