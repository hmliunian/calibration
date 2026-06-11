"""
两种机械臂 SDK 客户端实现

- :mod:`airbot_play` —— 一代臂 ``arm_sdk`` 封装（6 DOF）
- :mod:`airbot_p7` —— 二代臂 ``arm_p7_sdk`` 封装（7 DOF）

通常不直接 import，由 :func:`airbot_calib.arm.create_arm_client` 按产品分发。
本包 ``__init__`` 不主动导入具体 SDK 模块，避免选择二代臂时触发一代臂 SDK
缺失告警，反之亦然。
"""


def __getattr__(name: str):
    """按需导入具体 SDK 客户端，兼容旧的包级导入方式。"""
    if name == "ArmP7SDKClient":
        from . import airbot_p7

        return airbot_p7.ArmP7SDKClient
    if name in {"ArmSDKClient", "SDKJointState", "SDKEEFState"}:
        from . import airbot_play

        return getattr(airbot_play, name)
    raise AttributeError(name)


__all__ = [
    "ArmSDKClient",
    "ArmP7SDKClient",
    "SDKJointState",
    "SDKEEFState",
]
