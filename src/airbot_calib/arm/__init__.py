"""
机械臂抽象与产品分发

子模块：
- :mod:`arm_factory` —— ``ArmClient`` 协议、``create_arm_client`` 工厂、产品常量
- :mod:`arm_context` —— 进程内当前机械臂产品（airbot_play / airbot_p7）
- :mod:`sdk_client` —— 两种产品的具体 SDK 客户端实现

为方便上层使用，在此重导出常用 API：

    from airbot_calib.arm import create_arm_client, set_current_product, PRODUCT_DOF
"""

from .arm_context import (
    clear_current_arm_endpoint,
    clear_current_product,
    get_current_arm_endpoint,
    get_current_product,
    require_current_product,
    set_current_arm_endpoint,
    set_current_product,
)
from .arm_factory import (
    PRODUCT_CHOICES,
    PRODUCT_DOF,
    PRODUCT_LABELS,
    ArmClient,
    ProductName,
    create_arm_client,
    validate_joint_pose_length,
)

__all__ = [
    # arm_factory
    "ArmClient",
    "ProductName",
    "PRODUCT_CHOICES",
    "PRODUCT_DOF",
    "PRODUCT_LABELS",
    "create_arm_client",
    "validate_joint_pose_length",
    # arm_context
    "set_current_arm_endpoint",
    "get_current_arm_endpoint",
    "clear_current_arm_endpoint",
    "set_current_product",
    "get_current_product",
    "clear_current_product",
    "require_current_product",
]
