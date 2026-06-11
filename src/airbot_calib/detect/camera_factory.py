"""
相机工厂

把 ``camera_source`` 字符串路由到具体相机类（RealSense / Orbbec / USB），
让上层（CLI、采集、标定）只持有一个 ``CameraClient`` Protocol，不直接 import 具体实现。

只在被调用时延迟 import 对应类，缺哪个 SDK 只在选中时才报错，不影响其它来源。
"""

from __future__ import annotations

from typing import Literal, Protocol, Tuple, runtime_checkable

import numpy as np

CameraSource = Literal["realsense", "orbbec", "usb"]
CAMERA_SOURCES: tuple[CameraSource, ...] = ("realsense", "orbbec", "usb")

CAMERA_LABELS: dict[CameraSource, str] = {
    "realsense": "RealSense (RGB-D)",
    "orbbec": "Orbbec (RGB-D)",
    "usb": "USB 普通相机",
}


@runtime_checkable
class CameraClient(Protocol):
    """所有相机封装应满足的接口（与 ``RealsenseCamera`` 现有约定一致）。

    USB 相机不提供 INTRINSIC / DISTORTION（默认为 None），其它字段必须可读。
    """

    @property
    def WIDTH(self) -> int:
        ...

    @property
    def HEIGHT(self) -> int:
        ...

    def get_bgr(self) -> np.ndarray:
        ...

    def get_rgb(self) -> np.ndarray:
        ...

    def deinit(self) -> bool:
        ...


def create_camera(
    source: str,
    *,
    resolution: str | None = None,
    color_only: bool = False,
    quiet_intrinsic: bool = False,
    usb_device_id: int = 0,
    orbbec_serial: str | None = None,
) -> CameraClient:
    """按 ``source`` 字符串构造对应相机实例。

    Args:
        source: ``realsense`` / ``orbbec`` / ``usb``
        resolution: ``480p`` / ``720p``，对 RealSense 与 Orbbec 生效；USB 也接受。
        color_only: 仅彩色流（不开深度）。USB 默认就只有彩色，被忽略。
        quiet_intrinsic: 静音「内参来源」相关的提示，调用方明确随后会用外部内参覆盖时设 True。
        usb_device_id: 仅 ``source=usb`` 时使用。
        orbbec_serial: 仅 ``source=orbbec`` 时可指定具体设备序列号。

    Raises:
        ValueError: source 不在 ``CAMERA_SOURCES`` 中
        RuntimeError: 对应 SDK 不可用或设备未连接
    """
    src = source.lower().strip()
    if src not in CAMERA_SOURCES:
        raise ValueError(f"未知 camera source: {source!r}，可选 {list(CAMERA_SOURCES)}")

    if src == "usb":
        from airbot_calib.detect.airbot_camera import USBCamera

        return USBCamera(device_id=usb_device_id, resolution=resolution or "720p")

    if src == "realsense":
        from airbot_calib.detect.airbot_camera import RealsenseCamera

        return RealsenseCamera(
            color_only=color_only,
            resolution=resolution,
            quiet_intrinsic=quiet_intrinsic,
        )

    # orbbec
    from airbot_calib.detect.airbot_camera import OrbbecCamera

    return OrbbecCamera(
        color_only=color_only,
        resolution=resolution,
        quiet_intrinsic=quiet_intrinsic,
        serial=orbbec_serial,
    )
