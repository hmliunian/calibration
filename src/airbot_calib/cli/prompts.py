"""
交互模式下各步骤的工作流问卷

每个 ``_prompt_*_workflow_selection`` 返回一个 dict，由对应 step 函数消费：
- :func:`_prompt_intrinsic_workflow_selection` → step1 内参
- :func:`_prompt_hand_in_eye_workflow_selection` → step2 眼在手上
- :func:`_prompt_grasp_test_selection` → step4 抓取测试
"""

from __future__ import annotations

from pathlib import Path

import yaml

from airbot_calib.cli.config import (
    _resolve_existing_file_path,
    load_config,
)
from airbot_calib.utils.resource_path import get_current_session, list_session_dirs

_GRASP_ARUCO_DICT_CHOICES = {
    "1": "6x6_250",
    "2": "auto",
    "3": "original",
}


def _grasp_aruco_dict_names() -> set[str]:
    """延迟导入 block_grasp_demo（拉 cv2），让所有非抓取菜单流程不付这笔代价。"""
    from airbot_calib.grasp.block_grasp_demo import ARUCO_DICTS

    return set(ARUCO_DICTS.keys()) | {"auto"}


def _prompt_camera_source(default: str = "realsense") -> str:
    """三选一相机来源：USB / RealSense / Orbbec。

    返回 ``camera_factory.CAMERA_SOURCES`` 中的字符串之一。
    """
    print("\n请选择相机类型:")
    print("  [1] USB 相机")
    print("  [2] RealSense 相机")
    print("  [3] Orbbec 相机")
    default_idx = {"usb": "1", "realsense": "2", "orbbec": "3"}.get(default, "2")
    choice = input(f"请选择 (1/2/3, 默认 {default_idx}): ").strip() or default_idx
    if choice == "1":
        return "usb"
    if choice == "3":
        return "orbbec"
    return "realsense"


def _prompt_intrinsic_workflow_selection() -> dict:
    """交互式选择内参标定工作流参数"""
    camera_source = _prompt_camera_source()

    print("\n请选择分辨率:")
    print("  [1] 480p")
    print("  [2] 720p")
    resolution_choice = input("请选择 (1/2, 默认 2): ").strip() or "2"
    resolution = "480p" if resolution_choice == "1" else "720p"

    print("\n请选择相机安装场景（仅影响保存子目录与采集策略，均为内参标定）:")
    print("  [1] 臂载相机（装在机械臂上）")
    print("  [2] 环境相机（固定于环境中）")
    mount_choice = input("请选择 (1/2, 默认 1): ").strip() or "1"
    camera_mount = "hand" if mount_choice == "1" else "out_of_hand"

    capture_mode = "manual"
    if camera_mount == "hand":
        print("\n请选择采集方式:")
        print("  [1] 手动采集（重力补偿，拖动机械臂后按 s 保存）")
        print("  [2] 自动采集（机械臂按轨迹运动自动采样）")
        mode_choice = input("请选择 (1/2, 默认 2): ").strip() or "2"
        capture_mode = "manual" if mode_choice == "1" else "auto"
    else:
        print("\n环境相机仅支持手动采集，将自动使用手动模式。")

    usb_device_id = 0
    if camera_source == "usb":
        device_input = input("请输入 USB 相机设备号 (默认 0): ").strip()
        if device_input:
            try:
                usb_device_id = int(device_input)
            except ValueError:
                print("设备号无效，已使用默认值 0。")
                usb_device_id = 0

    return {
        "camera_source": camera_source,
        "resolution": resolution,
        "camera_type": camera_mount,
        "capture_mode": capture_mode,
        "usb_device_id": usb_device_id,
    }


def _prompt_hand_in_eye_workflow_selection() -> dict:
    """交互式选择眼在手上外参标定参数"""
    config = load_config()
    hand_in_eye_config = (config.get("extrinsic") or {}).get("hand_in_eye") or {}
    default_marker_length = float(hand_in_eye_config.get("marker_length", 0.18254))

    camera_source = _prompt_camera_source()

    print("\n请选择分辨率:")
    print("  [1] 480p")
    print("  [2] 720p")
    resolution_choice = input("请选择 (1/2, 默认 2): ").strip() or "2"
    resolution = "480p" if resolution_choice == "1" else "720p"

    print("\n请选择采样模式:")
    print("  [1] 手动采样（重力补偿，按 s 保存，按 q 结束）")
    print("  [2] 自动采样（机械臂按轨迹运动）")
    mode_choice = input("请选择 (1/2, 默认 2): ").strip() or "2"
    capture_mode = "manual" if mode_choice == "1" else "auto"

    usb_device_id = 0
    intrinsic_file = None
    marker_length = None
    marker_input = input(f"请输入 ArUco 黑色 marker 边长（米，默认 {default_marker_length:.5f}）: ").strip()
    if marker_input:
        try:
            marker_length = float(marker_input)
            if marker_length <= 0:
                print("边长必须大于 0，已忽略手动输入并使用配置值。")
                marker_length = None
        except ValueError:
            print("输入格式无效，已忽略手动输入并使用配置值。")
            marker_length = None

    if camera_source == "usb":
        device_input = input("请输入 USB 相机设备号 (默认 0): ").strip()
        if device_input:
            try:
                usb_device_id = int(device_input)
            except ValueError:
                print("设备号无效，已使用默认值 0。")
                usb_device_id = 0

    if camera_source == "usb":
        prompt = "请输入 USB 相机内参文件路径 (camera_params.txt，直接 Enter 则不加载标定内参): "
    else:
        prompt = "请输入相机内参文件路径 (camera_params.txt，直接 Enter 则从相机获取默认/出厂内参): "
    intrinsic_input = input(prompt).strip()
    if intrinsic_input:
        intrinsic_file = _resolve_existing_file_path(intrinsic_input, "用户输入的相机内参文件")
        if intrinsic_file:
            print(f"✓ 将使用内参文件: {intrinsic_file}")
        else:
            print("! 内参文件无效，本次将不加载标定内参。")
    else:
        if camera_source == "usb":
            print("未提供 USB 相机内参文件，本次将不加载标定内参。")
        else:
            print("未提供内参文件，本次将从相机获取默认/出厂内参。")

    return {
        "camera_source": camera_source,
        "resolution": resolution,
        "capture_mode": capture_mode,
        "usb_device_id": usb_device_id,
        "usb_intrinsic_file": intrinsic_file if camera_source == "usb" else None,
        "realsense_intrinsic_file": intrinsic_file if camera_source != "usb" else None,
        "skip_intrinsic_file_fallback": intrinsic_file is None,
        "marker_length": marker_length,
    }


def _latest_hand_in_eye_result() -> Path | None:
    """查找最近一次眼在手上外参结果，作为抓取测试路径输入的默认值。"""
    candidates: list[Path] = []
    current = get_current_session()
    if current is not None:
        candidates.extend(current.glob("extrinsic_hand_in_eye/res_*.yaml"))
    if not candidates:
        for session in list_session_dirs():
            candidates.extend(session.glob("extrinsic_hand_in_eye/res_*.yaml"))
    if not candidates:
        return None
    return max(candidates, key=lambda path: path.stat().st_mtime)


def _infer_camera_defaults_from_params(path: str) -> tuple[str, str]:
    """从手眼结果 YAML 中推断抓取测试的相机类型与运行分辨率。"""
    camera_type = "REALSENSE"
    rgb_resolution = "1280,720,30"

    try:
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    except Exception:
        return camera_type, rgb_resolution

    camera = data.get("camera") if isinstance(data, dict) else None
    if not isinstance(camera, dict):
        return camera_type, rgb_resolution

    raw_type = str(camera.get("type", camera_type)).strip().upper()
    if raw_type in {"REALSENSE", "USB", "ORBBEC"}:
        camera_type = raw_type

    profile = camera.get("profile")
    if isinstance(profile, (list, tuple)) and len(profile) >= 2:
        try:
            width = int(profile[0])
            height = int(profile[1])
            fps = int(profile[2]) if len(profile) >= 3 else 30
            rgb_resolution = f"{width},{height},{fps}"
        except (TypeError, ValueError):
            pass

    return camera_type, rgb_resolution


def _prompt_float_with_default(prompt: str, default: float) -> float:
    while True:
        raw = input(prompt).strip()
        if not raw:
            return default
        try:
            value = float(raw)
        except ValueError:
            print("输入格式无效，请输入数字。")
            continue
        if value <= 0:
            print("数值必须大于 0，请重新输入。")
            continue
        return value


def _prompt_int_with_default(prompt: str, default: int) -> int:
    while True:
        raw = input(prompt).strip()
        if not raw:
            return default
        try:
            return int(raw)
        except ValueError:
            print("输入格式无效，请输入整数。")


def _prompt_grasp_test_selection() -> dict:
    """交互式选择抓取测试参数。"""
    config = load_config()
    grasp_config = config.get("grasp_demo") or {}
    default_marker_id = int(grasp_config.get("aruco_marker_id", 0))
    default_marker_size = float(grasp_config.get("aruco_marker_size", 0.04))

    default_result = _latest_hand_in_eye_result()
    if default_result is not None:
        print(f"\n最近的眼在手上外参结果: {default_result}")

    while True:
        if default_result is not None:
            raw_path = input("请输入眼在手上外参结果 YAML 路径 (res_*.yaml，直接 Enter 使用最近结果): ").strip()
            if not raw_path:
                raw_path = str(default_result)
        else:
            raw_path = input("请输入眼在手上外参结果 YAML 路径 (res_*.yaml，必填): ").strip()
        params_path = _resolve_existing_file_path(raw_path, "眼在手上外参结果文件")
        if params_path:
            print(f"✓ 将使用外参结果文件: {params_path}")
            break
        print("请重新输入有效的外参结果文件路径。")

    camera_type, rgb_resolution = _infer_camera_defaults_from_params(params_path)
    print(f"\n相机运行参数: {camera_type} @ {rgb_resolution}（从外参结果文件推断）")

    print("\n请选择抓取 ArUco 字典:")
    print("  [1] 6x6_250（默认，6x6 二维码/Marker）")
    print("  [2] auto（自动尝试支持的字典）")
    print("  [3] original")
    print("  [4] 手动输入字典名")
    valid_dicts: set[str] | None = None
    while True:
        dict_choice = input("请选择 (1/2/3/4, 默认 1): ").strip() or "1"
        if dict_choice in _GRASP_ARUCO_DICT_CHOICES:
            aruco_dict = _GRASP_ARUCO_DICT_CHOICES[dict_choice]
            break
        if dict_choice == "4":
            if valid_dicts is None:
                valid_dicts = _grasp_aruco_dict_names()
            raw_dict = input("请输入字典名（如 6x6_250、6x6_1000、auto）: ").strip().lower()
            if raw_dict in valid_dicts:
                aruco_dict = raw_dict
                break
            print("字典名无效，请重新选择。")
            continue
        print("无效选择，请重新输入。")

    marker_id = _prompt_int_with_default(
        f"请输入抓取 Marker ID（默认 {default_marker_id}）: ",
        default_marker_id,
    )
    marker_size = _prompt_float_with_default(
        f"请输入抓取 Marker 黑色边长（米，默认 {default_marker_size:.3f}，40mm=0.040）: ",
        default_marker_size,
    )

    return {
        "camera_params": params_path,
        "camera_position": "hand",
        "camera_type": camera_type,
        "rgb_resolution": rgb_resolution,
        "aruco_dict": aruco_dict,
        "marker_id": marker_id,
        "marker_size": marker_size,
    }
