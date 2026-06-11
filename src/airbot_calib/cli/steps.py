"""
标定与抓取测试步骤的入口函数

- ``step1_calibrate_intrinsic`` —— 内参（采集 + 计算）
- ``step2_calibrate_hand_in_eye`` —— 眼在手上外参
- ``step3_calibrate_hand_out_eye`` —— 眼在手外外参
- ``step4_grasp_test`` —— 抓取测试
- ``step5_generate_report`` —— 报告占位

下层算法 / 采集模块通过延迟 import 引入，避免在 CLI 启动时就拉 cv2 / scipy。
"""

from __future__ import annotations

import shutil
from argparse import Namespace
from pathlib import Path
from typing import Any, NamedTuple

from airbot_calib.detect.camera_factory import create_camera
from airbot_calib.arm import (
    PRODUCT_DOF,
    PRODUCT_LABELS,
    ProductName,
    get_current_product,
    set_current_product,
)
from airbot_calib.utils.resource_path import (
    get_current_session,
    get_session_dir,
    list_session_dirs,
    set_current_session,
)

from .config import (
    _config_default_product,
    _resolve_arm_endpoint,
    _resolve_existing_file_path,
    _resolve_init_joint_pose,
    _resolve_intrinsic_file,
    config_file_path_context,
    get_config_path,
    load_config,
)
from .menu import _INTRINSIC_MOUNT_LABELS, ensure_new_session


class CameraPrecheckResult(NamedTuple):
    ready: bool
    error: str | None
    info: dict[str, str]


def _precheck_camera_ready(
    camera_source: str,
    *,
    resolution: str = "720p",
    usb_device_id: int = 0,
    orbbec_serial: str | None = None,
) -> CameraPrecheckResult:
    """Open the selected camera and grab one color frame before long-running flows."""
    camera = None
    try:
        camera = create_camera(
            camera_source,
            resolution=resolution,
            color_only=True,
            quiet_intrinsic=True,
            usb_device_id=usb_device_id,
            orbbec_serial=orbbec_serial,
        )
        frame = camera.get_bgr()
        if frame is None or getattr(frame, "size", 0) == 0:
            return CameraPrecheckResult(False, "相机已连接，但未获取到有效图像帧", {})
        return CameraPrecheckResult(True, None, _camera_info_from_runtime(camera_source, camera))
    except Exception as exc:
        return CameraPrecheckResult(False, str(exc), {})
    finally:
        if camera is not None:
            try:
                camera.deinit()
            except Exception:
                pass


def _camera_info_from_runtime(camera_source: str, camera: Any) -> dict[str, str]:
    """从已打开的相机对象提取可保存的运行时信息。"""
    info = {"相机来源": camera_source}
    serial = getattr(camera, "serial", None)
    if serial:
        info["相机SN号"] = str(serial)
    width = getattr(camera, "WIDTH", None)
    height = getattr(camera, "HEIGHT", None)
    fps = getattr(camera, "FPS", None)
    if width is not None and height is not None and fps is not None:
        info["相机profile"] = f"{width}x{height}@{fps}"
    return info


def step1_calibrate_intrinsic(
    args=None,
    camera_type: str = "hand",
    camera_source: str = "realsense",
    resolution: str = "720p",
    capture_mode: str = "auto",
    usb_device_id: int = 0,
    product: ProductName | None = None,
):
    """步骤 1: 相机内参标定（实时采集 → 计算 → 保存）"""
    print("\n" + "=" * 60)
    print("步骤 1: 相机内参标定")
    print("=" * 60)

    # 确保会话目录存在
    ensure_new_session("内参标定")

    # 加载配置
    config = load_config()
    intrinsic_config = config.get("intrinsic", {})

    # 解析产品（优先使用显式参数，否则取会话当前产品，否则取 YAML 默认）
    product = product or get_current_product() or _config_default_product(config)
    set_current_product(product)
    arm_host, arm_port = _resolve_arm_endpoint(config, product)

    # 确定输出目录
    if camera_type == "hand":
        subdir = intrinsic_config.get("output_dir_hand", "intrinsic_hand")
    else:
        subdir = intrinsic_config.get("output_dir_out_of_hand", "intrinsic_out_of_hand")

    output_dir = get_session_dir(subdir)

    print(f"\n机械臂产品: {PRODUCT_LABELS[product]}")
    print(f"相机安装场景: {_INTRINSIC_MOUNT_LABELS.get(camera_type, camera_type)}")
    print(f"相机来源: {camera_source}")
    print(f"分辨率: {resolution}")
    print(f"采集模式: {capture_mode}")
    print(f"输出目录: {output_dir}")

    camera_precheck = _precheck_camera_ready(
        camera_source,
        resolution=resolution,
        usb_device_id=usb_device_id,
    )
    if not camera_precheck.ready:
        print("\n✗ 请先连接相机")
        if camera_precheck.error:
            print(f"  详情: {camera_precheck.error}")
        return False
    camera_info = camera_precheck.info

    # 步骤 1a: 实时采集图像
    print("\n--- 步骤 1a: 采集标定图像 ---")

    # 检查是否已有图像
    existing_images = list(output_dir.glob(f"*.{intrinsic_config.get('image_format', 'png')}"))

    def _do_capture(mode: str):
        from airbot_calib.capture.capture_images import (
            capture_intrinsic_env,
            capture_intrinsic_hand_auto,
            capture_intrinsic_hand_manual,
        )

        # 环境相机：不依赖机械臂，直接走纯相机采集
        if camera_type == "out_of_hand":
            return capture_intrinsic_env(
                intrinsic_config,
                output_dir,
                camera_type,
                camera_source=camera_source,
                resolution=resolution,
                usb_device_id=usb_device_id,
            )

        # 臂载相机：需要 init_joint_pose（intrinsic 优先，否则回退到 extrinsic.hand_in_eye）
        try:
            init_joint_pose = _resolve_init_joint_pose(intrinsic_config, product)
            if init_joint_pose is None:
                hand_in_eye = config.get("extrinsic", {}).get("hand_in_eye", {})
                init_joint_pose = _resolve_init_joint_pose(hand_in_eye, product)
        except ValueError as e:
            print(f"✗ {e}")
            return 0
        if init_joint_pose is None:
            print(
                f"✗ 臂载相机需要 init_joint_pose（{product}, 期望 {PRODUCT_DOF[product]} 维），"
                "请在 intrinsic 或 extrinsic.hand_in_eye 中配置。"
            )
            return 0

        angle_span = intrinsic_config.get("angle_span")
        if angle_span is None:
            angle_span = config.get("extrinsic", {}).get("hand_in_eye", {}).get("angle_span", 20)
        trans_span = intrinsic_config.get("trans_span")
        if trans_span is None:
            trans_span = config.get("extrinsic", {}).get("hand_in_eye", {}).get("trans_span", 0.1)

        if mode == "auto":
            return capture_intrinsic_hand_auto(
                intrinsic_config,
                output_dir,
                camera_type,
                init_joint_pose=init_joint_pose,
                angle_span=float(angle_span),
                trans_span=float(trans_span),
                camera_source=camera_source,
                resolution=resolution,
                usb_device_id=usb_device_id,
                product=product,
                host=arm_host,
                port=arm_port,
            )
        return capture_intrinsic_hand_manual(
            intrinsic_config,
            output_dir,
            camera_type,
            init_joint_pose=init_joint_pose,
            camera_source=camera_source,
            resolution=resolution,
            usb_device_id=usb_device_id,
            product=product,
            host=arm_host,
            port=arm_port,
        )

    if existing_images:
        print(f"\n发现 {len(existing_images)} 张已存在的图像")
        choice = input("是否跳过采集，直接使用现有图像? (y/n, 默认 n): ").strip().lower()
        if choice != "y":
            saved_count = _do_capture(capture_mode)
            if saved_count < intrinsic_config.get("min_images", 50):
                print(
                    f"\n警告: 采集的图像数量 ({saved_count}) "
                    f"少于建议数量 ({intrinsic_config.get('min_images', 50)})"
                )
                proceed = input("是否继续进行标定? (y/n): ").strip().lower()
                if proceed != "y":
                    print("已取消标定")
                    return False
        else:
            print("使用现有图像进行标定")
    else:
        print("\n未发现已有图像，开始采集...")
        saved_count = _do_capture(capture_mode)
        if saved_count == 0:
            print("\n✗ 未采集到任何图像，无法进行标定")
            return False
        if saved_count < intrinsic_config.get("min_images", 50):
            print(
                f"\n警告: 采集的图像数量 ({saved_count}) "
                f"少于建议数量 ({intrinsic_config.get('min_images', 50)})"
            )
            proceed = input("是否继续进行标定? (y/n): ").strip().lower()
            if proceed != "y":
                print("已取消标定")
                return False

    # 步骤 1b: 计算内参
    print("\n--- 步骤 1b: 计算相机内参 ---")

    try:
        from airbot_calib.calibration.calib_cam_intrisics import calibrate_camera_intrinsic

        calib_config = intrinsic_config.copy()
        calib_config["image_size"] = [640, 480] if resolution == "480p" else [1280, 720]
        calib_config["camera_info"] = camera_info
        if camera_type == "hand":
            calib_config["output_dir_hand"] = str(output_dir)
        else:
            calib_config["output_dir_out_of_hand"] = str(output_dir)

        print("\n开始标定计算...")
        mtx, dist, mean_error = calibrate_camera_intrinsic(calib_config, camera_type)

        print("\n✓ 内参标定完成!")
        print(f"  平均重投影误差: {mean_error:.4f} pixels")
        print(f"  结果已保存到: {output_dir}/camera_params.txt")
        latest_intrinsic_file = output_dir / "camera_params.txt"
        shared_intrinsic_file = Path("config/camera_params.txt")
        try:
            shared_intrinsic_file.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(latest_intrinsic_file, shared_intrinsic_file)
            print(f"  已更新通用内参文件: {shared_intrinsic_file}")
        except Exception as copy_error:
            print(f"  警告: 更新 {shared_intrinsic_file} 失败: {copy_error}")
        print(f"  误差分析图: {output_dir}/error_analysis.png")
        return True

    except Exception as e:
        print(f"\n✗ 标定失败: {e}")
        import traceback

        traceback.print_exc()
        return False


def step2_calibrate_hand_in_eye(
    args=None,
    camera_source: str = "realsense",
    resolution: str = "720p",
    capture_mode: str = "auto",
    usb_device_id: int = 0,
    usb_intrinsic_file: str | None = None,
    realsense_intrinsic_file: str | None = None,
    skip_intrinsic_file_fallback: bool = False,
    marker_length: float | None = None,
    product: ProductName | None = None,
):
    """步骤 2: 相机外参标定（眼在手上）"""
    print("\n" + "=" * 60)
    print("步骤 2: 相机外参标定（眼在手上）")
    print("=" * 60)

    session_dir = ensure_new_session("外参标定-眼在手上")

    config = load_config()
    extrinsic_config = config.get("extrinsic", {})
    hand_in_eye_config = extrinsic_config.get("hand_in_eye", {})

    product = product or get_current_product() or _config_default_product(config)
    set_current_product(product)
    arm_host, arm_port = _resolve_arm_endpoint(config, product)

    marker_length_to_use = (
        float(marker_length)
        if marker_length is not None
        else float(
            hand_in_eye_config.get("marker_length", extrinsic_config.get("marker_length", 0.096))
        )
    )
    marker_id = hand_in_eye_config.get("marker_id")
    usb_intrinsic = _resolve_existing_file_path(usb_intrinsic_file, "用户指定的 USB 相机内参文件")
    rgbd_intrinsic = _resolve_existing_file_path(
        realsense_intrinsic_file,
        "用户指定的相机内参文件",
    )

    print("\n配置信息:")
    print(f"  机械臂产品: {PRODUCT_LABELS[product]}")
    print(f"  Marker 边长: {marker_length_to_use} m")
    print(f"  采样点数: {hand_in_eye_config.get('sample_counts', 17)}")
    print(f"  角度范围: ±{hand_in_eye_config.get('angle_span', 20)}°")
    print(f"  平移范围: ±{hand_in_eye_config.get('trans_span', 0.1)} m")
    print(f"  每点采样帧数: {hand_in_eye_config.get('sample_frames', 60)}")
    print(f"  相机来源: {camera_source}")
    print(f"  分辨率: {resolution}")
    print(f"  采样模式: {capture_mode}")
    if camera_source == "usb":
        if usb_intrinsic:
            print(f"  内参文件: {usb_intrinsic}")
        elif skip_intrinsic_file_fallback:
            print("  内参文件: 未提供（USB 相机不加载标定内参）")
    else:
        if rgbd_intrinsic:
            print(f"  内参文件: {rgbd_intrinsic}")
        elif skip_intrinsic_file_fallback:
            print("  内参文件: 未提供（将从相机获取默认/出厂内参）")

    print("\n注意: 此操作将自动控制机械臂运动")
    print("请确保:")
    print("  1. 机械臂已正确连接")
    print("  2. 工作空间内无障碍物")
    if marker_id is None:
        print("  3. ArUco 标定板已放置在视野范围内（当前配置不过滤 marker ID）")
    else:
        print(f"  3. ArUco 标定板 (ID={marker_id}) 已放置在视野范围内")

    camera_precheck = _precheck_camera_ready(
        camera_source,
        resolution=resolution,
        usb_device_id=usb_device_id,
    )
    if not camera_precheck.ready:
        print("\n✗ 请先连接相机")
        if camera_precheck.error:
            print(f"  详情: {camera_precheck.error}")
        return False

    confirm = input("\n确认开始标定? (y/n): ").strip().lower()
    if confirm != "y":
        print("已取消")
        return False

    try:
        from airbot_calib.calibration.calib_hand_in_eye import HighPrecisionCalibrator

        extrinsic_output_dir = get_session_dir("extrinsic_hand_in_eye")

        # 内参文件优先级：
        # 用户/CLI 参数 > YAML extrinsic.hand_in_eye.intrinsic_file > 会话自动拾取 > 相机默认内参。
        # 交互式提示直接按 Enter 时 skip_intrinsic_file_fallback=True，会跳过 YAML/会话自动拾取。
        rs_intrinsic = rgbd_intrinsic
        user_intrinsic = usb_intrinsic if camera_source == "usb" else rs_intrinsic
        yaml_intrinsic_file = None
        if not skip_intrinsic_file_fallback and not user_intrinsic:
            yaml_intrinsic_file = _resolve_intrinsic_file(hand_in_eye_config)

        if camera_source == "usb" and not usb_intrinsic and yaml_intrinsic_file:
            usb_intrinsic = yaml_intrinsic_file
            print(f"使用 YAML 配置的内参文件: {usb_intrinsic}")

        if camera_source in ("realsense", "orbbec") and not rs_intrinsic:
            if yaml_intrinsic_file:
                rs_intrinsic = yaml_intrinsic_file
                print(f"使用 YAML 配置的内参文件: {rs_intrinsic}")
            elif not skip_intrinsic_file_fallback:
                intrinsic_subdir = config.get("intrinsic", {}).get(
                    "output_dir_hand", "intrinsic_hand"
                )
                candidate = get_session_dir(intrinsic_subdir) / "camera_params.txt"
                if candidate.exists():
                    rs_intrinsic = str(candidate)
                    print(f"自动使用本会话内参标定结果: {rs_intrinsic}")
                else:
                    print(
                        f"提示: 未在 {candidate} 找到 camera_params.txt，"
                        f"外参将使用 {camera_source} 默认/出厂内参（精度较低）"
                    )
            else:
                print(f"未提供内参文件，外参将使用 {camera_source} 默认/出厂内参。")

        print("\n正在初始化标定器...")
        calib = HighPrecisionCalibrator(
            output_dir=str(extrinsic_output_dir),
            camera_source=camera_source,
            resolution=resolution,
            usb_device_id=usb_device_id,
            usb_intrinsic_file=usb_intrinsic,
            realsense_intrinsic_file=rs_intrinsic,
            marker_length=marker_length_to_use,
            marker_dict=hand_in_eye_config.get("marker_dict", "auto"),
            product=product,
            host=arm_host,
            port=arm_port,
        )

        calib.marker_id = marker_id
        calib.angle_span = hand_in_eye_config.get("angle_span", 20)
        calib.trans_span = hand_in_eye_config.get("trans_span", 0.1)
        reference_translation = hand_in_eye_config.get("reference_translation_mm")
        if reference_translation:
            calib.reference_translation_mm = reference_translation
        calib.reference_translation_weight = float(
            hand_in_eye_config.get("reference_translation_weight", 0.3)
        )

        try:
            init_pose = _resolve_init_joint_pose(hand_in_eye_config, product)
        except ValueError as e:
            print(f"✗ {e}")
            return False
        if init_pose:
            calib.init_joint_pose = init_pose

        try:
            if capture_mode == "manual":
                success = calib.run_manual(
                    sample_frames=hand_in_eye_config.get("sample_frames", 60)
                )
            else:
                success = calib.run()

            if success:
                print("\n✓ 外参标定完成!")
                print(f"  结果已保存到会话目录: {session_dir}")
                return True
            print("\n✗ 外参标定未完成，请检查相机内参与采样数据后重试。")
            return False
        finally:
            calib.close()

    except Exception as e:
        print(f"\n✗ 标定失败: {e}")
        import traceback

        traceback.print_exc()
        return False


def step3_calibrate_hand_out_eye(args=None, product: ProductName | None = None):
    """步骤 3: 相机外参标定（眼在手外）"""
    print("\n" + "=" * 60)
    print("步骤 3: 相机外参标定（眼在手外）")
    print("=" * 60)

    session_dir = ensure_new_session("外参标定-眼在手外")

    config = load_config()
    extrinsic_config = config.get("extrinsic", {})
    hand_out_eye_config = extrinsic_config.get("hand_out_eye", {})

    product = product or get_current_product() or _config_default_product(config)
    set_current_product(product)
    arm_host, arm_port = _resolve_arm_endpoint(config, product)

    intrinsic_file = _resolve_intrinsic_file(hand_out_eye_config)

    camera_source = str(hand_out_eye_config.get("camera_source", "realsense")).lower()
    if camera_source not in ("realsense", "orbbec"):
        print(f"警告: extrinsic.hand_out_eye.camera_source={camera_source!r} 不支持，" "回退到 realsense")
        camera_source = "realsense"

    board_to_end_mm = hand_out_eye_config.get("board_to_end_mm", [8, 0, 0])
    if isinstance(board_to_end_mm, dict):
        board_to_end_mm = board_to_end_mm.get(product, [8, 0, 0])

    board_type = str(hand_out_eye_config.get("board_type", "aruco")).strip().lower()
    is_charuco = board_type == "charuco"

    print("\n配置信息:")
    print(f"  机械臂产品: {PRODUCT_LABELS[product]}")
    print(f"  相机来源: {camera_source}")
    if is_charuco:
        print(
            f"  标定板: ChArUco "
            f"{hand_out_eye_config.get('charuco_squares_x', 9)}x"
            f"{hand_out_eye_config.get('charuco_squares_y', 12)}, "
            f"格子 {hand_out_eye_config.get('charuco_square_length', 0.015)} m / "
            f"marker {hand_out_eye_config.get('marker_length', 0.01125)} m, "
            f"字典 {hand_out_eye_config.get('marker_dict', 'DICT_5X5_250')}"
        )
        print(f"  标定板中心相对末端 (mm): {board_to_end_mm}")
    else:
        print(f"  Marker 边长: {hand_out_eye_config.get('marker_length', 0.096)} m")
        print(f"  标定板相对末端 (mm): {board_to_end_mm}")
    d_min = hand_out_eye_config.get("dist_recommended_min", 0.2)
    d_max = hand_out_eye_config.get("dist_recommended_max", 0.5)
    print(f"  建议拍摄距离: {d_min}-{d_max} m")
    if intrinsic_file:
        print(f"  内参文件: {intrinsic_file}")

    print("\n注意: 标定板安装在机械臂末端，相机固定；将标定 camera-to-base。")
    print("请确保:")
    print("  1. 机械臂已正确连接")
    if is_charuco:
        print("  2. 末端已安装 ChArUco 整板（字典/格子数需与 YAML 完全一致）")
    else:
        print("  2. 末端已安装 ArUco 标定板（6x6, ID=0，与眼在手上尺寸一致）")
    print("  3. 相机固定且能看见末端标定板")
    print("  模式: 手动标定（重力补偿，按 s 保存位姿，按 q 结束）")

    camera_precheck = _precheck_camera_ready(camera_source)
    if not camera_precheck.ready:
        print("\n✗ 请先连接相机")
        if camera_precheck.error:
            print(f"  详情: {camera_precheck.error}")
        return False

    try:
        init_pose = _resolve_init_joint_pose(hand_out_eye_config, product)
    except ValueError as e:
        print(f"✗ {e}")
        return False
    if not init_pose:
        print(
            f"✗ 需要配置 init_joint_pose（{product}, 期望 {PRODUCT_DOF[product]} 维），"
            "请在 extrinsic.hand_out_eye 中配置。"
        )
        return False

    input("\n按 Enter 键开始标定...")

    try:
        from airbot_calib.calibration.calib_hand_out_eye import HandOutEyeCalibrator

        extrinsic_output_dir = get_session_dir("extrinsic_hand_out_eye")

        print("\n正在初始化标定器...")
        calib = HandOutEyeCalibrator(
            config=hand_out_eye_config,
            output_dir=str(extrinsic_output_dir),
            product=product,
            host=arm_host,
            port=arm_port,
            init_joint_pose=init_pose,
            intrinsic_file=intrinsic_file,
            camera_source=camera_source,
        )
        try:
            calib.run_manual()
            print("\n✓ 眼在手外外参标定完成!")
            print(f"  结果已保存到会话目录: {session_dir}")
            return True
        finally:
            calib.close()
    except Exception as e:
        print(f"\n✗ 标定失败: {e}")
        import traceback

        traceback.print_exc()
        return False


_GRASP_RESULT_DIRS = ("extrinsic_hand_in_eye", "extrinsic_hand_out_eye", "calib_result")


def step4_grasp_test(
    args=None,
    camera_params: str | None = None,
    camera_position: str = "hand",
    camera_type: str = "REALSENSE",
    rgb_resolution: str = "1280,720,30",
    aruco_dict: str = "6x6_250",
    marker_id: int = 0,
    marker_size: float = 0.04,
    product: ProductName | None = None,
):
    """步骤 4: 使用眼在手上外参结果进行 ArUco 方块抓取测试。"""
    print("\n" + "=" * 60)
    print("步骤 4: 抓取测试")
    print("=" * 60)

    if args is not None:
        camera_params = getattr(args, "camera_params", camera_params)
        camera_position = getattr(args, "camera_position", camera_position)
        camera_type = getattr(args, "camera_type", camera_type)
        rgb_resolution = getattr(args, "rgb_resolution", rgb_resolution)
        aruco_dict = getattr(args, "aruco_dict", aruco_dict)
        marker_id = getattr(args, "marker_id", marker_id)
        marker_size = getattr(args, "marker_size", marker_size)
        product = getattr(args, "product", product)

    params_path = _resolve_existing_file_path(camera_params, "眼在手上外参结果文件")
    if params_path is None:
        print("✗ 未提供有效的眼在手上外参结果 YAML 文件，无法进行抓取测试。")
        return False

    try:
        with config_file_path_context(get_config_path(), "抓取测试配置文件") as config_path:
            config = load_config(str(config_path))
            product = product or get_current_product() or _config_default_product(config)
            set_current_product(product)
            arm_host, arm_port = _resolve_arm_endpoint(config, product)

            print("\n配置信息:")
            print(f"  机械臂产品: {PRODUCT_LABELS[product]}")
            print(f"  SDK 服务: {arm_host}:{arm_port}")
            print(f"  配置文件: {config_path}")
            print(f"  外参结果文件: {params_path}")
            print(f"  相机: {camera_type} @ {rgb_resolution}")
            print(f"  抓取 Marker: dict={aruco_dict}, id={marker_id}, size={marker_size:.3f} m")
            print("  执行模式: 按 0 -> 4 逐点引导并自动抓取")

            print("\n注意: 此操作将控制机械臂和夹爪运动")
            print("请确保:")
            print("  1. 机械臂已正确连接，工作空间内无障碍物")
            print("  2. 夹爪已安装并能正常开合")
            print("  3. 6x6 ArUco Marker (默认 ID=0, 40mm) 已贴在待抓取方块上并位于视野内")
            print("  4. 预览窗口会逐个高亮 0-4 引导框；每个位置稳定识别后在终端确认抓取")

            camera_precheck = _precheck_camera_ready(
                camera_type.lower(),
                resolution="480p" if rgb_resolution.startswith("640,480") else "720p",
            )
            if not camera_precheck.ready:
                print("\n✗ 请先连接相机")
                if camera_precheck.error:
                    print(f"  详情: {camera_precheck.error}")
                return False

            confirm = input("\n确认开始抓取测试? (y/n): ").strip().lower()
            if confirm != "y":
                print("已取消")
                return False

            from airbot_calib.grasp.block_grasp_demo import run_with_args

            grasp_args = Namespace(
                connection_config=Path(config_path),
                grasp_config=Path(config_path),
                camera_params=Path(params_path),
                camera_position=camera_position,
                camera_type=camera_type,
                rgb_resolution=rgb_resolution,
                camera_serial=None,
                usb_device_id=None,
                sdk_host=arm_host,
                sdk_port=arm_port,
                product=product,
                aruco_dict=aruco_dict,
                marker_id=marker_id,
                marker_size=marker_size,
                grasp_count=1,
                gripper_close_width=None,
                gripper_open_width=None,
                approach_height=None,
                grasp_offset_z=None,
                x_offset=None,
                y_offset=None,
                z_offset=None,
                place_x=None,
                place_y=None,
                auto_grasp=True,
                auto_steps=True,
                no_preview=False,
            )
            result = run_with_args(grasp_args)
        if result == 0:
            print("\n✓ 抓取测试结束")
            return True
        print(f"\n✗ 抓取测试异常退出，返回码: {result}")
        return False
    except Exception as e:
        print(f"\n✗ 抓取测试失败: {e}")
        import traceback

        traceback.print_exc()
        return False


def step5_generate_report(args=None):
    """步骤 5: 生成标定报告（当前仅扫描会话目录列出已有产物）"""
    print("\n" + "=" * 60)
    print("步骤 5: 生成标定报告")
    print("=" * 60)

    current = get_current_session()
    if current is None:
        print("\n未选择会话目录")

        sessions = list_session_dirs()
        if not sessions:
            print("未找到任何标定会话数据")
            return False

        print("\n可用的标定会话:")
        for i, session in enumerate(sessions, 1):
            print(f"  [{i}] {session.name}")

        choice = input("\n请选择会话 (输入序号): ").strip()
        try:
            idx = int(choice) - 1
            if 0 <= idx < len(sessions):
                current = sessions[idx]
                set_current_session(current)
            else:
                print("无效的选择")
                return False
        except ValueError:
            print("请输入有效的数字")
            return False

    print(f"\n会话目录: {current}")
    print("\n扫描标定结果...")

    intrinsic_dirs = list(current.glob("intrinsic_*"))
    if intrinsic_dirs:
        print("\n内参标定结果:")
        for idir in intrinsic_dirs:
            param_file = idir / "camera_params.txt"
            if param_file.exists():
                print(f"  ✓ {idir.name}/camera_params.txt")
            else:
                print(f"  ✗ {idir.name} (未找到 camera_params.txt)")

    extrinsic_results = [
        path for sub in _GRASP_RESULT_DIRS for path in current.glob(f"{sub}/res_*.yaml")
    ]
    if extrinsic_results:
        print("\n外参标定结果:")
        for res in extrinsic_results:
            print(f"  ✓ {res.relative_to(current)}")

    viz_images = [
        path for sub in _GRASP_RESULT_DIRS for path in current.glob(f"{sub}/visualization_*.png")
    ]
    if viz_images:
        print("\n可视化图像:")
        for img in viz_images:
            print(f"  ✓ {img.relative_to(current)}")

    print("\n报告生成功能开发中...")
    print("当前您可以查看上述文件获取标定结果")
    return True
