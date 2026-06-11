"""
实时图像采集模块

提供相机标定图像的实时采集功能，支持角点检测可视化。

三个采集入口，按"相机安装场景 + 采集模式"分流：
- capture_intrinsic_env         环境相机（固定）：纯相机 + 键盘采集，**不依赖机械臂 SDK**
- capture_intrinsic_hand_manual 臂载相机：重力补偿下拖动机械臂，手动按 s 保存
- capture_intrinsic_hand_auto   臂载相机：机械臂按球形 waypoints 自动采样

可视化画面按实际相机分辨率显示，不做缩放（不使用 cv2.resize）。
"""

import time
import cv2
import numpy as np
from pathlib import Path
from datetime import datetime
from typing import Dict, Tuple, Optional, List, Union

from airbot_calib.arm import ProductName, create_arm_client
from airbot_calib.detect.airbot_camera import OrbbecCamera, RealsenseCamera, USBCamera
from airbot_calib.detect.camera_factory import create_camera

P7_INIT_MOVE_VELOCITY_SCALING = 0.06
P7_INIT_MOVE_ACCELERATION_SCALING = 0.06


def _move_joint_to_init_slowly(robot, init_joint_pose: List[float], product: ProductName) -> bool:
    if product == "airbot_p7":
        return robot.move_joint(
            init_joint_pose,
            blocking=True,
            velocity_scaling_factor=P7_INIT_MOVE_VELOCITY_SCALING,
            acceleration_scaling_factor=P7_INIT_MOVE_ACCELERATION_SCALING,
        )
    return robot.move_joint(init_joint_pose, blocking=True)


def detect_and_visualize_corners(
    image: np.ndarray, pattern_size: Tuple[int, int], board_type: str = "chessboard"
) -> Tuple[np.ndarray, bool, Optional[np.ndarray]]:
    """
    检测并可视化棋盘格角点

    Args:
        image: 输入图像 (BGR格式)
        pattern_size: 棋盘格尺寸 (rows, cols) - 内角点数量
        board_type: 标定板类型 ("chessboard" 或 "circles")

    Returns:
        vis_image: 可视化后的图像
        detected: 是否检测到角点
        corners: 角点坐标（如果检测到）
    """
    vis_image = image.copy()
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    if board_type == "chessboard":
        ret, corners = cv2.findChessboardCorners(gray, pattern_size, None)
    elif board_type == "circles":
        ret, corners = cv2.findCirclesGrid(gray, pattern_size, flags=cv2.CALIB_CB_SYMMETRIC_GRID)
    else:
        raise ValueError(f"不支持的标定板类型: {board_type}")

    if ret:
        corners_refined = cv2.cornerSubPix(
            gray,
            corners,
            (11, 11),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
        )

        cv2.drawChessboardCorners(vis_image, pattern_size, corners_refined, ret)
        cv2.putText(
            vis_image,
            "Detected - Press 's' to save",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2,
        )
        return vis_image, True, corners_refined

    cv2.putText(vis_image, "Not detected", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return vis_image, False, None


# ==================== 相机辅助 ==================== #


def _open_camera(
    camera_source: str, resolution: str, usb_device_id: int
) -> Union[RealsenseCamera, OrbbecCamera, USBCamera]:
    """
    通过 ``camera_factory.create_camera`` 统一打开 USB / RealSense / Orbbec 相机。

    失败时原样抛出底层异常（USB 为 RuntimeError，RealSense / Orbbec 初始化问题通常
    也是 RuntimeError），调用方捕获并翻译为用户友好的"相机未找到"提示。
    """
    print(
        f"\n正在初始化相机（类型: {camera_source}, 分辨率: {resolution}"
        f"{'，仅彩色流' if camera_source != 'usb' else ''}）..."
    )
    camera = create_camera(
        camera_source,
        resolution=resolution,
        color_only=True,
        usb_device_id=usb_device_id,
    )
    print("✓ 相机初始化成功")
    return camera


# ==================== 纯相机采集循环 ==================== #


def _manual_capture_loop(
    camera: Union[RealsenseCamera, USBCamera],
    config: Dict,
    output_dir: Path,
    camera_type: str,
    window_title: str,
) -> int:
    """
    纯 OpenCV 采集循环：显示画面、可视化角点、's' 保存、'q' 退出。不碰机械臂。

    Returns:
        保存的有效图像数量
    """
    pattern_size = tuple(config["pattern_size"])
    board_type = config.get("board_type", "chessboard")
    show_corners = config.get("show_corners", True)
    min_images = config.get("min_images", 50)
    image_format = config.get("image_format", "png")

    cv2.namedWindow(window_title, cv2.WINDOW_NORMAL)
    saved_count = 0
    window_resized = False

    try:
        while True:
            image = camera.get_bgr()
            if image is None:
                continue
            if show_corners:
                vis_image, detected, corners = detect_and_visualize_corners(
                    image, pattern_size, board_type
                )
            else:
                vis_image = image.copy()
                detected = False
                corners = None

            if not window_resized:
                cv2.resizeWindow(window_title, vis_image.shape[1], vis_image.shape[0])
                window_resized = True
            info_text = f"Saved: {saved_count}/{min_images}  |  's' save  'q' quit"
            cv2.putText(
                vis_image,
                info_text,
                (10, vis_image.shape[0] - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2,
            )
            cv2.imshow(window_title, vis_image)
            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                print("\n用户结束采集")
                break
            if key == ord("s"):
                if detected and corners is not None:
                    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
                    filename = f"calib_{camera_type}_{timestamp}.{image_format}"
                    filepath = output_dir / filename
                    cv2.imwrite(str(filepath), image)
                    np.savez(
                        filepath.with_suffix(".npz"),
                        corners=corners,
                        detected=True,
                        pattern_size=pattern_size,
                        board_type=board_type,
                    )
                    saved_count += 1
                    print(f"✓ [{saved_count:3d}] 已保存: {filename}")
                else:
                    print("✗ 未检测到角点，无法保存")
    finally:
        cv2.destroyAllWindows()

    return saved_count


# ==================== 采集入口 ==================== #


def capture_intrinsic_env(
    config: Dict,
    output_dir: Path,
    camera_type: str,
    camera_source: str = "realsense",
    resolution: str = "720p",
    usb_device_id: int = 0,
) -> int:
    """
    环境相机内参采集：相机固定，用户手持标定板在画面中移动。完全不依赖机械臂 SDK。
    """
    print("\n" + "=" * 60)
    print("环境相机内参采集（纯相机，无需机械臂）")
    print("=" * 60)

    output_dir.mkdir(parents=True, exist_ok=True)

    try:
        camera = _open_camera(camera_source, resolution, usb_device_id)
    except (RuntimeError, OSError) as e:
        print(f"✗ 相机未找到: {e}")
        return 0

    print("\n操作说明:")
    print("  - 手持标定板，在画面中移动到不同位置/角度，覆盖画面各区域")
    print("  - 检测到角点（绿色）时，按 's' 键保存图像")
    print("  - 按 'q' 键结束采集")

    try:
        saved = _manual_capture_loop(
            camera, config, output_dir, camera_type, f"内参采集 - 环境相机 ({camera_type})"
        )
    finally:
        camera.deinit()

    print(f"\n采集完成，共保存 {saved} 张图像")
    return saved


def capture_intrinsic_hand_manual(
    config: Dict,
    output_dir: Path,
    camera_type: str,
    init_joint_pose: List[float],
    camera_source: str = "realsense",
    resolution: str = "720p",
    usb_device_id: int = 0,
    product: ProductName = "airbot_play",
    host: str = "localhost",
    port: int = 50051,
) -> int:
    """
    臂载相机内参采集（手动模式）：移动到起始关节角 → 进入重力补偿 → 用户拖动机械臂 → 按 s 保存。

    ``product`` 选择 airbot_play / airbot_p7；``init_joint_pose`` 长度需与产品 DOF 一致，
    CLI 会在调用前完成校验。
    """
    print("\n" + "=" * 60)
    print("臂载相机内参采集 - 手动模式（重力补偿，拖动后按 s 保存）")
    print("=" * 60)

    output_dir.mkdir(parents=True, exist_ok=True)

    print(f"\n正在连接机械臂（产品: {product}）...")
    robot = create_arm_client(product, host=host, port=port)
    if not robot.connect(acquire_control=True):
        print("✗ 机械臂连接失败")
        return 0
    print("✓ 机械臂连接成功")

    try:
        print(f"\n移动到起始关节角: {init_joint_pose}")
        if not _move_joint_to_init_slowly(robot, init_joint_pose, product):
            print("✗ 移动到起始位置失败")
            return 0
        time.sleep(1.0)

        print("\n进入重力补偿模式，可拖动机械臂。按 s 保存图像，按 q 结束。")
        if not robot.enter_gravity_compensation():
            print("✗ 进入重力补偿模式失败")
            return 0

        try:
            try:
                camera = _open_camera(camera_source, resolution, usb_device_id)
            except (RuntimeError, OSError) as e:
                print(f"✗ 相机未找到: {e}")
                return 0

            try:
                saved = _manual_capture_loop(
                    camera,
                    config,
                    output_dir,
                    camera_type,
                    f"内参手动采集 - {camera_type}",
                )
            finally:
                camera.deinit()
        finally:
            robot.exit_gravity_compensation()
    finally:
        robot.disconnect()

    print(f"\n采集完成，共保存 {saved} 张图像")
    return saved


def capture_intrinsic_hand_auto(
    config: Dict,
    output_dir: Path,
    camera_type: str,
    init_joint_pose: List[float],
    angle_span: float = 20.0,
    trans_span: float = 0.1,
    camera_source: str = "realsense",
    resolution: str = "720p",
    usb_device_id: int = 0,
    product: ProductName = "airbot_play",
    host: str = "localhost",
    port: int = 50051,
) -> int:
    """
    臂载相机内参采集（自动模式）：机械臂沿与眼在手上一致的球形 waypoints 运动，
    每位姿检测到棋盘格后自动保存；未检测到则等待用户移动标定板。

    ``product`` 选择 airbot_play / airbot_p7；``init_joint_pose`` 长度需与产品 DOF 一致。
    """
    from airbot_calib.calibration.calib_hand_in_eye import generate_spherical_waypoints_static

    print("\n" + "=" * 60)
    print("臂载相机内参采集 - 自动模式（机械臂按轨迹运动）")
    print("=" * 60)

    output_dir.mkdir(parents=True, exist_ok=True)
    pattern_size = tuple(config["pattern_size"])
    board_type = config.get("board_type", "chessboard")
    image_format = config.get("image_format", "png")

    print(f"\n正在连接机械臂（产品: {product}）...")
    robot = create_arm_client(product, host=host, port=port)
    if not robot.connect(acquire_control=True):
        print("✗ 机械臂连接失败")
        return 0
    print("✓ 机械臂连接成功")

    saved_count = 0
    try:
        try:
            camera = _open_camera(camera_source, resolution, usb_device_id)
        except (RuntimeError, OSError) as e:
            print(f"✗ 相机未找到: {e}")
            return 0

        try:
            print(f"\n移动到起始关节角: {init_joint_pose}")
            if not _move_joint_to_init_slowly(robot, init_joint_pose, product):
                print("✗ 移动到起始位置失败")
                return 0
            time.sleep(1.0)

            start_pose = robot.get_end_pose()
            if not start_pose:
                print("✗ 无法获取末端位姿")
                return 0
            waypoints = generate_spherical_waypoints_static(start_pose, angle_span, trans_span)
            print(f"计划采集 {len(waypoints)} 个位姿的图像")

            window_name = f"内参自动采集 - {camera_type}"
            cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
            window_resized = False

            for i, target in enumerate(waypoints):
                print(f"--> 位姿 {i + 1}/{len(waypoints)}")
                if not robot.move_end_pose(position=target[0], quaternion=target[1], blocking=True):
                    print("    运动不可达，跳过")
                    continue
                time.sleep(2.0)

                wait_printed = False
                save_image = None
                save_corners = None
                while True:
                    image = camera.get_bgr()
                    if image is None:
                        continue
                    vis_image, detected, corners = detect_and_visualize_corners(
                        image, pattern_size, board_type
                    )
                    if detected and corners is not None:
                        save_image = image.copy()
                        save_corners = corners
                        break
                    if not wait_printed:
                        print("    未检测到棋盘格，请移动标定板至视野内...")
                        wait_printed = True
                    cv2.putText(
                        vis_image,
                        "Move calibration board into view",
                        (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 0, 255),
                        2,
                    )
                    if not window_resized:
                        cv2.resizeWindow(window_name, vis_image.shape[1], vis_image.shape[0])
                        window_resized = True
                    cv2.imshow(window_name, vis_image)
                    cv2.waitKey(1)
                    time.sleep(0.3)

                if save_image is None or save_corners is None:
                    print("    跳过：未检测到棋盘格")
                    continue
                _, re_detected, re_corners = detect_and_visualize_corners(
                    save_image, pattern_size, board_type
                )
                if not re_detected or re_corners is None:
                    print("    跳过：保存前复检未通过")
                    continue
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
                filename = f"calib_{camera_type}_{timestamp}.{image_format}"
                filepath = output_dir / filename
                cv2.imwrite(str(filepath), save_image)
                np.savez(
                    filepath.with_suffix(".npz"),
                    corners=save_corners,
                    detected=True,
                    pattern_size=pattern_size,
                    board_type=board_type,
                )
                saved_count += 1
                print(f"    [保存] {filename} (共 {saved_count} 张)")

            robot.move_end_pose(position=start_pose[0], quaternion=start_pose[1], blocking=True)
        finally:
            cv2.destroyAllWindows()
            camera.deinit()
    finally:
        robot.disconnect()

    print(f"\n自动采集完成，共保存 {saved_count} 张图像")
    return saved_count
