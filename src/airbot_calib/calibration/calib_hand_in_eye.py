import cv2
import numpy as np
import pyrealsense2 as rs
import time
import os
import datetime
import yaml
from pathlib import Path
from scipy.spatial.transform import Rotation as R
from airbot_calib.arm import ProductName, create_arm_client
from airbot_calib.detect.airbot_camera import (
    RealsenseCamera,
    USBCamera,
)  # noqa: F401  保留以兼容外部 import
from airbot_calib.detect.aruco import AirbotAruco
from airbot_calib.detect.camera_factory import create_camera

from .calib_cam_intrisics import load_camera_params
import matplotlib

# 设置matplotlib后端，避免Qt插件问题
try:
    matplotlib.use("TkAgg")  # 尝试使用TkAgg后端
except:
    try:
        matplotlib.use("Agg")  # 如果TkAgg不可用，使用Agg后端（非交互式）
    except:
        pass  # 如果都不可用，使用默认后端
import matplotlib.pyplot as plt

P7_INIT_MOVE_VELOCITY_SCALING = 0.06
P7_INIT_MOVE_ACCELERATION_SCALING = 0.06


def _move_joint_to_init_slowly(robot, init_joint_pose, product):
    if product == "airbot_p7":
        return robot.move_joint(
            init_joint_pose,
            blocking=True,
            velocity_scaling_factor=P7_INIT_MOVE_VELOCITY_SCALING,
            acceleration_scaling_factor=P7_INIT_MOVE_ACCELERATION_SCALING,
        )
    return robot.move_joint(init_joint_pose, blocking=True)


def generate_spherical_waypoints_static(center_pose, angle_span, trans_span):
    """
    根据中心位姿与参数生成与眼在手上标定一致的 waypoints（可被内参采集等复用）。
    返回列表，每项为 [position_list, quaternion_list]。
    """
    center_pos = np.array(center_pose[0])
    center_quat = center_pose[1]
    center_rot = R.from_quat(center_quat)
    waypoints = [center_pose]
    angle_full = angle_span
    angle_half = angle_span / 2.0
    trans_step = trans_span
    axes = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}

    def add_rot_points(angle):
        for axis_name in ["x", "y", "z"]:
            axis = axes[axis_name]
            delta_rot_p = R.from_rotvec(np.array(axis) * np.radians(angle))
            waypoints.append([center_pos.tolist(), (center_rot * delta_rot_p).as_quat().tolist()])
            delta_rot_n = R.from_rotvec(np.array(axis) * np.radians(-angle))
            waypoints.append([center_pos.tolist(), (center_rot * delta_rot_n).as_quat().tolist()])

    add_rot_points(angle_full)
    add_rot_points(angle_half)
    waypoints.append([(center_pos + np.array([trans_step / 2, 0, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([-trans_step / 2, 0, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([0, trans_step, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([0, -trans_step, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([0, 0, trans_step / 3])).tolist(), center_quat])
    return waypoints


def generate_conservative_waypoints_static(center_pose, angle_span, trans_span):
    """
    P7 友好的保守采样点：保留 x/z 方向旋转，降低 y 方向正向旋转与大平移导致的不可达风险。
    返回列表每项为 [position_list, quaternion_list]。
    """
    center_pos = np.array(center_pose[0])
    center_quat = center_pose[1]
    center_rot = R.from_quat(center_quat)
    waypoints = [center_pose]
    angle_full = float(angle_span)
    angle_half = angle_full / 2.0
    trans_step = float(trans_span)
    axes = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}

    def add_rot(axis_name, angle):
        delta = R.from_rotvec(np.array(axes[axis_name]) * np.radians(angle))
        waypoints.append([center_pos.tolist(), (center_rot * delta).as_quat().tolist()])

    for angle in (angle_full, -angle_full, angle_half, -angle_half):
        add_rot("x", angle)
        add_rot("z", angle)

    # y 正向在当前 P7 姿态下更容易不可达，仅保留较小的负向 y 旋转增加姿态多样性。
    add_rot("y", -angle_half)

    waypoints.append([(center_pos + np.array([trans_step / 3, 0, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([-trans_step / 3, 0, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([0, trans_step / 2, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([0, -trans_step / 2, 0])).tolist(), center_quat])
    waypoints.append([(center_pos + np.array([0, 0, trans_step / 4])).tolist(), center_quat])
    return waypoints


class HighPrecisionCalibrator:
    def __init__(
        self,
        output_dir=None,
        camera_source: str = "realsense",
        resolution: str = "720p",
        usb_device_id: int = 0,
        usb_intrinsic_file: str = None,
        realsense_intrinsic_file: str = None,
        marker_length: float = 0.096,
        marker_dict: str = "auto",
        product: ProductName = "airbot_play",
        host: str = "localhost",
        port: int = 50051,
    ):
        # ================= [高精度配置] =================
        self.marker_length = float(marker_length)  # [重要] 标定板实际边长 (米)
        self.marker_dict = marker_dict  # auto 会依次尝试常用 ArUco 字典
        self.marker_id = None
        self._last_marker_signature = None

        # 自动采样参数
        self.sample_counts = 17  # 这里的数字仅作记录，实际点数由生成策略决定
        self.angle_span = 20  # 全角度范围 (度) - 建议 30 度
        self.trans_span = 0.1  # 平移范围 (米) - 建议 5 厘米
        self.marker_detect_timeout = 5.0  # 自动采样单点等待 ArUco 的最长时间（秒）
        self.reference_translation_mm = None  # 可选手量参考值 [x, y, z]，单位 mm
        self.reference_translation_weight = 0.3  # 参考值参与算法选择的权重

        # 产品 / 连接配置（airbot_play / airbot_p7 由工厂分发）
        self.product: ProductName = product
        self.host = host
        self.port = port

        # [自定义初始位置]
        # 如果为 None，则以程序启动时机械臂的位置为准
        # 如果填入关节角列表 (弧度)，则自动移动到该位置开始
        # 注意：airbot_play 为 6 维，airbot_p7 为 7 维；CLI 在调用前已按产品 DOF 校验。
        self.init_joint_pose = None

        # 输出目录（支持自定义）
        self.output_dir = output_dir if output_dir else "calib_result"
        # ===============================================

        self.camera_source = camera_source
        self.resolution = resolution
        self.usb_device_id = usb_device_id
        self.usb_intrinsic_file = usb_intrinsic_file
        self.realsense_intrinsic_file = realsense_intrinsic_file

        # --- 1. 相机初始化 ---
        if self.camera_source == "usb":
            self.camera = USBCamera(device_id=self.usb_device_id, resolution=self.resolution)
            self.camera_matrix = None
            self.dist_coeffs = None
            print(
                f"USB 相机已初始化: device_id={self.usb_device_id}, resolution={self.camera.WIDTH}x{self.camera.HEIGHT}"
            )
            if self.usb_intrinsic_file:
                intrinsic_path = Path(self.usb_intrinsic_file).expanduser()
                if intrinsic_path.exists():
                    try:
                        cam_mtx, cam_dist = load_camera_params(str(intrinsic_path))
                        if cam_mtx is not None and cam_dist is not None:
                            self.camera_matrix = np.array(cam_mtx, dtype=np.float64)
                            self.dist_coeffs = np.array(cam_dist, dtype=np.float64)
                            print(f"已加载 USB 相机内参: {intrinsic_path}")
                        else:
                            print(f"警告: 内参文件解析为空: {intrinsic_path}")
                    except Exception as e:
                        print(f"警告: 读取 USB 内参失败: {e}")
                else:
                    print(f"警告: USB 内参文件不存在: {intrinsic_path}")
        else:
            # 走 RGB-D 相机（realsense / orbbec），通过工厂构造，统一接口；
            # 各相机自身处理 yaml 加载和 pipeline 回退。
            self.camera = create_camera(
                self.camera_source,
                resolution=self.resolution,
                color_only=True,
                quiet_intrinsic=bool(self.realsense_intrinsic_file),
            )
            self.camera_matrix = np.array(self.camera.INTRINSIC)
            self.dist_coeffs = np.array(self.camera.DISTORTION)

            # 优先使用显式提供的内参标定结果（camera_params.txt），覆盖默认/出厂内参
            if self.realsense_intrinsic_file:
                intrinsic_path = Path(self.realsense_intrinsic_file).expanduser()
                if intrinsic_path.exists():
                    try:
                        cam_mtx, cam_dist = load_camera_params(str(intrinsic_path))
                        if cam_mtx is not None and cam_dist is not None:
                            self.camera_matrix = np.array(cam_mtx, dtype=np.float64)
                            self.dist_coeffs = np.array(cam_dist, dtype=np.float64)
                            print(f"已加载相机内参标定结果（{self.camera_source}）: {intrinsic_path}")
                        else:
                            print(f"警告: 内参文件解析为空，沿用默认内参: {intrinsic_path}")
                    except Exception as e:
                        print(f"警告: 读取内参文件失败，沿用默认内参: {e}")
                else:
                    print(f"警告: 内参文件不存在，沿用默认内参: {intrinsic_path}")

        # --- 2. Aruco 初始化 (使用 detect/aruco.py，采用亚像素优化) ---
        if self.camera_matrix is None or self.dist_coeffs is None:
            print("警告: 未提供有效相机内参，眼在手上外参将无法可靠计算。")
            self.aruco_detector = None
        else:
            aruco_dicts = self._resolve_aruco_dicts(self.marker_dict)
            print(f"ArUco 字典候选: {self._aruco_dict_names(aruco_dicts)}")
            print(f"ArUco marker 边长: {self.marker_length:.5f} m")
            self.aruco_detector = AirbotAruco(
                aruco_dict=aruco_dicts,
                camera_matrix=self.camera_matrix,
                dist_coeffs=self.dist_coeffs,
                marker_size=self.marker_length,
                target_ids=[self.marker_id] if self.marker_id is not None else None,
                max_reprojection_error_px=5.0,
            )

        self._check_camera_stream_ready()

        # --- 3. AIRBOT 初始化（按产品分发到对应 SDK 客户端）---
        print(f"正在连接 AIRBOT 机械臂（产品: {self.product}）...")
        self.robot = create_arm_client(self.product, host=self.host, port=self.port)
        if not self.robot.connect(acquire_control=True):
            raise Exception("连接失败")
        print("机械臂连接成功。")

        # 数据容器
        self.R_base_end = []
        self.t_base_end = []
        self.R_cam_marker = []
        self.t_cam_marker = []
        self.auto_skipped_points = []

    def _check_camera_stream_ready(self):
        """Fail before robot control if the selected camera is not delivering color frames."""
        try:
            frame = self.camera.get_bgr()
        except Exception as exc:
            raise RuntimeError(
                "相机已初始化，但没有拿到彩色图像帧；已在机械臂动作前停止。"
                "请确认相机未被 realsense-viewer/其它程序占用，USB 连接稳定，"
                "或改用 --resolution 480p 后重试。"
            ) from exc
        if frame is None or getattr(frame, "size", 0) == 0:
            raise RuntimeError("相机预检失败：获取到空图像帧")
        print(f"相机取帧预检通过: {frame.shape[1]}x{frame.shape[0]}")

    @staticmethod
    def _resolve_aruco_dicts(marker_dict):
        if marker_dict is None:
            marker_dict = "auto"
        if isinstance(marker_dict, int):
            return [marker_dict]
        name = str(marker_dict).strip()
        if name.lower() == "auto":
            return [
                cv2.aruco.DICT_6X6_250,
                cv2.aruco.DICT_ARUCO_ORIGINAL,
                cv2.aruco.DICT_5X5_250,
                cv2.aruco.DICT_4X4_250,
            ]
        if not hasattr(cv2.aruco, name):
            print(f"警告: 未知 ArUco 字典 {name!r}，回退到 auto")
            return HighPrecisionCalibrator._resolve_aruco_dicts("auto")
        return [getattr(cv2.aruco, name)]

    @staticmethod
    def _aruco_dict_names(dict_ids):
        known = {
            getattr(cv2.aruco, name): name
            for name in dir(cv2.aruco)
            if name.startswith("DICT_") and isinstance(getattr(cv2.aruco, name), int)
        }
        return [known.get(dict_id, str(dict_id)) for dict_id in dict_ids]

    def _aruco_dict_name(self, dict_id):
        return self._aruco_dict_names([dict_id])[0]

    def _report_marker_detection(self, ids):
        if ids is None or len(ids) == 0 or self.aruco_detector is None:
            return
        dict_id = getattr(self.aruco_detector, "last_dict_id", None)
        marker_ids = tuple(int(i) for i in np.array(ids).reshape(-1))
        signature = (dict_id, marker_ids)
        if signature == self._last_marker_signature:
            return
        self._last_marker_signature = signature
        dict_name = self._aruco_dict_name(dict_id) if dict_id is not None else "unknown"
        print(f"    检测到 ArUco: dict={dict_name}, ids={list(marker_ids)}")

    def get_robot_pose(self):
        """获取机械臂末端位姿 (RotationMatrix, Translation)"""
        end_pose = self.robot.get_end_pose()
        if end_pose is None:
            return None, None

        pos = np.array(end_pose[0])
        quat = end_pose[1]  # [x, y, z, w]
        rot_mat = R.from_quat(quat).as_matrix()
        return rot_mat, pos

    def get_current_joint_positions(self):
        """读取当前关节角，失败时返回 None。"""
        try:
            joint_state = self.robot.get_joint_state()
            if joint_state is None:
                return None
            positions = getattr(joint_state, "positions", None)
            return list(positions) if positions is not None else None
        except Exception as exc:
            print(f"    [警告] 读取当前关节角失败: {exc}")
            return None

    def get_high_precision_marker_pose(self, sample_frames=30):
        """
        [高精度采集] 连续采集多帧，去除异常值后取平均
        使用 detect/aruco.py 进行检测，并实时显示可视化效果
        """
        rvecs_list = []
        tvecs_list = []
        Rmats_list = []

        min_valid_frames = max(10, int(sample_frames * 0.5))
        max_attempts = max(sample_frames, min_valid_frames * 4)
        print(
            f"    正在进行高精度视觉采样 " f"(目标有效 {min_valid_frames} 帧，最多尝试 {max_attempts} 帧)...",
            end="",
            flush=True,
        )

        if self.aruco_detector is None:
            print(" 失败（缺少 ArUco 检测器）")
            return None, None

        for i in range(max_attempts):
            # 使用 camera 对象或 pipeline 获取图像
            image = self.camera.get_bgr()

            # 使用 AirbotAruco 进行检测，putAxis=True 启用可视化
            vis_image, Rmats, rvecs, tvecs, ids, corners = self.aruco_detector.detect(
                image, putAxis=True
            )

            if ids is not None and len(ids) > 0 and len(rvecs) > 0:
                self._report_marker_detection(ids)
                # 使用第一个检测到的 marker
                rvecs_list.append(rvecs[0].ravel())
                tvecs_list.append(tvecs[0].ravel())
                Rmats_list.append(Rmats[0])
                if len(tvecs_list) >= min_valid_frames:
                    cv2.imshow("ArUco Detection - High Precision View", vis_image)
                    cv2.waitKey(1)
                    break

            # 实时显示可视化效果
            cv2.imshow("ArUco Detection - High Precision View", vis_image)
            cv2.waitKey(1)

        print(f" 完成（有效 {len(tvecs_list)}/{i + 1}）")

        if len(tvecs_list) < min_valid_frames:
            print("    [失败] 有效帧数不足，视野不稳定")
            return None, None

        # --- 数据滤波与平均 ---
        # 1. 转换为 numpy 数组
        t_data = np.array(tvecs_list)
        r_data = np.array(rvecs_list)
        R_data = np.array(Rmats_list)

        # 2. 简单的均值滤波 (也可以用中值 np.median)
        t_avg = np.mean(t_data, axis=0)
        r_vec_avg = np.mean(r_data, axis=0)  # 旋转向量在小范围内平均是可行的

        # 3. 转回旋转矩阵
        rot_mat, _ = cv2.Rodrigues(r_vec_avg)
        return rot_mat, t_avg

    def wait_until_marker_detected(self, timeout_sec=None):
        """
        在当前位姿下循环取图检测，直到至少一帧检测到 ArUco 标定板。
        timeout_sec 为 None 时无限等待；自动模式传入超时后会跳过不可见点。
        """
        if self.aruco_detector is None:
            print("    缺少 ArUco 检测器，无法检测标定板。")
            return False

        start_time = time.time()
        wait_printed = False
        while True:
            image = self.camera.get_bgr()
            vis_image, Rmats, rvecs, tvecs, ids, corners = self.aruco_detector.detect(
                image, putAxis=True
            )
            if ids is not None and len(ids) > 0:
                self._report_marker_detection(ids)
                return True
            elapsed = time.time() - start_time
            if timeout_sec is not None and elapsed >= timeout_sec:
                return False
            if not wait_printed:
                print("    未检测到标定板，请移动标定板至视野内...")
                wait_printed = True
            remaining = "" if timeout_sec is None else f" ({max(timeout_sec - elapsed, 0.0):.1f}s)"
            cv2.putText(
                vis_image,
                f"Marker not visible{remaining}",
                (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2,
            )
            cv2.imshow("ArUco Detection - High Precision View", vis_image)
            cv2.waitKey(1)
            time.sleep(0.5)

    def _record_skipped_auto_point(self, point_index, target, reason):
        joints = self.get_current_joint_positions()
        record = {
            "point": point_index,
            "reason": reason,
            "target_position": list(target[0]),
            "target_quaternion": list(target[1]),
            "joint_positions": joints,
        }
        self.auto_skipped_points.append(record)
        print(f"    [跳过] 点位 {point_index}: {reason}")
        print(f"      目标末端位置: {record['target_position']}")
        print(f"      目标末端四元数: {record['target_quaternion']}")
        print(f"      当前关节角: {joints if joints is not None else '读取失败'}")

    def _print_auto_skip_summary(self):
        if not self.auto_skipped_points:
            print("\n自动采样跳过点位: 无")
            return
        print("\n========== 自动采样跳过点位汇总 ==========")
        for item in self.auto_skipped_points:
            print(f"点位 {item['point']}: {item['reason']}")
            print(f"  目标末端位置: {item['target_position']}")
            print(f"  目标末端四元数: {item['target_quaternion']}")
            print(
                f"  当前关节角: {item['joint_positions'] if item['joint_positions'] is not None else '读取失败'}"
            )
        print("==========================================")

    def generate_spherical_waypoints(self, center_pose):
        """生成 P7 友好的保守采样点。"""
        return generate_conservative_waypoints_static(center_pose, self.angle_span, self.trans_span)

    def run(self):
        print("\n================ 高精度自动标定 ================")

        if self.aruco_detector is None:
            print("缺少有效相机内参，无法进行眼在手上外参标定。")
            return False

        # 1. 移动到初始位置；若配置了 init_joint_pose，自动模式与手动模式保持一致。
        if self.init_joint_pose is not None:
            print(f"移动到自定义初始关节角: {self.init_joint_pose}")
            _move_joint_to_init_slowly(self.robot, self.init_joint_pose, self.product)
            time.sleep(1.0)
        else:
            print("使用当前机械臂位置作为初始中心点。")

        start_pose = self.robot.get_end_pose()
        if not start_pose:
            print("无法获取机械臂状态！")
            return
        # 2. 生成轨迹
        targets = self.generate_spherical_waypoints(start_pose)
        print(f"计划采集 {len(targets)} 个高精度样本...")

        # 3. 执行
        valid_samples = 0
        self.auto_skipped_points = []
        for i, target in enumerate(targets):
            point_index = i + 1
            print(f"--> 点位 {point_index}/{len(targets)}")

            # 移动
            if not self.robot.move_end_pose(
                position=target[0], quaternion=target[1], blocking=True
            ):
                self._record_skipped_auto_point(point_index, target, "运动不可达")
                continue

            # 必须等待机械臂完全静止，避免残余抖动影响精度
            time.sleep(3.0)

            # 若当前位姿检测不到标定板，有限等待后跳过，避免自动流程卡死。
            if not self.wait_until_marker_detected(timeout_sec=self.marker_detect_timeout):
                self._record_skipped_auto_point(
                    point_index,
                    target,
                    f"{self.marker_detect_timeout:.1f}s 内未检测到 ArUco 标定板",
                )
                continue

            # 采集
            R_rob, t_rob = self.get_robot_pose()
            R_cam, t_cam = self.get_high_precision_marker_pose(sample_frames=60)

            if R_rob is not None and R_cam is not None:
                self.R_base_end.append(R_rob)
                self.t_base_end.append(t_rob)
                self.R_cam_marker.append(R_cam)
                self.t_cam_marker.append(t_cam)
                valid_samples += 1
                print(f"    [成功] 累计有效样本: {valid_samples}")
            else:
                self._record_skipped_auto_point(point_index, target, "高精度视觉采样失败")

        # 4. 复位
        self.robot.move_end_pose(position=start_pose[0], quaternion=start_pose[1], blocking=True)
        self._print_auto_skip_summary()

        # 5. 计算
        if valid_samples >= 5:
            return self.compute_calibration()
        else:
            print("有效样本不足，无法计算。")
            return False

    def run_manual(self, sample_frames=60):
        print("\n================ 手动标定（眼在手上） ================")

        if self.aruco_detector is None:
            print("缺少有效相机内参，无法进行眼在手上外参标定。")
            return False

        if self.init_joint_pose is not None:
            print(f"移动到自定义初始关节角: {self.init_joint_pose}")
            _move_joint_to_init_slowly(self.robot, self.init_joint_pose, self.product)
            time.sleep(1.0)

        print("进入重力补偿模式，拖动机械臂调整姿态。")
        if not self.robot.enter_gravity_compensation():
            print("进入重力补偿模式失败")
            return False

        print("按 's' 采集当前样本，按 'q' 结束并计算结果。")
        window_name = "ArUco Detection - Manual Hand-in-Eye"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

        try:
            while True:
                image = self.camera.get_bgr()
                vis_image, Rmats, rvecs, tvecs, ids, corners = self.aruco_detector.detect(
                    image, putAxis=True
                )
                cv2.putText(
                    vis_image,
                    f"Saved: {len(self.R_base_end)}  |  s: save  q: finish",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2,
                )
                cv2.imshow(window_name, vis_image)
                key = cv2.waitKey(1) & 0xFF

                if key == ord("q"):
                    print("用户结束采样。")
                    break

                if key == ord("s"):
                    if ids is None or len(ids) == 0:
                        print("    [失败] 未检测到标定板，跳过本次采样")
                        continue

                    R_rob, t_rob = self.get_robot_pose()
                    R_cam, t_cam = self.get_high_precision_marker_pose(sample_frames=sample_frames)
                    if R_rob is not None and R_cam is not None:
                        self.R_base_end.append(R_rob)
                        self.t_base_end.append(t_rob)
                        self.R_cam_marker.append(R_cam)
                        self.t_cam_marker.append(t_cam)
                        print(f"    [成功] 已保存样本: {len(self.R_base_end)}")
                    else:
                        print("    [失败] 本次采样无效")
        finally:
            self.robot.exit_gravity_compensation()

        if len(self.R_base_end) >= 5:
            return self.compute_calibration()
        else:
            print(f"有效样本不足（当前 {len(self.R_base_end)}），无法计算。至少需要 5 个样本。")
            return False

    def compute_calibration(self):
        print("\n正在使用多种 Hand-Eye 算法进行求解...")

        methods = [
            ("Tsai", cv2.CALIB_HAND_EYE_TSAI),
            ("Park", cv2.CALIB_HAND_EYE_PARK),
            ("Horaud", cv2.CALIB_HAND_EYE_HORAUD),
            ("Andreff", cv2.CALIB_HAND_EYE_ANDREFF),
            ("Daniilidis", cv2.CALIB_HAND_EYE_DANIILIDIS),
        ]

        candidates = []
        reference = None
        if self.reference_translation_mm is not None:
            reference = np.array(self.reference_translation_mm, dtype=float).reshape(3)
            print(f"手量参考平移 [mm]: {reference.tolist()}")
            print(f"参考值权重: {self.reference_translation_weight}")

        for name, method in methods:
            try:
                R_test, t_test = cv2.calibrateHandEye(
                    self.R_base_end,
                    self.t_base_end,
                    self.R_cam_marker,
                    self.t_cam_marker,
                    method=method,
                )
            except cv2.error as e:
                print(f"  {name:<10}: 求解失败 ({e})")
                continue

            residual_mm, residual_deg = self._hand_eye_motion_residual(R_test, t_test)
            T_test = self._make_transform(R_test, t_test)
            t_mm = T_test[:3, 3] * 1000.0
            inv_t_mm = np.linalg.inv(T_test)[:3, 3] * 1000.0
            ref_err_mm = float(np.linalg.norm(t_mm - reference)) if reference is not None else 0.0
            score = residual_mm + self.reference_translation_weight * ref_err_mm
            candidates.append((score, name, R_test, t_test, residual_mm, residual_deg, ref_err_mm))

            ref_text = f", 参考差={ref_err_mm:7.2f}mm" if reference is not None else ""
            print(
                f"  {name:<10}: t=[{t_mm[0]:8.2f}, {t_mm[1]:8.2f}, {t_mm[2]:8.2f}]mm, "
                f"inv_t=[{inv_t_mm[0]:8.2f}, {inv_t_mm[1]:8.2f}, {inv_t_mm[2]:8.2f}]mm, "
                f"残差={residual_mm:7.2f}mm/{residual_deg:6.2f}deg{ref_text}, score={score:7.2f}"
            )

        if not candidates:
            print("所有 Hand-Eye 算法均求解失败。")
            return False

        candidates.sort(key=lambda item: item[0])
        _, best_name, R_cam2end, t_cam2end, best_res_mm, best_res_deg, best_ref_mm = candidates[0]
        print(
            f"\n选择算法: {best_name} "
            f"(残差 {best_res_mm:.2f}mm/{best_res_deg:.2f}deg"
            + (f", 参考差 {best_ref_mm:.2f}mm" if reference is not None else "")
            + ")"
        )

        print("\n========== [高精度标定结果] Eye-in-Hand ==========")
        print(f"平移向量 (x, y, z) [米]:\n {t_cam2end.ravel()}")
        print(f"旋转矩阵:\n{R_cam2end}")

        quat = R.from_matrix(R_cam2end).as_quat()
        print(f"四元数 [x, y, z, w]: {quat}")
        T_cam2end = self._make_transform(R_cam2end, t_cam2end)
        T_end2cam = np.linalg.inv(T_cam2end)
        print(f"反向平移 end_in_cam [米]:\n {T_end2cam[:3, 3]}")
        print("==================================================")

        # 保存标定结果用于可视化
        self.R_cam2end = R_cam2end
        self.t_cam2end = t_cam2end

        # 保存标定结果到 YAML 文件
        self.save_calibration_to_yaml(R_cam2end, t_cam2end)

        # 可视化相机和末端坐标系的关系
        self.visualize_calibration()
        return True

    @staticmethod
    def _make_transform(rotation_matrix, translation_vector):
        T = np.eye(4)
        T[:3, :3] = np.array(rotation_matrix, dtype=float)
        T[:3, 3] = np.array(translation_vector, dtype=float).reshape(3)
        return T

    def _hand_eye_motion_residual(self, R_cam2end, t_cam2end):
        """Evaluate AX=XB residual over all pose pairs. Returns mean translation mm and rotation deg."""
        X = self._make_transform(R_cam2end, t_cam2end)
        trans_errors = []
        rot_errors = []
        n = len(self.R_base_end)
        for i in range(n):
            T_base_end_i = self._make_transform(self.R_base_end[i], self.t_base_end[i])
            T_cam_marker_i = self._make_transform(self.R_cam_marker[i], self.t_cam_marker[i])
            for j in range(i + 1, n):
                T_base_end_j = self._make_transform(self.R_base_end[j], self.t_base_end[j])
                T_cam_marker_j = self._make_transform(self.R_cam_marker[j], self.t_cam_marker[j])
                A = np.linalg.inv(T_base_end_j) @ T_base_end_i
                B = T_cam_marker_j @ np.linalg.inv(T_cam_marker_i)
                delta = np.linalg.inv(A @ X) @ (X @ B)
                trans_errors.append(float(np.linalg.norm(delta[:3, 3]) * 1000.0))
                rot_errors.append(float(R.from_matrix(delta[:3, :3]).magnitude() * 180.0 / np.pi))
        if not trans_errors:
            return float("inf"), float("inf")
        return float(np.mean(trans_errors)), float(np.mean(rot_errors))

    def draw_frame(self, T, ax=None, name="frame"):
        """
        绘制3D坐标系

        Args:
            T: 4x4齐次变换矩阵
            ax: matplotlib 3D axes对象
            name: 坐标系名称

        Returns:
            ax: matplotlib 3D axes对象
        """
        length = 0.1
        linewidth = 1.0
        if ax is None:
            fig = plt.figure()
            ax = fig.add_subplot(111, projection="3d")

        origin = T[:3, 3]
        x_axis = T[:3, 0] * length
        y_axis = T[:3, 1] * length
        z_axis = T[:3, 2] * length

        ax.quiver(*origin, *x_axis, color="r", linewidth=linewidth)
        ax.quiver(*origin, *y_axis, color="g", linewidth=linewidth)
        ax.quiver(*origin, *z_axis, color="b", linewidth=linewidth)

        if origin[0] == 0 and origin[1] == 0 and origin[2] == 0:
            coord_str = f"{name} (0,0,0)"
        else:
            coord_str = f"{name} ({origin[0]:.3f},{origin[1]:.3f},{origin[2]:.3f})"
        ax.text(*origin, coord_str, fontsize=10)

        ax.set_xlim([-0.25, 0.25])
        ax.set_ylim([-0.25, 0.25])
        ax.set_zlim([-0.25, 0.25])
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
        ax.set_box_aspect([0.5, 0.5, 0.5])

        return ax

    def save_calibration_to_yaml(self, R_cam2end, t_cam2end):
        """
        保存标定结果到 YAML 文件
        格式与 Calibration_Report.txt 中的 yaml format 一致

        Args:
            R_cam2end: 旋转矩阵 (3x3)
            t_cam2end: 平移向量 (3x1)
        """
        # 创建输出目录
        os.makedirs(self.output_dir, exist_ok=True)

        # 生成文件名（使用日期时间）
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(self.output_dir, f"res_{timestamp}.yaml")

        # 构建4x4外参矩阵 (cam2end)
        extrinsics = np.eye(4)
        extrinsics[:3, :3] = R_cam2end
        extrinsics[:3, 3] = t_cam2end.ravel()

        # 写入 YAML 文件（手动格式化以匹配报告格式）
        try:
            with open(output_file, "w", encoding="utf-8") as f:
                # 写入文件头注释
                f.write(f"# camera_config.yaml\n")
                f.write(
                    f"# Generated on: {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n"
                )
                f.write(f"# Hand-in-Eye Calibration Result\n")
                f.write(f"# Marker size: {self.marker_length} m\n")
                f.write(f"# Calibration method: Daniilidis/Tsai\n\n")

                # 写入 camera 部分
                f.write("camera:\n")
                f.write(f"  type: {self.camera_source}\n")
                if self.camera_source == "usb":
                    f.write(f"  resolution: {self.camera.WIDTH}x{self.camera.HEIGHT}\n")
                    f.write("  profile: [0, 0, 0]\n")
                else:
                    f.write(f"  resolution: {self.resolution}\n")
                    f.write(
                        f"  profile: [{self.camera.WIDTH}, {self.camera.HEIGHT}, {self.camera.FPS}]\n"
                    )

                # 写入 intrinsics（格式：每行一个列表，与报告格式一致）
                f.write("  intrinsics:\n")
                for row in self.camera_matrix:
                    # 格式化数字，保持对齐（与报告格式一致）
                    formatted_vals = []
                    for val in row:
                        # 转换为 Python 标量（float）以避免格式化错误
                        val_scalar = float(val)
                        if val_scalar == 0.0:
                            formatted_vals.append("  0.        ")
                        else:
                            formatted_vals.append(f"{val_scalar:15.8f}")
                    row_str = ", ".join(formatted_vals)
                    f.write(f"    - [{row_str}]\n")

                # 写入 distortion（格式：单行列表，与报告格式一致）
                f.write("  distortion:\n")
                formatted_dist = []
                # 确保 dist_coeffs 是一维数组并转换为 Python 标量
                dist_flat = np.array(self.dist_coeffs).flatten()
                for val in dist_flat:
                    # 转换为 Python 标量（float）以避免格式化错误
                    val_scalar = float(val)
                    formatted_dist.append(f"{val_scalar:15.8f}")
                dist_str = ", ".join(formatted_dist)
                f.write(f"    - [{dist_str}]\n")

                # 写入 extrinsics（格式：每行一个列表，缩进4空格，与 distortion 格式一致）
                f.write("  extrinsics:\n")
                for row in extrinsics:
                    # 格式化数字，保持对齐（与报告格式一致）
                    formatted_vals = []
                    for val in row:
                        # 转换为 Python 标量（float）以避免格式化错误
                        val_scalar = float(val)
                        if val_scalar == 0.0:
                            formatted_vals.append(" 0.        ")
                        else:
                            formatted_vals.append(f"{val_scalar:15.8f}")
                    row_str = ", ".join(formatted_vals)
                    f.write(f"    - [{row_str}]\n")

            print(f"\n标定结果已保存到: {output_file}")
        except Exception as e:
            print(f"保存 YAML 文件失败: {e}")
            import traceback

            traceback.print_exc()

    def visualize_calibration(self):
        """
        可视化相机和末端坐标系的关系
        帮助理解相机与末端执行器的空间关系
        """
        print("\n正在生成可视化图像...")

        try:
            # 构建4x4齐次变换矩阵 cam2end
            cam2end = np.eye(4)
            cam2end[:3, :3] = self.R_cam2end
            cam2end[:3, 3] = self.t_cam2end.ravel()

            # 绘制末端坐标系 (eef) - 作为参考坐标系
            ax = self.draw_frame(np.eye(4), name="eef")
            fig = ax.figure  # 获取 figure 对象

            # 绘制相机坐标系 (cam) - 相对于末端坐标系
            self.draw_frame(cam2end, ax=ax, name="cam")

            # 设置视角
            ax.view_init(elev=20, azim=70)

            # 设置标题
            ax.set_title(
                "Hand-in-Eye Calibration Visualization\n(Red=X, Green=Y, Blue=Z)", fontsize=12
            )

            # 保存图像文件（避免显示问题）
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            output_file = os.path.join(self.output_dir, f"visualization_{timestamp}.png")
            os.makedirs(self.output_dir, exist_ok=True)
            plt.savefig(output_file, dpi=150, bbox_inches="tight")
            print(f"可视化图像已保存: {output_file}")

            # 打印坐标系信息
            origin_eef = np.array([0, 0, 0])
            origin_cam = cam2end[:3, 3]
            print(f"\n坐标系信息:")
            print(
                f"  EEF (末端执行器): 原点 ({origin_eef[0]:.3f}, {origin_eef[1]:.3f}, {origin_eef[2]:.3f})"
            )
            print(f"  CAM (相机): 原点 ({origin_cam[0]:.3f}, {origin_cam[1]:.3f}, {origin_cam[2]:.3f})")
            print(f"  相对位置: ({origin_cam[0]:.3f}, {origin_cam[1]:.3f}, {origin_cam[2]:.3f}) 米")

            # 关闭 figure 以释放资源，确保程序可以退出
            plt.close(fig)

        except Exception as e:
            print(f"可视化生成失败: {e}")
            import traceback

            traceback.print_exc()

    def close(self):
        if self.camera is not None:
            # 使用 RealsenseCamera 的 deinit 方法
            self.camera.deinit()
        if getattr(self, "robot", None) is not None:
            self.robot.disconnect()
        cv2.destroyAllWindows()
        # 关闭所有 matplotlib 图形，确保程序可以退出
        plt.close("all")


if __name__ == "__main__":
    calib = HighPrecisionCalibrator()

    # [设置] 如果您想指定初始位置，请取消下面的注释并填入关节角
    # calib.init_joint_pose = [0.0, -0.5, 1.0, 0.0, 1.57, 0.0]
    try:
        calib.run()
    finally:
        calib.close()
