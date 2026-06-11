"""
眼在手外标定：标定板安装在机械臂末端，相机固定，标定相机到机械臂 base 的变换 T_base_cam。
使用手动模式（重力补偿 + 按 s 保存位姿）进行标定。
"""
import cv2
import numpy as np
import time
import os
import datetime
from pathlib import Path
from scipy.spatial.transform import Rotation as R

from airbot_calib.arm import ProductName, create_arm_client
from airbot_calib.calibration.calib_cam_intrisics import load_camera_params
from airbot_calib.detect.airbot_camera import RealsenseCamera  # noqa: F401  保留以兼容外部 import
from airbot_calib.detect.aruco import AirbotAruco
from airbot_calib.detect.charuco import AirbotCharuco
from airbot_calib.detect.camera_factory import create_camera

import matplotlib

try:
    matplotlib.use("TkAgg")
except Exception:
    try:
        matplotlib.use("Agg")
    except Exception:
        pass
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


def build_T_end_board(board_to_end_mm):
    """
    从标定板相对末端的偏移 (mm) 构建 4x4 变换矩阵 T_end_board。
    仅平移，旋转为单位阵。偏移由配置决定；airbot_play 仍可保持 +x 8mm，
    airbot_p7/p7c 可配置为 +x 19.53mm。
    """
    t_m = np.array(board_to_end_mm, dtype=np.float64) / 1000.0  # mm -> m
    T = np.eye(4)
    T[:3, 3] = t_m
    return T


class HandOutEyeCalibrator:
    """
    眼在手外标定器：相机固定，标定板在末端，标定 T_base_cam（camera-to-base）。

    ========== 数学原理 ==========

    场景设置：
    - 相机固定在某处（位置未知，需要标定）
    - ArUco 标定板固定在机械臂末端
    - 机械臂移动到不同位姿，相机观察标定板

    坐标系关系：
    - base: 机械臂基座坐标系
    - end: 机械臂末端坐标系
    - marker/board: 标定板坐标系（固定在末端，相对末端的偏移按产品配置）
    - camera: 相机坐标系

    已知量：
    1. T_base_end: 末端在 base 中的位姿（从机械臂 SDK 获取）
    2. T_end_board: 标定板相对末端的固定偏移（配置文件 board_to_end_mm）
    3. T_cam_marker: 标定板在相机中的位姿（从 ArUco 检测获取）

    计算量：
    - T_base_marker = T_base_end @ T_end_board （标定板在 base 中的位姿）

    求解目标：
    - T_base_cam: 相机在 base 坐标系中的位姿

    OpenCV calibrateHandEye (eye-to-hand 模式) 输入要求：
    - R_gripper2base[], t_gripper2base[]: gripper（此处为 marker）到 base 的变换
    - R_target2cam[], t_target2cam[]: target（此处为 marker）在 cam 坐标系中的位姿

    因此需要：
    - 第1个参数：T_marker_base = T_base_marker^(-1) （需要对 base->marker 求逆）
    - 第2个参数：T_cam_marker （直接使用 ArUco 检测结果）

    ============================
    """

    def __init__(
        self,
        config=None,
        output_dir=None,
        product: ProductName = "airbot_play",
        host: str = "localhost",
        port: int = 50051,
        init_joint_pose=None,
        intrinsic_file: str | None = None,
        camera_source: str = "realsense",
    ):
        """
        config: extrinsic.hand_out_eye 配置 dict。若为 None 则使用默认值。
        output_dir: 标定结果与 YAML、可视化图保存目录。
        product: 机械臂产品（airbot_play / airbot_p7）。
        host / port: SDK 服务地址。
        init_joint_pose: 起始关节角；若为 None 则不主动移动到起始位置。
            CLI 在调用前会按产品 DOF 校验长度。
        intrinsic_file: 可选；camera_params.txt 路径，用于覆盖默认内参。
            CLI 在传入前已解析为绝对路径并验证存在性。
        camera_source: ``realsense`` 或 ``orbbec``，路由到 ``camera_factory.create_camera``。
            眼在手外只用 RGB 流 + 已知机械臂位姿，因此不接受 USB（无法保证内参）。
        """
        cfg = config or {}
        self.product: ProductName = product
        self.host = host
        self.port = port
        self.marker_length = float(cfg.get("marker_length", 0.096))
        self.marker_dict = cfg.get("marker_dict", "DICT_6X6_250")
        self.marker_id = cfg.get("marker_id", 0)
        # board_type: "charuco" 使用整板检测；"aruco"（默认）走单 marker，保持旧行为
        self.board_type = str(cfg.get("board_type", "aruco")).strip().lower()
        self.charuco_squares_x = int(cfg.get("charuco_squares_x", 9))
        self.charuco_squares_y = int(cfg.get("charuco_squares_y", 12))
        self.charuco_square_length = float(cfg.get("charuco_square_length", 0.015))
        self.board_to_end_mm = self._resolve_board_to_end_mm(
            cfg.get("board_to_end_mm", [8, 0, 0]),
            self.product,
        )
        self.init_joint_pose = init_joint_pose
        # 建议拍摄距离 (米)，用于画面提示与距离状态判断
        self.dist_recommended_min = float(cfg.get("dist_recommended_min", 0.2))
        self.dist_recommended_max = float(cfg.get("dist_recommended_max", 0.5))
        # 以下参数已不再使用（自动模式已移除），但保留读取以兼容旧配置文件
        # self.angle_span = int(cfg.get("angle_span", 20))
        # self.trans_span = float(cfg.get("trans_span", 0.1))
        # self.sample_frames = int(cfg.get("sample_frames", 60))
        self.output_dir = output_dir if output_dir else "calib_result"

        self.T_end_board = build_T_end_board(self.board_to_end_mm)

        if camera_source not in ("realsense", "orbbec"):
            raise ValueError(
                f"hand_out_eye 仅支持 realsense / orbbec，收到 camera_source={camera_source!r}"
            )
        self.camera_source = camera_source
        self.camera = create_camera(
            camera_source,
            quiet_intrinsic=bool(intrinsic_file),
        )
        self.camera_matrix = np.array(self.camera.INTRINSIC)
        self.dist_coeffs = np.array(self.camera.DISTORTION)

        if intrinsic_file:
            try:
                cam_mtx, cam_dist = load_camera_params(str(intrinsic_file))
                if cam_mtx is not None and cam_dist is not None:
                    self.camera_matrix = np.array(cam_mtx, dtype=np.float64)
                    self.dist_coeffs = np.array(cam_dist, dtype=np.float64)
                    print(f"已加载内参标定结果（覆盖默认内参）: {intrinsic_file}")
                else:
                    print(f"警告: 内参文件解析为空，沿用默认内参: {intrinsic_file}")
            except Exception as e:
                print(f"警告: 读取内参文件失败，沿用默认内参: {e}")

        if self.board_type == "charuco":
            sq_mm = self.charuco_square_length * 1000
            mk_mm = self.marker_length * 1000
            print(
                f"标定板模式: ChArUco 整板 "
                f"({self.charuco_squares_x}x{self.charuco_squares_y}, "
                f"格子 {sq_mm:.2f}mm / marker {mk_mm:.2f}mm, {self.marker_dict})"
            )
            self.detector = AirbotCharuco(
                dictionary=self._resolve_aruco_dict(self.marker_dict),
                squares_x=self.charuco_squares_x,
                squares_y=self.charuco_squares_y,
                square_length=self.charuco_square_length,
                marker_length=self.marker_length,
                camera_matrix=self.camera_matrix,
                dist_coeffs=self.dist_coeffs,
            )
        else:
            self.detector = AirbotAruco(
                aruco_dict=self._resolve_aruco_dict(self.marker_dict),
                camera_matrix=self.camera_matrix,
                dist_coeffs=self.dist_coeffs,
                marker_size=self.marker_length,
                target_ids=[self.marker_id] if self.marker_id is not None else None,
            )
        # 兼容旧属性名（外部若引用 aruco_detector 仍可用）
        self.aruco_detector = self.detector

        print(f"正在连接 AIRBOT 机械臂（产品: {self.product}）...")
        self.robot = create_arm_client(self.product, host=self.host, port=self.port)
        if not self.robot.connect(acquire_control=True):
            raise Exception("连接失败")
        print("机械臂连接成功。")

        self.R_base_marker = []
        self.t_base_marker = []
        self.R_cam_marker = []
        self.t_cam_marker = []

    @staticmethod
    def _resolve_board_to_end_mm(board_to_end_mm, product):
        """解析标定板相对末端偏移；支持 list 或 per-product dict。"""
        raw = board_to_end_mm
        if isinstance(raw, dict):
            raw = raw.get(product)
            if raw is None:
                raw = [8, 0, 0]
        offset = list(raw)
        if len(offset) != 3:
            raise ValueError(f"board_to_end_mm({product}) 应为 3 维 [x,y,z]，实际为 {len(offset)} 维")
        return offset

    @staticmethod
    def _resolve_aruco_dict(marker_dict):
        """把配置中的 ArUco 字典名解析为 OpenCV 常量，兼容直接传 int。"""
        if isinstance(marker_dict, int):
            return marker_dict
        name = str(marker_dict or "DICT_6X6_250")
        if not hasattr(cv2.aruco, name):
            print(f"警告: 未知 ArUco 字典 {name!r}，回退到 DICT_6X6_250")
            return cv2.aruco.DICT_6X6_250
        value = getattr(cv2.aruco, name)
        if not isinstance(value, int):
            print(f"警告: ArUco 字典 {name!r} 不是有效常量，回退到 DICT_6X6_250")
            return cv2.aruco.DICT_6X6_250
        return value

    def get_robot_pose(self):
        """获取机械臂末端位姿 (R_base_end 3x3, t_base_end 3,)"""
        end_pose = self.robot.get_end_pose()
        if end_pose is None:
            return None, None
        pos = np.array(end_pose[0])
        quat = end_pose[1]
        rot_mat = R.from_quat(quat).as_matrix()
        return rot_mat, pos

    def _append_sample(self, R_base_end, t_base_end, R_cam, t_cam):
        """
        由 T_base_end 与 T_cam_marker 计算 T_base_marker 并加入列表。

        参数说明：
        - R_base_end, t_base_end: 机械臂末端在 base 坐标系中的位姿（从 SDK 获取）
        - R_cam, t_cam: ArUco 标定板在相机坐标系中的位姿（从 ArUco 检测获取）

        计算过程：
        - T_base_marker = T_base_end @ T_end_board
          其中 T_end_board 是标定板相对末端的固定偏移（按产品配置）

        注意：存储的是 base->marker 和 cam->marker，
        在 compute_calibration 中会对 base->marker 求逆得到 marker->base
        """
        T_base_end = np.eye(4)
        T_base_end[:3, :3] = R_base_end
        T_base_end[:3, 3] = t_base_end
        T_base_marker = T_base_end @ self.T_end_board
        R_base_m = T_base_marker[:3, :3]
        t_base_m = T_base_marker[:3, 3]
        self.R_base_marker.append(R_base_m)
        self.t_base_marker.append(t_base_m)
        self.R_cam_marker.append(R_cam)
        self.t_cam_marker.append(t_cam)

        # 保存原始数据用于调试
        if not hasattr(self, "raw_data"):
            self.raw_data = []
        self.raw_data.append(
            {
                "R_base_end": R_base_end.copy(),
                "t_base_end": t_base_end.copy(),
                "R_cam_marker": R_cam.copy(),
                "t_cam_marker": t_cam.copy(),
                "R_base_marker": R_base_m.copy(),
                "t_base_marker": t_base_m.copy(),
            }
        )

    def run_manual(self):
        """手动标定：重力补偿，按 s 保存位姿与当前帧 T_cam_marker，按 q 退出后计算。"""
        print("\n================ 眼在手外 手动标定 ================")
        if self.init_joint_pose is not None:
            print(f"移动到初始关节角: {self.init_joint_pose}")
            _move_joint_to_init_slowly(self.robot, self.init_joint_pose, self.product)
            time.sleep(1.0)
        if not self.robot.enter_gravity_compensation():
            print("进入重力补偿模式失败")
            return
        print("进入重力补偿模式。拖动机械臂，按 s 保存当前位姿，按 q 结束。")
        window_name = "Hand-Out-Eye Manual - s: save, q: quit"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        # 按相机实际分辨率设置窗口大小
        win_w = getattr(self.camera, "WIDTH", self.camera.profile[0])
        win_h = getattr(self.camera, "HEIGHT", self.camera.profile[1])
        cv2.resizeWindow(window_name, win_w, win_h)
        saved = 0
        # 左上角信息：字体加粗、颜色区分状态
        font = cv2.FONT_HERSHEY_DUPLEX
        font_scale1 = 0.7
        font_scale2 = 0.6
        thickness = 2
        x_left, y_line1, y_line2 = 12, 32, 60
        color_ok = (0, 255, 0)  # 绿色：在推荐范围内
        color_bad = (0, 0, 255)  # 红色：未检测到或超出推荐范围
        color_hint = (0, 200, 255)  # 黄色：推荐距离提示（正常时）
        try:
            while True:
                image = self.camera.get_bgr()
                if image is None:
                    continue
                vis_image, Rmats, rvecs, tvecs, ids, _ = self.detector.detect(
                    image, putAxis=True
                )
                d_min, d_max = self.dist_recommended_min, self.dist_recommended_max
                # 左上角信息区域加一层深色半透明底，提高可读性
                h_bar = 58
                overlay = vis_image.copy()
                cv2.rectangle(overlay, (0, 0), (vis_image.shape[1], h_bar), (40, 40, 40), -1)
                cv2.addWeighted(overlay, 0.6, vis_image, 0.4, 0, vis_image)
                if ids is not None and len(ids) > 0 and tvecs is not None and len(tvecs) > 0:
                    t_cam = tvecs[0].ravel()
                    distance = np.linalg.norm(t_cam)
                    in_range = d_min <= distance <= d_max
                    line1 = f"X:{t_cam[0]:+.2f} Y:{t_cam[1]:+.2f} Z:{t_cam[2]:+.2f} m  |  {distance:.2f}m"
                    line2 = f"recommend {d_min}-{d_max}m"
                    if in_range:
                        c1, c2 = color_ok, color_hint
                    else:
                        c1, c2 = color_bad, color_bad
                        line2 = f"OUT OF RANGE (recommend {d_min}-{d_max}m)"
                    cv2.putText(
                        vis_image, line1, (x_left, y_line1), font, font_scale1, c1, thickness
                    )
                    cv2.putText(
                        vis_image, line2, (x_left, y_line2), font, font_scale2, c2, thickness
                    )
                else:
                    cv2.putText(
                        vis_image,
                        "ChArUco board not detected"
                        if self.board_type == "charuco"
                        else "ArUco not detected",
                        (x_left, y_line1),
                        font,
                        font_scale1,
                        color_bad,
                        thickness,
                    )
                    cv2.putText(
                        vis_image,
                        "Move board into view",
                        (x_left, y_line2),
                        font,
                        font_scale2,
                        color_bad,
                        thickness,
                    )

                # 底部显示保存信息
                cv2.putText(
                    vis_image,
                    f"Saved: {saved}  |  s: save  q: quit",
                    (10, vis_image.shape[0] - 20),
                    cv2.FONT_HERSHEY_DUPLEX,
                    0.65,
                    color_hint,
                    thickness,
                )
                cv2.imshow(window_name, vis_image)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("s"):
                    if ids is not None and len(ids) > 0 and len(rvecs) > 0:
                        R_rob, t_rob = self.get_robot_pose()
                        R_cam = Rmats[0]
                        t_cam = tvecs[0].ravel()
                        if R_rob is not None:
                            self._append_sample(R_rob, t_rob, R_cam, t_cam)
                            saved += 1
                            print(f"  [保存] 第 {saved} 帧")
                    else:
                        print("  未检测到 ArUco，无法保存")
        finally:
            cv2.destroyAllWindows()
            self.robot.exit_gravity_compensation()
        if saved >= 5:
            self.compute_calibration()
        else:
            print(f"有效样本数 {saved} 不足（至少 5），无法计算。")

    def compute_calibration(self):
        """使用 calibrateHandEye (eye-to-hand) 求 T_base_cam，保存 YAML 并可视化。"""
        print("\n正在使用 Hand-Eye 算法求解 (eye-to-hand)...")

        # 保存原始数据用于调试
        self.save_raw_data()

        # 诊断数据
        self.diagnose_data()

        # ====== 重要说明 ======
        # 对于 eye-to-hand（眼在手外）标定：
        # OpenCV calibrateHandEye 需要：
        #   输入1: R_gripper2base, t_gripper2base （gripper/标定板到base的变换）
        #   输入2: R_target2cam, t_target2cam （target/标定板在相机坐标系中的位姿）
        #   输出: R_cam2base, t_cam2base （相机到base的变换）
        #
        # 当前代码构造的数据：
        #   R_base_marker, t_base_marker 是 base->marker 的变换（需要求逆！）
        #   R_cam_marker, t_cam_marker 是 cam->marker 的变换（这个是正确的！）
        #
        # 因此需要对第一个输入求逆：marker->base
        # =====================

        # 求逆：将 base->marker 转换为 marker->base
        R_marker_base = [R.T for R in self.R_base_marker]
        t_marker_base = [-R.T @ t for R, t in zip(self.R_base_marker, self.t_base_marker)]

        # 使用正确的输入调用 calibrateHandEye
        # 尝试多种方法并选择重投影误差最小的
        print("\n[正确方法] 使用 marker->base, cam->marker")

        methods = [
            (cv2.CALIB_HAND_EYE_TSAI, "Tsai"),
            (cv2.CALIB_HAND_EYE_PARK, "Park"),
            (cv2.CALIB_HAND_EYE_HORAUD, "Horaud"),
            (cv2.CALIB_HAND_EYE_ANDREFF, "Andreff"),
            (cv2.CALIB_HAND_EYE_DANIILIDIS, "Daniilidis"),
        ]

        best_error = float("inf")
        best_R = None
        best_t = None
        best_method_name = ""

        for method, method_name in methods:
            try:
                R_test, t_test = cv2.calibrateHandEye(
                    R_marker_base,
                    t_marker_base,
                    self.R_cam_marker,
                    self.t_cam_marker,
                    method=method,
                )

                # 计算重投影误差
                error = self._compute_reprojection_error(R_test, t_test)
                print(f"  {method_name:12s}: 位置={t_test.ravel()}, 重投影误差={error:.1f}mm")

                if error < best_error:
                    best_error = error
                    best_R = R_test
                    best_t = t_test
                    best_method_name = method_name
            except cv2.error as e:
                print(f"  {method_name:12s}: 失败 - {e}")

        if best_R is None:
            raise Exception("所有手眼标定方法均失败")

        R_base_cam = best_R
        t_base_cam = best_t
        print(f"\n选择最佳方法: {best_method_name} (重投影误差: {best_error:.1f}mm)")

        print("\n========== [标定结果] Eye-to-Hand (camera-to-base) ==========")
        print(f"平移 (x,y,z) [米]: {t_base_cam.ravel()}")
        print(f"旋转矩阵:\n{R_base_cam}")
        quat = R.from_matrix(R_base_cam).as_quat()
        print(f"四元数 [x,y,z,w]: {quat}")
        print("==============================================================")
        self.R_base_cam = R_base_cam
        self.t_base_cam = t_base_cam
        self.save_calibration_to_yaml(R_base_cam, t_base_cam)
        self.visualize_calibration()

    def _compute_reprojection_error(self, R_base_cam, t_base_cam):
        """
        计算重投影误差
        验证方程：T_base_cam @ T_cam_marker = T_base_marker
        """
        T_base_cam = np.eye(4)
        T_base_cam[:3, :3] = R_base_cam
        T_base_cam[:3, 3] = t_base_cam.ravel()

        errors = []
        for i in range(len(self.R_cam_marker)):
            # 真实值：T_base_marker（从机械臂FK计算）
            T_base_marker_true = np.eye(4)
            T_base_marker_true[:3, :3] = self.R_base_marker[i]
            T_base_marker_true[:3, 3] = self.t_base_marker[i].ravel()

            # 预测值：T_base_cam @ T_cam_marker
            T_cam_marker = np.eye(4)
            T_cam_marker[:3, :3] = self.R_cam_marker[i]
            T_cam_marker[:3, 3] = self.t_cam_marker[i].ravel()
            T_base_marker_pred = T_base_cam @ T_cam_marker

            # 平移误差
            trans_error = np.linalg.norm(T_base_marker_true[:3, 3] - T_base_marker_pred[:3, 3])
            errors.append(trans_error)

        return np.mean(errors) * 1000  # 转换为毫米

    def diagnose_data(self):
        """诊断采集的数据，检查是否存在异常；同时将诊断信息保存为 txt 到输出目录。"""
        if not hasattr(self, "raw_data") or len(self.raw_data) == 0:
            return

        lines = []
        lines.append("========== 数据诊断 ==========")
        lines.append(f"样本数量: {len(self.raw_data)}")

        # 检查末端位置的范围
        t_base_end_all = np.array([d["t_base_end"] for d in self.raw_data])
        lines.append("")
        lines.append("末端位置范围 (base坐标系) [米]:")
        lines.append(f"  X: [{t_base_end_all[:, 0].min():.3f}, {t_base_end_all[:, 0].max():.3f}]")
        lines.append(f"  Y: [{t_base_end_all[:, 1].min():.3f}, {t_base_end_all[:, 1].max():.3f}]")
        lines.append(f"  Z: [{t_base_end_all[:, 2].min():.3f}, {t_base_end_all[:, 2].max():.3f}]")

        # 检查标定板在base坐标系中的位置范围
        t_base_marker_all = np.array([d["t_base_marker"] for d in self.raw_data])
        lines.append("")
        lines.append("标定板位置范围 (base坐标系) [米]:")
        lines.append(
            f"  X: [{t_base_marker_all[:, 0].min():.3f}, {t_base_marker_all[:, 0].max():.3f}]"
        )
        lines.append(
            f"  Y: [{t_base_marker_all[:, 1].min():.3f}, {t_base_marker_all[:, 1].max():.3f}]"
        )
        lines.append(
            f"  Z: [{t_base_marker_all[:, 2].min():.3f}, {t_base_marker_all[:, 2].max():.3f}]"
        )

        # 检查标定板在相机坐标系中的距离
        t_cam_marker_all = np.array([d["t_cam_marker"] for d in self.raw_data])
        distances = np.linalg.norm(t_cam_marker_all, axis=1)
        lines.append("")
        lines.append("标定板到相机距离 [米]:")
        lines.append(
            f"  最小: {distances.min():.3f}, 最大: {distances.max():.3f}, 平均: {distances.mean():.3f}"
        )

        # 检查位姿变化范围
        if len(self.raw_data) > 1:
            t_diff = np.diff(t_base_marker_all, axis=0)
            max_move = np.max(np.linalg.norm(t_diff, axis=1))
            lines.append("")
            lines.append(f"相邻样本间最大位移: {max_move:.3f} 米")

        lines.append("=" * 40)
        text = "\n".join(lines)

        # 打印到控制台
        print(f"\n{text}")

        # 保存到 txt 文件
        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        txt_path = os.path.join(self.output_dir, f"diagnose_{timestamp}.txt")
        try:
            with open(txt_path, "w", encoding="utf-8") as f:
                f.write(f"眼在手外标定 - 数据诊断\n")
                f.write(f"生成时间: {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")
                f.write(text)
            print(f"\n数据诊断已保存到: {txt_path}")
        except Exception as e:
            print(f"保存诊断文件失败: {e}")

    def save_raw_data(self):
        """保存原始采集数据到文件用于调试。"""
        if not hasattr(self, "raw_data") or len(self.raw_data) == 0:
            return

        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(self.output_dir, f"raw_data_{timestamp}.npz")

        # 将所有数据保存为numpy数组
        data_dict = {
            "R_base_end": np.array([d["R_base_end"] for d in self.raw_data]),
            "t_base_end": np.array([d["t_base_end"] for d in self.raw_data]),
            "R_cam_marker": np.array([d["R_cam_marker"] for d in self.raw_data]),
            "t_cam_marker": np.array([d["t_cam_marker"] for d in self.raw_data]),
            "R_base_marker": np.array([d["R_base_marker"] for d in self.raw_data]),
            "t_base_marker": np.array([d["t_base_marker"] for d in self.raw_data]),
            "board_to_end_mm": np.array(self.board_to_end_mm),
            "marker_length": self.marker_length,
        }

        np.savez(output_file, **data_dict)
        print(f"\n原始数据已保存到: {output_file}")

        # 同时保存一份可读的文本文件
        txt_file = os.path.join(self.output_dir, f"raw_data_{timestamp}.txt")
        with open(txt_file, "w", encoding="utf-8") as f:
            f.write(f"眼在手外标定原始数据 - {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"样本数量: {len(self.raw_data)}\n")
            if self.board_type == "charuco":
                f.write(
                    f"标定板: ChArUco {self.charuco_squares_x}x{self.charuco_squares_y}, "
                    f"格子 {self.charuco_square_length} m / marker {self.marker_length} m, "
                    f"字典 {self.marker_dict}（位姿参考点=板中心）\n"
                )
            else:
                f.write(f"ArUco marker 边长: {self.marker_length} m\n")
            f.write(f"标定板到末端偏移(板中心): {self.board_to_end_mm} mm\n")
            f.write("=" * 80 + "\n\n")

            for i, data in enumerate(self.raw_data):
                f.write(f"样本 {i+1}:\n")
                f.write(f"  末端位姿 (base -> end):\n")
                f.write(f"    平移 t_base_end [m]: {data['t_base_end']}\n")
                f.write(f"    旋转矩阵 R_base_end:\n")
                for row in data["R_base_end"]:
                    f.write(f"      {row}\n")
                f.write(f"\n  相机到标定板 (cam -> marker):\n")
                f.write(f"    平移 t_cam_marker [m]: {data['t_cam_marker']}\n")
                f.write(f"    旋转矩阵 R_cam_marker:\n")
                for row in data["R_cam_marker"]:
                    f.write(f"      {row}\n")
                f.write(f"\n  计算得到的标定板位姿 (base -> marker):\n")
                f.write(f"    平移 t_base_marker [m]: {data['t_base_marker']}\n")
                f.write(f"    旋转矩阵 R_base_marker:\n")
                for row in data["R_base_marker"]:
                    f.write(f"      {row}\n")
                f.write("\n" + "-" * 80 + "\n\n")

        print(f"可读原始数据已保存到: {txt_file}")

    def save_calibration_to_yaml(self, R_base_cam, t_base_cam):
        """保存标定结果到 YAML（Hand-Out-Eye, camera-to-base）。"""
        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(self.output_dir, f"res_{timestamp}.yaml")
        extrinsics = np.eye(4)
        extrinsics[:3, :3] = R_base_cam
        extrinsics[:3, 3] = t_base_cam.ravel()
        try:
            with open(output_file, "w", encoding="utf-8") as f:
                f.write("# camera_config.yaml\n")
                f.write(
                    f"# Generated on: {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n"
                )
                f.write("# Hand-Out-Eye Calibration Result (camera-to-base)\n")
                f.write(f"# Marker size: {self.marker_length} m\n")
                f.write(f"# board_to_end_mm: {self.board_to_end_mm}\n\n")
                f.write("camera:\n")
                f.write("  type: realsense\n")
                f.write("  resolution: 720p\n")
                f.write("  profile: [1280, 720, 30]\n")
                f.write("  intrinsics:\n")
                for row in self.camera_matrix:
                    formatted_vals = [
                        "  0.        " if float(v) == 0.0 else f"{float(v):15.8f}" for v in row
                    ]
                    f.write(f"    - [{', '.join(formatted_vals)}]\n")
                dist_flat = np.array(self.dist_coeffs).flatten()
                formatted_dist = [
                    "  0.        " if float(v) == 0.0 else f"{float(v):15.8f}" for v in dist_flat
                ]
                f.write("  distortion:\n")
                f.write(f"    - [{', '.join(formatted_dist)}]\n")
                f.write("  extrinsics:\n")
                for row in extrinsics:
                    formatted_vals = [
                        " 0.        " if float(v) == 0.0 else f"{float(v):15.8f}" for v in row
                    ]
                    f.write(f"    - [{', '.join(formatted_vals)}]\n")
            print(f"\n标定结果已保存到: {output_file}")
        except Exception as e:
            print(f"保存 YAML 失败: {e}")
            import traceback

            traceback.print_exc()

    def draw_frame(self, T, ax=None, name="frame"):
        """在 3D 轴上绘制坐标系。"""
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
        coord_str = (
            f"{name} (0,0,0)"
            if np.allclose(origin, 0)
            else f"{name} ({origin[0]:.3f},{origin[1]:.3f},{origin[2]:.3f})"
        )
        ax.text(*origin, coord_str, fontsize=10)
        ax.set_xlim([-0.5, 0.5])
        ax.set_ylim([-0.5, 0.5])
        ax.set_zlim([-0.5, 0.5])
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
        ax.set_box_aspect([1, 1, 1])
        return ax

    def visualize_calibration(self):
        """绘制 base 与 camera 的三维空间关系图。"""
        print("\n正在生成可视化图像...")
        try:
            base2cam = np.eye(4)
            base2cam[:3, :3] = self.R_base_cam
            base2cam[:3, 3] = self.t_base_cam.ravel()
            ax = self.draw_frame(np.eye(4), name="base")
            self.draw_frame(base2cam, ax=ax, name="camera")
            ax.view_init(elev=20, azim=70)
            ax.set_title(
                "Hand-Out-Eye Calibration (camera-to-base)\nRed=X, Green=Y, Blue=Z",
                fontsize=12,
            )
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            output_file = os.path.join(self.output_dir, f"visualization_{timestamp}.png")
            os.makedirs(self.output_dir, exist_ok=True)
            plt.savefig(output_file, dpi=150, bbox_inches="tight")
            print(f"可视化图像已保存: {output_file}")
            fig = ax.figure
            plt.close(fig)
        except Exception as e:
            print(f"可视化生成失败: {e}")
            import traceback

            traceback.print_exc()

    def close(self):
        if self.camera is not None:
            self.camera.deinit()
        if getattr(self, "robot", None) is not None:
            self.robot.disconnect()
        cv2.destroyAllWindows()
        plt.close("all")


if __name__ == "__main__":
    import yaml
    from pathlib import Path

    config_path = Path(__file__).resolve().parents[2] / "config" / "calib_config.yaml"
    config = {}
    if config_path.exists():
        with open(config_path, encoding="utf-8") as f:
            full = yaml.safe_load(f)
            config = full.get("extrinsic", {}).get("hand_out_eye", {})
    calib = HandOutEyeCalibrator(config=config, output_dir="calib_result")
    try:
        print("启动眼在手外手动标定...")
        calib.run_manual()
    finally:
        calib.close()
