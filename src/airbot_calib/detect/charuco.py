"""ChArUco 整板检测器（眼在手外用）。

与 :class:`airbot_calib.detect.aruco.AirbotAruco` 的 ``detect`` 返回约定保持一致，
因此 :class:`~airbot_calib.calibration.calib_hand_out_eye.HandOutEyeCalibrator`
可以在不改动下游逻辑的前提下，把单 ArUco marker 检测替换为整板检测。

ChArUco 板把棋盘格与板内 ArUco marker 结合：先用 ``CharucoDetector`` 找到所有
棋盘格内角点（已带 id），再用 ``cv2.solvePnP`` 一次性解出整板位姿。相比单个
11.25mm marker，使用整块板（54 个 marker / 88 个角点）解出的位姿更稳、更准。

注意坐标原点：OpenCV 的 ChArUco 板原点在板的某个角上。为了让配置项
``board_to_end_mm`` 仍然表示「末端 → 板参考点」的偏移，这里把位姿平移到
**板中心**（与旧的单 marker 用 marker 中心作参考点保持语义一致），旋转不变。
"""

from __future__ import annotations

import cv2
import numpy as np


class AirbotCharuco:
    def __init__(
        self,
        dictionary,
        squares_x,
        squares_y,
        square_length,
        marker_length,
        camera_matrix,
        dist_coeffs,
        min_corners=6,
        pose_at_center=True,
    ):
        """
        初始化 ChArUco 整板检测器。

        Args:
            dictionary: ArUco 字典常量（如 ``cv2.aruco.DICT_5X5_250``）或字典对象。
                **必须与板实际生成时使用的字典完全一致**，否则检测不到 marker。
            squares_x: 列方向格子数 (squaresX)。
            squares_y: 行方向格子数 (squaresY)。
            square_length: 棋盘格边长 (米)。
            marker_length: 板内 ArUco marker 边长 (米)。
            camera_matrix: 相机内参矩阵 (3x3)。
            dist_coeffs: 畸变系数。
            min_corners: 解算位姿所需的最少棋盘格角点数（少于此值视为未检测到）。
            pose_at_center: True 时把位姿原点平移到板中心（推荐，保持 board_to_end_mm 语义）。
        """
        aruco_dict = (
            dictionary
            if not isinstance(dictionary, int)
            else cv2.aruco.getPredefinedDictionary(dictionary)
        )
        self.board = cv2.aruco.CharucoBoard(
            (int(squares_x), int(squares_y)),
            float(square_length),
            float(marker_length),
            aruco_dict,
        )
        self.detector = cv2.aruco.CharucoDetector(self.board)
        self.camera_matrix = np.array(camera_matrix, dtype=np.float64)
        self.dist_coeffs = np.array(dist_coeffs, dtype=np.float64)
        self.square_length = float(square_length)
        self.min_corners = int(min_corners)
        self.pose_at_center = bool(pose_at_center)
        # 板中心在板坐标系下的位置（原点在角上，中心在 +halfW, +halfH）
        self._center_board = np.array(
            [squares_x * square_length / 2.0, squares_y * square_length / 2.0, 0.0],
            dtype=np.float64,
        )
        self.last_reprojection_error = None

    def detect(self, image, putAxis=False):
        """
        检测 ChArUco 整板并估计位姿。

        返回与 :meth:`AirbotAruco.detect` 相同结构的元组，但位姿列表只含一个元素
        （整板位姿）：

        Returns:
            image: 可视化后的图像（putAxis=True 时绘制角点与板中心坐标轴）
            Rmats: ``[R_cam_board]``（板中心旋转矩阵，长度 0 或 1）
            rvecs: ``[rvec]``
            tvecs: ``[t_cam_board]``（板中心平移，单位米）
            ids: 检测到的棋盘格角点 id（``len(ids) > 0`` 表示检测成功），否则 None
            corners: 棋盘格角点像素坐标
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        charuco_corners, charuco_ids, _marker_corners, _marker_ids = self.detector.detectBoard(gray)

        if charuco_corners is None or len(charuco_corners) < self.min_corners:
            return image, [], [], [], None, []

        obj_points, img_points = self.board.matchImagePoints(charuco_corners, charuco_ids)
        if obj_points is None or len(obj_points) < self.min_corners:
            return image, [], [], [], None, []

        ok, rvec, tvec = cv2.solvePnP(
            obj_points, img_points, self.camera_matrix, self.dist_coeffs
        )
        if not ok or float(tvec.reshape(-1)[2]) <= 0.0:
            return image, [], [], [], None, []

        # 重投影误差（像素），用于诊断
        projected, _ = cv2.projectPoints(
            obj_points, rvec, tvec, self.camera_matrix, self.dist_coeffs
        )
        self.last_reprojection_error = float(
            np.mean(np.linalg.norm(projected.reshape(-1, 2) - img_points.reshape(-1, 2), axis=1))
        )

        R, _ = cv2.Rodrigues(rvec)
        t = tvec.reshape(3, 1)
        if self.pose_at_center:
            # 把原点（板角）平移到板中心，旋转保持不变
            t = R @ self._center_board.reshape(3, 1) + t

        if putAxis:
            cv2.aruco.drawDetectedCornersCharuco(image, charuco_corners, charuco_ids)
            rvec_center, _ = cv2.Rodrigues(R)
            cv2.drawFrameAxes(
                image,
                self.camera_matrix,
                self.dist_coeffs,
                rvec_center,
                t,
                self.square_length,
            )

        return image, [R], [rvec], [t], charuco_ids, charuco_corners
