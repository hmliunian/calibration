import random
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

COLOR_BOX = {i: random.randint(0, 255) for i in range(20)}


class AirbotAruco:
    def __init__(
        self,
        aruco_dict,
        camera_matrix,
        dist_coeffs,
        marker_size,
        target_ids=None,
        max_reprojection_error_px=5.0,
    ):
        """
        初始化 ArUco 检测器，采用亚像素优化参数以提高检测精度

        Args:
            aruco_dict: ArUco 字典类型 (如 cv2.aruco.DICT_ARUCO_ORIGINAL)
            camera_matrix: 相机内参矩阵 (3x3)
            dist_coeffs: 相机畸变系数
            marker_size: marker 实际尺寸 (米)
        """
        dict_ids = aruco_dict if isinstance(aruco_dict, (list, tuple)) else [aruco_dict]
        self.detectors = []
        for dict_id in dict_ids:
            aruco_dict_pre = cv2.aruco.getPredefinedDictionary(dict_id)
            parameters = cv2.aruco.DetectorParameters()
            parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            parameters.cornerRefinementWinSize = 7
            parameters.cornerRefinementMaxIterations = 50
            parameters.cornerRefinementMinAccuracy = 0.01
            parameters.adaptiveThreshWinSizeMin = 3
            parameters.adaptiveThreshWinSizeMax = 53
            parameters.adaptiveThreshWinSizeStep = 4
            parameters.minMarkerPerimeterRate = 0.015
            parameters.maxMarkerPerimeterRate = 4.0
            parameters.polygonalApproxAccuracyRate = 0.04
            parameters.minCornerDistanceRate = 0.03
            self.detectors.append((dict_id, cv2.aruco.ArucoDetector(aruco_dict_pre, parameters)))
        self.camera_matrix = np.array(camera_matrix, dtype=np.float64)
        self.dist_coeffs = np.array(dist_coeffs, dtype=np.float64)
        self.marker_size = marker_size
        self.target_ids = None if target_ids is None else {int(i) for i in target_ids}
        self.max_reprojection_error_px = float(max_reprojection_error_px)
        self.last_dict_id = None
        self.last_reprojection_errors = []

    def estimatePoseSingleMarkers(self, corners, marker_size, mtx, distortion):
        """
        估计单个 marker 的姿态

        Args:
            corners: marker 角点坐标
            marker_size: marker 实际尺寸 (米)
            mtx: 相机内参矩阵
            distortion: 畸变系数

        Returns:
            rvecs: 旋转向量列表
            Rmats: 旋转矩阵列表
            tvecs: 平移向量列表
        """
        marker_points = np.array(
            [
                [-marker_size / 2, marker_size / 2, 0],
                [marker_size / 2, marker_size / 2, 0],
                [marker_size / 2, -marker_size / 2, 0],
                [-marker_size / 2, -marker_size / 2, 0],
            ],
            dtype=np.float32,
        )
        rvecs = []
        Rmats = []
        tvecs = []
        reprojection_errors = []
        for c in corners:
            _, r, t = cv2.solvePnP(
                marker_points, c, mtx, distortion, False, cv2.SOLVEPNP_IPPE_SQUARE
            )
            R, _ = cv2.Rodrigues(r)
            projected, _ = cv2.projectPoints(marker_points, r, t, mtx, distortion)
            reproj_error = np.mean(
                np.linalg.norm(projected.reshape(-1, 2) - c.reshape(-1, 2), axis=1)
            )
            rvecs.append(r)
            Rmats.append(R)
            tvecs.append(t)
            reprojection_errors.append(float(reproj_error))
        self.last_reprojection_errors = reprojection_errors
        return rvecs, Rmats, tvecs

    def draw_aruco_axis(self, image, corners_int, ids, rvecs, tvecs):
        """
        在图像上绘制 ArUco marker 的轮廓和坐标轴

        Args:
            image: 输入图像
            corners_int: 角点坐标 (整数)
            ids: marker ID 列表
            rvecs: 旋转向量列表
            tvecs: 平移向量列表

        Returns:
            image: 绘制后的图像
        """
        cv2.drawContours(image, corners_int, -1, (0, 255, 0), 3)
        for i in range(len(rvecs)):
            cv2.drawFrameAxes(image, self.camera_matrix, self.dist_coeffs, rvecs[i], tvecs[i], 0.01)
        return image

    def detect(self, image, putAxis=False):
        """
        检测 ArUco marker 并估计姿态

        Args:
            image: 输入图像 (BGR格式)
            putAxis: 是否绘制坐标轴和轮廓

        Returns:
            image: 可视化后的图像 (如果 putAxis=True)
            Rmats: 旋转矩阵列表
            rvecs: 旋转向量列表
            tvecs: 平移向量列表
            ids: marker ID 列表
            corners: 角点坐标列表
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners = []
        ids = None
        self.last_dict_id = None
        for dict_id, detector in self.detectors:
            corners, ids, _ = detector.detectMarkers(gray)
            if len(corners) > 0:
                self.last_dict_id = dict_id
                break

        if len(corners) > 0:
            # Estimate the pose of each marker
            rvecs, Rmats, tvecs = self.estimatePoseSingleMarkers(
                corners, self.marker_size, self.camera_matrix, self.dist_coeffs
            )
            keep_indices = []
            for i, marker_id in enumerate(ids.reshape(-1)):
                if self.target_ids is not None and int(marker_id) not in self.target_ids:
                    continue
                if float(tvecs[i].reshape(-1)[2]) <= 0.0:
                    continue
                if self.last_reprojection_errors[i] > self.max_reprojection_error_px:
                    continue
                keep_indices.append(i)

            if not keep_indices:
                return image, [], [], [], None, []

            corners = [corners[i] for i in keep_indices]
            ids = ids[keep_indices]
            rvecs = [rvecs[i] for i in keep_indices]
            Rmats = [Rmats[i] for i in keep_indices]
            tvecs = [tvecs[i] for i in keep_indices]
            self.last_reprojection_errors = [self.last_reprojection_errors[i] for i in keep_indices]
            if putAxis:
                corners_int = np.array(corners).astype(np.int32)
                self.draw_aruco_axis(image, corners_int, ids, rvecs, tvecs)
            return image, Rmats, rvecs, tvecs, ids, corners
        else:
            return image, [], [], [], ids, corners

    def inference(self, frame, depth_image, putAxis=False):
        """
        检测aruco码，返回像素框+姿态+tvec（cam系），并可选绘制坐标轴。

        Args:
            frame: 输入图像帧
            depth_image: 深度图像 (未使用，保留接口兼容性)
            putAxis: 是否绘制坐标轴

        Returns:
            frame: 可视化后的图像
            detected_objects: 检测到的对象信息列表
        """
        frame, Rmats, rvecs, tvecs, ids, corners = self.detect(frame, putAxis)
        detected_objects = []
        if ids is not None and len(ids) > 0:
            for i in range(len(ids)):
                marker_id = int(ids[i][0])
                # 计算中心点
                center_x = int(np.mean(corners[i][0][:, 0]))
                center_y = int(np.mean(corners[i][0][:, 1]))
                # 计算宽度和高度
                x_coords = corners[i][0][:, 0]  # 取出所有角点的x坐标
                y_coords = corners[i][0][:, 1]  # 取出所有角点的y坐标
                w = int(np.max(x_coords) - np.min(x_coords))  # 宽度 = 最大x - 最小x
                h = int(np.max(y_coords) - np.min(y_coords))  # 高度 = 最大y - 最小y
                obj_info = {
                    "class": "aruco",
                    "type": "aruco",
                    "confidence": 1.0,
                    "id": marker_id,
                    "x": center_x,
                    "y": center_y,
                    "w": w,
                    "h": h,
                }

                # cam坐标系下的姿态
                rx, ry, rz = Rotation.from_matrix(Rmats[i]).as_euler("xyz", degrees=True)
                obj_info["rx"] = round(rx, 3)
                obj_info["ry"] = round(ry, 3)
                obj_info["rz"] = round(rz, 3)

                # 直接使用PnP输出的tvec作为cam系坐标
                tvec = tvecs[i].reshape(-1)
                obj_info["X"] = float(tvec[0])
                obj_info["Y"] = float(tvec[1])
                obj_info["Z"] = float(tvec[2])
                obj_info["tvec"] = tvec.tolist()
                obj_info["rvec"] = rvecs[i].reshape(-1).tolist()

                detected_objects.append(obj_info)

        return frame, detected_objects

    def get_xyz(self, depth_image, center_x, center_y, INTRINSIC, depth_factor=1000.0):
        """
        从深度图像获取3D坐标

        Args:
            depth_image: 深度图像
            center_x: 中心点x坐标
            center_y: 中心点y坐标
            INTRINSIC: 相机内参矩阵
            depth_factor: 深度因子 (默认1000.0，将毫米转换为米)

        Returns:
            X, Y, Z: 3D坐标 (米)
        """
        fx, fy, cx, cy = (
            INTRINSIC[0][0],
            INTRINSIC[1][1],
            INTRINSIC[0][2],
            INTRINSIC[1][2],
        )
        if type(depth_image) == np.ndarray:
            Z = depth_image[center_y, center_x] / depth_factor
        else:
            Z = depth_image / depth_factor
        X = (center_x - cx) * Z / fx
        Y = (center_y - cy) * Z / fy
        return X, Y, Z


def draw_detection_boxes(image, detected_objects):
    """
    在图像上绘制检测框和信息

    Args:
        image: 输入图像
        detected_objects: 检测到的对象信息列表

    Returns:
        vis_image: 可视化后的图像
    """
    if image is None or image.size == 0:
        print("Warning: Input image is invalid")
        return None

    # Create a copy of the image to draw on
    vis_image = image.copy()

    for obj in detected_objects:
        x = obj["x"]
        y = obj["y"]
        w = obj["w"]
        h = obj["h"]
        conf = obj["confidence"]
        marker_id = obj.get("id", -1)
        X = obj.get("X", 0)
        Y = obj.get("Y", 0)
        Z = obj.get("Z", 0)

        rx = obj.get("rx", 0)
        ry = obj.get("ry", 0)
        rz = obj.get("rz", 0)

        x0 = int(x - w / 2)
        y0 = int(y - h / 2)
        x1 = int(x + w / 2)
        y1 = int(y + h / 2)

        color = COLOR_BOX[0]
        cv2.rectangle(vis_image, (x0, y0), (x1, y1), color, 2)

        # 显示 type、class、confidence 和 XYZ 坐标
        id_text = f"id:{marker_id}"
        cv2.putText(
            vis_image,
            id_text,
            (x0, y0 - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            color,
            2,
        )
        if X != 0 or Y != 0 or Z != 0:
            xyz_text = f"({X:.3f},{Y:.3f},{Z:.3f})"
            cv2.putText(
                vis_image,
                xyz_text,
                (x0, y0 - 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color,
                2,
            )
        if rx != 0 or ry != 0 or rz != 0:
            orient_text = f" ({rx:.3f},{ry:.3f},{rz:.3f})"
            cv2.putText(
                vis_image,
                orient_text,
                (x0, y0 - 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color,
                2,
            )

    return vis_image
