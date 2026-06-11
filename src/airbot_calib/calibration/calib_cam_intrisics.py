"""
Copyright: qiuzhi.tech
Author: hanyang
Date: 2025-03-10 16:07:23
LastEditTime: 2025-10-31 21:07:06
"""
from __future__ import annotations

import glob
import os
from datetime import datetime

import cv2
import matplotlib

matplotlib.use("Agg")  # Use non-interactive backend
import matplotlib.pyplot as plt
import numpy as np

# Suppress matplotlib debug messages
import logging

matplotlib_logger = logging.getLogger("matplotlib")
matplotlib_logger.setLevel(logging.WARNING)
font_manager_logger = logging.getLogger("matplotlib.font_manager")
font_manager_logger.setLevel(logging.WARNING)


def load_camera_params(file_path):
    camera_intrinsic = None
    camera_distCoeffs = None

    with open(file_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue

            if "[Intrinsic Matrix]" in line:
                f.readline()  # 跳过"fx, fy, cx, cy"标题行
                matrix = []
                for _ in range(3):
                    row = f.readline().strip().split()
                    matrix.append([float(x) for x in row])
                camera_intrinsic = np.array(matrix)

            elif "[Distortion Coefficients]" in line:
                f.readline()  # 跳过"k1, k2, p1, p2, k3"标题行
                dist_coeffs = []
                for _ in range(5):
                    coeff = float(f.readline().strip())
                    dist_coeffs.append(coeff)
                camera_distCoeffs = np.array(dist_coeffs)

    return camera_intrinsic, camera_distCoeffs


def save_camera_params(mtx, dist, mean_error, filepath, camera_info=None):
    with open(filepath, "w") as f:
        f.write(
            f"# Camera Calibration Results ({datetime.now().strftime('%Y-%m-%d %H:%M:%S')})\n\n"
        )
        if camera_info:
            f.write("[Camera Info]\n")
            for key, value in camera_info.items():
                f.write(f"{key}: {value}\n")
            f.write("\n")
        f.write("[Intrinsic Matrix]\n")
        np.savetxt(f, mtx, fmt="%.8f", header="fx, fy, cx, cy", comments="")
        f.write("\n[Distortion Coefficients]\n")
        np.savetxt(f, dist.ravel(), fmt="%.8f", header="k1, k2, p1, p2, k3", comments="")
        f.write(f"\n[Mean Reprojection Error]\n{mean_error:.6f} pixels\n")


def calibrate_camera_intrinsic(config, camera_type):
    img_path = ""
    if camera_type == "hand":
        if config.get("output_dir_hand"):
            img_path = config["output_dir_hand"]
        else:
            img_path = "./calib/hand_calib"
        os.makedirs(img_path, exist_ok=True)
    elif camera_type == "out_of_hand":
        if config.get("output_dir_out_of_hand"):
            img_path = config["output_dir_out_of_hand"]
        else:
            img_path = "./calib/out_of_hand_calib"
        os.makedirs(img_path, exist_ok=True)
    else:
        raise ValueError(f"不支持的相机类型: {camera_type}，仅支持 'hand' 或 'out_of_hand'")
    print("img_path is ", img_path)
    # 准备世界坐标点
    objp = np.zeros((config["pattern_size"][0] * config["pattern_size"][1], 3), np.float32)
    objp[:, :2] = (
        np.mgrid[0 : config["pattern_size"][0], 0 : config["pattern_size"][1]].T.reshape(-1, 2)
        * config["square_size"]
    )

    objpoints, imgpoints = [], []
    images = glob.glob(os.path.join(img_path, f"*.{config['image_format']}"))

    print(f"Processing {len(images)} images...")
    cached_count = 0
    detected_count = 0

    for fname in images:
        # Try to load cached corner data first
        corner_file = fname.replace(f".{config['image_format']}", "_corners.npz")
        corners_refined = None
        use_cached = False

        if os.path.exists(corner_file):
            try:
                corner_data = np.load(corner_file, allow_pickle=True)
                if corner_data.get("detected", False):
                    corners_refined = corner_data["corners"]
                    # Verify pattern size matches
                    cached_pattern_size = tuple(
                        corner_data.get("pattern_size", config["pattern_size"])
                    )
                    cached_board_type = corner_data.get("board_type", "chessboard")

                    # Only use cache if pattern size and board type match
                    if cached_pattern_size == config["pattern_size"]:
                        if (
                            cached_board_type == "chessboard"
                            and config["board_type"] == "chessboard"
                        ) or (cached_board_type == "circles" and config["board_type"] == "circles"):
                            use_cached = True
                            cached_count += 1
                            print(f"使用缓存的角点数据: {os.path.basename(fname)}")

            except Exception as e:
                print(f"加载角点缓存失败 {corner_file}: {e}, 将重新检测")

        # If no valid cache, detect corners from image
        if not use_cached:
            img = cv2.imread(fname)
            if img is None:
                print(f"无法读取图像: {fname}")
                continue

            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            if config["board_type"] == "chessboard":
                ret, corners = cv2.findChessboardCorners(gray, config["pattern_size"], None)
            elif config["board_type"] == "circles":
                ret, corners = cv2.findCirclesGrid(
                    gray, config["pattern_size"], flags=cv2.CALIB_CB_SYMMETRIC_GRID
                )
            else:
                raise ValueError("Unsupported board type. Choose 'chessboard' or 'circles'.")

            if ret:
                # 亚像素级精确化
                corners_refined = cv2.cornerSubPix(
                    gray,
                    corners,
                    (11, 11),
                    (-1, -1),
                    (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
                )
                detected_count += 1
            else:
                print(f"未能在 {fname} 中检测到角点")
                continue

        # Add to calibration points if corners are available
        if corners_refined is not None:
            objpoints.append(objp)
            imgpoints.append(corners_refined)

    print(f"角点统计: 使用缓存 {cached_count} 张, 重新检测 {detected_count} 张, 总有效图像 {len(objpoints)} 张")

    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, config["image_size"], None, None
    )

    total_error = 0
    per_image_errors = []
    for i in range(len(objpoints)):
        imgpoints2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], mtx, dist)
        error = cv2.norm(imgpoints[i], imgpoints2, cv2.NORM_L2) / len(imgpoints2)
        total_error += error
        per_image_errors.append(error)
    mean_error = total_error / len(objpoints)

    param_file = os.path.join(img_path, "camera_params.txt")
    save_camera_params(mtx, dist, mean_error, param_file, config.get("camera_info"))
    print(f"\nCamera parameters saved to: {param_file}")
    print("\n[Calibration Results]")
    print(f"Camera Matrix:\n{mtx}")
    print(f"Distortion Coefficients: {dist.ravel()}")
    print(f"Mean Reprojection Error: {mean_error:.4f} pixels")

    # 生成可视化图表
    plt.figure(figsize=(15, 5))

    # 每张图像误差曲线
    plt.subplot(131)
    plt.plot(per_image_errors, "b-")
    plt.xlabel("Image Index"), plt.ylabel("Error (pixels)")
    plt.title("Per-image Reprojection Error")
    plt.grid(True)

    # 误差直方图
    plt.subplot(132)
    all_errors = np.sqrt(
        np.sum(
            (
                np.array(imgpoints)
                - np.array(
                    [
                        cv2.projectPoints(o, r, t, mtx, dist)[0]
                        for o, r, t in zip(objpoints, rvecs, tvecs)
                    ]
                )
            )
            ** 2,
            axis=2,
        )
    )
    plt.hist(all_errors.ravel(), bins=50, color="g")
    plt.xlabel("Error (pixels)"), plt.ylabel("Count")
    plt.title("Error Histogram")
    plt.grid(True)

    # 误差分布箱线图
    plt.subplot(133)
    plt.boxplot(all_errors.ravel(), showfliers=False)
    plt.ylabel("Error (pixels)")
    plt.title("Error Distribution")

    # 保存图表
    plot_path = os.path.join(img_path, "error_analysis.png")
    plt.savefig(plot_path, dpi=300, bbox_inches="tight")
    print(f"Error analysis plot saved to: {plot_path}")

    plt.tight_layout()
    # plt.show()
    return mtx, dist, mean_error
