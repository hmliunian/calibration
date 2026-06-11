"""
眼在手外标定结果分析工具

用于验证标定结果的准确性，通过重投影误差等指标评估标定质量。
"""

import numpy as np
from scipy.spatial.transform import Rotation as R
import argparse


def load_raw_data(npz_file):
    """加载原始标定数据"""
    data = np.load(npz_file)
    return {
        "R_base_end": data["R_base_end"],
        "t_base_end": data["t_base_end"],
        "R_cam_marker": data["R_cam_marker"],
        "t_cam_marker": data["t_cam_marker"],
        "R_base_marker": data["R_base_marker"],
        "t_base_marker": data["t_base_marker"],
        "board_to_end_mm": data["board_to_end_mm"],
        "marker_length": float(data["marker_length"]),
    }


def build_transform_matrix(R, t):
    """构建 4x4 变换矩阵"""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t.ravel()
    return T


def inverse_transform(R, t):
    """求变换的逆"""
    R_inv = R.T
    t_inv = -R_inv @ t
    return R_inv, t_inv


def compute_reprojection_errors(data, R_base_cam, t_base_cam):
    """
    计算重投影误差

    验证方程：T_base_cam @ T_cam_marker = T_base_marker
    即：相机位姿 × 标定板在相机中的位姿 = 标定板在base中的位姿
    """
    T_base_cam = build_transform_matrix(R_base_cam, t_base_cam)

    errors_trans = []
    errors_rot = []

    n_samples = len(data["R_cam_marker"])

    for i in range(n_samples):
        # 真实值：T_base_marker（从机械臂 FK 计算得到）
        T_base_marker_true = build_transform_matrix(
            data["R_base_marker"][i], data["t_base_marker"][i]
        )

        # 预测值：T_base_cam @ T_cam_marker
        T_cam_marker = build_transform_matrix(data["R_cam_marker"][i], data["t_cam_marker"][i])
        T_base_marker_pred = T_base_cam @ T_cam_marker

        # 平移误差（米）
        trans_error = np.linalg.norm(T_base_marker_true[:3, 3] - T_base_marker_pred[:3, 3])
        errors_trans.append(trans_error)

        # 旋转误差（度）
        R_error = T_base_marker_true[:3, :3].T @ T_base_marker_pred[:3, :3]
        angle_error = np.arccos((np.trace(R_error) - 1) / 2)
        angle_error_deg = np.degrees(angle_error)
        errors_rot.append(angle_error_deg)

    return np.array(errors_trans), np.array(errors_rot)


def analyze_calibration(npz_file, R_base_cam, t_base_cam):
    """分析标定结果"""
    print("=" * 60)
    print("眼在手外标定结果分析")
    print("=" * 60)

    # 加载数据
    data = load_raw_data(npz_file)
    print(f"\n样本数量: {len(data['R_cam_marker'])}")
    print(f"ArUco 标定板边长: {data['marker_length']} 米")
    print(f"标定板到末端偏移: {data['board_to_end_mm']} mm")

    # 显示标定结果
    print("\n========== 标定结果 ==========")
    print(f"相机位置 (base坐标系) [米]:")
    print(f"  X: {t_base_cam[0]:.6f}")
    print(f"  Y: {t_base_cam[1]:.6f}")
    print(f"  Z: {t_base_cam[2]:.6f}")

    quat = R.from_matrix(R_base_cam).as_quat()
    print(f"\n相机姿态 (四元数 [x,y,z,w]):")
    print(f"  {quat}")

    euler = R.from_matrix(R_base_cam).as_euler("xyz", degrees=True)
    print(f"\n相机姿态 (欧拉角 XYZ [度]):")
    print(f"  Roll:  {euler[0]:.2f}°")
    print(f"  Pitch: {euler[1]:.2f}°")
    print(f"  Yaw:   {euler[2]:.2f}°")

    # 计算重投影误差
    print("\n========== 重投影误差分析 ==========")
    errors_trans, errors_rot = compute_reprojection_errors(data, R_base_cam, t_base_cam)

    print(f"平移误差统计 [米]:")
    print(f"  平均: {errors_trans.mean()*1000:.3f} mm")
    print(f"  最大: {errors_trans.max()*1000:.3f} mm")
    print(f"  最小: {errors_trans.min()*1000:.3f} mm")
    print(f"  标准差: {errors_trans.std()*1000:.3f} mm")

    print(f"\n旋转误差统计 [度]:")
    print(f"  平均: {errors_rot.mean():.3f}°")
    print(f"  最大: {errors_rot.max():.3f}°")
    print(f"  最小: {errors_rot.min():.3f}°")
    print(f"  标准差: {errors_rot.std():.3f}°")

    # 质量评估
    print("\n========== 标定质量评估 ==========")
    if errors_trans.mean() < 0.005:  # < 5mm
        quality = "优秀"
    elif errors_trans.mean() < 0.010:  # < 10mm
        quality = "良好"
    elif errors_trans.mean() < 0.020:  # < 20mm
        quality = "一般"
    else:
        quality = "需要改进"

    print(f"整体质量: {quality}")

    if errors_trans.mean() > 0.010:
        print("\n改进建议:")
        print("- 增加采样点数量（建议 > 30 个）")
        print("- 增大机械臂运动范围（旋转和平移）")
        print("- 确保标定板到末端的偏移量设置正确")
        print("- 检查相机内参标定是否准确")
        print("- 避免标定板在相机视野边缘")

    print("=" * 60)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="分析眼在手外标定结果")
    parser.add_argument("npz_file", help="原始数据文件路径 (raw_data_*.npz)")
    parser.add_argument("--tx", type=float, required=True, help="相机 X 位置 (米)")
    parser.add_argument("--ty", type=float, required=True, help="相机 Y 位置 (米)")
    parser.add_argument("--tz", type=float, required=True, help="相机 Z 位置 (米)")
    parser.add_argument("--qx", type=float, required=True, help="四元数 x")
    parser.add_argument("--qy", type=float, required=True, help="四元数 y")
    parser.add_argument("--qz", type=float, required=True, help="四元数 z")
    parser.add_argument("--qw", type=float, required=True, help="四元数 w")

    args = parser.parse_args()

    # 构建变换矩阵
    t_base_cam = np.array([args.tx, args.ty, args.tz])
    quat = np.array([args.qx, args.qy, args.qz, args.qw])
    R_base_cam = R.from_quat(quat).as_matrix()

    # 分析
    analyze_calibration(args.npz_file, R_base_cam, t_base_cam)
