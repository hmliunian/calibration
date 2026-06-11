"""
Copyright: qiuzhi.tech
Author: hanyang
Date: 2025-03-31 19:14:53
LastEditTime: 2025-04-01 16:21:31
"""

# 程序功能： 在一个A4大小的PDF页面上生成 4个 aruco二维码，id 不同， aruco 二维码类型为 6x6，大小为 40mm， 二维码之间的间距为 150mm
import cv2
import cv2.aruco as aruco
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
import os


def generate_aruco_pdf():
    # 基本参数
    #  A4尺寸（单位：毫米）
    a4_width_mm, a4_height_mm = 210, 297
    marker_size = 40 * 2.83465  # 40mm转点
    square_side = 150 * 2.83465  # 正方形边长

    c = canvas.Canvas("aruco_markers.pdf", pagesize=A4)
    aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)

    # 计算中心坐标
    center_x, center_y = A4[0] / 2 - 50, A4[1] / 2

    # 五个标记的位置 (正方形四角 + 中心)
    positions = [
        (center_x - square_side / 2, center_y + square_side / 2),  # ID1 (左上)
        (center_x + square_side / 2, center_y + square_side / 2),  # ID2 (右上)
        (center_x + square_side / 2, center_y - square_side / 2),  # ID3 (右下)
        (center_x - square_side / 2, center_y - square_side / 2),  # ID4 (左下)
        (center_x, center_y),  # ID0 (中心)
    ]

    # 生成并放置二维码
    for idx, (x, y) in enumerate(positions):
        # marker_id = idx+1 if idx < 4 else 0
        marker_id = 0
        marker = aruco.generateImageMarker(aruco_dict, marker_id, int(marker_size))

        temp_file = f"temp_{marker_id}.png"
        cv2.imwrite(temp_file, marker)
        c.drawImage(temp_file, x, y, width=marker_size, height=marker_size)
        os.remove(temp_file)

    c.save()


if __name__ == "__main__":
    generate_aruco_pdf()
