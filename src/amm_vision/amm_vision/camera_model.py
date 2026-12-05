"""Mô hình camera — thông số nội và hệ số méo ống kính.

Ánh xạ báo cáo: mục 2.5 (mô hình pinhole), mục 5.3.1 (kết quả hiệu chỉnh).
Ánh xạ SPEC: H6.
Node ROS 2 tương lai: không có node riêng, lớp này được node aruco_detector_node nạp.

File này KHÔNG import rclpy và KHÔNG mở camera.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Tuple

import numpy as np


@dataclass
class CameraModel:
    """Thông số nội của camera, kết quả của bước hiệu chỉnh.

    Attributes:
        camera_matrix: ma trận 3x3, chứa fx, fy, cx, cy.
        dist_coeffs: hệ số méo ống kính, thường 5 phần tử k1 k2 p1 p2 k3.
        image_size: (width, height) tại thời điểm hiệu chỉnh, đơn vị pixel.
        rms_error: sai số tái chiếu RMS của phép hiệu chỉnh, đơn vị pixel.
    """

    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray
    image_size: Tuple[int, int]
    rms_error: float = float("nan")

    # ---------------------------------------------------------------- đọc ghi
    @classmethod
    def load(cls, path: str) -> "CameraModel":
        """Nạp thông số từ file .npz do tools/calibrate_camera.py sinh ra.

        File này KHÔNG có sẵn trong kho mã. Nó là kết quả đo của riêng từng
        camera, sinh ra ở bước hiệu chỉnh. Thiếu nó thì `np.load` ném ra một
        traceback của numpy, không nói được gì cho người dùng, nên ở đây chặn
        trước và nói rõ phải chạy lệnh nào.
        """
        if not os.path.exists(path):
            raise FileNotFoundError(
                f"Chưa có file hiệu chỉnh: {path}\n"
                "\n"
                "File này là KẾT QUẢ ĐO của chính camera đang dùng, không có sẵn\n"
                "trong kho mã và không tải về được từ đâu. Phải tự sinh ra:\n"
                "\n"
                "  1. python tools/gen_calib_pdf.py      (sinh tờ bàn cờ, in ra)\n"
                "  2. python tools/calibrate_camera.py capture\n"
                "  3. python tools/calibrate_camera.py solve --square-mm <số đo thật>\n"
                "\n"
                "Trong lúc chưa có, bỏ tham số --camera-params thì chương trình vẫn\n"
                "chạy: phát hiện và đọc ID bình thường, chỉ không có pose."
            )
        data = np.load(path)
        return cls(
            camera_matrix=data["camera_matrix"],
            dist_coeffs=data["dist_coeffs"],
            image_size=(int(data["image_size"][0]), int(data["image_size"][1])),
            rms_error=float(data["rms_error"]),
        )

    def save(self, path: str) -> None:
        np.savez(
            path,
            camera_matrix=self.camera_matrix,
            dist_coeffs=self.dist_coeffs,
            image_size=np.array(self.image_size),
            rms_error=np.array(self.rms_error),
        )

    # ---------------------------------------------------------------- truy vấn
    @property
    def fx(self) -> float:
        return float(self.camera_matrix[0, 0])

    @property
    def fy(self) -> float:
        return float(self.camera_matrix[1, 1])

    @property
    def cx(self) -> float:
        return float(self.camera_matrix[0, 2])

    @property
    def cy(self) -> float:
        return float(self.camera_matrix[1, 2])

    def check_resolution(self, width: int, height: int) -> bool:
        """Kiểm tra độ phân giải đang chạy có khớp lúc hiệu chỉnh không.

        Đây là lỗi im lặng nguy hiểm nhất của cả pipeline. Ma trận nội tỉ lệ
        thuận với độ phân giải: hiệu chỉnh ở 1280x720 rồi chạy ở 640x480 thì
        fx sai gấp đôi, và mọi khoảng cách ước lượng sai gấp đôi theo. Không có
        gì báo lỗi, marker vẫn được phát hiện bình thường.
        """
        return (width, height) == self.image_size

    def summary(self) -> str:
        """Chuỗi một dòng để in ra hoặc chép vào SPEC H6."""
        return (f"fx={self.fx:.2f} fy={self.fy:.2f} cx={self.cx:.2f} cy={self.cy:.2f} "
                f"RMS={self.rms_error:.4f}px size={self.image_size[0]}x{self.image_size[1]}")
