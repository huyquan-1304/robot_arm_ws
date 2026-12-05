"""amm_vision — phân hệ thị giác của Autonomous Mobile Manipulator.

Tên package này CỐ Ý trùng với tên package ROS 2 sẽ tạo ở giai đoạn 2. Nhờ vậy
câu lệnh import không đổi khi chuyển:

    giai đoạn 1:  amm_ws/prototype/amm_vision/aruco_detector.py
    giai đoạn 2:  amm_ws/src/amm_vision/amm_vision/aruco_detector.py

    cả hai:  from amm_vision.aruco_detector import ArucoDetector

Quy tắc bất di bất dịch: KHÔNG file nào trong package này được import rclpy.
"""

from .aruco_detector import ArucoDetector, MarkerDetection, opencv_info
from .camera_model import CameraModel
from .marker_id_filter import FilterResult, MarkerIdFilter
from .object_table import ObjectTable, ObjectType

__all__ = [
    "ArucoDetector",
    "MarkerDetection",
    "CameraModel",
    "ObjectTable",
    "ObjectType",
    "MarkerIdFilter",
    "FilterResult",
    "opencv_info",
]

__version__ = "0.1.0"
