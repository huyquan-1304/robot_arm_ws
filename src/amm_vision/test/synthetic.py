"""Dựng ảnh tổng hợp chứa marker ở pose đã biết trước.

File này KHÔNG phải test, nó là công cụ dùng chung cho các test. Vì vậy tên
không bắt đầu bằng `test_`, để pytest không thu gom nó.

Vì sao cần ảnh tổng hợp: khi chạy trên camera thật, nếu pose sai thì không
phân biệt được lỗi nằm ở code, ở calibration, hay ở phép đo marker. Ảnh tổng
hợp loại bỏ toàn bộ phần cứng và cho phép kiểm tra riêng phần toán.
"""

from __future__ import annotations

from typing import Tuple

import cv2
import numpy as np

from amm_vision.aruco_detector import generate_marker_image

from amm_vision.camera_model import CameraModel

WIDTH, HEIGHT = 1280, 720
BACKGROUND_GRAY = 200


def synthetic_camera(width: int = WIDTH, height: int = HEIGHT, fov_diag_deg: float = 55.0) -> CameraModel:
    """Camera giả lập gần giống C270, FOV chéo khoảng 55 độ (SPEC H6).

    Đây là số GIẢ LẬP để kiểm chứng code. KHÔNG phải kết quả hiệu chỉnh và
    không được chép vào SPEC H6.
    """
    diag = float(np.hypot(width, height))
    f = (diag / 2.0) / np.tan(np.radians(fov_diag_deg / 2.0))
    K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1.0]], np.float64)
    return CameraModel(K, np.zeros((1, 5)), (width, height), 0.0)


def pose_facing_camera(rx_deg: float, ry_deg: float) -> np.ndarray:
    """Vector xoay của một marker quay mặt về camera, nghiêng rx quanh X và ry quanh Y.

    Rx(180 độ) là phần bắt buộc: hệ toạ độ marker có trục Y hướng LÊN còn hệ
    toạ độ ảnh có trục y hướng XUỐNG. Thiếu phép lật này, marker dựng ra sẽ bị
    LẬT GƯƠNG. Marker lật gương không phải mã hợp lệ nên sẽ không phát hiện
    được, mà script thì không báo lỗi gì cả.
    """
    R_face = cv2.Rodrigues(np.array([np.pi, 0.0, 0.0]))[0]
    R_tilt = (cv2.Rodrigues(np.array([np.radians(rx_deg), 0.0, 0.0]))[0]
              @ cv2.Rodrigues(np.array([0.0, np.radians(ry_deg), 0.0]))[0])
    return cv2.Rodrigues(R_tilt @ R_face)[0]


def render_marker_scene(
    marker_id: int,
    camera: CameraModel,
    marker_length_m: float,
    rvec: np.ndarray,
    tvec: np.ndarray,
    core_px: int = 600,
    quiet_px: int = 100,
) -> np.ndarray:
    """Dựng một khung hình BGR chứa marker ở đúng pose cho trước."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = generate_marker_image(dictionary, marker_id, core_px)
    marker = cv2.copyMakeBorder(marker, quiet_px, quiet_px, quiet_px, quiet_px,
                                cv2.BORDER_CONSTANT, value=255)

    # Chiếu cả vùng trắng bao quanh, không chỉ riêng ô đen.
    quiet_ratio = (core_px + 2 * quiet_px) / core_px
    h = marker_length_m / 2.0 * quiet_ratio
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    img_pts, _ = cv2.projectPoints(obj, rvec, tvec, camera.camera_matrix, camera.dist_coeffs)
    dst = img_pts.reshape(4, 2).astype(np.float32)

    n = marker.shape[0]
    src = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32)
    M = cv2.getPerspectiveTransform(src, dst)

    w, hgt = camera.image_size
    scene = np.full((hgt, w), BACKGROUND_GRAY, np.uint8)
    warped = cv2.warpPerspective(marker, M, (w, hgt), borderValue=255)
    mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), M, (w, hgt))
    scene[mask > 0] = warped[mask > 0]
    return cv2.cvtColor(scene, cv2.COLOR_GRAY2BGR)


def angle_between_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    """Góc quay nhỏ nhất đưa Ra về Rb, đơn vị độ."""
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


def make_case(
    marker_id: int, z_mm: float, dx_mm: float, dy_mm: float,
    rx_deg: float, ry_deg: float, marker_mm: float = 50.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, CameraModel]:
    """Trả về (scene, rvec_true, tvec_true, camera) cho một trường hợp thử."""
    camera = synthetic_camera()
    rvec = pose_facing_camera(rx_deg, ry_deg)
    tvec = np.array([[dx_mm / 1000.0], [dy_mm / 1000.0], [z_mm / 1000.0]], np.float64)
    scene = render_marker_scene(marker_id, camera, marker_mm / 1000.0, rvec, tvec)
    return scene, rvec, tvec, camera
