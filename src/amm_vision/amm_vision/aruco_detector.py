"""Phát hiện marker ArUco và ước lượng tư thế trong hệ toạ độ camera.

Ánh xạ báo cáo: mục 4.4.1 "Node thị giác: phát hiện marker và ước lượng tư thế",
                mục 5.3.2 và 5.3.3 (kết quả thực nghiệm).
Ánh xạ SPEC: O4 (DICT_4X4_50, LOCKED), S3 (OpenCV), H6 (camera).
Node ROS 2 tương lai: aruco_detector_node.

File này KHÔNG import rclpy, KHÔNG mở camera, KHÔNG vẽ gì lên màn hình.
Nó nhận một mảng ảnh numpy và trả về danh sách MarkerDetection.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .camera_model import CameraModel

# --------------------------------------------------------------------------
# Tương thích phiên bản OpenCV
# --------------------------------------------------------------------------
# OpenCV < 4.7  : cv2.aruco.detectMarkers(img, dict, parameters=params)
#                 tham số tạo bằng cv2.aruco.DetectorParameters_create()
# OpenCV >= 4.7 : cv2.aruco.ArucoDetector(dict, params).detectMarkers(img)
#                 tham số tạo bằng cv2.aruco.DetectorParameters()
#                 estimatePoseSingleMarkers bị deprecated
# OpenCV 5.0    : estimatePoseSingleMarkers đã bị XOÁ hẳn
#
# CẢNH BÁO — ĐÃ KIỂM CHỨNG TRÊN OPENCV 4.6.0 NGÀY 2026-09-30
# Trên 4.6, `cv2.aruco.DetectorParameters` TỒN TẠI và gọi được như hàm dựng
# mà không báo lỗi. Nhưng đối tượng nó trả về bị hỏng: gán bất kỳ thuộc tính
# nào vào đó làm tiến trình chết bằng SIGSEGV (exit 139).
#
# Đây là lỗi ở tầng C++, không phải ngoại lệ Python, nên try/except KHÔNG bắt
# được. Không có traceback, không có thông báo, chỉ có "Segmentation fault".
#
# Hệ quả: `hasattr(cv2.aruco, "DetectorParameters")` là phép kiểm tra SAI cho
# việc chọn API. Phải kiểm tra `ArucoDetector`, vì lớp đó chỉ xuất hiện từ 4.7,
# đúng thời điểm hàm dựng mới trở nên an toàn.
#
# Điều này quan trọng với đề tài vì Ubuntu 24.04 (SPEC S1) phát hành kèm
# OpenCV 4.6, tức là phiên bản sẽ gặp trên Raspberry Pi 5 nếu dùng gói
# python3-opencv của hệ thống.
_HAS_DETECTOR_CLASS: bool = hasattr(cv2.aruco, "ArucoDetector")


def generate_marker_image(dictionary, marker_id: int, side_px: int) -> np.ndarray:
    """Vẽ ảnh marker, chạy được trên mọi phiên bản OpenCV của đề tài.

    Hàm đổi tên ở 4.7: `drawMarker` thành `generateImageMarker`. Bản cũ vẫn còn
    ở 4.7 và 4.8 dưới dạng deprecated, nhưng đã bị xoá ở 5.0, nên không có tên
    nào dùng được cho cả hai đầu. Gom chỗ khác biệt vào đây để mọi nơi khác chỉ
    gọi một tên duy nhất.
    """
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_px)


def opencv_info() -> str:
    """Mô tả môi trường OpenCV đang chạy. Ghi vào báo cáo mục 5.3."""
    return (f"OpenCV {cv2.__version__} | ArucoDetector: {_HAS_DETECTOR_CLASS} | "
            f"IPPE_SQUARE: {hasattr(cv2, 'SOLVEPNP_IPPE_SQUARE')}")


# --------------------------------------------------------------------------
# Kết quả
# --------------------------------------------------------------------------
@dataclass
class MarkerDetection:
    """Một marker được phát hiện trong một khung hình.

    Đây là cấu trúc dữ liệu sẽ được chuyển thành một ROS 2 message ở giai đoạn
    sau. Giữ nó thuần dữ liệu, không gắn hành vi nào phụ thuộc camera.
    """

    AMBIGUITY_THRESHOLD = 0.7

    marker_id: int
    corners: np.ndarray                      # (4,2) float32, thứ tự TL TR BR BL
    center: Tuple[float, float]              # tâm marker trong ảnh, pixel
    side_px: float                           # cạnh trung bình trong ảnh, pixel
    sharpness: Optional[float] = None        # phương sai Laplacian thô trong vùng marker
    sharpness_norm: Optional[float] = None   # như trên nhưng đã chuẩn hoá kích thước

    rvec: Optional[np.ndarray] = None        # (3,1) vector xoay Rodrigues
    tvec: Optional[np.ndarray] = None        # (3,1) vector tịnh tiến, mét
    distance_m: Optional[float] = None
    reproj_error_px: Optional[float] = None

    rvec_alt: Optional[np.ndarray] = None    # nghiệm PnP thứ hai
    tvec_alt: Optional[np.ndarray] = None
    ambiguity_ratio: Optional[float] = None  # err_tot_nhat / err_nhi, trong (0,1]
    pnp_method: str = ""

    @property
    def has_pose(self) -> bool:
        return self.tvec is not None

    @property
    def is_ambiguous(self) -> bool:
        """True khi hai nghiệm xoay gần tương đương, tức HƯỚNG không tin được.

        Vị trí vẫn dùng được trong trường hợp này.
        """
        return (self.ambiguity_ratio is not None
                and self.ambiguity_ratio > self.AMBIGUITY_THRESHOLD)

    def is_sharpness_comparable(self, patch_px: int = 120) -> bool:
        """True khi sharpness_norm so sánh được với các lần đo ở khoảng cách khác.

        Chỉ đúng khi marker chiếm ít nhất bằng kích thước ô chuẩn hoá, vì khi đó
        phép nắn là thu nhỏ chứ không phải phóng to. Xem _normalized_sharpness.
        """
        return self.side_px >= patch_px

    def rotation_matrix(self) -> Optional[np.ndarray]:
        if self.rvec is None:
            return None
        R, _ = cv2.Rodrigues(self.rvec)
        return R

    def euler_deg(self) -> Optional[Tuple[float, float, float]]:
        """Roll, pitch, yaw trong hệ toạ độ camera, đơn vị độ. Chỉ dùng khi debug.

        Khi lên ROS 2, truyền quaternion qua TF thay vì góc Euler.
        """
        R = self.rotation_matrix()
        if R is None:
            return None
        sy = float(np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
        if sy > 1e-6:
            x, y, z = np.arctan2(R[2, 1], R[2, 2]), np.arctan2(-R[2, 0], sy), np.arctan2(R[1, 0], R[0, 0])
        else:
            x, y, z = np.arctan2(-R[1, 2], R[1, 1]), np.arctan2(-R[2, 0], sy), 0.0
        return tuple(float(np.degrees(v)) for v in (x, y, z))


# --------------------------------------------------------------------------
# Bộ phát hiện
# --------------------------------------------------------------------------
class ArucoDetector:
    """Phát hiện marker và ước lượng tư thế trong hệ toạ độ camera.

    Hệ toạ độ marker, gốc tại tâm marker:
        X sang phải theo cạnh trên, Y hướng lên, Z vuông góc chĩa về phía camera.
    """

    FALLBACK_REPROJ_PX = 3.0

    def __init__(
        self,
        marker_length_m: float,
        camera: Optional[CameraModel] = None,
        dictionary_name: str = "DICT_4X4_50",   # SPEC O4, LOCKED
        corner_refine: bool = True,
    ) -> None:
        if not hasattr(cv2.aruco, dictionary_name):
            raise ValueError(f"OpenCV không có từ điển {dictionary_name}")
        if marker_length_m <= 0:
            raise ValueError("marker_length_m phải lớn hơn 0")

        self.dictionary_name = dictionary_name
        self.marker_length_m = float(marker_length_m)
        self.camera = camera

        self._dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        # Phải chọn hàm dựng theo phiên bản, KHÔNG được gọi thẳng
        # DetectorParameters(). Xem ghi chú ở đầu file: trên OpenCV 4.6, lệnh
        # đó tạo được đối tượng nhưng gán thuộc tính vào nó thì SEGFAULT.
        self._params = (cv2.aruco.DetectorParameters() if _HAS_DETECTOR_CLASS
                        else cv2.aruco.DetectorParameters_create())

        if corner_refine:
            self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._params.cornerRefinementWinSize = 5
            self._params.cornerRefinementMaxIterations = 50
            self._params.cornerRefinementMinAccuracy = 0.01

        self._detector = cv2.aruco.ArucoDetector(self._dict, self._params) if _HAS_DETECTOR_CLASS else None

        h = self.marker_length_m / 2.0
        self._object_points = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float32
        )

    # ---------------------------------------------------------------- detect
    def detect(self, frame: np.ndarray, estimate_pose: bool = True) -> List[MarkerDetection]:
        """Phát hiện toàn bộ marker trong một khung hình BGR hoặc ảnh xám."""
        if frame is None or frame.size == 0:
            return []
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)

        if ids is None or len(ids) == 0:
            return []

        results: List[MarkerDetection] = []
        for quad, mid in zip(corners, ids.flatten()):
            pts = quad.reshape(4, 2).astype(np.float32)
            det = MarkerDetection(
                marker_id=int(mid),
                corners=pts,
                center=(float(pts[:, 0].mean()), float(pts[:, 1].mean())),
                side_px=self._mean_side_px(pts),
                sharpness=self._roi_sharpness(gray, pts),
                sharpness_norm=self._normalized_sharpness(gray, pts),
            )
            if estimate_pose and self.camera is not None:
                self._estimate_pose(det)
            results.append(det)

        results.sort(key=lambda d: d.marker_id)
        return results

    # ---------------------------------------------------------------- pose
    def _estimate_pose(self, det: MarkerDetection) -> None:
        """Ước lượng pose bằng solvePnPGeneric với cờ SOLVEPNP_IPPE_SQUARE.

        NHẬP NHẰNG TƯ THẾ. Marker phẳng luôn cho HAI nghiệm xoay đối xứng nhau.
        Hai nghiệm cho vị trí gần giống nhau nhưng hướng khác hẳn. Khi marker
        gần song song với mặt cảm biến, hai sai số tái chiếu gần bằng nhau và
        việc chọn trở thành ngẫu nhiên. Đã đo được trường hợp nghiệm sai chỉ hơn
        nghiệm đúng 0.04 px nhưng lệch hướng 39 độ. Hàm này giữ cả hai nghiệm và
        trả cờ is_ambiguous.

        DỰ PHÒNG. Ở tư thế chính diện gần tuyệt đối, IPPE_SQUARE có thể suy biến
        trên OpenCV 5.0.0 và trả nghiệm sai với sai số tái chiếu rất lớn. Khi
        phát hiện, hàm chuyển sang SOLVEPNP_ITERATIVE.
        """
        assert self.camera is not None
        K, D = self.camera.camera_matrix, self.camera.dist_coeffs

        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
            self._object_points, det.corners, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

        if n > 0:
            errs = np.ravel(np.asarray(errs, dtype=np.float64))
            order = np.argsort(errs)
            best = int(order[0])
            det.rvec, det.tvec = rvecs[best], tvecs[best]
            det.pnp_method = "IPPE_SQUARE"
            if n > 1:
                second = int(order[1])
                det.rvec_alt, det.tvec_alt = rvecs[second], tvecs[second]
                if errs[second] > 1e-9:
                    det.ambiguity_ratio = float(errs[best] / errs[second])

        det.reproj_error_px = self._reproj_error(det)

        if det.reproj_error_px is None or det.reproj_error_px > self.FALLBACK_REPROJ_PX:
            ok, rvec, tvec = cv2.solvePnP(
                self._object_points, det.corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE
            )
            if ok:
                det.rvec, det.tvec = rvec, tvec
                det.rvec_alt = det.tvec_alt = det.ambiguity_ratio = None
                det.pnp_method = "ITERATIVE (du phong)"
                det.reproj_error_px = self._reproj_error(det)

        if det.tvec is not None:
            det.distance_m = float(np.linalg.norm(det.tvec))

    def _reproj_error(self, det: MarkerDetection) -> Optional[float]:
        """Sai số tái chiếu trung bình của 4 góc, đơn vị pixel.

        Đây là chỉ số tự kiểm tra duy nhất có sẵn. Nếu nó tăng vọt thì hoặc
        marker_length khai báo sai, hoặc thông số hiệu chỉnh không khớp độ phân
        giải đang chạy, hoặc ảnh mất nét.
        """
        if det.rvec is None or det.tvec is None or self.camera is None:
            return None
        projected, _ = cv2.projectPoints(
            self._object_points, det.rvec, det.tvec,
            self.camera.camera_matrix, self.camera.dist_coeffs,
        )
        return float(np.mean(np.linalg.norm(projected.reshape(4, 2) - det.corners, axis=1)))

    # ---------------------------------------------------------------- helper
    @staticmethod
    def _mean_side_px(pts: np.ndarray) -> float:
        return float(np.mean([np.linalg.norm(pts[(i + 1) % 4] - pts[i]) for i in range(4)]))

    NORM_PATCH_PX = 120

    @staticmethod
    def _roi_sharpness(gray: np.ndarray, pts: np.ndarray) -> float:
        """Phương sai Laplacian trong vùng bao marker. Càng cao càng nét.

        Camera C270 lấy nét cố định (SPEC H6). Ở khoảng cách gần, ảnh mất nét
        làm nhoè biên marker và tăng sai số pose mà không báo lỗi.

        CẢNH BÁO KHI DÙNG: chỉ số này KHÔNG so sánh được giữa các khoảng cách
        khác nhau. Marker ở xa chiếm ít pixel hơn, nên mật độ biên trên mỗi
        pixel cao hơn và phương sai Laplacian tăng theo, hoàn toàn độc lập với
        việc ảnh có nét hay không. Để so sánh theo khoảng cách phải dùng
        sharpness_norm.
        """
        x0, x1 = max(int(pts[:, 0].min()), 0), min(int(pts[:, 0].max()) + 1, gray.shape[1])
        y0, y1 = max(int(pts[:, 1].min()), 0), min(int(pts[:, 1].max()) + 1, gray.shape[0])
        if x1 - x0 < 8 or y1 - y0 < 8:
            return float("nan")
        return float(cv2.Laplacian(gray[y0:y1, x0:x1], cv2.CV_64F).var())

    @classmethod
    def _normalized_sharpness(cls, gray: np.ndarray, pts: np.ndarray) -> float:
        """Độ nét đã chuẩn hoá kích thước, so sánh được giữa các khoảng cách.

        Cách làm: nắn phối cảnh bốn góc marker về một hình vuông cố định
        NORM_PATCH_PX rồi mới tính phương sai Laplacian. Sau phép nắn, một ô
        của marker luôn chiếm đúng NORM_PATCH_PX / 6 pixel bất kể marker ở gần
        hay xa, nên chỉ số chỉ còn phản ánh độ nhoè của biên chứ không phản ánh
        kích thước marker trong ảnh.

        Đây là chỉ số phải dùng khi đo vùng lấy nét hợp lệ (SPEC H6, rủi ro
        R13). Dùng sharpness thô cho việc này sẽ cho kết luận ngược: marker ở
        xa mờ tịt vẫn cho chỉ số cao hơn marker ở gần và nét.

        GIỚI HẠN CỦA CHÍNH CHỈ SỐ NÀY: phép nắn chỉ đúng là thu nhỏ khi marker
        chiếm từ NORM_PATCH_PX pixel trở lên. Marker nhỏ hơn thế bị phóng to,
        và phép nội suy khi phóng to làm mượt ảnh nên chỉ số bị hạ thấp một
        cách giả tạo. Dùng is_sharpness_comparable() để biết giá trị có so sánh
        được hay không, đừng so sánh mù.
        """
        n = cls.NORM_PATCH_PX
        dst = np.array([[0, 0], [n - 1, 0], [n - 1, n - 1], [0, n - 1]], np.float32)
        try:
            M = cv2.getPerspectiveTransform(pts.astype(np.float32), dst)
            patch = cv2.warpPerspective(gray, M, (n, n))
        except cv2.error:
            return float("nan")
        return float(cv2.Laplacian(patch, cv2.CV_64F).var())
