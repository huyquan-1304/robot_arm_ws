"""Vẽ kết quả lên ảnh để người quan sát. KHÔNG tham gia xử lý.

Ánh xạ báo cáo: không có mục riêng, dùng để chụp hình minh hoạ cho mục 5.3.

Dùng ở hai nơi:
- Công cụ chạy tay trên Windows (prototype/tools), vẽ rồi mở cửa sổ OpenCV.
- Node ROS 2 (từ 2026-10-12): vẽ lên một bản sao của ảnh, nén JPEG rồi phát
  lên topic `~/debug_image/compressed` để xem bằng rqt_image_view trên laptop.
  Node KHÔNG mở cửa sổ, vì Pi 5 không có màn hình.

Tách riêng file này ra khỏi aruco_detector.py là có chủ ý: kết quả phát hiện
không bao giờ phụ thuộc vào việc có vẽ hay không. Tắt phần vẽ (tham số
`publish_debug_image`) thì kết quả của node giữ nguyên.
"""

from __future__ import annotations

from typing import List, Optional, Tuple

import cv2
import numpy as np

from .aruco_detector import MarkerDetection
from .camera_model import CameraModel
from .marker_id_filter import FilterResult, MarkerIdFilter

GREEN = (0, 255, 0)
RED = (0, 0, 255)
YELLOW = (0, 255, 255)
ORANGE = (0, 140, 255)
WHITE = (255, 255, 255)
GRID = (90, 90, 90)


def draw_detections(
    frame: np.ndarray,
    detections: List[MarkerDetection],
    camera: Optional[CameraModel] = None,
    axis_length_m: float = 0.025,
) -> np.ndarray:
    """Vẽ khung marker, tâm, ID, khoảng cách và hệ trục toạ độ lên một bản sao."""
    out = frame.copy()
    for det in detections:
        pts = det.corners.astype(int)
        colour = ORANGE if det.is_ambiguous else GREEN
        cv2.polylines(out, [pts], True, colour, 2)
        cv2.circle(out, (int(det.center[0]), int(det.center[1])), 4, RED, -1)

        label = f"ID {det.marker_id}"
        if det.has_pose:
            label += f"  {det.distance_m * 1000:.0f}mm"
        if det.is_ambiguous:
            label += f"  POSE AMBIGUOUS r={det.ambiguity_ratio:.2f}"
        cv2.putText(out, label, (pts[0][0], pts[0][1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, YELLOW, 2)

        if det.has_pose and camera is not None:
            cv2.drawFrameAxes(out, camera.camera_matrix, camera.dist_coeffs,
                              det.rvec, det.tvec, axis_length_m, 2)
    return out


def _boxed_text(frame: np.ndarray, text: str, org, colour, scale: float = 0.6,
               thickness: int = 1) -> None:
    """Vẽ một dòng chữ trên nền hộp đen, tự dời vào trong nếu tràn mép ảnh.

    Không dùng kiểu "viền đen nét đậm rồi chữ màu nét mảnh đè lên": trên
    OpenCV 5, chữ nét đậm và nét mảnh có độ rộng khác nhau nên hai lớp lệch
    nhau, chữ bị nhòe (đã thấy 2026-10-12).
    """
    font = cv2.FONT_HERSHEY_SIMPLEX
    (w, h), base = cv2.getTextSize(text, font, scale, thickness)
    H, W = frame.shape[:2]
    x = int(min(max(org[0], 0), max(W - w - 6, 0)))
    y = int(min(max(org[1], h + 6), H - base - 2))
    cv2.rectangle(frame, (x - 3, y - h - 4), (x + w + 3, y + base + 2), (0, 0, 0), -1)
    cv2.putText(frame, text, (x, y), font, scale, colour, thickness, cv2.LINE_AA)


def draw_text_panel(frame: np.ndarray, lines: List[str], x: int = 10, y0: int = 25) -> np.ndarray:
    """Vẽ bảng chữ trên nền đen để đọc được trên mọi nền. Vẽ trực tiếp lên frame."""
    for i, text in enumerate(lines):
        _boxed_text(frame, text, (x, y0 + i * 26), GREEN, scale=0.6)
    return frame


def draw_info_table(frame: np.ndarray, title: str, rows: List[Tuple[str, str, tuple]],
                    x: int = 10, y: int = 10, scale: float = 0.75,
                    alpha: float = 0.85) -> np.ndarray:
    """Vẽ bảng thông tin hai cột ở góc ảnh. Vẽ trực tiếp lên frame.

    Cột trái là tên mục, cố định, màu trắng. Cột phải là giá trị, màu do người
    gọi chọn (xanh lá cho số liệu thay đổi theo thời gian, đỏ cho cảnh báo).
    Tách màu như vậy để mắt tìm ngay chỗ đang thay đổi mà không phải đọc lại cả
    dòng (yêu cầu 2026-10-21).

    Nền đen bán trong suốt thay cho nền đen đặc, để bảng không che kín phần ảnh
    phía sau. Các cột căn thẳng hàng theo độ rộng chữ dài nhất của mỗi cột.

    Chỉ đưa vào bảng những gì thay đổi lúc chạy. Thông số cố định (ví dụ N của
    bộ lọc) đã in ở log khởi động, không lặp lại ở đây. Bảng giữ dưới khoảng
    8 phần trăm diện tích khung 1280x720 để ít che marker (yêu cầu 2026-10-21).
    """
    font = cv2.FONT_HERSHEY_SIMPLEX
    pad, gap, row_h = 12, 28, int(34 * scale / 0.75)
    th = 1 if scale < 0.7 else 2

    def size(t):
        (w, h), _ = cv2.getTextSize(t, font, scale, th)
        return w, h

    label_w = max(size(r[0])[0] for r in rows)
    value_w = max(size(r[1])[0] for r in rows)
    title_w = size(title)[0]
    W = max(pad + label_w + gap + value_w + pad, pad + title_w + pad)
    H = pad + row_h + (row_h * len(rows)) + pad // 2

    Hf, Wf = frame.shape[:2]
    x1, y1 = min(x + W, Wf), min(y + H, Hf)
    roi = frame[y:y1, x:x1]
    roi[:] = (roi * (1.0 - alpha)).astype(roi.dtype)   # phủ đen bán trong suốt

    text_h = size("Ag")[1]
    ty = y + pad + text_h
    cv2.putText(frame, title, (x + pad, ty), font, scale, WHITE, th, cv2.LINE_AA)
    cv2.line(frame, (x + pad, ty + 10), (x1 - pad, ty + 10), WHITE, 1, cv2.LINE_AA)

    vx = x + pad + label_w + gap
    for i, (label, value, colour) in enumerate(rows):
        by = ty + row_h * (i + 1)
        cv2.putText(frame, label, (x + pad, by), font, scale, WHITE, th, cv2.LINE_AA)
        cv2.putText(frame, value, (vx, by), font, scale, colour, th, cv2.LINE_AA)
        if i < len(rows) - 1:
            ly = by + (row_h - text_h) // 2 + 2
            cv2.line(frame, (x + pad, ly), (x1 - pad, ly), GRID, 1)
    return frame


def draw_filter_overlay(
    frame: np.ndarray,
    detections: List[MarkerDetection],
    result: FilterResult,
    id_filter: MarkerIdFilter,
    camera: Optional[CameraModel] = None,
    axis_length_m: float = 0.025,
    fps: Optional[float] = None,
) -> np.ndarray:
    """Vẽ khung marker tô màu theo trạng thái của bộ lọc ID (D13).

    fps là tốc độ xử lý ảnh do node đo và truyền vào. File này không tự đo thời
    gian, để giữ hàm vẽ thuần, không phụ thuộc đồng hồ.

    Nhãn viết bằng thuật ngữ tiếng Anh (chọn 2026-10-21) để ảnh chụp đưa vào
    báo cáo thống nhất và đúng thuật ngữ chuyên ngành. OpenCV cũng không vẽ
    được tiếng Việt có dấu.

    Xanh lá : CONFIRMED. Đã xác nhận, được phép dùng để tra bảng O2.
    Vàng    : PENDING k/N. Có trong bảng nhưng chưa đủ N khung liên tiếp.
    Đỏ      : REJECTED. ID không có trong bảng, bị loại (nghi đọc sai).
    Cam     : CONFIRMED nhưng POSE AMBIGUOUS. Hai nghiệm PnP của marker phẳng
              có sai số tái chiếu gần bằng nhau (tỉ số r trên ngưỡng 0,7), nên
              hướng nghiêng của mặt marker không chắc. Vị trí vẫn dùng được.

    Trả về một bản sao, ảnh gốc không bị sửa.
    """
    out = frame.copy()
    confirmed = set(result.confirmed_ids)
    unknown = set(result.unknown_ids)
    n = id_filter.confirm_frames

    for det in detections:
        pts = det.corners.astype(int)
        mid = det.marker_id
        if mid in unknown:
            colour, label = RED, f"ID {mid} REJECTED (not in table)"
        elif mid in confirmed:
            colour = ORANGE if det.is_ambiguous else GREEN
            label = f"ID {mid} CONFIRMED"
            if det.has_pose:
                label += f"  {det.distance_m * 1000:.0f}mm"
            if det.is_ambiguous:
                label += f"  POSE AMBIGUOUS r={det.ambiguity_ratio:.2f}"
        else:
            colour, label = YELLOW, f"ID {mid} PENDING {id_filter.streak(mid)}/{n}"

        cv2.polylines(out, [pts], True, colour, 3)
        cv2.circle(out, (int(det.center[0]), int(det.center[1])), 4, colour, -1)
        _boxed_text(out, label, (int(pts[:, 0].min()), int(pts[:, 1].min()) - 12),
                    colour, scale=0.7, thickness=2)

        if mid in confirmed and det.has_pose and camera is not None:
            cv2.drawFrameAxes(out, camera.camera_matrix, camera.dist_coeffs,
                              det.rvec, det.tvec, axis_length_m, 2)

    ids = ", ".join(str(i) for i in result.confirmed_ids) if result.confirmed_ids else "none"
    rows = [
        ("Confirmed IDs", ids, GREEN),
        ("Rate", f"{fps:.1f} fps" if fps else "--", GREEN),
        ("Rejected IDs", f"{id_filter.unknown_total}", GREEN),
        ("Short runs", f"{id_filter.short_streak_total}", GREEN),
        ("Camera", "calibrated" if camera is not None else "uncalibrated",
         GREEN if camera is not None else RED),
    ]
    return draw_info_table(out, "ARUCO DETECTOR", rows)
