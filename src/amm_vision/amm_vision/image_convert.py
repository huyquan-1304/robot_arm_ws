"""Chuyển sensor_msgs/Image sang mảng numpy, KHÔNG dùng cv_bridge.

Ánh xạ báo cáo: mục 4.4.1. Ánh xạ SPEC: S3.
File này KHÔNG import rclpy và KHÔNG import sensor_msgs.

VÌ SAO KHÔNG DÙNG cv_bridge
cv_bridge là một thư viện C++ được biên dịch và liên kết tĩnh với bản OpenCV
CỦA HỆ THỐNG. Trên Ubuntu 24.04 (SPEC S1) bản đó là OpenCV 4.6.

Đề tài lại ghim `opencv-contrib-python==5.0.0.93` qua pip, vì 4.6 có hai vấn đề
đã kiểm chứng (segfault ở DetectorParameters, và ngưỡng nhập nhằng không còn
đúng — xem ghi chú đầu `aruco_detector.py`).

Dùng cả hai nghĩa là nạp HAI bản libopencv khác nhau vào cùng một tiến trình.
Đây là xung đột ABI, và triệu chứng của nó là sập hoặc hỏng dữ liệu ở chỗ
không liên quan gì tới nguyên nhân.

Cách né sạch sẽ: tự chuyển đổi. `sensor_msgs/Image` chỉ là một mảng byte thô
kèm chiều cao, chiều rộng và tên kiểu mã hoá. Việc chuyển sang numpy là vài
dòng, không cần thư viện nào, và bỏ luôn được `cv_bridge` khỏi `package.xml`.

Đổi lại: phải tự xử lý tên mã hoá. Hàm dưới đây chỉ nhận các kiểu hay gặp.
Node `usb_cam` ở chế độ `mjpeg2rgb` phát `rgb8` (D17). Kiểu lạ thì báo lỗi rõ ràng thay vì đoán.
"""

from __future__ import annotations

import numpy as np

# Số kênh màu của từng kiểu mã hoá được hỗ trợ.
_CHANNELS = {"mono8": 1, "bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4}


def image_msg_to_bgr(msg) -> np.ndarray:
    """Trả về ảnh BGR (hoặc ảnh xám 2 chiều nếu nguồn là mono8).

    Tham số `msg` là một `sensor_msgs.msg.Image`, nhưng hàm này chỉ đọc thuộc
    tính nên không cần import kiểu đó. Nhờ vậy `amm_vision` vẫn không phụ thuộc
    ROS 2, và test chạy được bằng một đối tượng giả.

    Ném `ValueError` khi gặp mã hoá chưa hỗ trợ hoặc khi số byte không khớp với
    kích thước khai báo. Không đoán, vì đoán sai ở đây cho ra ảnh lệch màu hoặc
    lệch dòng mà vẫn phát hiện được marker — đúng loại lỗi không tự lộ ra.
    """
    enc = msg.encoding
    if enc not in _CHANNELS:
        raise ValueError(
            f"Chưa hỗ trợ mã hoá {enc!r}. Các kiểu hỗ trợ: {sorted(_CHANNELS)}. "
            f"Đặt tham số pixel_format của node camera về một trong các kiểu này.")

    ch = _CHANNELS[enc]
    expected = msg.height * msg.width * ch
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if buf.size != expected:
        # Thường do `step` có đệm, hoặc do mã hoá khai báo sai số kênh.
        raise ValueError(
            f"Số byte không khớp: nhận {buf.size}, cần {expected} "
            f"({msg.height}x{msg.width}x{ch}, mã hoá {enc}).")

    img = buf.reshape(msg.height, msg.width, ch)

    if enc == "mono8":
        return img[:, :, 0]
    if enc == "bgr8":
        return img
    if enc == "rgb8":
        return img[:, :, ::-1]
    if enc == "bgra8":
        return img[:, :, :3]
    # rgba8
    return img[:, :, 2::-1]


def camera_info_to_arrays(msg):
    """Tách ma trận nội (3x3) và hệ số méo từ `sensor_msgs/CameraInfo`.

    Dùng để nhận thông số camera qua topic thay vì đọc file .npz, nhờ vậy node
    không cần biết đường dẫn file nào trên máy. Đây là cách làm chuẩn của ROS 2
    và là lý do `npz_to_ros_camera_info.py` tồn tại.
    """
    k = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
    d = np.asarray(msg.d, dtype=np.float64).reshape(-1, 1)
    return k, d
