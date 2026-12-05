"""Node ROS 2 bọc quanh amm_vision.aruco_detector.

Ánh xạ báo cáo: mục 4.4.1.

ĐÂY LÀ LỚP VỎ, KHÔNG PHẢI LÕI.
So sánh với tools/run_detect_live.py ở giai đoạn 1 sẽ thấy chúng làm đúng một
việc như nhau: lấy ảnh từ đâu đó, gọi ArucoDetector, rồi đưa kết quả đi đâu đó.
Khác biệt duy nhất là nguồn ảnh và đích đến. Toàn bộ phần xử lý ảnh nằm ở
aruco_detector.py và file đó KHÔNG SỬA MỘT DÒNG NÀO khi chuyển sang ROS 2.

BA ĐIỂM KHÁC SO VỚI SCRIPT CHẠY TAY

1. Node KHÔNG tự mở camera. Việc đọc camera là của một node driver riêng,
   hiện là usb_cam (D17). Tách như vậy thì đổi camera không phải sửa node này, và có
   thể phát lại dữ liệu cũ từ `ros2 bag` mà không cần cắm camera.

2. Thông số nội camera lấy từ topic `camera_info` thay vì file .npz. Đây là
   cách chuẩn của ROS 2. Node driver đọc file YAML hiệu chỉnh rồi phát lên
   topic, nên mọi node cần đều nhận được cùng một bộ thông số.

3. Kết quả đi ra bằng TF và PoseArray thay vì vẽ lên cửa sổ. Muốn xem thì mở
   rviz2, không phải sửa code.

CHẠY (cách thường dùng là file launch, xem launch/vision.launch.py):
    ros2 launch amm_vision vision.launch.py

4. Chưa hiệu chỉnh camera thì usb_cam vẫn phát camera_info, nhưng ma trận nội
   toàn số 0. Dùng ma trận đó để tính pose sẽ ra kết quả vô nghĩa mà không có
   lỗi nào. Node phát hiện trường hợp này, chỉ đọc ID và cảnh báo một lần.

5. Bộ lọc ID (D13, thêm 2026-10-12). Mọi detection đi qua MarkerIdFilter
   trước khi được dùng. Chỉ ID có trong bảng O2 VÀ thấy liên tiếp N khung mới
   được xác nhận. Xem amm_vision/marker_id_filter.py.

CÁC TOPIC PHÁT RA
    ~/marker_ids     Int32MultiArray  ID THÔ, chưa lọc. Chỉ để debug và đo tỉ lệ
                                      đọc sai. KHÔNG dùng để tra bảng.
    ~/confirmed_ids  Int32MultiArray  ID đã qua bộ lọc, phát MỌI khung (rỗng khi
                                      không còn ID nào). Node phía sau dùng topic này.
    ~/marker_poses   PoseArray        Pose của các marker đã xác nhận, chỉ để XEM
                                      trên rviz2. Không ghép với topic ID theo chỉ số.
    TF aruco_marker_<id>              Pose của marker đã xác nhận. Đây là giao tiếp
                                      pose chính thức, vì tên frame mang sẵn ID.
    ~/debug_image/compressed          Ảnh JPEG có vẽ khung marker tô màu theo trạng
                     (CompressedImage) thái bộ lọc. CHỈ để người xem, xem bằng
                                      rqt_image_view. Tắt bằng publish_debug_image:=false.
"""

import os
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster

# Import từ chính package này. Câu lệnh import y hệt giai đoạn 1.
# image_convert nằm trong amm_vision nên nó di trú cùng, và nó thay thế
# hoàn toàn vai trò của cv_bridge.
from amm_vision.aruco_detector import ArucoDetector
from amm_vision.image_convert import image_msg_to_bgr
from amm_vision.camera_model import CameraModel
from amm_vision.marker_id_filter import MarkerIdFilter
from amm_vision.object_table import ObjectTable
from amm_vision.visualization import draw_filter_overlay


class ArucoDetectorNode(Node):
    """Nhận ảnh, phát hiện marker, phát pose ra TF và PoseArray."""

    def __init__(self) -> None:
        super().__init__("aruco_detector_node")

        # Tham số khai báo qua declare_parameter thì đổi được lúc chạy bằng
        # dòng lệnh hoặc file YAML, không phải sửa code rồi build lại.
        self.declare_parameter("marker_length_m", 0.025)      # SPEC O4
        self.declare_parameter("dictionary", "DICT_4X4_50")   # SPEC O4, LOCKED
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("camera_info_topic", "/camera_info")
        self.declare_parameter("camera_frame", "camera_link") # P3 §3.10
        self.declare_parameter("publish_tf", True)
        # Bộ lọc ID (D13). Đường dẫn rỗng nghĩa là dùng bảng cài kèm package.
        self.declare_parameter("object_table_path", "")
        self.declare_parameter("confirm_frames", 5)
        self.declare_parameter("stats_period_s", 30.0)        # 0 là tắt
        # Ảnh debug cho người xem. Phát 1 trên debug_every_n khung để đỡ tải
        # wifi và CPU. Không ảnh hưởng kết quả phát hiện.
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("debug_every_n", 2)
        self.declare_parameter("debug_jpeg_quality", 70)

        marker_len = self.get_parameter("marker_length_m").value
        dictionary = self.get_parameter("dictionary").value
        self.camera_frame = self.get_parameter("camera_frame").value
        self.publish_tf = self.get_parameter("publish_tf").value

        # Tạo detector NGAY, chưa có camera thì vẫn đọc được ID.
        self.detector = ArucoDetector(
            marker_length_m=marker_len, camera=None, dictionary_name=dictionary
        )
        # KHONG dung cv_bridge. No lien ket voi OpenCV CUA HE THONG (4.6 tren
        # Ubuntu 24.04), trong khi de tai ghim OpenCV 5.0 qua pip. Nap hai ban
        # libopencv vao mot tien trinh la xung dot ABI. Tu chuyen doi bang
        # numpy vua tranh duoc chuyen do, vua bo duoc mot phu thuoc.
        self.camera: Optional[CameraModel] = None
        self._warned_uncalibrated = False
        # Tốc độ xử lý ảnh thực tế. Làm mượt KHOẢNG THỜI GIAN giữa hai khung
        # rồi mới nghịch đảo. Không làm mượt trực tiếp 1/dt, vì trung bình của
        # 1/dt luôn lớn hơn 1/(trung bình dt) khi dt dao động, nên số fps bị
        # thổi phồng (đã thấy 26 fps trong khi camera chỉ xuất khoảng 20 fps,
        # 2026-10-21). Tụt xuống là dấu hiệu Pi quá tải hoặc wifi chậm.
        self._last_image_t: Optional[float] = None
        self._dt_avg: Optional[float] = None
        self.fps: Optional[float] = None

        self.sub_info = self.create_subscription(
            CameraInfo, self.get_parameter("camera_info_topic").value,
            self.on_camera_info, 10)
        self.sub_image = self.create_subscription(
            Image, self.get_parameter("image_topic").value, self.on_image, 10)

        # Bảng tra và bộ lọc ID. Đọc bảng lỗi thì DỪNG node ngay: chạy tiếp
        # mà không có whitelist thì mọi ID đều bị loại, hệ thống trông như
        # "không thấy marker" và rất khó tìm ra nguyên nhân.
        table_path = self.get_parameter("object_table_path").value or os.path.join(
            get_package_share_directory("amm_vision"), "config", "object_table.yaml")
        table = ObjectTable.from_yaml(table_path)
        if len(table) == 0:
            raise RuntimeError(f"Bang tra O2 rong: {table_path}")
        self.id_filter = MarkerIdFilter(
            allowed_ids=table.ids(),
            confirm_frames=int(self.get_parameter("confirm_frames").value))

        self.pub_poses = self.create_publisher(PoseArray, "~/marker_poses", 10)
        self.pub_ids = self.create_publisher(Int32MultiArray, "~/marker_ids", 10)
        self.pub_confirmed = self.create_publisher(Int32MultiArray, "~/confirmed_ids", 10)
        self.publish_debug = bool(self.get_parameter("publish_debug_image").value)
        self.debug_every_n = max(1, int(self.get_parameter("debug_every_n").value))
        self.debug_quality = int(self.get_parameter("debug_jpeg_quality").value)
        self.pub_debug = (self.create_publisher(CompressedImage, "~/debug_image/compressed", 2)
                          if self.publish_debug else None)
        self.tf_broadcaster = TransformBroadcaster(self)

        stats_period = float(self.get_parameter("stats_period_s").value)
        if stats_period > 0:
            self.create_timer(stats_period, self.log_stats)

        self.get_logger().info(
            f"Khoi dong. marker_length={marker_len*1000:.1f}mm, dictionary={dictionary}. "
            f"Dang cho {self.get_parameter('camera_info_topic').value} de co pose.")
        self.get_logger().info(
            f"Bo loc ID: whitelist {sorted(table.ids())} tu {table_path}, "
            f"xac nhan sau {self.id_filter.confirm_frames} khung lien tiep.")

    # ------------------------------------------------------------------
    def on_camera_info(self, msg: CameraInfo) -> None:
        """Nhận thông số nội camera. Chỉ xử lý lần đầu và khi độ phân giải đổi."""
        if self.camera is not None and self.camera.image_size == (msg.width, msg.height):
            return
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if k[0, 0] <= 0.0 or k[1, 1] <= 0.0:
            # Camera chưa hiệu chỉnh: driver phát ma trận toàn số 0. Không được
            # dùng để tính pose. Chỉ cảnh báo một lần để không ngập log.
            if not self._warned_uncalibrated:
                self.get_logger().warn(
                    "camera_info chua co thong so hieu chinh (fx = 0). "
                    "Node chi doc ID marker, KHONG tinh pose. Can hieu chinh camera (D12).")
                self._warned_uncalibrated = True
            return
        self.camera = CameraModel(
            camera_matrix=k,
            dist_coeffs=np.array(msg.d, dtype=np.float64).reshape(1, -1),
            image_size=(msg.width, msg.height),
        )
        self.detector.camera = self.camera
        self.get_logger().info(f"Da nhan thong so camera: {self.camera.summary()}")

    def on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if self._last_image_t is not None:
            dt = now - self._last_image_t
            if dt > 0:
                self._dt_avg = dt if self._dt_avg is None else 0.9 * self._dt_avg + 0.1 * dt
                self.fps = 1.0 / self._dt_avg
        self._last_image_t = now

        try:
            frame = image_msg_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return

        # Kiểm tra độ phân giải ảnh có khớp lúc hiệu chỉnh không. Lệch thì pose
        # sai theo tỉ lệ mà không có triệu chứng nào.
        if self.camera is not None and not self.camera.check_resolution(
                msg.width, msg.height):
            self.get_logger().warn(
                f"Anh {msg.width}x{msg.height} khong khop hieu chinh "
                f"{self.camera.image_size}. Pose se sai.", throttle_duration_sec=5.0)

        detections = self.detector.detect(frame)

        # ID thô, chưa lọc. Giữ lại để đo tỉ lệ đọc sai bằng `ros2 topic echo`.
        if detections:
            self.pub_ids.publish(Int32MultiArray(data=[d.marker_id for d in detections]))

        # Bộ lọc phải được gọi ở MỌI khung, kể cả khung không có marker.
        # Bỏ qua khung rỗng thì chuỗi đếm không bị cắt và lớp lọc N khung vô tác dụng.
        result = self.id_filter.update(detections)
        self.pub_confirmed.publish(Int32MultiArray(data=result.confirmed_ids))

        if result.unknown_ids:
            self.get_logger().warn(
                f"Loai ID {result.unknown_ids}: khong co trong bang O2 (nghi doc sai ID)",
                throttle_duration_sec=2.0)
        if result.newly_confirmed_ids:
            self.get_logger().info(
                f"Xac nhan ID {result.newly_confirmed_ids}"
                + ("" if self.camera is not None else " (chua co pose: camera chua hieu chinh)"))
        if result.lost_ids:
            self.get_logger().info(f"Mat ID {result.lost_ids}")

        if self.pub_debug is not None and self.id_filter.frames % self.debug_every_n == 0:
            self.publish_debug_image(msg, frame, detections, result)

        if not result.confirmed or self.camera is None:
            return

        poses = PoseArray()
        poses.header = msg.header
        poses.header.frame_id = self.camera_frame

        for det in result.confirmed:
            if not det.has_pose:
                continue

            if det.is_ambiguous:
                # Vị trí vẫn dùng được, hướng thì không. Node phía sau phải
                # biết điều này. Xem ghi chú trong aruco_detector.py.
                self.get_logger().warn(
                    f"Marker {det.marker_id}: huong khong tin duoc "
                    f"(ambiguity_ratio={det.ambiguity_ratio:.2f})",
                    throttle_duration_sec=2.0)

            q = self._rvec_to_quaternion(det.rvec)
            pose = Pose()
            pose.position.x = float(det.tvec[0, 0])
            pose.position.y = float(det.tvec[1, 0])
            pose.position.z = float(det.tvec[2, 0])
            pose.orientation.x, pose.orientation.y = q[0], q[1]
            pose.orientation.z, pose.orientation.w = q[2], q[3]
            poses.poses.append(pose)

            if self.publish_tf:
                t = TransformStamped()
                t.header = poses.header
                t.child_frame_id = f"aruco_marker_{det.marker_id}"
                t.transform.translation.x = pose.position.x
                t.transform.translation.y = pose.position.y
                t.transform.translation.z = pose.position.z
                t.transform.rotation = pose.orientation
                self.tf_broadcaster.sendTransform(t)

        self.pub_poses.publish(poses)

    def publish_debug_image(self, msg: Image, frame, detections, result) -> None:
        """Vẽ trạng thái bộ lọc lên ảnh, nén JPEG và phát đi.

        Phát thẳng CompressedImage, không qua image_transport, vì rclpy không
        có image_transport. rqt_image_view vẫn nhận được: chọn topic
        /aruco_detector/debug_image/compressed trong danh sách.
        """
        img = draw_filter_overlay(frame, detections, result, self.id_filter, self.camera,
                                  fps=self.fps)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.debug_quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header
        out.header.frame_id = self.camera_frame
        out.format = "jpeg"
        out.data = buf.tobytes()
        self.pub_debug.publish(out)

    def log_stats(self) -> None:
        """In thống kê bộ lọc định kỳ. Đây là số liệu cho M4b, tỉ lệ đọc sai ID."""
        self.get_logger().info("\n" + self.id_filter.summary())

    # ------------------------------------------------------------------
    @staticmethod
    def _rvec_to_quaternion(rvec: np.ndarray) -> tuple:
        """Đổi vector Rodrigues sang quaternion (x, y, z, w).

        ROS 2 dùng quaternion ở mọi nơi, không dùng góc Euler. Lý do là
        quaternion không bị gimbal lock và không có nhập nhằng thứ tự quay.
        """
        R, _ = cv2.Rodrigues(rvec)
        trace = float(np.trace(R))
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x, y = (R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
            y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
            y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
            y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
        return float(x), float(y), float(z), float(w)


def main(args=None) -> None:
    """Điểm vào mà setup.py trỏ tới trong entry_points."""
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # In thống kê lần cuối khi Ctrl+C. Dùng print vì lúc này hệ thống log
        # của ROS 2 có thể đã tắt.
        print("\n" + node.id_filter.summary(), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
