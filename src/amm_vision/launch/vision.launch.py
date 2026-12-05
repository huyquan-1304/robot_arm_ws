"""Launch file: khoi dong driver camera va node phat hien marker cung luc.

Launch file giai quyet mot van de rat thuc te: he thong cuoi cung co khoang
muoi node. Mo muoi cua so terminal de go muoi lenh `ros2 run` la khong the lam
duoc. Launch file goi ca nhom trong mot lenh.

Chay:
    ros2 launch amm_vision vision.launch.py
    ros2 launch amm_vision vision.launch.py marker_length_m:=0.05
    ros2 launch amm_vision vision.launch.py video_device:=/dev/video2
    ros2 launch amm_vision vision.launch.py confirm_frames:=10
    ros2 launch amm_vision vision.launch.py debug_image:=true   # khi can xem anh (rqt, m6_track --view)
    ros2 launch amm_vision vision.launch.py framerate:=30.0

Mac dinh tu 2026-11-28: framerate 15, debug_image false. Ly do: do tren Pi 5 khi chay
cung tay may, camera 20 khung/s va anh debug chiem khoang mot nhan CPU, gay Overrun cho
ros2_control va WATCHDOG STM32. Robot dung yen khi gap nen 15 khung/s la du (D17).

Tham so driver camera nam trong config/astra_rgb_usb_cam.yaml, khong nam o day.
Sua file YAML khong phai sua code. Voi `colcon build --symlink-install` thi
cung khong phai build lai.

LUU Y: file nay va file YAML chi vao duoc install/ neu setup.py co khai bao
chung trong data_files. Thieu dong do thi `ros2 launch` bao khong tim thay file.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    camera_params = os.path.join(
        get_package_share_directory("amm_vision"), "config", "astra_rgb_usb_cam.yaml")

    marker_length = LaunchConfiguration("marker_length_m")
    video_device = LaunchConfiguration("video_device")
    confirm_frames = LaunchConfiguration("confirm_frames")
    debug_image = LaunchConfiguration("debug_image")
    framerate = LaunchConfiguration("framerate")

    return LaunchDescription([
        DeclareLaunchArgument(
            "marker_length_m", default_value="0.025",
            description="Canh den cua marker tinh bang met, DO BANG THUOC sau khi in (SPEC O4)"),
        DeclareLaunchArgument(
            "video_device", default_value="/dev/video0",
            description="Node anh mau cua Astra Pro. /dev/video1 chi chua metadata (SPEC H6)"),
        DeclareLaunchArgument(
            "confirm_frames", default_value="5",
            description="So khung lien tiep de xac nhan mot marker ID (D13)"),
        DeclareLaunchArgument(
            "debug_image", default_value="false",
            description="Phat anh co ve khung marker len ~/debug_image/compressed de xem bang rqt_image_view"),
        DeclareLaunchArgument(
            "framerate", default_value="15.0",
            description="So khung/s xin camera (ghi de file YAML). 15 de giam tai CPU (D17)"),

        # Driver camera (D17). Doc camera va phat len /image_raw va /camera_info.
        # Node nay KHONG thuoc goi amm_vision, no la goi co san cua ROS 2.
        Node(
            package="usb_cam",
            executable="usb_cam_node_exe",
            name="camera",
            parameters=[camera_params, {
                "video_device": video_device,
                "framerate": ParameterValue(framerate, value_type=float),
            }],
            output="screen",
        ),

        Node(
            package="amm_vision",
            executable="aruco_detector_node",
            name="aruco_detector",
            parameters=[{
                "marker_length_m": marker_length,
                "dictionary": "DICT_4X4_50",     # SPEC O4, LOCKED
                "camera_frame": "camera_optical_frame",   # khung quang hoc, xem astra_rgb_usb_cam.yaml
                # Bo loc ID (D13). Bang tra O2 lay tu config/object_table.yaml
                # cai kem package, khong can khai duong dan.
                "confirm_frames": ParameterValue(confirm_frames, value_type=int),
                "publish_debug_image": ParameterValue(debug_image, value_type=bool),
            }],
            output="screen",
        ),
    ])
