#!/usr/bin/env python3
"""CAMERA: Astra Pro (usb_cam) + nhan dien hop cua nhom (aruco_detector) + thi giac dock cua xe (dock_vision).

  ros2 launch amm_base_description camera.launch.py
  (navigation.launch.py goi file nay khi camera:=true, mac dinh bat)

Gom:
  1. amm_vision/vision.launch.py cua nhom, GIU NGUYEN: usb_cam (/image_raw, MJPG 1280x720, 15 fps)
     + aruco_detector (hop ID 0, 1, 2, cho canh tay). Chi chay MOT usb_cam tren ca he.
  2. dock_vision.py: marker tram (60 mm) + hop. Khong ton CPU khi chua bat (/dock_vision/enable).
     dock_cam.py va mission.py tu bat / tat.
  OPENCV_FOR_THREADS_NUM=1 cho ca hai node nhan dien: do tren Pi 5 (05/12/2026), OpenCV tu chia 4 luong
  lam aruco_detector tu 85 % len 137 % CPU ma khong nhanh hon.

Tham so:
  box_marker_m      0.0285  canh den marker hop (do bang thuoc, nhom dung 28.5 mm)
  station_marker_m  0.060   canh den marker tram
  station_pairs     A:10;B:12  (1 marker giua be) | A:10,11;B:12,13 (2 marker)
  debug_image       false   true: aruco_detector phat anh co ve khung (ton them khoang 1 nhan)
  video_device      /dev/video0
  arm_vision        false (mac dinh khi CHUA gan tay): chi chay usb_cam, KHONG chay aruco_detector cua nhom.
                    true: chay nguyen vision.launch.py (usb_cam + aruco_detector) cho canh tay.
                    Ly do (Pi 5, 05/12/2026): aruco_detector ton khoang 45 % mot nhan lien tuc. Khi chay cung
                    Nav2, Pi qua tai (tai trung binh 8 den 13): ros2_control Overrun, lidar treo phai reset
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    vision_share = get_package_share_directory('amm_vision')
    vision = os.path.join(vision_share, 'launch', 'vision.launch.py')
    cam_params = os.path.join(vision_share, 'config', 'astra_rgb_usb_cam.yaml')
    L = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('box_marker_m', default_value='0.0285'),
        DeclareLaunchArgument('station_marker_m', default_value='0.060'),
        DeclareLaunchArgument('station_pairs', default_value='A:10;B:12'),
        DeclareLaunchArgument('debug_image', default_value='false'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('arm_vision', default_value='false'),
        SetEnvironmentVariable('OPENCV_FOR_THREADS_NUM', '1'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(vision),
            launch_arguments={'marker_length_m': L('box_marker_m'), 'debug_image': L('debug_image'),
                              'video_device': L('video_device')}.items(),
            condition=IfCondition(L('arm_vision'))),
        # Chua gan tay: chi camera, cung tham so voi vision.launch.py cua nhom (ten node 'camera', 15 fps)
        Node(package='usb_cam', executable='usb_cam_node_exe', name='camera', output='screen',
             parameters=[cam_params, {'video_device': L('video_device'), 'framerate': 15.0}],
             condition=UnlessCondition(L('arm_vision'))),
        Node(package='amm_base_description', executable='dock_vision.py', name='dock_vision', output='screen',
             parameters=[{'station_marker_m': ParameterValue(L('station_marker_m'), value_type=float),
                          'box_marker_m': ParameterValue(L('box_marker_m'), value_type=float),
                          'station_pairs': ParameterValue(L('station_pairs'), value_type=str)}]),
    ])
