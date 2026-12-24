#!/usr/bin/env python3
"""CAMERA: Astra Pro (usb_cam) + nhan dien hop cua nhom (aruco_detector) + thi giac dock cua xe (dock_vision).

  ros2 launch amm_base_description camera.launch.py
  (navigation.launch.py goi file nay khi camera:=true, mac dinh bat)

Gom:
  1. on_demand:=true (MAC DINH tu 11/12/2026): cam_manager.py bat / tat usb_cam va aruco_detector THEO PHA.
     dock_cam.py, mission.py tu goi: Nav2 giua tram → off, dock → camera, tay gap → arm, xong → off.
     Ly do (Pi 5, 11/12/2026): usb_cam khoang 23 %, aruco_detector khoang 76 % mot nhan, chay suot ca luc xe
     di Nav2. Tat khi khong dung thi Pi chi phai ganh MOT khoi nang mot luc.
     Lenh tay: ros2 service call /cam_manager/arm std_srvs/srv/Trigger   (off | camera | arm)
     on_demand:=false: nhu truoc, usb_cam (va aruco_detector neu arm_vision) chay suot.
  2. dock_vision.py: marker tram (60 mm) + hop. Khong ton CPU khi chua bat (/dock_vision/enable).
     dock_cam.py va mission.py tu bat / tat.
  OPENCV_FOR_THREADS_NUM=1 cho ca hai node nhan dien: do tren Pi 5 (05/12/2026), OpenCV tu chia 4 luong
  lam aruco_detector tu 85 % len 137 % CPU ma khong nhanh hon.

Tham so:
  box_marker_m      0.0285  canh den marker hop (do bang thuoc, nhom dung 28.5 mm)
  station_marker_m  0.060   canh den marker tram
  station_pairs     A:10;B:12;C:14  (1 marker giua be, 24/12 them C) | A:10,11;B:12,13 (2 marker)
  debug_image       false   true: aruco_detector phat anh co ve khung (ton them khoang 1 nhan)
  video_device      /dev/video0
  on_demand         true    xem tren
  arm_vision        false   on_demand:=true: true thi cam_manager bat san che do arm (camera + aruco) luc khoi
                            dong, de thu m6_track watch / run bang tay. dock_cam, mission xong viec thi tra lai
                            che do nay. false: khoi dong o che do off (mission tu bat).
                            on_demand:=false: true thi chay them aruco_detector suot (nhu truoc 11/12)
  cpus              auto    tien trinh camera chay tren nhan nao. auto: Pi 4 nhan → 0-2 (nhan 3 cho ros2_control,
                            mux, cau noi STM32 cua real_base). Rong: khong gioi han
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def auto_cpus(v):
    """'auto' → tat ca nhan tru nhan cuoi (may tu 4 nhan), con lai giu nguyen."""
    v = v.strip()
    if v.lower() != 'auto':
        return v
    n = os.cpu_count() or 1
    return f'0-{n - 2}' if n >= 4 else ''


def launch_setup(context, *args, **kwargs):
    get = lambda n: LaunchConfiguration(n).perform(context)
    flag = lambda n: get(n).lower() == 'true'
    vision_share = get_package_share_directory('amm_vision')
    cpus = auto_cpus(get('cpus'))
    prefix = f'taskset -c {cpus}' if cpus else None
    actions = []
    if flag('on_demand'):
        actions.append(Node(
            package='amm_base_description', executable='cam_manager.py', name='cam_manager', output='screen',
            prefix=prefix,
            parameters=[{'start_mode': 'arm' if flag('arm_vision') else 'off',
                         'video_device': get('video_device'), 'framerate': 15.0,
                         'marker_length_m': float(get('box_marker_m')),
                         'debug_image': flag('debug_image'), 'cpus': cpus}]))
    elif flag('arm_vision'):
        # vision.launch.py cua nhom, GIU NGUYEN: usb_cam (/image_raw, MJPG 1280x720, 15 fps) + aruco_detector
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(vision_share, 'launch', 'vision.launch.py')),
            launch_arguments={'marker_length_m': get('box_marker_m'), 'debug_image': get('debug_image'),
                              'video_device': get('video_device')}.items()))
    else:
        # Chi camera, cung tham so voi vision.launch.py cua nhom (ten node 'camera', 15 fps)
        actions.append(Node(
            package='usb_cam', executable='usb_cam_node_exe', name='camera', output='screen', prefix=prefix,
            parameters=[os.path.join(vision_share, 'config', 'astra_rgb_usb_cam.yaml'),
                        {'video_device': get('video_device'), 'framerate': 15.0}]))
    actions.append(Node(
        package='amm_base_description', executable='dock_vision.py', name='dock_vision', output='screen',
        prefix=prefix,
        parameters=[{'station_marker_m': float(get('station_marker_m')),
                     'box_marker_m': float(get('box_marker_m')),
                     'station_pairs': get('station_pairs')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('box_marker_m', default_value='0.0285'),
        DeclareLaunchArgument('station_marker_m', default_value='0.060'),
        DeclareLaunchArgument('station_pairs', default_value='A:10;B:12;C:14'),   # 24/12: them tram C (ID 14)
        DeclareLaunchArgument('debug_image', default_value='false'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('on_demand', default_value='true'),
        DeclareLaunchArgument('arm_vision', default_value='false'),
        DeclareLaunchArgument('cpus', default_value='auto'),
        SetEnvironmentVariable('OPENCV_FOR_THREADS_NUM', '1'),
        OpaqueFunction(function=launch_setup),
    ])
