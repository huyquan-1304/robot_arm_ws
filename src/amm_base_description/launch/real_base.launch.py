#!/usr/bin/env python3
"""Chay XE THAT (4 banh, chua IMU) tren ROS 2 Jazzy. STM32 thay cho Gazebo, phan con lai giong mo phong.

  /cmd_vel → mecanum_drive_controller → /base/wheel_commands → base_bridge → STM32 → 4 motor
  4 encoder → STM32 → base_bridge → /base/wheel_states → mecanum_drive_controller → /odom + TF

IMU + EKF (tham so use_ekf, chi voi hw:=real):
  use_ekf:=false  (mac dinh) controller phat /odom va TF odom → base_footprint, giong luc chua co IMU.
  use_ekf:=true   them wit_imu_node (IMU USB) → imu_bias_calibrator → ekf_filter_node.
                  EKF phat /odometry/filtered va TF. Controller tat TF.
                  DE XE DUNG YEN ~5 s sau khi khoi dong: calibrator do bias con quay.
  imu_port:=/dev/ttyUSB0

GIU HUONG (tham so heading_hold, can use_ekf:=true):
  heading_hold:=true  them heading_hold_node: /cmd_vel_raw → (bu xoay bang IMU) → /cmd_vel.
                      Teleop / Nav2 phai phat len /cmd_vel_raw (teleop: -p topic:=/cmd_vel_raw).

LIDAR RPLIDAR A1M8 (tham so lidar, chi voi hw:=real):
  lidar:=true  them rplidar_node (goi rplidar_ros) phat /scan, frame lidar_link.
               Chay qua scripts/rplidar_guard.py: reset lidar qua serial truoc moi lan chay driver.
               Lidar loi giua chung: tu reset roi chay lai, khong can rut cam USB.
               Chi reset lidar: ros2 run amm_base_description rplidar_guard.py --reset-only
  lidar_port:=/dev/serial/by-id/...   NEN dung duong dan by-id: IMU va lidar deu la USB-serial,
               ten /dev/ttyUSB0, /dev/ttyUSB1 co the doi cho nhau moi lan cam lai.
  Ve ban do  : them slam.launch.py use_sim_time:=false rviz:=false
  Dinh vi    : them localization.launch.py use_sim_time:=false rviz:=false map:=...

DUNG AN TOAN BANG LIDAR (tham so safety, can lidar:=true):
  safety:=true  them nav2_collision_monitor (config/collision_monitor.yaml):
                /cmd_vel → collision_monitor → /cmd_vel_safe → mecanum_drive_controller
                Teleop, goto_test, heading_hold khong phai doi topic.
                Theo doi: ros2 topic echo /collision_monitor_state
  arm:=true     (mac dinh) vung an toan tinh ca canh tay nho ra truoc (mep 0.31 m).
                Chay xe KHONG gan tay: arm:=false. Quen dat thi van an toan (vung lon hon).

Che do (tham so hw):
  hw:=real      Xe that qua USB (port:=/dev/ttyACM0). Mac dinh TAT, phai goi ~/enable.
  hw:=loopback  Gia lap STM32 trong node base_bridge, khong can phan cung. Tu BAT.
                Dung de thu toan bo phan ROS tren may ao truoc khi ra xe.

Chay:
  ros2 launch amm_base_description real_base.launch.py                       # xe that
  ros2 launch amm_base_description real_base.launch.py hw:=loopback rviz:=true
  ros2 launch amm_base_description real_base.launch.py use_ekf:=true       # xe that + IMU + EKF
  ros2 launch amm_base_description real_base.launch.py use_ekf:=true heading_hold:=true
  ros2 launch amm_base_description real_base.launch.py use_ekf:=true lidar:=true \
      imu_port:=/dev/serial/by-id/<IMU> lidar_port:=/dev/serial/by-id/<LIDAR>

  # Terminal 2, xe that: bat xe
  ros2 service call /base_bridge/enable std_srvs/srv/SetBool "{data: true}"
  # Terminal 3: lai xe (dong ho that, toc do vua phai)
  ros2 run amm_base_description amm_teleop_key.py --ros-args -p use_sim:=false -p linear:=0.08 -p angular:=0.35
  # Terminal 4: xem odometry so voi diem xuat phat
  ros2 run amm_base_description odom_check.py

Thu tu khoi dong:
  1. robot_state_publisher, base_bridge, ros2_control_node
  2. Sau 3 s (cho STM32 gui so xung): joint_state_broadcaster
  3. Sau do: mecanum_drive_controller
  4. RViz (neu rviz:=true), fixed frame = odom
"""

from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'amm_base_description'


def launch_setup(context, *args, **kwargs):
    hw = LaunchConfiguration('hw').perform(context).lower()
    if hw not in ('real', 'loopback'):
        raise RuntimeError(f'hw:={hw} khong hop le. Chon real hoac loopback')
    port = LaunchConfiguration('port').perform(context)
    use_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    auto_enable = LaunchConfiguration('auto_enable').perform(context).lower()
    auto_enable = (hw == 'loopback') if auto_enable == 'auto' else auto_enable == 'true'
    use_ekf = LaunchConfiguration('use_ekf').perform(context).lower() == 'true'
    imu_port = LaunchConfiguration('imu_port').perform(context)
    if use_ekf and hw != 'real':
        raise RuntimeError('use_ekf:=true can IMU that, chi dung voi hw:=real')
    heading_hold = LaunchConfiguration('heading_hold').perform(context).lower() == 'true'
    use_lidar = LaunchConfiguration('lidar').perform(context).lower() == 'true'
    lidar_port = LaunchConfiguration('lidar_port').perform(context)
    if use_lidar and hw != 'real':
        raise RuntimeError('lidar:=true can lidar that, chi dung voi hw:=real')
    safety = LaunchConfiguration('safety').perform(context).lower() == 'true'
    # Cho phep safety:=true voi lidar:=false: lidar chay rieng o terminal khac (rplidar_composition,
    # flip_x_axis:=true) de khoi dong lai phan con lai ma khong tat lidar (A1M8 hay loi khi bi tat dot ngot).
    # Van an toan: khong co /scan thi collision_monitor chan moi lenh sau source_timeout 1 s.
    # safety: lenh /cmd_vel → collision_monitor → /cmd_vel_safe → controller
    cmd_vel_topic = '/cmd_vel_safe' if safety else '/cmd_vel'
    if heading_hold and not use_ekf:
        raise RuntimeError('heading_hold:=true can use_ekf:=true (lay huong tu EKF + IMU)')

    share = Path(get_package_share_directory(PACKAGE_NAME))
    config = share / 'config'

    robot_description = xacro.process_file(
        str(share / 'urdf' / 'amm_base.urdf.xacro'),
        mappings={'drive_mode': 'real', 'use_ekf': str(use_ekf).lower()},
    ).toxml()

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
            output='screen',
        ),
        Node(
            package=PACKAGE_NAME,
            executable='base_bridge_node.py',
            name='base_bridge',
            parameters=[str(config / 'base_bridge.yaml'), {
                'port': port,
                'loopback': hw == 'loopback',
                'auto_enable': auto_enable,
            }],
            output='screen',
        ),
        # Jazzy: controller_manager tu nhan URDF qua topic /robot_description
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                str(config / 'amm_base_controllers.yaml'),
                str(config / 'amm_base_controllers_real.yaml'),   # ghi de: gioi han toc do xe that
                *([str(config / 'amm_base_controllers_ekf.yaml')] if use_ekf else []),  # EKF phat TF
            ],
            # Cung ten topic voi mo phong: teleop, RViz, Nav2 khong phai sua
            remappings=[
                ('/mecanum_drive_controller/reference', cmd_vel_topic),
                ('/mecanum_drive_controller/odometry', '/odom'),
                ('/mecanum_drive_controller/tf_odometry', '/tf'),
            ],
            output='screen',
        ),
    ]

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '30'],
            output='screen',
        )

    jsb = spawner('joint_state_broadcaster')
    mecanum = spawner('mecanum_drive_controller')
    actions += [
        # Cho STM32 gui so xung truoc khi bat controller
        TimerAction(period=3.0, actions=[jsb]),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[mecanum])),
    ]

    if use_ekf:
        actions.append(Node(
            package=PACKAGE_NAME,
            executable='wit_imu_node.py',
            name='wit_imu',
            # gyro_scale: bai xoay 5 vong (25/11/2026) cho thay con quay khop goc that, khong can hieu chinh
            # IMU 50 Hz tu 05/12/2026 (wit_imu_config.py setup --rate 50 --save): giam tai Pi, EKF cung 50 Hz.
            # Canh bao khi duoi 40 Hz (nguong 50 bao gia lien tuc)
            parameters=[{'port': imu_port, 'baud': 115200, 'frame_id': 'imu_link', 'gyro_scale': 1.0,
                         'min_rate_warn': 40.0}],
            output='screen',
        ))
        calibrator = Node(
            package=PACKAGE_NAME,
            executable='imu_bias_calibrator.py',
            parameters=[{
                'input_topic': '/imu/data_raw',
                'output_topic': '/imu/corrected',
                'frame_id': 'imu_link',
                'use_sim': False,
                'calib_duration': 10.0,
            }],
            output='screen',
        )
        ekf = Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[str(config / 'ekf.yaml'), {'use_sim_time': False}],
            output='screen',
        )
        # Sau khi controller chay (/odom co), calibrator cho xe dung yen roi do bias
        after_mecanum = [calibrator, ekf]
        if heading_hold:
            after_mecanum.append(Node(
                package=PACKAGE_NAME,
                executable='heading_hold_node.py',
                name='heading_hold',
                parameters=[{'hold_heading': True, 'rate_loop': True}],
                output='screen',
            ))
        actions.append(RegisterEventHandler(OnProcessExit(target_action=mecanum, on_exit=after_mecanum)))

    if use_lidar:
        # Driver Slamtec rplidar_composition (node rplidar_node, frame lidar_link, flip_x_axis bat vi lidar
        # lap nguoc), chay QUA rplidar_guard.py (02/12/2026):
        #   A1M8 hay bao "Cannot start scan" / OPERATION_TIMEOUT khi lan truoc driver bi tat dot ngot,
        #   respawn khong go duoc, phai rut cam USB. rplidar_guard gui STOP + RESET qua serial truoc moi
        #   lan chay driver, doi motor quay du toc, driver chet thi reset roi chay lai,
        #   Ctrl+C thi chuyen SIGINT cho driver de no dung lidar dung cach.
        actions.append(Node(
            package=PACKAGE_NAME,
            executable='rplidar_guard.py',
            name='rplidar_guard',
            arguments=['--port', lidar_port],
            # Launch cho 10 s truoc khi gui SIGTERM: du de driver dung lidar va script thoat
            sigterm_timeout='10',
            output='screen',
        ))

    if safety:
        # Controller Mecanum bat xong moi bat collision_monitor
        actions.append(RegisterEventHandler(OnProcessExit(target_action=mecanum, on_exit=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / 'launch' / 'safety.launch.py')),
                launch_arguments={'use_sim_time': 'false',
                                  'arm': LaunchConfiguration('arm').perform(context)}.items(),
            )])))

    if use_rviz:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(share / 'rviz' / 'amm_base.rviz')],
            parameters=[{'use_sim_time': False}],
            output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hw', default_value='real',
                              description='real: xe that qua USB | loopback: gia lap STM32 trong node'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='Cong USB CDC cua STM32 (chi dung khi hw:=real)'),
        DeclareLaunchArgument('auto_enable', default_value='auto',
                              description='auto: loopback tu BAT, xe that phai goi ~/enable | true | false'),
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='true: them IMU (USB) + hieu chuan bias + EKF (chi hw:=real)'),
        DeclareLaunchArgument('imu_port', default_value='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0', description='Cong USB cua IMU'),
        DeclareLaunchArgument('heading_hold', default_value='false',
                              description='true: giu huong bang IMU (can use_ekf:=true). Teleop phat len /cmd_vel_raw'),
        DeclareLaunchArgument('lidar', default_value='false',
                              description='true: them driver RPLIDAR A1M8 phat /scan (chi hw:=real)'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
                              description='Cong USB cua lidar. Nen dung /dev/serial/by-id/...'),
        DeclareLaunchArgument('safety', default_value='false',
                              description='true: dung an toan bang lidar (can lidar:=true), controller nghe /cmd_vel_safe'),
        DeclareLaunchArgument('arm', default_value='true',
                              description='Vung an toan tinh ca canh tay (true) hay chi xe (false)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Mo RViz tren may nay (Pi khong man hinh thi de false)'),
        OpaqueFunction(function=launch_setup),
    ])
