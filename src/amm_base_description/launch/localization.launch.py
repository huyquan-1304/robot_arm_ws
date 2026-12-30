#!/usr/bin/env python3
"""DINH VI tren ban do co san: map_server + AMCL (Nav2), dung cho ca mo phong va xe that.

  ~/maps/<ten>.yaml → map_server → /map
  /map + /scan + TF odom → base_footprint (EKF) → AMCL → TF map → odom + /amcl_pose

Can chay TRUOC (terminal 1):
  Mo phong : ros2 launch amm_base_description gazebo.launch.py world:=amm_room rviz:=false
  Xe that  : ros2 launch amm_base_description real_base.launch.py use_ekf:=true   (+ driver lidar)

Terminal 2:
  ros2 launch amm_base_description localization.launch.py map:=$HOME/maps/amm_room.yaml
  # Xe khong dat o goc ban do: them x:= y:= yaw:= (m, m, do), hoac dung nut "2D Pose Estimate" trong RViz
  # Xe that (Pi): them use_sim_time:=false rviz:=false
  # lift_home BAT MAC DINH (03/12/2026): phat hien xe bi nhac (IMU) hoac vi tri AMCL sai (lidar),
  # tat dong co, tu dinh vi lai khi dat ve home. Tat: lift:=false
  #   Theo doi (terminal rieng): ros2 run amm_base_description lift_monitor.py
  #   Dinh vi lai ve home bang tay: ros2 service call /lift_home/relocalize std_srvs/srv/Trigger
  # lift_lidar:=cu (mac dinh) | ghi | xuyen (30/12/2026): cach kiem vi tri sai bang lidar, xem lift_home.py

Kiem tra:
  ros2 topic echo /amcl_pose --once
  ros2 run tf2_ros tf2_echo map base_footprint
"""

import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'amm_base_description'


def launch_setup(context, *args, **kwargs):
    share = Path(get_package_share_directory(PACKAGE_NAME))
    params = str(share / 'config' / 'amcl.yaml')
    get = lambda n: LaunchConfiguration(n).perform(context)

    map_yaml = os.path.expanduser(get('map'))
    if not Path(map_yaml).is_file():
        raise FileNotFoundError(f'Khong thay ban do {map_yaml}. Ve va luu ban do bang slam.launch.py truoc')
    # 21/12/2026: ban do chi con tuong (tach_ban_do.py xoa chan ban ghe) cho ca AMCL va static_layer.
    # 23/12/2026: mac dinh tinh auto → false. Lab co nhieu chan ban CO DINH: tach_ban_do.py xoa ca chung,
    # planner lap duong xuyen qua khu ban roi toi gan moi thay chan ban va lap lai. Ban do goc giu chan ban
    # nen lap duong 1 lan. tinh:=auto (dung <map>_tinh.yaml neu co) khi phong co nhieu ghe di dong
    tv = get('tinh').strip().lower()
    goc = os.path.splitext(map_yaml)[0]
    goc = goc[:-5] if goc.endswith('_tinh') else goc
    if tv == 'false':
        map_yaml = goc + '.yaml' if Path(goc + '.yaml').is_file() else map_yaml
    elif Path(goc + '_tinh.yaml').is_file():
        map_yaml = goc + '_tinh.yaml'
    use_sim_time = get('use_sim_time').lower() == 'true'
    # AMCL khai bao kieu double: phai doi chuoi launch sang so, khong truyen chuoi
    x0, y0, yaw0 = float(get('x')), float(get('y')), math.radians(float(get('yaw')))

    actions = []
    if get('loc_tay').lower() == 'true':
        actions.append(Node(package=PACKAGE_NAME, executable='loc_scan_tay.py', name='loc_scan_tay',
                            parameters=[{'use_sim_time': use_sim_time}], output='screen'))
    actions += [
        LogInfo(msg=f'Ban do: {map_yaml}' + (' (tinh: da xoa chan ban ghe)' if map_yaml.endswith('_tinh.yaml')
                                              else '')),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[params, {'yaml_filename': map_yaml, 'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[params, {
                'use_sim_time': use_sim_time,
                # 22/12/2026: loc_tay:=true → AMCL doc /scan_loc (loc_scan_tay.py bo diem trung than xe / tay)
                'scan_topic': 'scan_loc' if get('loc_tay').lower() == 'true' else 'scan',
                'initial_pose.x': x0,
                'initial_pose.y': y0,
                'initial_pose.yaw': yaw0,
            }],
            output='screen',
        ),
        # Tu chuyen map_server va amcl sang trang thai active
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[params, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ]
    if get('lift').lower() == 'true':
        # Phat hien bi nhac (IMU) → tat dong co → dat xuong o home → tu dinh vi lai (scripts/lift_home.py)
        actions.append(Node(
            package=PACKAGE_NAME,
            executable='lift_home.py',
            name='lift_home',
            parameters=[{'use_sim_time': use_sim_time,
                         'odom_topic': get('lift_odom'),
                         'lost_mode': get('lift_lidar')}],
            output='screen',
        ))
    if get('rviz').lower() == 'true':
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(share / 'rviz' / 'amm_map.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='~/maps/amm_room.yaml', description='File .yaml cua ban do'),
        DeclareLaunchArgument('loc_tay', default_value='true',
                              description='true: AMCL doc /scan_loc (loc diem lidar trung than xe / tay)'),
        DeclareLaunchArgument('tinh', default_value='false',   # 23/12: auto → false (chan ban co dinh)
                              description='false: ban do goc | auto: dung <map>_tinh.yaml (tach_ban_do.py) neu co'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true: mo phong (dong ho Gazebo) | false: xe that'),
        DeclareLaunchArgument('x', default_value='0.0', description='Vi tri ban dau x (m) tren ban do'),
        DeclareLaunchArgument('y', default_value='0.0', description='Vi tri ban dau y (m) tren ban do'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Huong ban dau (do) tren ban do'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mo RViz (ban do + dam hat)'),
        DeclareLaunchArgument('lift', default_value='true',
                              description='true: phat hien xe bi nhac / vi tri sai, tu dinh vi lai khi dat ve home'),
        DeclareLaunchArgument('lift_lidar', default_value='cu',   # 30/12/2026, moi them, mac dinh nhu cu
                              description='cu | ghi (chi ghi, khong tat dong co) | xuyen (cach D)'),
        DeclareLaunchArgument('lift_odom', default_value='/odometry/filtered',
                              description='Topic odometry de biet xe dang chay (khong EKF: /odom)'),
        OpaqueFunction(function=launch_setup),
    ])
