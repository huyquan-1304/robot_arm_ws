#!/usr/bin/env python3
"""VE BAN DO (SLAM) bang slam_toolbox, dung cho ca mo phong va xe that.

  /scan + TF odom → base_footprint (EKF)  →  slam_toolbox  →  /map + TF map → odom

Can chay TRUOC (terminal 1):
  Mo phong : ros2 launch amm_base_description gazebo.launch.py world:=amm_room rviz:=false
  Xe that  : ros2 launch amm_base_description real_base.launch.py use_ekf:=true   (+ driver lidar)

Terminal 2:
  ros2 launch amm_base_description slam.launch.py                        # mo phong
  ros2 launch amm_base_description slam.launch.py use_sim_time:=false rviz:=false   # xe that (Pi)

Terminal 3: lai xe CHAM di het phong, di sat cac goc, quay lai diem xuat phat (de khep vong)
  ros2 run amm_base_description amm_teleop_key.py               # mo phong

Terminal 4: luu ban do khi da kin phong
  mkdir -p ~/maps
  ros2 run nav2_map_server map_saver_cli -f ~/maps/amm_room --ros-args -p use_sim_time:=true
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import tempfile

import yaml
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'amm_base_description'


def launch_setup(context, *args, **kwargs):
    share = Path(get_package_share_directory(PACKAGE_NAME))
    slam_share = Path(get_package_share_directory('slam_toolbox'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('slam_params_file').perform(context)
    loc = LaunchConfiguration('loc_tay').perform(context).lower() == 'true'
    actions = []
    if loc:
        # 22/12/2026: loc diem lidar trung than xe / canh tay (loc_scan_tay.py) truoc khi vao slam_toolbox
        d = yaml.safe_load(Path(params_file).read_text(encoding='utf-8'))
        d['slam_toolbox']['ros__parameters']['scan_topic'] = '/scan_loc'
        tmp = Path(tempfile.gettempdir()) / 'amm_slam_toolbox_scan_loc.yaml'
        tmp.write_text(yaml.safe_dump(d, sort_keys=False), encoding='utf-8')
        params_file = str(tmp)
        actions.append(Node(package=PACKAGE_NAME, executable='loc_scan_tay.py', name='loc_scan_tay',
                            parameters=[{'use_sim_time': use_sim_time}], output='screen'))

    # Launch goc cua slam_toolbox (Jazzy: LifecycleNode, tu configure + activate khi autostart)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_share / 'launch' / 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': params_file,
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(share / 'rviz' / 'amm_map.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )
    return actions + [slam, rviz]


def generate_launch_description():
    share = Path(get_package_share_directory(PACKAGE_NAME))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true: mo phong (dong ho Gazebo) | false: xe that'),
        DeclareLaunchArgument('slam_params_file', default_value=str(share / 'config' / 'slam_toolbox.yaml'),
                              description='File tham so slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mo RViz (ban do)'),
        DeclareLaunchArgument('loc_tay', default_value='true',
                              description='true: loc diem lidar trung than xe / tay (/scan → /scan_loc) cho SLAM'),
        OpaqueFunction(function=launch_setup),
    ])
