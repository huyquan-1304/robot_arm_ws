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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'amm_base_description'


def generate_launch_description():
    share = Path(get_package_share_directory(PACKAGE_NAME))
    slam_share = Path(get_package_share_directory('slam_toolbox'))
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Launch goc cua slam_toolbox (Jazzy: LifecycleNode, tu configure + activate khi autostart)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_share / 'launch' / 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': LaunchConfiguration('slam_params_file'),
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

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true: mo phong (dong ho Gazebo) | false: xe that'),
        DeclareLaunchArgument('slam_params_file', default_value=str(share / 'config' / 'slam_toolbox.yaml'),
                              description='File tham so slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mo RViz (ban do)'),
        slam,
        rviz,
    ])
