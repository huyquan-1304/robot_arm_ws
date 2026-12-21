#!/usr/bin/env python3
"""Che do MANUAL bang tay cam, 1 lenh (21/12/2026): joy_linux (doc tay cam) + manual.py (lai xe, chay khop).

T1 (amm_full.launch.py) phai dang chay. Xem huong dan nut bam o dau scripts/manual.py.

  ros2 launch amm_base_description manual.launch.py                     Bluetooth ghep thang vao Pi (mac dinh)
  ros2 launch amm_base_description manual.launch.py ket_noi:=bo_thu     bo thu 2.4G cam vao Pi (qua hub)
  ros2 launch amm_base_description manual.launch.py ket_noi:=bo_thu joy:=false
                                                                        bo thu cam laptop: joy_linux chay tren VM

Tham so:
  ket_noi  bt | bo_thu        so do nut / truc tay cam (khac nhau giua Bluetooth va bo thu)
  dev      /dev/input/js0     thiet bi tay cam tren Pi
  joy      true | false       chay joy_linux tren Pi (false khi /joy den tu may khac)
  v_max    0.13               m/s, toc do tien lui toi da cua xe khi bop het RT

Bluetooth: Pi can module joydev + uhid (/etc/modules-load.d/tay-cam.conf) va AutoEnable=true trong
/etc/bluetooth/main.conf. Bat tay cam bang 1 lan bam HOME (tay cam da duoc trust se tu noi lai).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ket_noi = LaunchConfiguration('ket_noi')
    dev = LaunchConfiguration('dev')
    joy = LaunchConfiguration('joy')
    v_max = LaunchConfiguration('v_max')
    return LaunchDescription([
        DeclareLaunchArgument('ket_noi', default_value='bt', description='bt | bo_thu'),
        DeclareLaunchArgument('dev', default_value='/dev/input/js0', description='thiet bi tay cam tren Pi'),
        DeclareLaunchArgument('joy', default_value='true', description='chay joy_linux tren Pi'),
        DeclareLaunchArgument('v_max', default_value='0.13', description='m/s, toc do xe toi da'),
        LogInfo(msg=['MANUAL: ket_noi ', ket_noi, ', tay cam ', dev, ' (joy tren Pi: ', joy, ')']),
        Node(
            package='joy_linux', executable='joy_linux_node', name='joy_linux', output='screen',
            condition=IfCondition(joy),
            parameters=[{'dev': dev, 'autorepeat_rate': 20.0, 'deadzone': 0.05}],
        ),
        Node(
            package='amm_base_description', executable='manual.py', name='manual', output='screen',
            parameters=[{'ket_noi': ket_noi, 'v_max': v_max}],
        ),
    ])
