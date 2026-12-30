#!/usr/bin/env python3
"""KHOI DONG MOT LENH: xe + tay + cam bien (+ Nav2), tu home tay, tu bat dong co (14/12/2026).

  ros2 launch amm_base_description amm_full.launch.py 2>&1 | tee ~/log_t1.txt
  ros2 launch amm_base_description amm_full.launch.py home_xe:=true 2>&1 | tee ~/log_t1.txt   (chay mission)
  ros2 launch amm_base_description amm_full.launch.py home_xe:=true planner:=smac map:=~/maps/<ten>.yaml ...  (22/12)
  tinh:=auto (29/12): dung <ten>_tinh.yaml (tach_ban_do.py da xoa chan ban ghe) neu co. Mac dinh false
  ros2 launch amm_base_description amm_full.launch.py che_do:=quet ten:=amm_lab11 2>&1 | tee ~/log_t1.txt
                                                                       (quet ban do + tu hoc tram, 15/12/2026)

Truoc khi chay: tay khong vuong gi (se tu home), xe dung yen tren san. home_xe:=true: xe o HOME, song song tuong.

Trinh tu (scripts/khoi_dong.py, theo doi: ros2 topic echo /khoi_dong/trang_thai):
  1  Ket noi STM32 (tay + xe)          real_base with_arm, stm32_mux, 2 cau noi
  2  Controller (5 cai active)
  3  IMU do bias (xe phai dung yen)
  4  Lidar /scan >= 5 Hz lien tuc 5 s
  5  EKF /odometry/filtered
  6  Dung an toan (collision_monitor active)
  -- dat het 1..6 moi bat phan sau (tranh Nav2 tranh CPU luc IMU do bias) --
  home_xe:=true   navigation.launch.py (ban do, AMCL, lift_home, Nav2, camera)
                  7 Ban do + AMCL   8 Xe o HOME (lift_home dinh vi lai, khop >= 50 %)   9 Nav2 active
  home_xe:=false  (mac dinh, luc dang thu robot) chi camera.launch.py, khong ban do, khong Nav2
  .. Home tay (canh bao dem nguoc 5 s, khoang 30 s)
  .. Dong bo controller tay (thay 3 cap lenh set_controller_state)
  .. Bat dong co tay roi xe
che_do:=quet (xe dat o HOME, song song tuong: goc ban do SLAM = home):
  sau 1..6: slam_toolbox + camera + hoc_tram.py (tu hoc be A, B khi xe dung yen 1 s cach be 0.3-1.2 m)
  roi home tay, bat dong co nhu thuong. Lai teleop quet phong, khep vong o home, ghe lai tung be.
  Luu: ros2 service call /hoc_tram/luu_ban_do std_srvs/srv/Trigger
       → ~/maps/<ten>.yaml/.pgm, ~/maps/<ten>_stations.yaml, ~/maps/<ten>_keepout.yaml
Giai doan khong dat trong thoi han: dung, bao LOI, KHONG bat dong co. Sua xong:
  ros2 service call /khoi_dong/chay_lai std_srvs/srv/Trigger      (chay tiep tu buoc loi)

Tham so:
  map       ban do (chi dung khi home_xe:=true), mac dinh ~/maps/amm_lab10.yaml
  port      cong STM32, mac dinh /dev/stm32
  home_xe   false (mac dinh): khong Nav2 | true: Nav2 + kiem tra xe o home (chay mission)
  che_do    chay (mac dinh) | quet: SLAM + tu hoc tram (bo qua home_xe, map)
  ten       ten ban do moi khi che_do:=quet (bat buoc), vd amm_lab11
  home_tay  luon (mac dinh): luon home tay | neu_can: bo qua neu STM32 dang bao da home
  rviz      false
  lift_lidar  cu (mac dinh): lift_home quyet dinh vi tri sai nhu truoc | ghi: chi ghi CSV, lop lidar
              khong tat dong co | xuyen: cach D (cham tia xuyen tuong). 30/12/2026, xem lift_home.py
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'amm_base_description'
BAN_DO_DANG_CHAY = '~/maps/.ban_do_dang_chay'   # 17/12: mission.py doc de tu chon file tram


def launch_setup(context, *args, **kwargs):
    share = Path(get_package_share_directory(PACKAGE_NAME))
    get = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    home_xe = get('home_xe').lower() == 'true'
    che_do = get('che_do').lower()
    if che_do not in ('chay', 'quet'):
        raise RuntimeError(f'che_do:={che_do} khong hop le. Chon chay hoac quet')
    ten = get('ten')
    if che_do == 'quet':
        if not ten:
            raise RuntimeError('che_do:=quet can ten:=<ten ban do moi>, vd ten:=amm_lab11')
        home_xe = False         # quet: chua co ban do, khong AMCL / Nav2
    home_tay = get('home_tay').lower()
    if home_tay not in ('luon', 'neu_can'):
        raise RuntimeError(f'home_tay:={home_tay} khong hop le. Chon luon hoac neu_can')

    def include(name, args):
        # scoped: launch-prefix (taskset) cua tung file khong lan sang file khac
        return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / name)), launch_arguments=args.items())])

    base = include('real_base.launch.py', {
        'port': get('port'), 'use_ekf': 'true', 'lidar': 'true', 'safety': 'true', 'arm': 'true',
        'with_arm': 'true', 'dong_bo': 'false', 'rviz': 'false'})

    params = [{'home_xe': home_xe, 'home_tay': home_tay}]
    nen = Node(package=PACKAGE_NAME, executable='khoi_dong.py', name='khoi_dong_nen', arguments=['nen'],
               parameters=params, output='screen')
    chinh = Node(package=PACKAGE_NAME, executable='khoi_dong.py', name='khoi_dong', arguments=['chinh'],
                 parameters=params, output='screen')

    if home_xe:
        # 17/12/2026: ghi ban do dang chay de mission.py tu tim file tram (<ten>_stations.yaml), khong can --stations
        try:
            duong = os.path.abspath(os.path.expanduser(os.path.expandvars(get('map'))))
            with open(os.path.expanduser(BAN_DO_DANG_CHAY), 'w', encoding='utf-8') as fh:
                fh.write(duong + '\n')
        except OSError:
            pass
        sau = [include('navigation.launch.py', {
            'use_sim_time': 'false', 'map': get('map'), 'arm': 'true', 'camera': 'true', 'rviz': get('rviz'),
            'planner': get('planner'), 'tinh': get('tinh'), 'lift_lidar': get('lift_lidar')})]
    elif che_do == 'quet':
        sau = [include('slam.launch.py', {'use_sim_time': 'false', 'rviz': get('rviz')}),
               include('camera.launch.py', {}),
               Node(package=PACKAGE_NAME, executable='hoc_tram.py', name='hoc_tram', arguments=['--ten', ten],
                    output='screen', additional_env={'PYTHONUNBUFFERED': '1'})]
    else:
        sau = [include('camera.launch.py', {})]

    def sau_nen(event, _ctx):
        if event.returncode != 0:
            return [LogInfo(msg=f'[khoi_dong] giai doan nen thoat ma {event.returncode}, KHONG chay tiep')]
        return sau + [chinh]

    return [
        LogInfo(msg=f'[amm_full] che_do {che_do}{" ten " + ten if che_do == "quet" else ""}, home_xe {home_xe}, '
                    f'home_tay {home_tay}. '
                    'Theo doi: ros2 topic echo /khoi_dong/trang_thai'),
        base,
        nen,
        RegisterEventHandler(OnProcessExit(target_action=nen, on_exit=sau_nen)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='~/maps/amm_lab10.yaml', description='Ban do (home_xe:=true)'),
        DeclareLaunchArgument('port', default_value='/dev/stm32', description='Cong USB cua STM32'),
        DeclareLaunchArgument('home_xe', default_value='false',
                              description='false: dang thu robot, khong Nav2 | true: Nav2 + xe phai o home (mission)'),
        DeclareLaunchArgument('home_tay', default_value='luon',
                              description='luon: luon home tay | neu_can: bo qua neu da home'),
        DeclareLaunchArgument('che_do', default_value='chay',
                              description='chay: nhu cu | quet: SLAM + tu hoc tram (xe dat o home)'),
        DeclareLaunchArgument('ten', default_value='', description='Ten ban do moi (che_do:=quet), vd amm_lab11'),
        # 29/12/2026: chuyen tiep tinh cho navigation / localization. Mac dinh false GIU NGUYEN (23/12: ban do goc,
        # giu chan ban co dinh). tinh:=auto: dung <map>_tinh.yaml (tach_ban_do.py xoa chan ban ghe) neu co.
        # Truoc 29/12 amm_full khong truyen tinh nen luon la ban do goc
        DeclareLaunchArgument('tinh', default_value='false',
                              description='false: ban do goc | auto: <map>_tinh.yaml neu co (xoa chan ban ghe)'),
        # 30/12/2026: chuyen tiep cho lift_home (tham so lost_mode). Mac dinh cu GIU NGUYEN hanh vi truoc 30/12
        DeclareLaunchArgument('lift_lidar', default_value='cu',
                              description='cu | ghi (chi ghi, khong tat dong co) | xuyen (cach D)'),
        DeclareLaunchArgument('planner', default_value='navfn',
                              description='navfn | smac (22/12: SmacPlanner2D, can ros-jazzy-nav2-smac-planner)'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz (home_xe:=true hoac che_do:=quet)'),
        OpaqueFunction(function=launch_setup),
    ])
