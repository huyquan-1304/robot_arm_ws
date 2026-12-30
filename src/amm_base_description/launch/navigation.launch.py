#!/usr/bin/env python3
"""DIEU HUONG Nav2: ban do + AMCL (localization.launch.py) + lap duong di + bam duong + phuc hoi.

  /goal_pose (nut "2D Goal Pose" trong RViz) hoac scripts/nav_goal.py
    → bt_navigator → planner_server (A*) → controller_server (MPPI Omni) → /cmd_vel
    → collision_monitor → /cmd_vel_safe → mecanum_drive_controller

MO PHONG
  Terminal 1 (Gazebo, CO dung an toan):
    ros2 launch amm_base_description gazebo.launch.py world:=amm_room safety:=true rviz:=false
  Terminal 2 (ban do + AMCL + Nav2 + RViz):
    ros2 launch amm_base_description navigation.launch.py
    # ban do khac: map:=$HOME/maps/<ten>.yaml   | xe co canh tay: arm:=true
  Terminal 3: dat dich bang nut "2D Goal Pose" trong RViz, hoac
    ros2 run amm_base_description nav_goal.py 1.0 0.5 90 --ros-args -p use_sim_time:=true

Tham so:
  map           ban do .yaml (mac dinh ~/maps/amm_room.yaml)
  planner       navfn (mac dinh): NavFn A*, inflation global 0.45 / 4.0 | smac (21/12/2026): SmacPlanner2D,
                inflation global 0.45 / 8.0, di qua khe vua xe thay vi vong xa. Xem amm_smac2d trong nav2.yaml
  tinh          false (mac dinh tu 23/12/2026, truoc la auto): ban do goc, giu chan ban co dinh nen planner lap
                duong 1 lan. auto: dung <map>_tinh.yaml (tach_ban_do.py da xoa chan ban ghe) cho AMCL va global
                costmap neu co. Keepout van tim <map>_keepout.yaml theo ten goc
  use_sim_time  true: mo phong | false: xe that
  arm           false: footprint chi xe | true: them canh tay nho ra truoc (safety_zones.yaml)
  controller    rpp (mac dinh): Regulated Pure Pursuit, van toc co dinh, xoay tai cho khi lech > 45°
                mppi: MPPI Omni (dung kem straight)
  straight      (chi controller:=mppi) true: doan dai xoay roi chay thang, 0.5 m cuoi MPPI Omni
                false: chi MPPI Omni (di cheo tu do) | xem amm_follow_long trong nav2.yaml
  localization  true: chay luon map_server + AMCL + lift_home | false: da chay rieng
  x y yaw       vi tri ban dau tren ban do (m, m, do), mac dinh 0 0 0 (home)
  lift          true: lift_home (phat hien xe bi nhac, dinh vi lai o home)
  lift_lidar    cu (mac dinh) | ghi | xuyen: cach lift_home kiem vi tri sai bang lidar (30/12/2026)
  camera        true (mac dinh): chay camera.launch.py (cam_manager hoac usb_cam, aruco_detector, dock_vision)
                cho tram camera cua mission.py. false: khong camera (mo phong, hoac camera da chay rieng)
  on_demand     true (mac dinh, 11/12/2026): camera va aruco_detector chi bat theo pha (cam_manager.py),
                mission / dock_cam tu goi. Xe di Nav2 thi camera tat. Xem camera.launch.py
  arm_vision    false (mac dinh): on_demand:=true thi camera khoi dong o che do off. true: bat san camera +
                aruco_detector (thu m6_track bang tay)
  cpus          auto (mac dinh, 11/12/2026): xe that, Pi 4 nhan → moi node cua launch nay (Nav2, AMCL, camera)
                chay tren nhan 0-2, nhan 3 de rieng cho ros2_control, stm32_mux, cau noi (real_base rt_cpu).
                Rong: khong gioi han. Mo phong (use_sim_time:=true): khong gioi han
  keepout       auto (mac dinh): neu co <map>_keepout.yaml (vung_cam.py sinh tu vung_be trong file tram) thi
                nap lam vung cam cho ca 2 costmap (keepout filter). Duong dan .yaml: dung file do. false: tat
                Ly do: be thap hon mat phang quet lidar, map va costmap khong co be, Nav2 co the lap duong cat qua be
  rviz          true: mo RViz voi cau hinh amm_nav.rviz

Thu tu khoi dong (moi nhom do lifecycle manager rieng bat):
  1. lifecycle_manager_localization: map_server → amcl
  2. lifecycle_manager_navigation : controller_server → planner_server → behavior_server
                                     → bt_navigator → waypoint_follower
  Costmap toan cuc cho /map va TF map → odom (AMCL) roi moi active, nen 2 nhom bat cung luc duoc.

Footprint 2 costmap sinh tu config/safety_zones.yaml, cung nguon voi vung dung an toan.
In footprint da sinh (khong can ROS):
  python3 ~/ros2_ws/src/amm_base_description/launch/navigation.launch.py --arm
"""

import copy
import re
import sys
import tempfile
from pathlib import Path

import yaml

PACKAGE_NAME = 'amm_base_description'
NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower']


def make_footprint(zones, arm):
    """Da giac footprint (base_footprint, x truoc, y trai), cac dinh lan luot quanh mep xe."""
    fp = zones['footprint']
    f, r, hw = fp['front'], fp['rear'], fp['half_width']
    pts = [[f, hw]]
    if arm:
        # Canh tay chi nho ra phia truoc o giua xe: them 1 phan chu nhat
        af, ahw = zones['arm']['front'], zones['arm']['half_width']
        pts += [[f, ahw], [af, ahw], [af, -ahw], [f, -ahw]]
    pts += [[f, -hw], [r, -hw], [r, hw]]
    return pts


def footprint_str(pts):
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in pts) + ']'


def deep_update(dst, src):
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            deep_update(dst[k], v)
        else:
            dst[k] = v


def build_params(share, use_sim_time, arm, straight=True, controller='rpp', keepout=False, planner='navfn'):
    """Doc nav2.yaml, ghi de footprint, use_sim_time, duong dan BT, controller, planner → file tam."""
    params = yaml.safe_load((share / 'config' / 'nav2.yaml').read_text(encoding='utf-8'))
    long_cfg = params.pop('amm_follow_long')
    rpp_cfg = params.pop('amm_rpp')
    smac_cfg = params.pop('amm_smac2d')
    pad_arm = smac_cfg.pop('global_footprint_padding_arm', None)
    if planner == 'smac' and arm and pad_arm is not None:
        # 22/12/2026: cam planner chon khe < ~0.55 m khi co tay (xem amm_smac2d trong nav2.yaml)
        params['global_costmap']['global_costmap']['ros__parameters']['footprint_padding'] = pad_arm
    if planner == 'smac':
        # 21/12/2026: Smac2D + inflation global doc hon (xem amm_smac2d trong nav2.yaml)
        params['planner_server']['ros__parameters']['GridBased'] = smac_cfg['planner']
        params['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'].update(
            smac_cfg['inflation_global'])
    cs = params['controller_server']['ros__parameters']
    if controller == 'rpp':
        cs['FollowPath'] = rpp_cfg      # thay toan bo MPPI
        straight = False                # RPP tu xoay roi chay thang, khong can FollowPathLong
    if straight:
        # FollowPathLong = ban sao MPPI cua FollowPath, ghi de han che di ngang, boc RotationShim
        long = copy.deepcopy(cs['FollowPath'])
        deep_update(long, long_cfg['mppi'])
        long.update(long_cfg['shim'])
        cs['FollowPathLong'] = long
        cs['controller_plugins'] = ['FollowPath', 'FollowPathLong']
    zones = yaml.safe_load((share / 'config' / 'safety_zones.yaml').read_text(encoding='utf-8'))
    fp = footprint_str(make_footprint(zones, arm))

    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['footprint'] = fp
        if keepout:
            # Vung cam (be thap). Bo loc ap len costmap SAU cac lop (ke ca inflation_layer), nen o be chi la
            # LETHAL, khong co vung thoi phong. NavFn chi xet o tam xe → duong di sat mep vung cam, than xe
            # lan vao o LETHAL, bo dieu khien chan, xe dung nhich xoay (xe that 05/12/2026, chang A → B).
            # Cach cua Nav2 (trang Keepout Filter): them mot InflationLayer vao 'filters' sau keepout_filter,
            # cung tham so voi inflation_layer cua costmap
            cm = params[name][name]['ros__parameters']
            cm['filters'] = ['keepout_filter', 'keepout_inflation']
            cm['keepout_filter'] = {'plugin': 'nav2_costmap_2d::KeepoutFilter', 'enabled': True,
                                    'filter_info_topic': '/costmap_filter_info'}
            # 21/12/2026: co dinh 0.45 / 4.0, khong chep inflation_layer nua (planner:=smac lam inflation global
            # doc hon, vung quanh be van giu nhu cu)
            cm['keepout_inflation'] = {'plugin': 'nav2_costmap_2d::InflationLayer',
                                       'inflation_radius': 0.45, 'cost_scaling_factor': 4.0}
    bt_dir = share / 'config' / 'bt'
    bt = params['bt_navigator']['ros__parameters']
    bt['default_nav_to_pose_bt_xml'] = str(bt_dir / ('navigate_to_pose_amm_straight.xml' if straight
                                                     else 'navigate_to_pose_amm.xml'))
    bt['default_nav_through_poses_bt_xml'] = str(bt_dir / 'navigate_through_poses_amm.xml')
    if arm:
        # 22/12/2026: co tay thi BO Spin khoi chuoi phuc hoi (con xoa costmap ↔ Wait). Mo phong amm_ghe khe 0.5 m:
        # Spin 90° trong cho hep bi collision_monitor chan, 'Exceeded time allowance' sau ~23 s, 3 lan lien tiep,
        # khong giup gi. Vong xoay xe co tay ban kinh ~0.35 m, cho hep nao xoay duoc thi RPP da tu xoay.
        # Thoat cho hep: mission dung thoat_ket (di ngang / cheo). Ghi ban da bo Spin ra file tam, BT goc giu nguyen.
        for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
            src = Path(bt[key])
            xml = src.read_text(encoding='utf-8')
            moi = re.sub(r'\n[ \t]*<Spin [^>]*/>', '', xml)
            if moi != xml:
                dst = Path(tempfile.gettempdir()) / f'{src.stem}_arm_khong_spin.xml'
                dst.write_text(moi, encoding='utf-8')
                bt[key] = str(dst)

    def set_sim(d):
        if isinstance(d, dict):
            if 'ros__parameters' in d:
                d['ros__parameters']['use_sim_time'] = use_sim_time
            for v in d.values():
                set_sim(v)
    set_sim(params)

    out = Path(tempfile.gettempdir()) / (f'amm_nav2_{"arm" if arm else "base"}_{controller}_{planner}'
                                         f'{"_straight" if straight else ""}{"_keepout" if keepout else ""}.yaml')
    out.write_text(yaml.safe_dump(params, sort_keys=False, allow_unicode=True), encoding='utf-8')
    return str(out), fp


def launch_setup(context, *args, **kwargs):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription, LogInfo
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    share = Path(get_package_share_directory(PACKAGE_NAME))
    get = lambda n: LaunchConfiguration(n).perform(context)
    flag = lambda n: get(n).lower() == 'true'

    for f in ('nav2.yaml', 'safety_zones.yaml', 'bt/navigate_to_pose_amm.xml', 'bt/navigate_to_pose_amm_straight.xml',
              'bt/navigate_through_poses_amm.xml'):
        if not (share / 'config' / f).is_file():
            raise FileNotFoundError(f'Khong thay config/{f}. colcon build lai (install DIRECTORY config)')

    use_sim_time = flag('use_sim_time')
    ctrl = get('controller').lower()
    if ctrl not in ('rpp', 'mppi'):
        raise ValueError(f'controller phai la rpp hoac mppi, nhan {ctrl}')
    # Vung cam: auto = <map>_keepout.yaml neu co
    import os
    kv = get('keepout').strip()
    keepout_yaml = ''
    if kv.lower() == 'auto':
        goc = os.path.splitext(os.path.expanduser(get('map')))[0]
        goc = goc[:-5] if goc.endswith('_tinh') else goc       # 21/12: ban do tinh dung chung keepout
        cand = goc + '_keepout.yaml'
        keepout_yaml = cand if os.path.isfile(cand) else ''
    elif kv.lower() not in ('false', '0', 'no', ''):
        keepout_yaml = os.path.expanduser(kv)
        if not os.path.isfile(keepout_yaml):
            raise FileNotFoundError(f'keepout: khong thay {keepout_yaml}')
    pl = get('planner').strip().lower()
    if pl not in ('navfn', 'smac'):
        raise ValueError(f"planner:={pl} khong hop le (navfn | smac)")
    params_file, fp = build_params(share, use_sim_time, flag('arm'), flag('straight'), ctrl, bool(keepout_yaml),
                                   pl)

    # 11/12/2026: moi node trong launch nay (ca file include) chay tren nhan 0-2 qua launch-prefix mac dinh.
    # Nhan 3 de cho ros2_control, stm32_mux, 2 cau noi (real_base.launch.py rt_cpu): Nav2 hay camera day
    # 3 nhan kia cung khong lam vong dieu khien tay / xe tre (Overrun, WATCHDOG STM32)
    from launch.actions import SetLaunchConfiguration
    cpus = get('cpus').strip()
    if cpus.lower() == 'auto':
        n = os.cpu_count() or 1
        cpus = f'0-{n - 2}' if n >= 4 and not use_sim_time else ''
    pre = [SetLaunchConfiguration('launch-prefix', f'taskset -c {cpus}'),
           LogInfo(msg=f'Cac node chay tren CPU {cpus} (nhan con lai cho real_base)')] if cpus else []

    actions = pre + [LogInfo(msg=f'Nav2 footprint ({"co canh tay" if flag("arm") else "chi xe"}): {fp}'),
               LogInfo(msg='Controller: ' + (
                   'Regulated Pure Pursuit (xoay tai cho + chay thang 0.10 m/s)' if ctrl == 'rpp' else
                   'MPPI: doan dai FollowPathLong (xoay + chay thang), 0.5 m cuoi MPPI Omni'
                   if flag('straight') else 'MPPI Omni'))]

    if flag('localization'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'localization.launch.py')),
            launch_arguments={
                'map': get('map'), 'use_sim_time': get('use_sim_time'),
                'x': get('x'), 'y': get('y'), 'yaw': get('yaw'),
                'lift': get('lift'), 'rviz': 'false', 'tinh': get('tinh'),
                'lift_lidar': get('lift_lidar'),
            }.items(),
        ))

    # Khong remap cmd_vel: controller_server va behavior_server phat /cmd_vel (TwistStamped).
    # safety:=true (Gazebo/real_base): collision_monitor nghe /cmd_vel → /cmd_vel_safe → controller.
    # safety:=false: controller nghe thang /cmd_vel (KHONG co dung an toan).
    pkg = {'controller_server': 'nav2_controller', 'planner_server': 'nav2_planner',
           'behavior_server': 'nav2_behaviors', 'bt_navigator': 'nav2_bt_navigator',
           'waypoint_follower': 'nav2_waypoint_follower'}
    for name in NAV_NODES:
        actions.append(Node(package=pkg[name], executable=name, name=name,
                            parameters=[params_file], output='screen'))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_navigation', parameters=[params_file], output='screen'))

    if keepout_yaml:
        actions.append(LogInfo(msg=f'Vung cam (be thap): {keepout_yaml}'))
        actions.append(Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
                            output='screen',
                            parameters=[{'yaml_filename': keepout_yaml, 'topic_name': '/keepout_filter_mask',
                                         'frame_id': 'map', 'use_sim_time': use_sim_time}]))
        actions.append(Node(package='nav2_map_server', executable='costmap_filter_info_server',
                            name='keepout_info_server', output='screen',
                            parameters=[{'type': 0, 'filter_info_topic': '/costmap_filter_info',
                                         'mask_topic': '/keepout_filter_mask', 'base': 0.0, 'multiplier': 1.0,
                                         'use_sim_time': use_sim_time}]))
        actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                            name='lifecycle_manager_keepout', output='screen',
                            parameters=[{'node_names': ['keepout_mask_server', 'keepout_info_server'],
                                         'autostart': True, 'use_sim_time': use_sim_time}]))
    else:
        actions.append(LogInfo(msg='Khong co vung cam (keepout). Nav2 KHONG biet vi tri be thap'))

    if flag('camera'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'camera.launch.py')),
            launch_arguments={'arm_vision': get('arm_vision'), 'on_demand': get('on_demand'),
                              'cpus': cpus}.items()))

    if flag('rviz'):
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(share / 'rviz' / 'amm_nav.rviz')],
                            parameters=[{'use_sim_time': use_sim_time}], output='screen'))
    return actions


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='~/maps/amm_room.yaml', description='File .yaml cua ban do'),
        DeclareLaunchArgument('tinh', default_value='false',   # 23/12: auto → false (chan ban co dinh)
                              description='false: ban do goc | auto: dung <map>_tinh.yaml (tach_ban_do.py) neu co'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true: mo phong (dong ho Gazebo) | false: xe that'),
        DeclareLaunchArgument('arm', default_value='false',
                              description='true: footprint co canh tay nho ra truoc'),
        DeclareLaunchArgument('planner', default_value='navfn',
                              description='navfn (mac dinh, nhu cu) | smac: SmacPlanner2D + inflation global doc '
                                          'hon (amm_smac2d trong nav2.yaml). Can ros-jazzy-nav2-smac-planner'),
        DeclareLaunchArgument('controller', default_value='rpp',
                              description='rpp: Regulated Pure Pursuit | mppi: MPPI Omni (xem straight)'),
        DeclareLaunchArgument('straight', default_value='true',
                              description='true: doan dai xoay roi chay thang, 0.5 m cuoi di ngang duoc | false: chi MPPI'),
        DeclareLaunchArgument('localization', default_value='true',
                              description='true: chay map_server + AMCL (+ lift_home) cung Nav2'),
        DeclareLaunchArgument('x', default_value='0.0', description='Vi tri ban dau x (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Vi tri ban dau y (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Huong ban dau (do)'),
        DeclareLaunchArgument('lift', default_value='true', description='true: chay lift_home'),
        DeclareLaunchArgument('lift_lidar', default_value='cu',   # 30/12/2026, moi them, mac dinh nhu cu
                              description='cu | ghi (chi ghi, khong tat dong co) | xuyen (cach D)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mo RViz (amm_nav.rviz)'),
        DeclareLaunchArgument('keepout', default_value='auto',
                              description='auto: nap <map>_keepout.yaml neu co | false | duong dan .yaml'),
        DeclareLaunchArgument('arm_vision', default_value='false',
                              description='true: chay ca aruco_detector cua nhom (khi da gan tay)'),
        DeclareLaunchArgument('on_demand', default_value='true',
                              description='true: camera, aruco_detector chi bat theo pha (cam_manager.py)'),
        DeclareLaunchArgument('cpus', default_value='auto',
                              description='auto: xe that Pi 4 nhan → node chay tren nhan 0-2 | rong: khong gioi han'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='true: chay camera.launch.py (camera + dock_vision). Mo phong: false'),
        OpaqueFunction(function=launch_setup),
    ])


if __name__ == '__main__':
    # In footprint da sinh: python3 navigation.launch.py [--arm]
    here = Path(__file__).resolve().parent.parent
    z = yaml.safe_load((here / 'config' / 'safety_zones.yaml').read_text(encoding='utf-8'))
    arm = '--arm' in sys.argv
    pts = make_footprint(z, arm)
    print(f'Footprint ({"co canh tay" if arm else "chi xe"}), {len(pts)} dinh:')
    print(' ', footprint_str(pts))
    r = max((x * x + y * y) ** 0.5 for x, y in pts)
    print(f'  Ban kinh ngoai tiep {r:.3f} m (inflation_radius trong nav2.yaml phai lon hon)')
