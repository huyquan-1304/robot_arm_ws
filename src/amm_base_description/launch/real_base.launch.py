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

XE + TAY MAY CHUNG (tham so with_arm, 11/12/2026):
  with_arm:=true  them canh tay vao CUNG launch nay:
                  - stm32_mux.py mo /dev/stm32 duy nhat, tao cong ao /tmp/stm32_base (base_bridge)
                    va /tmp/stm32_arm (stm32_bridge cua tay). Firmware chi nhan 1 duong ROS.
                  - URDF ghep (launch/amm_full_urdf.py): arm_mount -> tay may -> GRIPPER_TCP. URDF ghep phat tren
                    /amm_full_description (robot_state_publisher, controller_manager, RViz dung).
                  - /robot_description CHI chua URDF tay (y nhu real_robot.launch.py). Ly do (11/12/2026):
                    m6_track lay goc IK la goc cua URDF tren /robot_description. Neu la URDF ghep thi goc thanh
                    base_footprint cua xe, lech 55 mm theo x so voi goc tay (world) luc calib -> gap hut 5..6 cm.
                  - 1 controller_manager: mecanum + arm_controller, gripper_controller, wrist_controller
                    (final.yaml cua tay + config/amm_full_controllers.yaml, 50 Hz).
                  Lay robot_arm_4_dof tu arm_ws:=~/arm_ws (ban cua nhom dang chay m6_track). Khong co thi tim
                  theo ament (overlay da source).
                  Camera cho tay: navigation.launch.py arm_vision:=true, hoac camera.launch.py arm_vision:=true.
  rt:=true        (mac dinh) ros2_control_node FIFO 50, stm32_mux FIFO 45, 2 cau noi FIFO 40 nhu ban nhom.
  fast_arm:=true  (mac dinh, 12/12/2026) buoc lon cua tay do DRIVER TU CHAY: arm_fast_proxy.py dung ten action
                  /arm_controller/follow_joint_trajectory (m6_track khong sua), JTC that doi ten arm_stream_controller.
                  Bat lai controller sau home: dong_bo_tay.py tu lam (14/12/2026), xem duoi.
                  fast_mode:=fast (mac dinh): ca doan ha / nhac o hop cung do driver tu chay. Thu 12/12: em hon
                  gui tung diem (gia toc bang moi x 4 lam J2 giat moi 20 ms), ngon kep khong quet hop (lech duong
                  thang toi da 3.85 mm, kep ho moi ben ~10 mm), doan ha 2.6 s -> 1.2..1.35 s.
                  auto: doan thang dung van gui tung diem. stream: nhu cu.
                  Can firmware co CMD_MOVE (0x08). fast_arm:=false: nhu cu.
  dong_bo_tay     (with_arm, 14/12/2026) nghe /stm32_bridge/status, home xong (het NOT_HOMED / HOMING) thi tu
                  tat roi bat lai controller tay, wrist, gripper de chung lay tu the giu = goc that sau home.
                  Truoc day phai go tay 3 cap lenh ros2 control set_controller_state. Cho log
                  "Da dong bo ..." roi moi goi /stm32_bridge/enable. Lam lai bang tay:
                  ros2 service call /dong_bo_tay/dong_bo std_srvs/srv/Trigger
  rt_cpu:=auto    (mac dinh, 11/12/2026) DE DANH nhan 3 (Pi 5) cho 4 tien trinh tren: moi node KHAC cua launch
                  nay chay nhan 0-2. Nav2, camera, mission, m6_track cung tranh nhan 3 (cpus / --cpus auto).
                  4 tien trinh FIFO KHONG bi ghim: chay nhan nao cung duoc, luon co nhan 3 trong.
                  Ly do: luc tay gap, load 4..6, controller_manager Overrun (vong 31 ms).
                  KHONG ghim ca 4 vao 1 nhan: xe that 11/12/2026, ghim chung nhan 3 thi controller_manager treo
                  321..349 ms (4 tien trinh la 1 day chuyen, chung 1 nhan phai cho nhau), J2 lech 2.3 do vuot
                  dung sai, tay dung giua chung. Bo ghim (de danh nhan): tre lon nhat 26.6 ms, gap OK.
                  rt_cpu:=off: khong de danh nhan nao.
                  Khong co quyen rtprio thi chay uu tien thuong, in canh bao.

  ros2 launch amm_base_description real_base.launch.py port:=/dev/stm32 use_ekf:=true lidar:=true safety:=true with_arm:=true
  # bat xe va tay (rieng tung cau noi)
  ros2 service call /base_bridge/enable std_srvs/srv/SetBool "{data: true}"
  ros2 service call /stm32_bridge/enable std_srvs/srv/SetBool "{data: true}"

Thu tu khoi dong:
  1. robot_state_publisher, (stm32_mux), base_bridge, (stm32_bridge), ros2_control_node
  2. Sau 3 s (cho STM32 gui so xung): joint_state_broadcaster
  3. Sau do: mecanum_drive_controller (va arm_controller, gripper_controller, wrist_controller)
  4. RViz (neu rviz:=true), fixed frame = odom
"""

import os
import sys
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetLaunchConfiguration, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_NAME = 'amm_base_description'
ARM_PACKAGE = 'robot_arm_4_dof'
MUX_BASE = '/tmp/stm32_base'
MUX_ARM = '/tmp/stm32_arm'
MUX_FAST = '/tmp/stm32_arm_fast'   # arm_fast_proxy: CMD_MOVE (12/12/2026)


def rt_prefix(rt, prio, cpu=''):
    """Chay tien trinh voi SCHED_FIFO (nhu patch_arm_launch.py cua nhom). Khong co quyen thi chay thuong.
    cpu (11/12/2026): ghim vao nhan nay (taskset), vd '3'. Rong: khong ghim."""
    if not rt:
        return None
    ts = f'taskset -c {cpu} ' if cpu else ''
    return ("bash -c 'if chrt -f %d true 2>/dev/null; then exec %schrt -f %d \"$0\" \"$@\"; "
            "else echo \"[rt] KHONG dat duoc SCHED_FIFO %d, chay uu tien thuong\" >&2; "
            "exec %s\"$0\" \"$@\"; fi'" % (prio, ts, prio, prio, ts))


def arm_paths(arm_ws):
    """(share, lib) cua robot_arm_4_dof: uu tien arm_ws/install (ban nhom), khong co thi theo ament."""
    prefix = Path(os.path.expanduser(arm_ws)) / 'install' / ARM_PACKAGE
    if (prefix / 'share' / ARM_PACKAGE).is_dir():
        return prefix / 'share' / ARM_PACKAGE, prefix / 'lib' / ARM_PACKAGE
    share = Path(get_package_share_directory(ARM_PACKAGE))
    return share, share.parent.parent / 'lib' / ARM_PACKAGE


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
    with_arm = LaunchConfiguration('with_arm').perform(context).lower() == 'true'
    # 12/12/2026: buoc lon cua tay do driver tu chay (arm_fast_proxy.py + CMD_MOVE cua firmware)
    fast_arm = with_arm and LaunchConfiguration('fast_arm').perform(context).lower() == 'true'
    rt = with_arm and LaunchConfiguration('rt').perform(context).lower() == 'true'
    # 11/12/2026: de danh nhan cho vong dieu khien. rt_cpu auto: Pi 4 nhan → nhan 3. Moi node khac cua launch
    # nay chay nhan 0-2 (launch-prefix). Nav2, camera (navigation.launch.py cpus auto) va dock_cam / mission /
    # m6_track (--cpus auto) cung tranh nhan 3. 4 tien trinh FIFO KHONG ghim (ghim chung 1 nhan: treo 350 ms)
    rt_cpu = LaunchConfiguration('rt_cpu').perform(context).strip()
    n_cpu = os.cpu_count() or 1
    if rt_cpu.lower() == 'auto':
        rt_cpu = str(n_cpu - 1) if n_cpu >= 4 else ''
    elif rt_cpu.lower() in ('off', 'none', 'false', '0-%d' % (n_cpu - 1)):
        rt_cpu = ''                   # ros2 launch khong nhan gia tri rong: tat ghim bang rt_cpu:=off
    rt_cpu = rt_cpu if rt else ''
    other_cpus = ','.join(str(c) for c in range(n_cpu) if str(c) != rt_cpu) if rt_cpu else ''
    rtp = lambda prio: rt_prefix(rt, prio)   # noqa: E731  (khong ghim, xem tren)

    share = Path(get_package_share_directory(PACKAGE_NAME))
    config = share / 'config'

    robot_description = xacro.process_file(
        str(share / 'urdf' / 'amm_base.urdf.xacro'),
        mappings={'drive_mode': 'real', 'use_ekf': str(use_ekf).lower()},
    ).toxml()

    arm_config_files = []
    arm_description = None
    full_topic = '/amm_full_description' if with_arm else '/robot_description'
    mux = hw == 'real' and with_arm
    fast_arm = fast_arm and mux                   # CMD_MOVE di qua cong nhanh cua mux, chi co tren xe that
    base_port = MUX_BASE if mux else port
    if with_arm:
        arm_share, arm_lib = arm_paths(LaunchConfiguration('arm_ws').perform(context))
        sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
        from amm_full_urdf import merge
        arm_description = xacro.process_file(
            str(arm_share / 'urdf' / 'robot_arm_4_dof.urdf.xacro'), mappings={'use_real_hw': 'true'}).toxml()
        robot_description, info = merge(robot_description, arm_description)
        print(f'[with_arm] tay may tu {arm_share}. Ghep: {info}')
        arm_config_files = [str(arm_share / 'config' / 'final.yaml'), str(config / 'amm_full_controllers.yaml')]

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
            remappings=[('robot_description', full_topic)],
            output='screen',
        ),
        Node(
            package=PACKAGE_NAME,
            executable='base_bridge_node.py',
            name='base_bridge',
            parameters=[str(config / 'base_bridge.yaml'), {
                'port': base_port,
                'loopback': hw == 'loopback',
                'auto_enable': auto_enable,
            }],
            prefix=rtp(40),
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
                *arm_config_files,   # with_arm: controller tay + ghi de 50 Hz, joint_state_broadcaster
                {'robot_description_topic': full_topic},
            ],
            prefix=rtp(50),
            # Cung ten topic voi mo phong: teleop, RViz, Nav2 khong phai sua
            remappings=[
                ('/mecanum_drive_controller/reference', cmd_vel_topic),
                ('/mecanum_drive_controller/odometry', '/odom'),
                ('/mecanum_drive_controller/tf_odometry', '/tf'),
                ('robot_description', full_topic),
                ('~/robot_description', full_topic),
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

    if mux:
        # Mot tien trinh duy nhat mo cong that. 2 cau noi mo cong ao, tu thu lai moi 1 s neu mux chua san sang
        actions.insert(0, Node(
            package=PACKAGE_NAME,
            executable='stm32_mux.py',
            name='stm32_mux',
            arguments=['--port', port, '--base_link', MUX_BASE, '--arm_link', MUX_ARM, '--fast_link', MUX_FAST],
            prefix=rtp(45),
            output='screen',
        ))
    if with_arm:
        # /robot_description = URDF tay RIENG, goc 'world' nhu luc calib (m6_track dung lam goc IK).
        # Node nay chi phat URDF: TF va joint_states chuyen sang /arm_desc/* de khong dung cay TF that.
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='arm_description_publisher',
            parameters=[{'robot_description': arm_description, 'use_sim_time': False}],
            remappings=[('/tf', '/arm_desc/tf'), ('/tf_static', '/arm_desc/tf_static'),
                        ('joint_states', '/arm_desc/joint_states')],
            output='screen',
        ))
        actions.append(Node(
            executable=str(arm_lib / 'stm32_bridge_node.py'),   # ban trong arm_ws, khong lay nham overlay
            name='stm32_bridge',
            parameters=[str(arm_share / 'config' / 'stm32_bridge.yaml'), {
                'port': MUX_ARM if mux else port,
                'loopback': hw == 'loopback',
                # Tay that: KHONG tu bat, phai goi /stm32_bridge/enable
                'auto_enable': hw != 'real',
            }],
            prefix=rtp(40),
            output='screen',
        ))
    if fast_arm:
        # vmax_dps, amax_dps2 PHAI giong bang trong firmware joint.c (12/12/2026)
        actions.append(Node(
            package=PACKAGE_NAME,
            executable='arm_fast_proxy.py',
            name='arm_fast_proxy',
            parameters=[{
                'port': MUX_FAST,
                'vmax_dps': [80.0, 40.0, 48.0, 80.0],
                'amax_dps2': [40.0, 35.0, 43.0, 18.0],
                # 17/12/2026: bang nhanh + hinh thang lech (giam toc dai gap 2 lan tang toc, can firmware 17/12).
                # J4 18 = dung 3 RPM/s, driver khong lam tron. Ve nhu cu: bang [35, 43] / [30, 35, 10], ty_le_giam 1.0
                'ty_le_giam': 2.0,
                'mode': LaunchConfiguration('fast_mode').perform(context),
            }],
            output='screen',
        ))

    jsb = spawner('joint_state_broadcaster')
    mecanum = spawner('mecanum_drive_controller')
    after_jsb = [mecanum]
    if with_arm:
        # fast_arm: JTC that ten arm_stream_controller, arm_fast_proxy dung ten action arm_controller
        arm_ctrl = 'arm_stream_controller' if fast_arm else 'arm_controller'
        after_jsb += [spawner(arm_ctrl), spawner('gripper_controller'), spawner('wrist_controller')]
        # 14/12/2026: home xong tu tat / bat lai 3 controller tay (thay 3 cap lenh set_controller_state).
        # amm_full.launch.py tat (dong_bo:=false): khoi_dong.py tu dong bo
    if with_arm and LaunchConfiguration('dong_bo').perform(context).lower() == 'true':
        actions.append(Node(
            package=PACKAGE_NAME,
            executable='dong_bo_tay.py',
            name='dong_bo_tay',
            parameters=[{'controllers': [arm_ctrl, 'wrist_controller', 'gripper_controller']}],
            output='screen',
        ))
    actions += [
        # Cho STM32 gui so xung truoc khi bat controller
        TimerAction(period=3.0, actions=[jsb]),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=after_jsb)),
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
            remappings=[('/robot_description', full_topic)],
            output='screen',
        ))
    if other_cpus:
        print(f'[rt] De danh CPU {rt_cpu} cho ros2_control, mux, cau noi (SCHED_FIFO, khong ghim). '
              f'Node khac: CPU {other_cpus}')
        actions = [SetLaunchConfiguration('launch-prefix', f'taskset -c {other_cpus}')] + actions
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
        DeclareLaunchArgument('with_arm', default_value='false',
                              description='true: them canh tay (stm32_mux, URDF ghep, controller tay, stm32_bridge)'),
        DeclareLaunchArgument('arm_ws', default_value='~/arm_ws',
                              description='Workspace chua robot_arm_4_dof ban nhom (lay install/robot_arm_4_dof)'),
        DeclareLaunchArgument('rt', default_value='true',
                              description='with_arm: chay ros2_control_node, mux, cau noi voi SCHED_FIFO'),
        DeclareLaunchArgument('fast_arm', default_value='true',
                              description='with_arm: buoc lon cua tay do driver tu chay (arm_fast_proxy, CMD_MOVE). '
                                          'false: nhu cu, arm_controller gui tung diem'),
        DeclareLaunchArgument('fast_mode', default_value='fast',
                              description='fast_arm: fast (moi buoc driver tu chay, mac dinh tu 12/12) | '
                                          'auto (doan ha/nhac thang dung van gui tung diem) | stream'),
        DeclareLaunchArgument('dong_bo', default_value='true',
                              description='with_arm: chay dong_bo_tay.py (home xong tu dong bo controller tay)'),
        DeclareLaunchArgument('rt_cpu', default_value='auto',
                              description='with_arm, rt: nhan de danh cho ros2_control, mux, cau noi. auto: nhan '
                                          'cuoi (Pi 5: 3), node khac chay nhan con lai. off: khong de danh'),
        OpaqueFunction(function=launch_setup),
    ])
