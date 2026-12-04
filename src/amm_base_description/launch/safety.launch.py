#!/usr/bin/env python3
"""Dung an toan bang lidar: nav2_collision_monitor + lifecycle manager.

Thuong khong chay rieng. gazebo.launch.py va real_base.launch.py goi file nay khi safety:=true
(dong thoi doi topic controller tu /cmd_vel sang /cmd_vel_safe).

Luong lenh:
  teleop / goto_test / Nav2 → /cmd_vel → collision_monitor → /cmd_vel_safe → mecanum_drive_controller

Tham so:
  arm:=false  footprint chi xe (mep truoc 0.22 m)
  arm:=true   footprint co canh tay (mep truoc 0.31 m, khau 4 nho ra truoc)

Chay rieng (debug):
  ros2 launch amm_base_description safety.launch.py use_sim_time:=true arm:=false

Xem bang da giac (khong can ROS dang chay, dung cho bao cao):
  python3 safety.launch.py          # chi xe
  python3 safety.launch.py --arm    # co canh tay

Kiem tra:
  ros2 topic echo /collision_monitor_state     # STOP=1, SLOWDOWN=2, kem ten vung
Cau hinh: config/collision_monitor.yaml (thong so chung), config/safety_zones.yaml (hinh hoc)
"""

import math
import sys
from pathlib import Path

import yaml

PACKAGE_NAME = 'amm_base_description'

# 8 huong, moi huong rong 45°: (ten, cx, cy). cx, cy ∈ {-1, 0, 1}: huong chay theo x, y
SECTORS = [
    ('forward', 1, 0), ('forward_left', 1, 1), ('left', 0, 1), ('back_left', -1, 1),
    ('back', -1, 0), ('back_right', -1, -1), ('right', 0, -1), ('forward_right', 1, -1),
]
HALF_SECTOR = math.radians(22.5)
STILL_SPEED = 0.02     # m/s, |v| nho hon: coi nhu dung yen hoac chi xoay
# 04/12/2026: da giac xoay chi dung khi |v| <= STILL_SPEED VA |w| >= ROT_W (xe thuc su dang xoay).
# Truoc day dung cho moi lenh |v| <= 0.02: Nav2 (MPPI) tang toc tu 0 nen vai lenh dau < 0.02 m/s,
# xe dung sat tuong (home, tram gap sat ban) bi chan ~7 s moi xuat phat duoc (xe that, map amm_lab2).
# Xuat phat di thang (|w| < ROT_W) dung vung theo huong chay nhu luc dang chay.
ROT_W = 0.05           # rad/s. Goc xe (r 0.275-0.314 m) quet <= 1.6 cm/s o muc nay
V_MAX = 1.0            # m/s, tran cua cac vung chay (lon hon moi lenh thuc te)
W_LIMIT = 1.0          # rad/s, tran van toc xoay


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def footprint(z, arm):
    """(rear, front, half_width) cua hinh chu nhat bao xe (+ canh tay neu arm)."""
    fp = z['footprint']
    front = max(fp['front'], z['arm']['front']) if arm else fp['front']
    return fp['rear'], front, fp['half_width']


def rotate_radius(z, arm):
    """Diem xa tam nhat khi xoay tai cho + du phong."""
    fp = z['footprint']
    r = max(math.hypot(fp['front'], fp['half_width']), math.hypot(fp['rear'], fp['half_width']))
    if arm:
        r = max(r, math.hypot(z['arm']['front'], z['arm']['half_width']))
    return r + z['rotate_margin']


def sector_rect(rear, front, hw, cx, cy, ahead, side):
    """Hinh chu nhat cua 1 huong: keo dai 'ahead' ve phia chay, 'side' theo truc khong chay."""
    def ext(c):  # (phan them phia am, phan them phia duong) theo 1 truc
        if c > 0:
            return 0.0, ahead
        if c < 0:
            return ahead, 0.0
        return side, side
    xm, xp = ext(cx)
    ym, yp = ext(cy)
    return rear - xm, front + xp, -hw - ym, hw + yp


def rect_points(x0, x1, y0, y1):
    return [[x1, y1], [x1, y0], [x0, y0], [x0, y1]]


def octagon(r):
    return [[r * math.cos(k * math.pi / 4), r * math.sin(k * math.pi / 4)] for k in range(8)]


def fmt(points):
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in points) + ']'


def zone_params(z, arm):
    """Tra ve dict tham so collision_monitor cho StopZone va SlowZone, va bang de in."""
    rear, front, hw = footprint(z, arm)
    params, table = {}, []
    for zone, key in (('StopZone', 'stop'), ('SlowZone', 'slow')):
        ahead, side = z[key]['ahead'], z[key]['side']
        names = []
        # Xoay tai cho (|v| <= 0.02, |w| >= ROT_W): vung dung = da giac 8 canh, vung giam toc = footprint.
        # theta_min..theta_max phai lien tuc nen tach 2 chieu xoay
        still = octagon(rotate_radius(z, arm)) if zone == 'StopZone' else rect_points(rear, front, -hw, hw)
        for sname, wmin, wmax in (('still_ccw', ROT_W, W_LIMIT), ('still_cw', -W_LIMIT, -ROT_W)):
            params[f'{zone}.{sname}.points'] = fmt(still)
            params[f'{zone}.{sname}.linear_min'] = 0.0
            params[f'{zone}.{sname}.linear_max'] = STILL_SPEED
            params[f'{zone}.{sname}.theta_min'] = wmin
            params[f'{zone}.{sname}.theta_max'] = wmax
            names.append(sname)
        table.append((zone, 'still (xoay)', None, still))
        for name, cx, cy in SECTORS:
            center = math.atan2(cy, cx)
            x0, x1, y0, y1 = sector_rect(rear, front, hw, cx, cy, ahead, side)
            pts = rect_points(x0, x1, y0, y1)
            p = f'{zone}.{name}'
            params[f'{p}.points'] = fmt(pts)
            params[f'{p}.linear_min'] = 0.0
            params[f'{p}.linear_max'] = V_MAX
            params[f'{p}.theta_min'] = -W_LIMIT
            params[f'{p}.theta_max'] = W_LIMIT
            params[f'{p}.direction_start_angle'] = round(wrap(center - HALF_SECTOR), 4)
            params[f'{p}.direction_end_angle'] = round(wrap(center + HALF_SECTOR), 4)
            names.append(name)
            table.append((zone, name, (x0, x1, y0, y1), pts))
        # Vung xoay xet dau tien. Dung yen ma khong xoay (|w| < ROT_W): roi vao vung theo huong chay
        params[f'{zone}.velocity_polygons'] = names
    return params, table


def load_zones(path):
    with open(path, encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def print_table(z, arm):
    rear, front, hw = footprint(z, arm)
    _, table = zone_params(z, arm)
    print(f'Footprint ({"co canh tay" if arm else "chi xe"}): x [{rear:.3f}, {front:.3f}], y ±{hw:.3f}')
    print(f'Vung dung khi xoay: da giac 8 canh r = {rotate_radius(z, arm):.3f} m, '
          f'chi khi |v| <= {STILL_SPEED} m/s va |w| >= {ROT_W} rad/s')
    print(f'{"vung":<9} {"huong":<14} {"x_min":>7} {"x_max":>7} {"y_min":>7} {"y_max":>7}')
    for zone, name, rect, _ in table:
        if rect is None:
            continue
        x0, x1, y0, y1 = rect
        print(f'{zone:<9} {name:<14} {x0:7.3f} {x1:7.3f} {y0:7.3f} {y1:7.3f}')


def launch_setup(context, *args, **kwargs):
    from ament_index_python.packages import get_package_share_directory
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    arm = LaunchConfiguration('arm').perform(context).lower() == 'true'
    config = Path(get_package_share_directory(PACKAGE_NAME)) / 'config'
    params = config / 'collision_monitor.yaml'
    zones_file = config / 'safety_zones.yaml'
    for f in (params, zones_file):
        if not f.exists():
            raise FileNotFoundError(f'Khong tim thay {f}. colcon build lai.')

    zone_dict, _ = zone_params(load_zones(zones_file), arm)
    return [
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            parameters=[str(params), zone_dict, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
        # collision_monitor la lifecycle node: phai configure + activate moi chay
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_safety',
            parameters=[str(params), {'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ]


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('arm', default_value='false',
                              description='true: footprint co canh tay (mep truoc 0.31 m)'),
        OpaqueFunction(function=launch_setup),
    ])


if __name__ == '__main__':
    # In bang da giac, khong can ROS: python3 safety.launch.py [--arm]
    here = Path(__file__).resolve().parent.parent / 'config' / 'safety_zones.yaml'
    print_table(load_zones(here), '--arm' in sys.argv)
