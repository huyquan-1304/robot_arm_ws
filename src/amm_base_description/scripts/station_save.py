#!/usr/bin/env python3
"""DAY TRAM: luu vi tri xe hien tai (AMCL) thanh 1 tram trong file tram cua mission.py.

Cach dung tren xe that:
  1. navigation.launch.py dang chay voi ban do can dung (vd amm_lab3), AMCL dinh vi dung.
  2. Lai xe (teleop) toi DUNG cho muon xe dung o tram: mui xe cach mat vat ≥ 13 cm
     (vung dung phia truoc 0.10 m, va tam xe cach vat ≥ 0.35 m de xoay duoc khi co tay).
  3. TAT teleop, cho xe dung yen, roi chay:
       ros2 run amm_base_description station_save.py A --file ~/maps/amm_lab3_stations.yaml --viec gap
       ros2 run amm_base_description station_save.py B --file ~/maps/amm_lab3_stations.yaml --viec tha
     Script goi AMCL cap nhat tai cho toi khi vi tri on dinh roi moi luu.
  4. Home la goc ban do, nhap thang (khong can lai xe):
       ros2 run amm_base_description station_save.py home --file ~/maps/amm_lab3_stations.yaml \
         --pose 0 0 0 --approach phai

CACH 2 (--rviz, 04/12/2026): KHOANH TRAM TREN BAN DO, khong can lai xe (teleop kho canh thang, nhac xe
thi lift_home tat dong co). Can navigation.launch.py dang chay (map_server phat /map) va RViz amm_nav.rviz.
  ros2 run amm_base_description station_save.py A --file ~/maps/amm_lab4_stations.yaml --viec gap --rviz
  Trong RViz bam nut "Publish Point" (thanh cong cu), click 2 lan:
    lan 1: vao GIUA TRU (vat o tram)
    lan 2: vao vung trong PHIA XE SE DUNG (truoc mat tru)
  Script do mat tru tren ban do, can xe vuong goc mat tru, dat mui xe cach mat tru --gap (0.15 m),
  hien mui ten xem truoc (/station_preview) roi hoi Enter de luu. Sai so: o ban do 5 cm → khoang ±2.5 cm.
  Xem station_pick.py.

Tuy chon:
  --approach auto | thang | trai | phai   cach xe vao tram tu diem cho. auto (--rviz): tu chon huong co
                                   du cho xoay o diem cho va diem lui. Can cho trong 0.4 m
                                   phia sau (thang) hoac ben hong (trai/phai) cua vi tri tram
  --viec gap | tha                 mission.py cho Enter o tram nay
  --pose X Y YAW                   ghi toa do nhap tay (m, m, do) thay vi doc AMCL
  --rviz                           khoanh tram bang 2 click Publish Point (xem tren)
  --gap 0.15                       (--rviz) mui xe cach mat tru (m)
  --no_align                       (--rviz) khong can vuong goc mat tru, giu huong 2 diem click
Tram da co se bi ghi de. Cac tram khac giu nguyen.
"""

import argparse
import math
import os
import sys
import time

import rclpy
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_goal import Dock  # noqa: E402


def pick_rviz(a):
    """Nhan /map va 2 diem /clicked_point, tinh tram, hien xem truoc, hoi Enter. Tra ve (x, y, yaw_deg)."""
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    import numpy as np
    import yaml as _yaml
    from station_pick import Grid, pick_station
    from dock_goal import pre_pose

    rclpy.init(args=sys.argv)
    node = Node('station_pick')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    st = {'map': None, 'clicks': []}
    node.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m), latched)
    node.create_subscription(PointStamped, '/clicked_point',
                             lambda m: st['clicks'].append((m.point.x, m.point.y)), 10)
    pub = node.create_publisher(PoseStamped, '/station_preview', latched)
    try:
        print('Cho ban do /map ...')
        t0 = time.monotonic()
        while st['map'] is None and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(node, timeout_sec=0.2)
        if st['map'] is None:
            print('Khong nhan duoc /map. navigation.launch.py (map_server) da chay chua?')
            return None
        m = st['map']
        g = Grid(np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width), m.info.resolution,
                 m.info.origin.position.x, m.info.origin.position.y)
        fp, rot_arm = {'front': 0.22, 'half_width': 0.165}, 0.314
        try:
            from ament_index_python.packages import get_package_share_directory
            zpath = os.path.join(get_package_share_directory('amm_base_description'), 'config', 'safety_zones.yaml')
            with open(zpath, encoding='utf-8') as f:
                z = _yaml.safe_load(f)
            fp = z['footprint']
            # Ban kinh quet khi xoay tai cho, tinh ca canh tay (giong safety.launch.py)
            rot_arm = max(math.hypot(z['arm']['front'], z['arm']['half_width']),
                          math.hypot(fp['front'], fp['half_width']), math.hypot(fp['rear'], fp['half_width']))
        except Exception as e:  # noqa: BLE001
            print(f'Khong doc duoc safety_zones.yaml ({e}), dung gia tri mac dinh')
        while True:
            # Bo click thua (vd click luc dang hoi Luu?): nhan het hang doi roi moi xoa
            t_drain = time.monotonic()
            while time.monotonic() - t_drain < 0.3:
                rclpy.spin_once(node, timeout_sec=0.05)
            st['clicks'].clear()
            print(f'\nRViz → nut "Publish Point": click 1 vao GIUA TRU {a.name}, click 2 vao cho trong PHIA XE SE DUNG')
            while len(st['clicks']) < 2:
                rclpy.spin_once(node, timeout_sec=0.1)
            p1, p2 = st['clicks'][0], st['clicks'][1]
            try:
                r = pick_station(g, p1, p2, gap=a.gap, front=fp['front'], align=not a.no_align)
            except ValueError as e:
                print(f'  Loi: {e}. Click lai.')
                continue
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = node.get_clock().now().to_msg()
            ps.pose.position.x, ps.pose.position.y = r['x'], r['y']
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(r['yaw'] / 2), math.cos(r['yaw'] / 2)
            pub.publish(ps)
            rclpy.spin_once(node, timeout_sec=0.1)
            print(f"  Mat tru tai ({r['face'][0]:.3f}, {r['face'][1]:.3f}) | huong: {r['note']}")
            print(f"  Tram {a.name}: ({r['x']:.3f}, {r['y']:.3f}, {math.degrees(r['yaw']):.1f}°)")
            ok = True
            c = r['clear_center']
            if c < rot_arm + 0.035:
                ok = False
                print(f'  CANH BAO: tam xe cach vat gan nhat {c:.2f} m < {rot_arm + 0.035:.2f} m: xoay tai tram se cham vat'
                      ' (tinh ca canh tay)')
            else:
                print(f'  Tam xe cach vat gan nhat {c:.2f} m (can >= {rot_arm + 0.035:.2f} m de xoay, tinh ca canh tay): OK')
            tgt = (r['x'], r['y'], r['yaw'])
            # 04/12: diem cho va diem lui la noi xe XOAY LON (Nav2 xoay ve huong tram, xoay de roi tram),
            # nen phai du ban kinh xoay. Ban dau chi kiem tra du cho dung (0.215 m): tram B amm_lab4 diem cho
            # sat ban, xe khong xoay duoc. Danh gia ca 3 huong vao, chon huong dat
            need = rot_arm + 0.035
            res = {}
            print(f'  Huong vao (diem lui 0.15 m va diem cho {a.pre:.2f} m phai cach vat >= {need:.2f} m de xoay):')
            for ap_ in ('thang', 'trai', 'phai'):
                pts = [pre_pose(*tgt, ap_, dd) for dd in (0.15, a.pre)]
                cls = [g.nearest_occ(q[0], q[1]) if g.free(q[0], q[1]) else 0.0 for q in pts]
                # duong tiep can thang tu diem cho vao tram: than xe khong cham vat
                lane = min(g.nearest_occ(tgt[0] + (pts[1][0] - tgt[0]) * k / 10.0,
                                         tgt[1] + (pts[1][1] - tgt[1]) * k / 10.0) for k in range(11))
                good = min(cls) >= need and lane >= fp['half_width'] + 0.02
                res[ap_] = (good, min(cls), lane)
                print(f'    {ap_:5s}: diem lui cach vat {cls[0]:.2f} m, diem cho {cls[1]:.2f} m ({pts[1][0]:.2f}, '
                      f'{pts[1][1]:.2f}), duong vao {lane:.2f} m → {"DAT" if good else "khong dat"}')
            if a.approach != 'auto':
                approach = a.approach
            else:
                okays = [k for k in ('thang', 'trai', 'phai') if res[k][0]]
                approach = okays[0] if okays else max(res, key=lambda k: res[k][1])
            if not res[approach][0]:
                ok = False
                print(f'  CANH BAO: huong vao {approach} khong dat. Dat tru xa vat khac hon, hoac click phia xe o huong khac')
            print(f'  → Chon huong vao: {approach}')
            ans = input('  Luu tram nay? [Enter = luu, r = click lai, q = thoat] ' if ok else
                        '  Co canh bao. Van luu? [Enter = luu, r = click lai, q = thoat] ').strip().lower()
            if ans == 'q':
                return None
            if ans == 'r':
                continue
            return r['x'], r['y'], math.degrees(r['yaw']), approach
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description='Luu vi tri xe hien tai thanh 1 tram')
    ap.add_argument('name')
    ap.add_argument('--file', required=True)
    ap.add_argument('--approach', choices=['thang', 'trai', 'phai', 'auto'], default='auto',
                    help='auto (--rviz): tu chon huong vao co du cho xoay. Khong --rviz: auto = thang')
    ap.add_argument('--viec', choices=['gap', 'tha', ''], default='')
    ap.add_argument('--pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--map', default='', help='ten ban do ghi vao file (mac dinh: lay tu ten file)')
    ap.add_argument('--rviz', action='store_true')
    ap.add_argument('--gap', type=float, default=0.15)
    ap.add_argument('--pre', type=float, default=0.4, help='(--rviz) khoang diem cho, giong dock_goal')
    ap.add_argument('--no_align', action='store_true')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if a.approach == 'auto' and not a.rviz:
        a.approach = 'thang'
    path = os.path.expanduser(a.file)

    if a.pose:
        x, y, yaw_deg = a.pose
        nguon = 'nhap tay'
    elif a.rviz:
        res = pick_rviz(a)
        if res is None:
            return
        x, y, yaw_deg, a.approach = res
        nguon = f'RViz, mui xe cach mat tru {a.gap:.2f} m'
    else:
        rclpy.init(args=sys.argv)
        node = Dock()
        try:
            print('Cho TF map → base_footprint ...')
            t0 = time.monotonic()
            while node.pose() is None and time.monotonic() - t0 < 10.0:
                node.wait(0.2)
            if node.pose() is None:
                print('Khong doc duoc vi tri. navigation.launch.py (AMCL) da chay chua?')
                return
            n, dp = node.settle_amcl(15)
            p = node.pose()
            print(f'AMCL cap nhat tai cho {n} lan, vi tri doi {math.hypot(dp[0], dp[1]) * 1000:.1f} mm, '
                  f'{math.degrees(dp[2]):+.2f}°')
            x, y, yaw_deg = p[0], p[1], math.degrees(p[2])
            nguon = 'AMCL'
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

    data = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    data.setdefault('map', a.map or os.path.basename(path).replace('_stations.yaml', ''))
    data.setdefault('tram', {})
    data['tram'][a.name] = {'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw_deg, 2),
                            'approach': a.approach, 'viec': a.viec,
                            'luu': f'{time.strftime("%Y-%m-%d %H:%M")} ({nguon})'}
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        f.write('# Tram cho mission.py. x, y (m), yaw (do) la vi tri XE DUNG, frame map.\n'
                '# Tao/sua bang station_save.py. approach: thang | trai | phai. viec: gap | tha\n')
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    print(f'Da luu tram {a.name}: ({x:.4f}, {y:.4f}, {yaw_deg:.2f}°) vao {a.approach}'
          + (f', viec {a.viec}' if a.viec else '') + f' → {path}')


if __name__ == '__main__':
    main()
