#!/usr/bin/env python3
"""DO CHANG NAV2 A ↔ B - so lieu nen truoc / sau khi sua planner, costmap, BT (21/12/2026).

Gui NavigateToPose lan luot A → B, B → A (--n luot di ve), moi chang ghi:
  t_s          thoi gian chang (s, dong ho ROS: mo phong dung sim time)
  ket_qua      DAT / LOI / HET_GIO
  quang_m      quang duong theo odom
  n_plan       so lan planner phat /plan (lap duong)
  n_stop, t_stop_s     so lan va tong thoi gian collision_monitor STOP
  t_stop_xoay_s        trong do: STOP o vung xoay tai cho (still_ccw / still_cw) = xoay bi chan
  n_slow, t_slow_s     SLOWDOWN
  t_xoay_s     thoi gian xe xoay tai cho (|v| < 0.02 m/s, |w| > 0.05 rad/s, theo odom)
  n_phuc_hoi   so lan BT chay hanh vi phuc hoi (Spin, Wait, xoa costmap o nhanh phuc hoi)
  scan_min_m   khoang cach nho nhat lidar thay trong chang (tam lidar → vat)
  quang_plan_dau_m  (29/12) chieu dai duong DAU TIEN planner lap trong chang. So voi quang_m: xe phai di vong
               them bao nhieu (vat can bat ngo lam lap lai duong). So voi chang khong vat can: vat can lam duong dai them
  lech_dich_mm, lech_goc_do  (29/12) cuoi chang: tu the xe (TF map → base_footprint, AMCL) so voi dich
  thuoc_khe_mm, thuoc_ngang_mm, thuoc_goc_trai_mm, thuoc_goc_phai_mm  (29/12, --do_thuoc) so do THUOC sau chang
               toi tram (A→B): khe mep truoc tam lidar (giua xe) toi mat be, tam marker lech duong giua xe (+ trai),
               tuy chon khe 2 goc truoc than xe (cach nhau 260 mm) de tinh goc. Nhap tay khi script dung cho
               (thoi gian chang khong tinh luc cho). Dich Nav2 la diem quan sat thi khe dung = 300 mm
  n_dao_chieu  so lan xe DOI CHIEU XOAY (odom, |w| > 0.05 rad/s), gom ca luc dang chay (lai trai phai)
  n_dao_tai_cho  trong do: luc xe gan dung yen (|v| < 0.03 m/s) = xoay tai cho qua lai
               Dong in kem thoi diem (s, sim time) va quang da di (m) moi lan doi chieu, dau * = tai cho

  --thoat: truoc moi chang chay ThoatKet nhu mission (thoat_ket.py): xoay truoc MOT chieu neu goc toi duong
  > 45 do, thoat ngang / cheo neu xoay bi chan. Thoi gian chang tinh ca buoc nay.

  Mo phong (toa do am: viet --a=..., khong co dau = argparse tuong la tuy chon):
    ros2 run amm_base_description do_chang.py --a=-1.2,0,180 --b=2.0,0,0 --n 3 --sim --nhan nen_goc
  Xe that (tay hold, khong camera / dock): bo --sim
    ros2 run amm_base_description do_chang.py --a=0.5,0.3,0 --b=2.4,-0.6,180 --n 3 --nhan nen_lab14

CSV ghi them vao ~/ket_qua_do/do_chang.csv (--csv), moi dong 1 chang, cot nhan de so cac lan thu.

  --thu_sau D (21/12/2026): thu bo go ket o dich (thoat_ket.ve_dich). Moi lan gui goal cach D m NGAY SAU LUNG
  vi tri hien tai (cung huong), --n lan. Can --thoat --khong_xoay_truoc. D trong (0.08, 0.15) thi dieu kien hinh
  hoc phai kich hoat → DAT_GO. Dung vi tri xe that thay vi diem A co dinh: Nav2 dung trong 8 cm quanh A nen
  'B = A + 0.12 m' co khi da nam trong dung sai (lan thu dau 21/12: moi chang DAT 0 s, 0 m).
  Truoc khi do, script cho /clock, odom, scan (toi 15 s). Thieu thi dung (mo phong bi pause → so lieu vo nghia).
"""

import argparse
import csv
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog, CollisionMonitorState
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from dock_cam import drive, odom_pose  # noqa: E402
from thoat_ket import ThoatKet, add_thoat_args  # noqa: E402

PHUC_HOI = {'Spin', 'Wait', 'ClearLocalCostmap-Subtree', 'ClearGlobalCostmap-Subtree'}
COT = ['nhan', 'gio', 'luot', 'chang', 't_s', 'ket_qua', 'quang_m', 'n_plan', 'n_stop', 't_stop_s',
       't_stop_xoay_s', 'n_slow', 't_slow_s', 't_xoay_s', 'n_phuc_hoi', 'scan_min_m', 'n_dao_chieu',
       'n_dao_tai_cho', 'dao_chieu', 'n_go_ket', 'quang_plan_dau_m', 'lech_dich_mm', 'lech_goc_do',
       'thuoc_khe_mm', 'thuoc_ngang_mm', 'thuoc_goc_trai_mm', 'thuoc_goc_phai_mm']


def pose3(s):
    x, y, yaw = (float(v) for v in s.split(','))
    return x, y, math.radians(yaw)


class DoChang(Node):
    def __init__(self, a):
        super().__init__('do_chang', parameter_overrides=[Parameter('use_sim_time', value=a.sim)])
        self.a = a
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(Path, a.plan_topic, self._plan, 10)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state', self._cm, 10)
        self.create_subscription(Odometry, a.odom, self._odom, 20)
        self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
        self.create_subscription(BehaviorTreeLog, '/behavior_tree_log', self._bt, 50)
        # 22/12: /collision_monitor_state chi bao ten vung ('StopZone'), khong bao da giac con → tach 'dung khi xoay'
        # theo lenh Nav2 /cmd_vel luc dung (|v| <= 0.02, |w| >= 0.05)
        self.lenh_nav = (0.0, 0.0)
        self.create_subscription(TwistStamped, '/cmd_vel', self._lenh, 10)
        self.do = None
        self.cm = (0, '', None)          # action_type, polygon, t bat dau
        self.odom_cu = None
        self.chieu = 0                   # chieu xoay gan nhat (+1 / -1)
        self.t_bd = 0.0
        # Cho ThoatKet / drive (giong dock_goal.Dock)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.cmd = [0.0, 0.0, 0.0]
        self.thoat = None

    def tu_the(self):
        """29/12: tu the xe trong map (AMCL) hoac None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def wait(self, sec):
        end = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until(self, fut):
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result()

    def send(self, vx, vy, wz, acc, alpha, dt):
        lim = (acc * dt, acc * dt, alpha * dt)
        self.cmd = [c + max(-l, min(l, g - c)) for c, g, l in zip(self.cmd, (vx, vy, wz), lim)]
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = self.cmd
        self.pub.publish(m)

    def stop(self):
        self.cmd = [0.0, 0.0, 0.0]
        for _ in range(5):
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def bat_dau(self):
        self.do = dict(n_plan=0, n_stop=0, t_stop_s=0.0, t_stop_xoay_s=0.0, n_slow=0, t_slow_s=0.0,
                       t_xoay_s=0.0, n_phuc_hoi=0, quang_m=0.0, scan_min_m=float('inf'), n_dao_chieu=0,
                       n_dao_tai_cho=0, dao_chieu='', n_go_ket=0, quang_plan_dau_m='', lech_dich_mm='',
                       lech_goc_do='')
        self.cm = (self.cm[0], self.cm[1], self.now())
        self.chieu = 0
        self.t_bd = self.now()

    def _lenh(self, m):
        self.lenh_nav = (math.hypot(m.twist.linear.x, m.twist.linear.y), abs(m.twist.angular.z))

    def _plan(self, m):
        if self.do is not None:
            self.do['n_plan'] += 1
            # 21/12: ghi lai tung duong (so diem, dau, cuoi) de chan doan --thu_sau
            if m.poses and self.do['quang_plan_dau_m'] == '':     # 29/12: chieu dai duong dau tien
                self.do['quang_plan_dau_m'] = round(sum(
                    math.hypot(q.pose.position.x - p.pose.position.x, q.pose.position.y - p.pose.position.y)
                    for p, q in zip(m.poses, m.poses[1:])), 3)
            if m.poses:
                a, b = m.poses[0].pose.position, m.poses[-1].pose.position
                self.do.setdefault('ds_plan', []).append(
                    f'{len(m.poses)} diem ({a.x:+.3f}, {a.y:+.3f}) → ({b.x:+.3f}, {b.y:+.3f})')
            else:
                self.do.setdefault('ds_plan', []).append('rong')

    def _dong_cm(self, t):
        loai, ten, t0 = self.cm
        if self.do is None or t0 is None:
            return
        dt = max(0.0, t - t0)
        if loai == CollisionMonitorState.STOP:
            self.do['t_stop_s'] += dt
            if ten.startswith('still'):
                self.do['t_stop_xoay_s'] += dt
        elif loai == CollisionMonitorState.SLOWDOWN:
            self.do['t_slow_s'] += dt

    def _cm(self, m):
        t = self.now()
        ten = m.polygon_name
        if m.action_type == CollisionMonitorState.STOP and self.lenh_nav[0] <= 0.02 and self.lenh_nav[1] >= 0.05:
            ten = 'still (theo lenh xoay)'
        if (m.action_type, ten) == self.cm[:2]:
            return
        self._dong_cm(t)
        if self.do is not None:
            if m.action_type == CollisionMonitorState.STOP:
                self.do['n_stop'] += 1
            elif m.action_type == CollisionMonitorState.SLOWDOWN:
                self.do['n_slow'] += 1
        self.cm = (m.action_type, ten, t)

    def _odom(self, m):
        t = self.now()
        p = m.pose.pose.position
        if self.do is not None and self.odom_cu is not None:
            x0, y0, t0 = self.odom_cu
            dt = t - t0
            self.do['quang_m'] += math.hypot(p.x - x0, p.y - y0)
            v = m.twist.twist.linear
            wz = m.twist.twist.angular.z
            if math.hypot(v.x, v.y) < 0.02 and abs(wz) > 0.05 and 0 < dt < 0.5:
                self.do['t_xoay_s'] += dt
            if abs(wz) > 0.05:
                c = 1 if wz > 0 else -1
                if self.chieu and c != self.chieu:
                    tai_cho = math.hypot(v.x, v.y) < 0.03
                    self.do['n_dao_chieu'] += 1
                    self.do['n_dao_tai_cho'] += int(tai_cho)
                    self.do['dao_chieu'] += f'{"*" if tai_cho else ""}{t - self.t_bd:.1f}s@{self.do["quang_m"]:.2f}m '
                self.chieu = c
        self.odom_cu = (p.x, p.y, t)

    def _scan(self, m):
        if self.do is None:
            return
        r = [v for v in m.ranges if m.range_min < v < m.range_max]
        if r:
            self.do['scan_min_m'] = min(self.do['scan_min_m'], min(r))

    def _bt(self, m):
        if self.do is None:
            return
        for e in m.event_log:
            if e.node_name in PHUC_HOI and e.previous_status == 'IDLE' and e.current_status == 'RUNNING':
                self.do['n_phuc_hoi'] += 1

    def spin_toi(self, fut, han):
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > han:
                return False
        return fut.done()

    def chang(self, dich):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = dich[0], dich[1]
        yaw = dich[2]
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        han = time.monotonic() + self.a.t_max
        self.bat_dau()
        t0 = self.now()
        if self.thoat is not None:
            self.thoat(dich)            # xoay truoc mot chieu / thoat ket, nhu mission
            self.thoat.reset_rung()
        n_go = 0
        while True:
            g.pose.header.stamp = self.get_clock().now().to_msg()
            fut = self.client.send_goal_async(g)
            if not self.spin_toi(fut, han) or not fut.result().accepted:
                return 'LOI', self.now() - t0
            h = fut.result()
            if self.thoat is not None:
                self.thoat.bat_dau_chang()
            res = h.get_result_async()
            rung = go = False
            while rclpy.ok() and not res.done() and time.monotonic() < han:
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.thoat is not None and self.thoat.rung_dich(dich):
                    rung = True
                    break
                # 22/12 GD4: Safety chan lenh xoay giua chang → huy, thoat_ket, gui lai (nhu dock_goal.nav)
                if (self.thoat is not None and n_go < self.a.go_ket_max and self.thoat.ket_giua(dich)):
                    go = True
                    break
            if not go:
                break
            n_go += 1
            self.do['n_go_ket'] += 1
            c = h.cancel_goal_async()
            self.spin_toi(c, time.monotonic() + 5.0)
            self.thoat.go_ket(dich)
        if rung:
            c = h.cancel_goal_async()
            self.spin_toi(c, time.monotonic() + 5.0)
            kq = 'DAT_GO' if self.thoat.ve_dich(dich) else 'LOI_GO'
        elif not res.done():
            c = h.cancel_goal_async()
            self.spin_toi(c, time.monotonic() + 5.0)
            kq = 'HET_GIO'
        else:
            kq = 'DAT' if res.result().status == GoalStatus.STATUS_SUCCEEDED else 'LOI'
        t = self.now()
        self._dong_cm(t)
        # 29/12: sai so toi dich theo AMCL (cho 0.5 s cho TF moi nhat)
        self.wait(0.5)
        T = self.tu_the()
        if T is not None:
            self.do['lech_dich_mm'] = round(math.hypot(T[0] - dich[0], T[1] - dich[1]) * 1000, 1)
            self.do['lech_goc_do'] = round(math.degrees(math.atan2(math.sin(T[2] - dich[2]),
                                                                  math.cos(T[2] - dich[2]))), 2)
        return kq, t - t0


def nhap_thuoc():
    """29/12: dung cho nguoi do thuoc o tram. 2 so bat buoc + 2 so tuy chon (mm):
    khe (mep truoc tam lidar, giua xe → mat be), ngang (tam marker lech duong giua xe, + = sang trai),
    [khe goc truoc TRAI than xe, khe goc truoc PHAI than xe → mat be] de tinh goc xe."""
    print('>>> DO THUOC (mm): khe giua (mep tam lidar → mat be), lech ngang (marker so voi giua xe, + trai)'
          ' [, khe goc trai than xe, khe goc phai than xe]. Vd: 302 -4  hoac  302 -4 341 337. Enter: bo qua')
    while True:
        try:
            s = input('    so thuoc: ').replace(',', ' ').split()
        except EOFError:
            return {}
        if not s:
            return {}
        try:
            v = [float(x) for x in s]
        except ValueError:
            print('    Chi nhap so')
            continue
        if len(v) not in (2, 4):
            print('    Can 2 hoac 4 so')
            continue
        out = dict(thuoc_khe_mm=v[0], thuoc_ngang_mm=v[1])
        if len(v) == 4:
            out.update(thuoc_goc_trai_mm=v[2], thuoc_goc_phai_mm=v[3])
        return out


def main():
    ap = argparse.ArgumentParser(description='Do chang Nav2 A ↔ B, ghi CSV')
    ap.add_argument('--a', type=pose3, help='x,y,yaw_do diem A (map)')
    ap.add_argument('--b', type=pose3, help='x,y,yaw_do diem B (map)')
    ap.add_argument('--thu_sau', type=float, default=0.0,
                    help='thu go ket: goal cach D m sau lung vi tri hien tai, --n lan (can --thoat --khong_xoay_truoc)')
    ap.add_argument('--n', type=int, default=3, help='so luot di ve')
    ap.add_argument('--nhan', default='', help='nhan cho lan thu, vd nen_khe07, smac_khe07')
    ap.add_argument('--sim', action='store_true', help='mo phong: dung sim time')
    ap.add_argument('--t_max', type=float, default=180.0, help='gioi han moi chang (s thuc)')
    ap.add_argument('--odom', default='/odometry/filtered', help='topic odom')
    ap.add_argument('--plan_topic', default='/plan')
    ap.add_argument('--csv', default='~/ket_qua_do/do_chang.csv')
    ap.add_argument('--khong_ve_a', action='store_true', help='xe da o A: khong chay chang dau ve A')
    ap.add_argument('--do_thuoc', action='store_true',
                    help='29/12: sau moi chang A→B dung cho nhap so thuoc (khe, ngang [, khe 2 goc than xe], mm)')
    ap.add_argument('--thoat', action='store_true',
                    help='truoc moi chang chay ThoatKet nhu mission: xoay truoc mot chieu, thoat ket')
    add_thoat_args(ap)
    # Tham so drive() (nhu dock_goal) cho buoc thoat ngang / cheo
    ap.add_argument('--acc', type=float, default=0.08)
    ap.add_argument('--alpha', type=float, default=0.30)
    ap.add_argument('--vmin', type=float, default=0.006)
    ap.add_argument('--stop_frac', type=float, default=0.333)
    ap.add_argument('--wmax', type=float, default=0.30)
    a = ap.parse_args()
    if a.thu_sau <= 0 and (a.a is None or a.b is None):
        ap.error('can --a va --b (hoac --thu_sau D)')
    if a.thu_sau > 0 and not a.thoat:
        ap.error('--thu_sau can --thoat (va nen --khong_xoay_truoc)')

    rclpy.init()
    node = DoChang(a)
    if a.thoat:
        node.thoat = ThoatKet(node, a, odom_pose, drive)
    if not node.client.wait_for_server(timeout_sec=10.0):
        print('Khong thay action navigate_to_pose. Chay navigation.launch.py truoc')
        return
    # 21/12: kiem tra du lieu truoc khi do (lan thu Gazebo pause: quang 0, scan inf, thoi gian nhay 526 s)
    nhan = {'scan': False}
    sub = node.create_subscription(LaserScan, '/scan', lambda _: nhan.update(scan=True), qos_profile_sensor_data)
    han = time.monotonic() + 15.0
    while rclpy.ok() and time.monotonic() < han:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.odom_cu is not None and nhan['scan'] and (not a.sim or node.now() > 0.0):
            break
    node.destroy_subscription(sub)
    thieu = [t for t, ok in (('/clock', not a.sim or node.now() > 0.0), (a.odom, node.odom_cu is not None),
                             ('/scan', nhan['scan'])) if not ok]
    if thieu:
        print(f'DUNG: 15 s khong nhan duoc {", ".join(thieu)}. Gazebo dang pause / chua chay? '
              f'Kiem tra: ros2 topic hz /clock')
        return
    f_csv = os.path.expanduser(a.csv)
    os.makedirs(os.path.dirname(f_csv), exist_ok=True)
    moi = not os.path.isfile(f_csv)
    if not moi:
        with open(f_csv, encoding='utf-8') as f:
            dau = f.readline().strip()
        if dau != ','.join(COT):          # file cua ban cu (it cot hon): doi ten, ghi file moi
            cu = f_csv[:-4] + time.strftime('_cu_%H%M%S.csv')
            os.rename(f_csv, cu)
            print(f'CSV cu khac cot, doi ten thanh {cu}')
            moi = True
    rows = []
    if a.thu_sau > 0:
        try:
            for k in range(1, a.n + 1):
                node.wait(1.0)
                T, han_tf = None, time.monotonic() + 10.0
                while T is None and time.monotonic() < han_tf:   # buffer TF moi tao: cho AMCL phat map → odom
                    rclpy.spin_once(node, timeout_sec=0.1)
                    T = node.thoat.tf('map', 'base_footprint')
                if T is None:
                    thieu = [f'{d} → {c}' for d, c in (('map', 'odom'), ('odom', 'base_footprint'))
                             if node.thoat.tf(d, c) is None]
                    print(f'Khong doc duoc TF map → base_footprint sau 10 s (thieu: {", ".join(thieu) or "?"}). '
                          f'AMCL da co vi tri chua? Dat 2D Pose Estimate trong RViz')
                    break
                dich = (T[0] - a.thu_sau * math.cos(T[2]), T[1] - a.thu_sau * math.sin(T[2]), T[2])
                print(f'[THU {k}] Xe ({T[0]:+.3f}, {T[1]:+.3f}, {math.degrees(T[2]):+.0f} do) → dich sau lung '
                      f'{a.thu_sau * 100:.0f} cm ({dich[0]:+.3f}, {dich[1]:+.3f})')
                kq, t = node.chang(dich)
                d, node.do = node.do, None
                T2 = node.thoat.tf('map', 'base_footprint')
                sai = math.hypot(dich[0] - T2[0], dich[1] - T2[1]) * 100 if T2 else float('nan')
                print(f'[THU {k}] {kq} {t:.1f} s | {d["quang_m"]:.2f} m | doi chieu {d["n_dao_chieu"]} '
                      f'(tai cho {d["n_dao_tai_cho"]}) | cach dich sau cung {sai:.1f} cm')
                for j, ds in enumerate(d.get('ds_plan', []), 1):
                    print(f'         /plan {j}: {ds}')
                if not d.get('ds_plan'):
                    print('         /plan: khong nhan duong nao trong chang')
        except KeyboardInterrupt:
            print('Dung')
        node.destroy_node()
        rclpy.shutdown()
        return
    try:
        if not a.khong_ve_a:
            print('Ve A truoc (khong tinh)')
            node.chang(a.a)
            node.do = None
        for luot in range(1, a.n + 1):
            for ten, dich in (('A→B', a.b), ('B→A', a.a)):
                kq, t = node.chang(dich)
                d = node.do
                node.do = None
                row = dict(nhan=a.nhan, gio=time.strftime('%H:%M:%S'), luot=luot, chang=ten, t_s=round(t, 1),
                           ket_qua=kq, **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items() if k in COT})
                if a.do_thuoc and ten == 'A→B':
                    row.update(nhap_thuoc())
                rows.append(row)
                print(f'[{luot} {ten}] {kq} {t:.1f} s | {d["quang_m"]:.2f} m | plan {d["n_plan"]} | '
                      f'STOP {d["n_stop"]} lan {d["t_stop_s"]:.1f} s (xoay {d["t_stop_xoay_s"]:.1f} s) | '
                      f'SLOW {d["t_slow_s"]:.1f} s | xoay {d["t_xoay_s"]:.1f} s | phuc hoi {d["n_phuc_hoi"]} | '
                      f'scan min {d["scan_min_m"]:.2f} m | doi chieu {d["n_dao_chieu"]} '
                      f'(tai cho {d["n_dao_tai_cho"]}) | go ket {d["n_go_ket"]} | duong dau {d["quang_plan_dau_m"]} m'
                      f' | lech dich {d["lech_dich_mm"]} mm {d["lech_goc_do"]} do'
                      + (f' ({d["dao_chieu"].strip()})' if d['dao_chieu'] else ''))
                with open(f_csv, 'a', newline='', encoding='utf-8') as f:
                    w = csv.DictWriter(f, fieldnames=COT)
                    if moi:
                        w.writeheader()
                        moi = False
                    w.writerow(row)
    except KeyboardInterrupt:
        print('Dung')
    if rows:
        print(f'\nTong {a.nhan or ""}: {len(rows)} chang, dat {sum(r["ket_qua"].startswith("DAT") for r in rows)} '
              f'(go rung o dich {sum(r["ket_qua"] == "DAT_GO" for r in rows)})')
        for ten in ('A→B', 'B→A'):
            rs = [r for r in rows if r['chang'] == ten]
            if rs:
                tb = lambda k: sum(r[k] for r in rs) / len(rs)
                print(f'  {ten}: t {tb("t_s"):.1f} s | STOP {tb("t_stop_s"):.1f} s (xoay {tb("t_stop_xoay_s"):.1f}) | '
                      f'SLOW {tb("t_slow_s"):.1f} s | xoay {tb("t_xoay_s"):.1f} s | plan {tb("n_plan"):.0f} | '
                      f'phuc hoi {tb("n_phuc_hoi"):.1f} | doi chieu {tb("n_dao_chieu"):.1f} '
                      f'(tai cho {tb("n_dao_tai_cho"):.1f})')
        print(f'CSV: {f_csv}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
