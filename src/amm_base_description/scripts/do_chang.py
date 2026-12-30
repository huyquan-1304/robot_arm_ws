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
  lech_duong_max_mm, lech_duong_rms_mm  (29/12) BAM QUY DAO: khoang cach tu tu the xe (AMCL, lay mau 5 Hz) toi
               DUONG DAU TIEN planner lap, lon nhat / trung binh binh phuong. Co vat can bat ngo (lap lai duong) thi
               so nay gom ca phan di vong
  Quy dao moi chang (29/12, de ve): ~/ket_qua_do/quy_dao/<nhan>_L<luot>_<gio>_<AB|BA>.csv: duong dau tien planner lap
  (loai=plan) va tu the AMCL 5 Hz (loai=xe: t, x, y, yaw, lech toi duong co dau: + = xe ben TRAI duong theo
  chieu di). Ve: ve_quy_dao.py
  lech_dich_mm, lech_goc_do  (29/12) cuoi chang: tu the xe (TF map → base_footprint, AMCL) so voi dich
  quang_nav2_m, quang_tinh_m  (30/12) quang odom tach: phan Nav2 va phan buoc tinh (doan bu cuoi). quang_m = tong
  thuoc_khe_mm, thuoc_ngang_mm, thuoc_goc_trai_mm, thuoc_goc_phai_mm  (29/12, --do_thuoc) so do THUOC sau chang
               toi tram (A→B): khe mep truoc tam lidar (giua xe) toi mat be, tam marker lech duong giua xe (+ trai),
               tuy chon khe 2 goc truoc than xe (cach nhau 260 mm) de tinh goc. Nhap tay khi script dung cho
               (thoi gian chang khong tinh luc cho). Dich Nav2 la diem quan sat thi khe dung = 300 mm
  n_dao_chieu  so lan xe DOI CHIEU XOAY (odom, |w| > 0.05 rad/s), gom ca luc dang chay (lai trai phai)
  n_dao_tai_cho  trong do: luc xe gan dung yen (|v| < 0.03 m/s) = xoay tai cho qua lai
               Dong in kem thoi diem (s, sim time) va quang da di (m) moi lan doi chieu, dau * = tai cho

  --mission TRAM (29/12/2026): moi chang chay NHU MISSION de do do chinh xac cuoi cung:
    A→B: Nav2 toi diem cho (lui --pre_cam 0.05 m sau tu the tram trong file tram), roi
         `dock_cam.py quan_sat TRAM` (C1: camera dua mep tam lidar cach mat be 30 cm, vuong goc, giua marker)
    B→A: Nav2 toi diem cho HOME (lui 'pre' cua home trong file tram, khong co thi --pre_cam), roi
         `dock_goal.py` (Nav2 lai toi diem cho: da o do nen dat ngay, tiep can tinh theo AMCL 5 mm 0.5 do,
         AMCL cap nhat tai cho) = buoc ve HOME cua mission
    A, B lay tu file tram (--stations, bo trong: file tram cua ban do T1, nhu mission). Khong can --a --b.
    Cot them: t_tinh_s (thoi gian buoc tinh), ket_qua_tinh, lech_cuoi_mm / lech_cuoi_goc_do (AMCL so voi tu the
    tram / HOME sau buoc tinh). lech_dich_mm luc nay la sau Nav2, so voi DIEM CHO. t_s = Nav2 + buoc tinh.

  --tinh (29/12/2026): nhu --mission nhung cho dich BAT KY (--a, --b), khong camera: moi chang Nav2 toi diem cho
    lui --pre_cam (0.05 m) truoc dich, roi dock_goal.py tiep can tinh theo AMCL (5 mm, 0.5 do) toi dung dich.
    Dung cho bai chay thang va ve HOME. Cot ket qua giong --mission (t_tinh_s, ket_qua_tinh, lech_cuoi_*).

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
import shlex
import subprocess
import sys
import threading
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
       'thuoc_khe_mm', 'thuoc_ngang_mm', 'thuoc_goc_trai_mm', 'thuoc_goc_phai_mm',
       't_tinh_s', 'ket_qua_tinh', 'lech_cuoi_mm', 'lech_cuoi_goc_do', 'lech_duong_max_mm', 'lech_duong_rms_mm',
       'quang_nav2_m', 'quang_tinh_m']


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
                self.do['_duong'] = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
                self.do['_plan_dau'] = self.do['_duong']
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

    def _bam_duong(self, t):
        """29/12: 5 Hz, khoang cach tu the AMCL toi duong dau tien (polyline)."""
        d = self.do
        if d is None or '_duong' not in d or t - d.get('_t_bam', -1.0) < 0.2:
            return
        d['_t_bam'] = t
        T = self.tu_the()
        if T is None:
            return
        px, py = T[0], T[1]
        pts = d['_duong']
        best, dau = math.hypot(px - pts[0][0], py - pts[0][1]), 0.0
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            vx, vy = bx - ax, by - ay
            L2 = vx * vx + vy * vy
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
            dd = math.hypot(px - ax - u * vx, py - ay - u * vy)
            if dd < best:
                best, dau = dd, vx * (py - ay) - vy * (px - ax)     # > 0: xe ben TRAI duong (theo chieu di)
        lech = best if dau >= 0 else -best
        d.setdefault('_mau', []).append((round(t - self.t_bd, 2), round(px, 4), round(py, 4),
                                         round(math.degrees(T[2]), 2), round(lech * 1000, 1)))
        d['_bam_max'] = max(d.get('_bam_max', 0.0), best)
        d['_bam_ss'] = d.get('_bam_ss', 0.0) + best * best
        d['_bam_n'] = d.get('_bam_n', 0) + 1

    def _odom(self, m):
        t = self.now()
        self._bam_duong(t)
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
        self.cm = (self.cm[0], self.cm[1], t)      # 29/12: --mission cong tiep buoc tinh, khong tinh trung
        self.do['quang_nav2_m'] = round(self.do['quang_m'], 3)   # 30/12: quang odom rieng phan Nav2
        if self.do.get('_bam_n'):
            self.do['lech_duong_max_mm'] = round(self.do['_bam_max'] * 1000, 1)
            self.do['lech_duong_rms_mm'] = round(math.sqrt(self.do['_bam_ss'] / self.do['_bam_n']) * 1000, 1)
            self.do.pop('_duong', None)            # ngung lay mau (buoc tinh --mission khong tinh vao bam duong)
        # 29/12: sai so toi dich theo AMCL (cho 0.5 s cho TF moi nhat)
        self.wait(0.5)
        T = self.tu_the()
        if T is not None:
            self.do['lech_dich_mm'] = round(math.hypot(T[0] - dich[0], T[1] - dich[1]) * 1000, 1)
            self.do['lech_goc_do'] = round(math.degrees(math.atan2(math.sin(T[2] - dich[2]),
                                                                  math.cos(T[2] - dich[2]))), 2)
        return kq, t - t0


def ghi_quy_dao(d, nhan, luot, ten, thu_muc='~/ket_qua_do/quy_dao'):
    """29/12: ghi duong dau tien va tu the AMCL cua chang ra CSV de ve (ve_quy_dao.py)."""
    if not d.get('_plan_dau') and not d.get('_mau'):
        return None
    td = os.path.expanduser(thu_muc)
    os.makedirs(td, exist_ok=True)
    # 29/12: them gio chay vao ten: chay nhieu lan --n 1 cung nhan khong ghi de nhau
    f = os.path.join(td, f'{nhan or "chang"}_L{luot}_{time.strftime("%H%M%S")}_{"AB" if ten == "A→B" else "BA"}.csv')
    with open(f, 'w', newline='', encoding='utf-8') as fh:
        w = csv.writer(fh)
        w.writerow(['loai', 't_s', 'x_m', 'y_m', 'yaw_do', 'lech_mm'])
        for x, y in d.get('_plan_dau', []):
            w.writerow(['plan', '', round(x, 4), round(y, 4), '', ''])
        for m in d.get('_mau', []):
            w.writerow(['xe', *m])
    return f


def file_tram(duong):
    """29/12: file tram nhu mission: --stations, bo trong thi <ban do T1>_stations.yaml."""
    import yaml
    if not duong:
        try:
            with open(os.path.expanduser('~/maps/.ban_do_dang_chay'), encoding='utf-8') as fh:
                bd = fh.read().strip()
        except OSError:
            sys.exit('Khong biet ban do T1 (~/maps/.ban_do_dang_chay). Ghi ro --stations ~/maps/<ten>_stations.yaml')
        duong = (bd[:-5] if bd.endswith('.yaml') else bd) + '_stations.yaml'
    duong = os.path.expanduser(duong)
    with open(duong, encoding='utf-8') as fh:
        d = yaml.safe_load(fh) or {}
    print(f'File tram: {duong}')
    return d.get('tram', {})


def lui(p, d):
    """Diem cho: lui d (m) sau tu the p = (x, y, yaw rad), cung huong (nhu dock_goal.pre_pose 'thang')."""
    return p[0] - d * math.cos(p[2]), p[1] - d * math.sin(p[2]), p[2]


def chay_tinh(node, lenh, dau_hieu_dat, dau_hieu_loi, dat_truoc):
    """29/12: chay buoc tinh cua mission bang tien trinh con (dock_cam / dock_goal), in log co tien to, van spin
    node de dem STOP / SLOW. Tra ve (ket_qua, thoi gian s)."""
    print(f'[TINH] {" ".join(lenh)}')
    t0 = time.monotonic()
    env = dict(os.environ, PYTHONUNBUFFERED='1')
    pr = subprocess.Popen(lenh, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    dong = []

    def doc():
        for ln in pr.stdout:
            dong.append(ln)
            print('    | ' + ln.rstrip(), flush=True)

    th = threading.Thread(target=doc, daemon=True)
    th.start()
    try:
        while pr.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pr.terminate()
        raise
    th.join(timeout=2.0)
    t = time.monotonic() - t0
    out = ''.join(dong)
    # dock_cam: dong 'LOI: khong thay marker (lan k)' co the chi la lan thu lai → xet DAT truoc (co [C2] la C1 xong).
    # dock_goal: in 'KET QUA DOCK' ca khi LOI_TIEP_CAN → xet LOI truoc. Thu tu theo dau_hieu_dat[0] / tham so
    dat = any(x in out for x in dau_hieu_dat)
    loi = any(x in out for x in dau_hieu_loi)
    if dat_truoc and dat:
        kq = 'DAT'
    elif loi:
        kq = 'LOI'
    elif dat:
        kq = 'DAT'
    else:
        kq = 'KHONG_RO'
    print(f'[TINH] {kq} sau {t:.1f} s')
    return kq, t


def nhap_thuoc(kieu='tram', ten=''):
    """29/12: dung cho nguoi do thuoc. 2 so bat buoc + 2 so tuy chon (mm), ghi vao thuoc_khe_mm, thuoc_ngang_mm,
    thuoc_goc_trai_mm, thuoc_goc_phai_mm.
    kieu 'tram': khe (mep truoc tam lidar, giua xe → mat be), ngang (tam marker lech duong giua xe, + = sang trai),
                 [khe goc truoc TRAI / PHAI than xe → mat be] de tinh goc xe.
    kieu 'thang' (bai chay thang): doc (quang thuoc tu vach HOME toi cung 1 diem tren xe; ve HOME: xe lech vach
                 HOME bao nhieu, + = vuot qua), ngang (diem do lech duong vach, + = trai),
                 [khoang cach 2 goc truoc than xe toi 1 vach ngang] de tinh goc."""
    if kieu == 'thang':
        print(f'>>> DO THUOC {ten} (mm): doc (A→B: quang vach HOME → xe. B→A: lech so voi vach HOME, + vuot qua), '
              'lech ngang so voi duong vach (+ trai) [, 2 goc truoc than xe toi vach ngang]. Vd: 4925 12. Enter: bo qua')
    else:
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
    ap.add_argument('--mission', default='', metavar='TRAM',
                    help='29/12: chang nhu mission: A=home, B=TRAM tu file tram, Nav2 toi diem cho + buoc tinh')
    ap.add_argument('--tinh', action='store_true',
                    help='29/12: moi chang Nav2 toi diem cho (lui --pre_cam) roi dock_goal tiep can tinh toi dich')
    ap.add_argument('--stations', default='', help='file tram (bo trong: theo ban do T1, nhu mission)')
    ap.add_argument('--pre_cam', type=float, default=0.05, help='diem cho (m), nhu mission --pre (0.05): tram camera, va home neu file tram khong co pre rieng')
    ap.add_argument('--dock_args', default='--vmax_cam 0.14 --wmax_cam 0.35',
                    help='tham so them cho dock_cam.py quan_sat')
    ap.add_argument('--home_args', default='', help='tham so them cho dock_goal.py ve HOME')
    ap.add_argument('--do_thuoc', action='store_true',
                    help='29/12: sau moi chang A→B dung cho nhap so thuoc (khe, ngang [, khe 2 goc than xe], mm)')
    ap.add_argument('--thuoc_kieu', choices=['tram', 'thang'], default='tram',
                    help='tram: khe toi mat be. thang (bai chay thang): quang doc tu vach HOME, lech ngang so voi vach')
    ap.add_argument('--do_thuoc_ve', action='store_true', help='hoi so thuoc ca sau chang ve (B→A)')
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
    tinh = {}
    if a.mission:
        tram = file_tram(a.stations)
        if a.mission not in tram or 'home' not in tram:
            ap.error(f'File tram can muc {a.mission} va home (co: {", ".join(tram)})')
        st, hm = tram[a.mission], tram['home']
        p_st = (float(st['x']), float(st['y']), math.radians(float(st['yaw'])))
        p_hm = (float(hm['x']), float(hm['y']), math.radians(float(hm['yaw'])))
        pre_hm = float(hm.get('pre', a.pre_cam))     # nhu mission: 'pre' rieng cua home, khong co thi --pre (0.05)
        a.b = lui(p_st, a.pre_cam)
        a.a = lui(p_hm, pre_hm)
        tinh['A→B'] = (p_st, ['ros2', 'run', 'amm_base_description', 'dock_cam.py', 'quan_sat', a.mission]
                       + shlex.split(a.dock_args), ('[C2] Quan sat',), ('LOI', 'DUNG'), True)
        tinh['B→A'] = (p_hm, ['ros2', 'run', 'amm_base_description', 'dock_goal.py', f'{p_hm[0]}', f'{p_hm[1]}',
                              f'{math.degrees(p_hm[2])}', '--pre', f'{pre_hm}',
                              '--approach', str(hm.get('approach', 'thang'))] + shlex.split(a.home_args),
                       ('KET QUA DOCK',), ('DUNG:', 'Ngoai nguong kiem tra'), False)
        print(f'MISSION: tram {a.mission} ({p_st[0]:.3f}, {p_st[1]:.3f}, {st["yaw"]} do), diem cho lui {a.pre_cam} m | '
              f'HOME ({p_hm[0]:.3f}, {p_hm[1]:.3f}, {hm["yaw"]} do), diem cho lui {pre_hm} m')
    if a.thu_sau <= 0 and (a.a is None or a.b is None):
        ap.error('can --a va --b (hoac --thu_sau D, hoac --mission TRAM)')
    if a.tinh and not a.mission:
        def lenh_goal(p):
            return (['ros2', 'run', 'amm_base_description', 'dock_goal.py', f'{p[0]}', f'{p[1]}',
                     f'{math.degrees(p[2])}', '--pre', f'{a.pre_cam}', '--approach', 'thang']
                    + shlex.split(a.home_args))
        tinh['A→B'] = (a.b, lenh_goal(a.b), ('KET QUA DOCK',), ('DUNG:', 'Ngoai nguong kiem tra'), False)
        tinh['B→A'] = (a.a, lenh_goal(a.a), ('KET QUA DOCK',), ('DUNG:', 'Ngoai nguong kiem tra'), False)
        a.b, a.a = lui(a.b, a.pre_cam), lui(a.a, a.pre_cam)
        print(f'TINH: Nav2 toi diem cho lui {a.pre_cam} m, roi dock_goal toi dung dich (A, B)')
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
                if ten in tinh and kq.startswith('DAT'):
                    # 29/12 --mission: buoc tinh nhu mission, van dem STOP / SLOW vao chang nay
                    dich_cuoi, lenh, dau_dat, dau_loi, dat_truoc = tinh[ten]
                    kq_t, t_t = chay_tinh(node, lenh, dau_dat, dau_loi, dat_truoc)
                    node._dong_cm(node.now())
                    node.wait(0.5)
                    T = node.tu_the()
                    node.do.update(t_tinh_s=round(t_t, 1), ket_qua_tinh=kq_t,
                                   quang_tinh_m=round(node.do['quang_m'] - node.do['quang_nav2_m'], 3))
                    if T is not None:
                        node.do['lech_cuoi_mm'] = round(math.hypot(T[0] - dich_cuoi[0], T[1] - dich_cuoi[1]) * 1000, 1)
                        node.do['lech_cuoi_goc_do'] = round(math.degrees(math.atan2(
                            math.sin(T[2] - dich_cuoi[2]), math.cos(T[2] - dich_cuoi[2]))), 2)
                    t += t_t
                elif ten in tinh:
                    node.do.update(ket_qua_tinh='BO_QUA (Nav2 khong dat)')
                d = node.do
                node.do = None
                f_qd = ghi_quy_dao(d, a.nhan, luot, ten)
                if f_qd:
                    print(f'    quy dao: {f_qd}')
                row = dict(nhan=a.nhan, gio=time.strftime('%H:%M:%S'), luot=luot, chang=ten, t_s=round(t, 1),
                           ket_qua=kq, **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items() if k in COT})
                rows.append(row)
                print(f'[{luot} {ten}] {kq} {t:.1f} s | {d["quang_m"]:.2f} m | plan {d["n_plan"]} | '
                      f'STOP {d["n_stop"]} lan {d["t_stop_s"]:.1f} s (xoay {d["t_stop_xoay_s"]:.1f} s) | '
                      f'SLOW {d["t_slow_s"]:.1f} s | xoay {d["t_xoay_s"]:.1f} s | phuc hoi {d["n_phuc_hoi"]} | '
                      f'scan min {d["scan_min_m"]:.2f} m | doi chieu {d["n_dao_chieu"]} '
                      f'(tai cho {d["n_dao_tai_cho"]}) | go ket {d["n_go_ket"]} | duong dau {d["quang_plan_dau_m"]} m'
                      f' | lech dich {d["lech_dich_mm"]} mm {d["lech_goc_do"]} do'
                      f' | bam duong max {d.get("lech_duong_max_mm", "")} rms {d.get("lech_duong_rms_mm", "")} mm'
                      + (f' | TINH {d.get("ket_qua_tinh", "")} {d.get("t_tinh_s", "")} s, lech cuoi '
                         f'{d.get("lech_cuoi_mm", "")} mm {d.get("lech_cuoi_goc_do", "")} do' if ten in tinh else '')
                      + (f' ({d["dao_chieu"].strip()})' if d['dao_chieu'] else ''))
                # 29/12: hoi so thuoc SAU khi in ket qua AMCL (truoc: hoi truoc, nguoi do khong thay lech dich)
                if a.do_thuoc and (ten == 'A→B' or a.do_thuoc_ve):
                    row.update(nhap_thuoc(a.thuoc_kieu, ten))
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
