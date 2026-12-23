#!/usr/bin/env python3
"""Bang trang thai buoi quet ban do (23/12/2026): chay o 1 terminal rieng de quay minh chung qua trinh.

Hien, cap nhat moi giay:
  1. SLAM: slam_toolbox da chay chua, /map (kich thuoc, dien tich da biet), tan so /scan va /scan_loc,
     ti le diem lidar trung tay bi loc (log loc_scan_tay)
  2. Xe: vi tri tren ban do (TF map → base_footprint), quang da di, so lan SLAM chinh map → odom.
     Nhat ky chi ghi lan chinh >= --khep_cm 15 / --khep_do 3 (nghi khep vong), lan nho gom 60 s 1 dong
  3. Hoc tram: HOME, A, B doc tu ~/maps/<ten>_stations.yaml (hoc_tram.py ghi), kem goi y moi nhat cua
     hoc_tram (vd "Thay A nhung khe ... ngoai ...: lai gan hon")
  4. Luu ban do: cac file <ten>.yaml / .pgm / .posegraph / _keepout.yaml duoc ghi SAU khi bang nay bat dau
  5. Nhat ky moc thoi gian: SLAM kich hoat, ban do dau tien, hoc tram, khep vong, luu ban do.
     Ghi them ra ~/ket_qua_do/slam_<ten>_<ngay_gio>.txt

Chay (sau T1 amm_full.launch.py che_do:=quet ten:=...):
  ros2 run amm_base_description trang_thai_slam.py
  ros2 run amm_base_description trang_thai_slam.py --ten map_lab_c304
--ten bo trong: tu doc tu tien trinh hoc_tram.py dang chay (tham so --ten cua no).
Chi doc (khong gui lenh nao), chay / tat luc nao cung duoc.
"""

import argparse
import math
import os
import sys
import time
from collections import deque

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

XANH, VANG, DO, DAM, MO, HET = '\033[32m', '\033[33m', '\033[31m', '\033[1m', '\033[2m', '\033[0m'
OK, CHO, LOI = f'{XANH}✔{HET}', f'{VANG}…{HET}', f'{DO}✘{HET}'
NHAY_MAP_ODOM_M = 0.03          # map → odom doi hon chung nay (hoac 1 do) trong 1 s: dem la 1 lan SLAM chinh
NHAY_MAP_ODOM_DO = 1.0
# 23/12/2026 (xe that): SLAM chinh 3-13 cm vai giay 1 lan suot luc lai (bu truot banh mecanum), ghi het lam
# nhat ky ngap. Nhat ky chi ghi lan chinh >= --khep_cm / --khep_do (nghi khep vong), con lai gom 60 s 1 dong
TONG_HOP_S = 60.0


def ten_tu_hoc_tram():
    """Doc --ten tu dong lenh cua tien trinh hoc_tram.py dang chay (Linux /proc)."""
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                args = f.read().decode(errors='ignore').split('\0')
        except OSError:
            continue
        if any(x.endswith('hoc_tram.py') for x in args) and '--ten' in args:
            i = args.index('--ten')
            if i + 1 < len(args):
                return args[i + 1]
    return ''


def yaw_cua(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def gio(t):
    return time.strftime('%H:%M:%S', time.localtime(t))


class TrangThai(Node):
    def __init__(self, ten, thu_muc, khep_cm=15.0, khep_do=3.0):
        super().__init__('trang_thai_slam')
        self.khep_m, self.khep_do = khep_cm / 100.0, khep_do
        self.ten = ten
        self.base = os.path.join(os.path.expanduser(thu_muc), ten)
        self.t0 = time.time()
        os.makedirs(os.path.expanduser('~/ket_qua_do'), exist_ok=True)
        self.f_log = os.path.expanduser(f'~/ket_qua_do/slam_{ten}_{time.strftime("%Y%m%d_%H%M%S")}.txt')
        self.su_kien = []                           # (thoi gian, chuoi)
        self.da_bao = set()                         # moc chi ghi 1 lan

        self.map_info = None                        # (w, h, res, m2 da biet, m2 trong, t nhan)
        self.n_map = 0
        self.scan_t = {'/scan': deque(maxlen=60), '/scan_loc': deque(maxlen=60)}
        self.loc_dong = ''
        self.hoc_dong, self.hoc_t = '', 0.0
        self.pose = None
        self.quang = 0.0
        self.pose_cu = None
        self.mo_cu = None
        self.n_khep = 0                             # lan chinh lon (>= khep), ghi nhat ky
        self.n_chinh = 0                            # moi lan chinh >= 3 cm / 1 do
        self.chinh_max = 0.0
        self.gom = []                               # lan chinh nho chua tong hop (cm)
        self.t_gom = time.time()
        self.hoc_rosout = set()
        self.tram = {}
        self.tram_mtime = 0.0
        self.file_luu = {}

        q_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.cb_map, q_map)
        for tp in self.scan_t:
            self.create_subscription(LaserScan, tp, lambda _m, tp=tp: self.scan_t[tp].append(time.time()),
                                     qos_profile_sensor_data)
        self.create_subscription(Log, '/rosout', self.cb_rosout, QoSProfile(depth=200))
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.ghi(f'Bat dau theo doi buoi quet ban do {ten}')
        self.create_timer(1.0, self.tick)

    # ---------- nhat ky ----------
    def ghi(self, s, khoa=None):
        if khoa is not None:
            if khoa in self.da_bao:
                return
            self.da_bao.add(khoa)
        t = time.time()
        self.su_kien.append((t, s))
        try:
            with open(self.f_log, 'a', encoding='utf-8') as f:
                f.write(f'{gio(t)}  {s}\n')
        except OSError:
            pass

    # ---------- callback ----------
    def cb_map(self, m):
        d = np.asarray(m.data, dtype=np.int8)
        res = m.info.resolution
        biet = int(np.count_nonzero(d >= 0))
        trong = int(np.count_nonzero((d >= 0) & (d < 50)))
        self.map_info = (m.info.width, m.info.height, res, biet * res * res, trong * res * res, time.time())
        self.n_map += 1
        self.ghi(f'SLAM: nhan ban do dau tien ({m.info.width} x {m.info.height} o, {res * 100:.0f} cm/o)', 'map1')

    def cb_rosout(self, m):
        ten = m.name.split('.')[-1]
        if ten == 'loc_scan_tay':
            if m.msg.startswith('10 s:'):
                self.loc_dong = m.msg
            elif m.msg.startswith('Loc diem'):
                self.ghi('Loc diem lidar trung tay: da bat (/scan → /scan_loc)', 'loc')
        elif ten == 'hoc_tram':
            self.hoc_dong, self.hoc_t = m.msg, time.time()
            if m.msg.startswith('San sang'):
                self.ghi('Hoc tram: san sang (dung xe truoc be 1-2 s de hoc)', 'hoc_ss')
            elif m.msg.startswith('DA HOC TRAM'):
                self.ghi(m.msg)
                self.hoc_rosout.add(m.msg.split()[3] if len(m.msg.split()) > 3 else '')

    # ---------- kiem tra dinh ky ----------
    def doc_tf(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
            tr = t.transform
            p = (tr.translation.x, tr.translation.y, yaw_cua(tr.rotation))
            if self.pose_cu is not None:
                d = math.hypot(p[0] - self.pose_cu[0], p[1] - self.pose_cu[1])
                if d < 0.5:                         # bo buoc nhay (khoi dong / khep vong)
                    self.quang += d
            self.pose_cu = self.pose = p
        except TransformException:
            pass
        try:
            t = self.tf.lookup_transform('map', 'odom', Time())
            tr = t.transform
            mo = (tr.translation.x, tr.translation.y, yaw_cua(tr.rotation))
            if self.mo_cu is not None:
                dd = math.hypot(mo[0] - self.mo_cu[0], mo[1] - self.mo_cu[1])
                da = abs(math.degrees(math.atan2(math.sin(mo[2] - self.mo_cu[2]), math.cos(mo[2] - self.mo_cu[2]))))
                if dd > NHAY_MAP_ODOM_M or da > NHAY_MAP_ODOM_DO:
                    self.n_chinh += 1
                    self.chinh_max = max(self.chinh_max, dd * 100)
                    if dd >= self.khep_m or da >= self.khep_do:
                        self.n_khep += 1
                        self.ghi(f'SLAM chinh LON map → odom: {dd * 100:.1f} cm, {da:.1f} do (nghi khep vong)')
                    else:
                        self.gom.append(dd * 100)
            self.mo_cu = mo
            if time.time() - self.t_gom >= TONG_HOP_S:
                if self.gom:
                    self.ghi(f'SLAM chinh nho {len(self.gom)} lan trong {TONG_HOP_S:.0f} s qua, '
                             f'lon nhat {max(self.gom):.1f} cm (bu truot banh, binh thuong)')
                self.gom, self.t_gom = [], time.time()
        except TransformException:
            pass

    def doc_tram(self):
        f = self.base + '_stations.yaml'
        try:
            mt = os.path.getmtime(f)
        except OSError:
            return
        if mt == self.tram_mtime:
            return
        self.tram_mtime = mt
        try:
            with open(f, encoding='utf-8') as fh:
                self.tram = (yaml.safe_load(fh) or {}).get('tram', {}) or {}
        except (OSError, yaml.YAMLError):
            return
        for n in ('A', 'B'):
            if n in self.tram and n not in self.hoc_rosout:     # chi khi lo mat dong DA HOC TRAM
                self.ghi(f'Tram {n} co trong file tram', f'tram_{n}')

    def doc_file_luu(self):
        for duoi in ('.yaml', '.pgm', '.posegraph', '_keepout.yaml'):
            try:
                mt = os.path.getmtime(self.base + duoi)
            except OSError:
                continue
            if mt >= self.t0 - 1.0 and duoi not in self.file_luu:
                self.file_luu[duoi] = mt
                self.ghi(f'Luu ban do: da ghi {self.ten}{duoi}')
        if '.yaml' in self.file_luu and '.pgm' in self.file_luu:
            self.ghi(f'LUU BAN DO XONG: {self.base}.yaml', 'luu')

    def tick(self):
        names = set(self.get_node_names())
        if 'slam_toolbox' in names:
            self.ghi('SLAM: slam_toolbox da kich hoat', 'slam')
        if self.hz('/scan_loc') > 5.0:            # dong 'Loc diem' co the in truoc khi bang nay chay
            self.ghi('Loc diem lidar trung tay: /scan_loc dang phat', 'loc')
        self.doc_tf()
        self.doc_tram()
        self.doc_file_luu()
        self.ve(names)

    # ---------- ve bang ----------
    def hz(self, tp):
        now = time.time()
        n = sum(1 for t in self.scan_t[tp] if now - t <= 2.0)
        return n / 2.0

    def ve(self, names):
        now = time.time()
        chay = int(now - self.t0)
        L = [f'{DAM}AMM — QUET BAN DO {self.ten}{HET}   {gio(now)}   theo doi {chay // 60:02d}:{chay % 60:02d}', '']

        L.append(f'{DAM}1. SLAM{HET}')
        slam_ok = 'slam_toolbox' in names
        L.append(f'  {OK if slam_ok else LOI} slam_toolbox {"dang chay" if slam_ok else "CHUA CHAY"}')
        if self.map_info:
            w, h, res, biet, trong, tm = self.map_info
            L.append(f'  {OK} Ban do {w} x {h} o ({w * res:.1f} x {h * res:.1f} m) | da biet {biet:.1f} m² | '
                     f'trong {trong:.1f} m² | cap nhat {now - tm:.0f} s truoc ({self.n_map} lan)')
        else:
            L.append(f'  {CHO} Chua nhan /map')
        h1, h2 = self.hz('/scan'), self.hz('/scan_loc')
        L.append(f'  {OK if h1 > 5 else LOI} /scan {h1:.1f} Hz   {OK if h2 > 5 else LOI} /scan_loc {h2:.1f} Hz')
        if self.loc_dong:
            L.append(f'  {MO}loc_scan_tay: {self.loc_dong}{HET}')
        L.append('')

        L.append(f'{DAM}2. XE{HET}')
        if self.pose:
            x, y, yw = self.pose
            L.append(f'  Vi tri ({x:+.2f}, {y:+.2f}) m, huong {math.degrees(yw):+.0f}° | da di {self.quang:.1f} m | '
                     f'SLAM chinh {self.n_chinh} lan (lon nhat {self.chinh_max:.0f} cm), '
                     f'nghi khep vong {self.n_khep} lan')
        else:
            L.append(f'  {CHO} Chua co TF map → base_footprint')
        L.append('')

        L.append(f'{DAM}3. HOC TRAM{HET}   ({self.base}_stations.yaml)')
        for n in ('home', 'A', 'B'):
            s = self.tram.get(n)
            if s and 'x' in s:
                viec = s.get('viec') or ('goc ban do' if n == 'home' else '')
                luu = str(s.get('luu', ''))[:16]
                L.append(f'  {OK} {n:<4} ({s["x"]:+.2f}, {s["y"]:+.2f}, {float(s["yaw"]):+.0f}°) '
                         f'{viec:<9} {MO}{luu}{HET}')
            else:
                L.append(f'  {CHO} {n:<4} chua hoc')
        if self.hoc_dong:
            L.append(f'  {MO}hoc_tram ({now - self.hoc_t:.0f} s truoc): {self.hoc_dong[:110]}{HET}')
        L.append('')

        L.append(f'{DAM}4. LUU BAN DO{HET}')
        for duoi in ('.yaml', '.pgm', '.posegraph', '_keepout.yaml'):
            if duoi in self.file_luu:
                L.append(f'  {OK} {self.ten}{duoi:<14} {gio(self.file_luu[duoi])}')
            else:
                L.append(f'  {CHO} {self.ten}{duoi:<14} chua luu')
        L.append('')

        L.append(f'{DAM}5. NHAT KY{HET}   ({self.f_log})')
        for t, s in self.su_kien[-10:]:
            L.append(f'  {gio(t)}  {s[:120]}')
        sys.stdout.write('\033[H\033[J' + '\n'.join(L) + '\n')
        sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser(description='Bang trang thai buoi quet ban do (SLAM, hoc tram, luu)')
    ap.add_argument('--ten', default='', help='ten ban do. Bo trong: lay tu hoc_tram.py dang chay')
    ap.add_argument('--thu_muc', default='~/maps')
    ap.add_argument('--khep_cm', type=float, default=15.0,
                    help='SLAM chinh map → odom >= chung nay (cm) trong 1 s: ghi nhat ky (nghi khep vong)')
    ap.add_argument('--khep_do', type=float, default=3.0, help='nhu --khep_cm, theo goc (do)')
    a, ros_args = ap.parse_known_args()
    ten = a.ten or ten_tu_hoc_tram()
    if not ten:
        sys.exit('Khong thay hoc_tram.py dang chay. Chay T1 che_do:=quet truoc, hoac them --ten <ten ban do>')
    rclpy.init(args=ros_args)
    node = TrangThai(ten, a.thu_muc, a.khep_cm, a.khep_do)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ghi('Ket thuc theo doi')
        print(f'\nNhat ky: {node.f_log}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
