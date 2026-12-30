#!/usr/bin/env python3
"""Phat hien xe bi NHAC len, tu dinh vi lai khi xe duoc dat xuong o HOME.

Van de (03/12/2026): bung xe di noi khac, AMCL van tin xe o cho cu (banh khong quay nen odometry
bao dung yen, AMCL khong cap nhat, cac hat van don o vi tri cu). Quyet dinh: chi dinh vi lai o MOT
diem home co dinh (ban do dung tu home nen home = goc ban do 0, 0, 0°). Trong nha, ghe ban hay bi doi
cho nen dinh vi o diem tuy y khong dang tin.

Trang thai:
  NORMAL     xe tren san, ghi nho goc nghieng nen (roll, pitch)
  LIFTED     roll/pitch lech nen > tilt_deg, hoac (xe dung yen va) gia toc lech g > accel_dev.
             → TAT DONG CO (/base_bridge/enable false), vi tri AMCL coi nhu khong tin duoc
  CHECKING   goc nghieng ve lai nen va on dinh settle_s giay: thu gia thuyet "xe dang o home".
             Cham diem khop vong quet voi ban do quanh home (± search_xy m, ± search_yaw_deg)
  NOT_HOME   diem khop < match_min: bao "dat xe ve home", thu lai moi recheck_s giay
  RELOCALIZING  khop: gui /initialpose tai vi tri tot nhat quanh home, goi AMCL cap nhat tai cho 3 lan,
          doi AMCL xu ly (reloc_wait_s), doc lai vi tri AMCL, cham diem, ve NORMAL.
          KHONG tu bat lai dong co: nguoi bat bang lenh enable.

GIAM TAI (09/12/2026, lan 2): lift_home con 26 % CPU tren Pi 5. Moi goi tin rclpy phai giai ma
thanh doi tuong Python, ton nhieu hon ca phan tinh. Truoc: 4 luong 50 Hz (euler, imu, odom) + scan 7 Hz.
  Bo /imu/euler_deg: goc nghieng tinh tu gia toc trong /imu/data_raw (loc thong thap tilt_tau s).
  /imu/data_raw va odom nhan dang raw (khong giai ma), chi giai ma 1 trong imu_decim / odom_decim goi.
  Vong lap 20 → 10 Hz. So goi phai giai ma: khoang 157 → 42 moi giay.

LOP KIEM CHUNG BANG LIDAR (03/12/2026). IMU chi bat duoc khi nhac NGHIENG > tilt_deg: nhac thang,
day truot, hoac AMCL bam nham deu lot. Khi NORMAL va xe dung yen, moi check_period giay cham diem
khop tai CHINH vi tri AMCL dang tin. Diem < lost_min lien tuc lost_s giay: vi tri AMCL sai → LOST:
tat dong co, xu ly nhu bi nhac (cho dat ve home). AMCL bam dung cho moi (diem cao) thi khong bao.
Lop nay KHONG tinh ra vi tri moi, chi kiem chung vi tri AMCL dung hay sai.
Nguong (do tren xe that 03/12/2026, ghe da doi cho so voi ban do):
  o home 73 %, o cho khac 17 den 26 %  → match_min 0.50 (dinh vi lai o home), lost_min 0.40

Diem khop = ti le tia lidar (0.15 den 8 m) co diem cuoi cach o chiem cho tren ban do <= match_tol m.
Tim 2 buoc (thu mo phong 03/12/2026: buoc 5 cm voi dung sai 10 cm cho nhieu vi tri cung 100 %):
  tho  ± search_xy (buoc 5 cm), ± search_yaw_deg (buoc 2.5°), cham voi dung sai match_tol
  tinh ± 5 cm (buoc 1 cm), ± 2.5° (buoc 0.5°) quanh diem tho, cham voi dung sai 1 o ban do (5 cm)

CACH D, CHAM "TIA XUYEN TUONG" (30/12/2026, tham so lost_mode, MAC DINH 'cu' = nhu truoc).
Van de: TN2 (Nav2 chay thang 5 m co thung vat can, ban do tach ghe) xe dung yen o dich, diem khop
duoi 40 % lien tuc → LOST → tat dong co, du xe KHONG bi doi cho. Nguyen nhan: tia lidar cham vat
moi (thung, chan ghe da xoa khoi ban do) khong trung o chiem cho nao nen bi tinh la "khong khop".
Y tuong: tia cham vat GAN HON tuong tren ban do la vat moi, khong chung minh gi. Chi tia XUYEN QUA
o ma ban do la tuong (ban do bao co tuong, lidar thay xa hon) moi mau thuan voi vi tri AMCL.
  khop  = tia co diem cuoi trung o chiem cho (noi rong match_tol), khong xuyen tuong
  xuyen = tia di qua o chiem cho (ban do goc, khong noi rong) truoc diem cuoi hon xuyen_bo_m
  D     = khop / (khop + xuyen). Tia ngan vao vung trong (vat moi) va tia ra ngoai ban do: khong tinh
  Xe bi doi cho that: khoang mot nua so tia dai hon ban do du doan → xuyen nhieu → D thap.
lost_mode:
  cu     (mac dinh) quyet dinh bang diem khop cu, nhu truoc 30/12
  ghi    lop lidar KHONG tat dong co (IMU van bat nhac). Tinh ca diem cu va D moi lan kiem tra
         khi xe dung yen, ghi CSV (lift_csv) va bao 1 dong moi lan "cach cu se tat dong co"
  xuyen  chi khi diem cu < lost_min moi tinh D (luc binh thuong khong ton gi). Tat dong co khi
         diem cu < lost_min VA D < xuyen_min lien tuc lost_s giay. Bang chung (khop + xuyen) it hon
         bang_chung_min tia: khong ket luan
'xuyen' chi tat dong co khi CA HAI cach deu bao sai, nen khong bao gio tat nhieu hon 'cu'.
Mo phong tren map_lab_c304 (30/12/2026, quet gia lap 360 tia, thung + chan ghe khong co trong ban do):
  AMCL dung vi tri: D 100 % o moi canh (diem cu 24 den 48 %, cach cu bao nham khi < 40 %)
  AMCL sai 0.5 m / 20° / 1 m + 45°: D 13 den 48 %. Sai 0.3 m hoac 1 m doc hanh lang co nhieu vat moi:
  D 84 den 99 %, KHONG bat duoc (vat moi che tuong nen it bang chung)
  → xuyen_min 0.80 lay tu mo phong, CHUA do tren xe that: chay 'ghi' truoc de lay so that.

Chay (can AMCL dang chay: localization.launch.py, va IMU wit_imu tren xe that):
  ros2 run amm_base_description lift_home.py
Theo doi (terminal rieng, mo luc nao cung duoc, khong anh huong khoi dong):
  ros2 run amm_base_description lift_monitor.py
  (hoac: ros2 topic echo /lift_home/status std_msgs/msg/String)
Dinh vi lai ve home bang tay (vd luc moi bat, hoac thu tren mo phong):
  ros2 service call /lift_home/relocalize std_srvs/srv/Trigger
Luu vi tri AMCL hien tai lam home (xe dang dung DUNG o home), ghi ~/.ros/amm_home_pose.yaml:
  ros2 run amm_base_description lift_home.py --save
"""

import math
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_msgs.msg import TFMessage

HOME_FILE = Path.home() / '.ros' / 'amm_home_pose.yaml'
G = 9.81


def cham_xuyen(occ, dil, res, ox, oy, x, y, yaw_deg, lidar_xy, goc, r, dau, bo, bang_chung_min):
    """Cach D (30/12/2026). occ: o chiem cho ban do goc, dil: noi rong match_tol (nhu score()).
    goc, r: goc tia trong base_footprint va do dai (m). Tra ve (D, khop, xuyen, so tia)."""
    h, w = occ.shape
    n = len(r)
    if n == 0:
        return (None, 0, 0, 0)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    lx, ly = lidar_xy
    px, py = x + c * lx - s * ly, y + s * lx + c * ly          # tam lidar trong map
    th = math.radians(yaw_deg) + goc.astype(np.float64)
    ct, st = np.cos(th), np.sin(th)
    # Diem cuoi: khop neu trung vung noi rong
    ex, ey = px + ct * r, py + st * r
    i = np.floor((ex - ox) / res).astype(np.int64)
    j = np.floor((ey - oy) / res).astype(np.int64)
    ins = (i >= 0) & (i < w) & (j >= 0) & (j < h)
    hit = np.zeros(n, dtype=bool)
    hit[ins] = dil[j[ins], i[ins]]
    # Xuyen: doan tu dau den (r - bo) di qua o chiem cho cua ban do goc. Buoc nua o
    d = np.arange(dau, float(r.max()), res / 2.0)
    if len(d) == 0:
        xuyen = np.zeros(n, dtype=bool)
    else:
        m = d[None, :] < (r[:, None] - bo)
        ii = np.floor((px + ct[:, None] * d[None, :] - ox) / res).astype(np.int64)
        jj = np.floor((py + st[:, None] * d[None, :] - oy) / res).astype(np.int64)
        m &= (ii >= 0) & (ii < w) & (jj >= 0) & (jj < h)
        np.clip(ii, 0, w - 1, out=ii)
        np.clip(jj, 0, h - 1, out=jj)
        xuyen = (occ[jj, ii] & m).any(axis=1)
    khop = int((hit & ~xuyen).sum())
    nx = int(xuyen.sum())
    D = khop / (khop + nx) if khop + nx >= bang_chung_min else None
    return (D, khop, nx, n)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


# ── TF tinh, khong dung TransformListener ──
# 09/12/2026: lift_home ton 32 % CPU tren Pi 5 khi chay cung Nav2. Phan nang nhat la TransformListener
# Python (luong rieng, giai ma MOI goi /tf: EKF, AMCL, robot_state_publisher). Node chi can 2 bien doi:
#   lidar trong base_footprint: CO DINH → doc 1 lan tu /tf_static
#   xe trong map: /amcl_pose (AMCL phat moi lan cap nhat, tuc sau moi 5 cm hoac 2.9°) cong them doan
#     odom (EKF) tu luc AMCL cap nhat toi gio. Giong TF map → base_footprint ma khong can TF
def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _qrot(q, v):
    x, y, z, _ = _qmul(_qmul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def _compose(a, b):
    """a: T_parent_mid, b: T_mid_child → T_parent_child. T = ((x, y, z), (qx, qy, qz, qw))."""
    r = _qrot(a[1], b[0])
    return ((a[0][0] + r[0], a[0][1] + r[1], a[0][2] + r[2]), _qmul(a[1], b[1]))


def _inverse(a):
    qi = (-a[1][0], -a[1][1], -a[1][2], a[1][3])
    t = _qrot(qi, a[0])
    return ((-t[0], -t[1], -t[2]), qi)


def static_chain(edges, target, source):
    """T_target_source tu cac canh tinh {child: (parent, T_parent_child)}. None neu khong noi duoc."""
    def to_root(f):
        T, seen = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)), {f: None}
        path = {f: T}
        while f in edges:
            parent, Tpc = edges[f]
            T = _compose(Tpc, T)
            f = parent
            if f in path:
                return None
            path[f] = T
        return path            # {to tien: T_totien_source}
    ps, pt = to_root(source), to_root(target)
    if ps is None or pt is None:
        return None
    for anc, T_anc_src in ps.items():
        if anc in pt:
            return _compose(_inverse(pt[anc]), T_anc_src)
    return None


def yaw_q(q):
    return math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]))


class LiftHome(Node):
    def __init__(self):
        super().__init__('lift_home')
        p = self.declare_parameter
        # Home mac dinh = goc ban do (ban do dung tu home). ~/.ros/amm_home_pose.yaml (--save) ghi de
        self.home = [p('home_x', 0.0).value, p('home_y', 0.0).value, p('home_yaw_deg', 0.0).value]
        self.tilt_deg = p('tilt_deg', 5.0).value          # lech roll/pitch coi la bi nhac
        self.accel_dev = p('accel_dev', 3.0).value        # m/s², lech |a| so voi g khi dung yen
        self.lift_hold = p('lift_hold_s', 0.2).value      # dieu kien nhac phai keo dai
        self.settle_tilt = p('settle_tilt_deg', 2.0).value
        self.settle_s = p('settle_s', 1.0).value          # dat xuong on dinh bao lau thi kiem tra
        self.match_tol = p('match_tol', 0.10).value       # m
        self.match_min = p('match_min', 0.50).value       # khop toi thieu de dinh vi lai o home
        self.lost_min = p('lost_min', 0.40).value         # khop tai vi tri AMCL duoi muc nay: vi tri sai
        self.lost_s = p('lost_s', 2.0).value              # ... lien tuc bao lau
        self.check_period = p('check_period', 1.0).value  # s, chu ky kiem chung bang lidar
        self.check_grace = p('check_grace_s', 5.0).value  # s, cho AMCL on dinh (luc bat, sau dinh vi lai)
        self.search_xy = p('search_xy', 0.10).value       # m, tim quanh home (dat tay khong chinh xac)
        self.search_yaw = p('search_yaw_deg', 10.0).value
        self.recheck_s = p('recheck_s', 2.0).value
        self.reloc_wait_s = p('reloc_wait_s', 2.5).value  # doi AMCL xu ly vong quet sau initialpose
        self.odom_topic = p('odom_topic', '/odometry/filtered').value
        self.disable_motors = p('disable_motors', True).value
        self.imu_decim = max(1, int(p('imu_decim', 2).value))    # 50 Hz → 25 Hz
        self.odom_decim = max(1, int(p('odom_decim', 5).value))  # 50 Hz → 10 Hz
        self.tilt_tau = p('tilt_tau', 0.2).value          # s, loc gia toc truoc khi tinh goc nghieng
        # Cach D (30/12/2026, moi them, mac dinh 'cu' giu hanh vi cu). Xem docstring dau file
        self.lost_mode = str(p('lost_mode', 'cu').value).strip().lower()
        if self.lost_mode not in ('cu', 'ghi', 'xuyen'):
            self.get_logger().warn(f'lost_mode "{self.lost_mode}" khong hop le, dung "cu"')
            self.lost_mode = 'cu'
        self.xuyen_min = p('xuyen_min', 0.80).value       # D duoi muc nay: vi tri sai (mo phong 30/12, chua do xe that)
        self.xuyen_bo = p('xuyen_bo_m', 0.25).value       # m, bo doan cuoi tia (tia cheo sat tuong)
        self.xuyen_dau = p('xuyen_dau_m', 0.10).value     # m, bo doan dau tia (than xe)
        self.bang_chung_min = int(p('bang_chung_min', 30).value)
        csv_p = str(p('lift_csv', '').value).strip()
        if not csv_p and self.lost_mode != 'cu':
            csv_p = '~/ket_qua_do/lift_lidar.csv'
        self.csv_path = Path(csv_p).expanduser() if csv_p else None
        self._load_home_file()

        self.state = 'NORMAL'
        self.base = None              # (roll, pitch) nen
        self.tilt = None              # (roll, pitch) hien tai
        self.acc_dev_now = 0.0
        self.moving = False
        self.lift_since = None
        self.settle_since = None
        self.next_check = 0.0
        self.scan = None
        self.grid = None              # (mask noi rong match_tol, res, ox, oy, w, h)
        self.grid_fine = None         # mask noi rong 1 o, dung cho buoc tim tinh
        self.reloc = None             # dang dinh vi lai: {'t0', 'best', 'sent'}
        self.lidar_tf = None          # (x, y, yaw) lidar_link trong base_footprint
        self.dev_now = None           # do lech nghieng hien tai (do), None: chua co IMU
        self.score_now = None         # diem khop tai vi tri AMCL (lan kiem chung gan nhat)
        self.lost_since = None
        self.cu_since = None          # diem cu < lost_min tu luc nao (de bao 'ghi' / 'xuyen')
        self.cu_bao = False           # da bao 1 lan cho dot nay chua
        self.d_now = None             # D (cach xuyen) lan tinh gan nhat
        self.occ = None               # o chiem cho ban do goc (khong noi rong), cho cach D
        self.scan_tia = None          # (goc tia trong base_footprint, do dai) cho cach D
        self.next_lidar = 0.0
        self.grace_until = time.monotonic() + self.check_grace

        self.static_edges = {}        # {child: (parent, T)} tu /tf_static
        self.amcl = None              # (x, y, yaw rad) tu /amcl_pose
        self.amcl_odom = None         # vi tri odom (EKF) dung luc AMCL cap nhat
        self.odom_hist = deque(maxlen=150)   # (t, x, y, yaw) odom 10 Hz, khoang 15 s
        self.n_imu = 0
        self.n_odom = 0
        self.acc_f = None             # gia toc da loc (x, y, z)
        self.acc_t = None
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.sub_static = self.create_subscription(TFMessage, '/tf_static', self._on_tf_static, static_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, map_qos)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        # raw=True: nhan bytes, chi giai ma 1 trong N goi (_on_imu_raw, _on_odom_raw)
        self.create_subscription(Imu, '/imu/data_raw', self._on_imu_raw, qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom_raw, 10, raw=True)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.pub_state = self.create_publisher(String, '~/state', 10)
        # Cho lift_monitor.py: 1 dong trang thai moi giay, va tung su kien
        self.pub_status = self.create_publisher(String, '~/status', 10)
        self.pub_event = self.create_publisher(String, '~/event', 10)
        self.cli_nomotion = self.create_client(Empty, '/request_nomotion_update')
        self.cli_enable = self.create_client(SetBool, '/base_bridge/enable')
        self.create_service(Trigger, '~/relocalize', self._srv_relocalize)
        self.create_timer(0.1, self._tick)
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info(
            f'Home = ({self.home[0]:.3f}, {self.home[1]:.3f}, {self.home[2]:.1f}°). '
            f'Nhac: nghieng > {self.tilt_deg}° hoac |a - g| > {self.accel_dev} m/s². '
            f'Dinh vi lai o home khi khop >= {self.match_min * 100:.0f} %. '
            f'Vi tri sai khi khop < {self.lost_min * 100:.0f} % trong {self.lost_s:.0f} s')
        if self.lost_mode != 'cu':
            self.get_logger().warn(
                f'lost_mode = {self.lost_mode}: '
                + ('lop lidar CHI GHI, khong tat dong co' if self.lost_mode == 'ghi' else
                   f'tat dong co khi khop < {self.lost_min * 100:.0f} % VA D < {self.xuyen_min * 100:.0f} %')
                + (f'. CSV: {self.csv_path}' if self.csv_path else ''))

    def _load_home_file(self):
        if HOME_FILE.exists():
            d = yaml.safe_load(HOME_FILE.read_text()) or {}
            self.home = [float(d.get('x', 0.0)), float(d.get('y', 0.0)), float(d.get('yaw_deg', 0.0))]
            self.get_logger().info(f'Doc home tu {HOME_FILE}')

    # ── du lieu vao ──
    def _on_map(self, m):
        w, h, res = m.info.width, m.info.height, m.info.resolution
        occ = np.array(m.data, dtype=np.int16).reshape(h, w) >= 65
        # Noi rong o chiem cho them match_tol: tia nao roi vao vung nay coi la khop
        k = max(1, int(round(self.match_tol / res)))
        pad = np.pad(occ, k)
        dil = np.zeros_like(occ)
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                if dx * dx + dy * dy <= k * k:
                    dil |= pad[k + dy:k + dy + h, k + dx:k + dx + w]
        o = m.info.origin.position
        self.grid = (dil, res, o.x, o.y, w, h)
        self.occ = occ
        fine = np.zeros_like(occ)
        pad1 = np.pad(occ, 1)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                fine |= pad1[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
        self.grid_fine = fine
        self.get_logger().info(f'Nhan ban do {w} x {h} o, {res} m/o')

    def _on_tf_static(self, m):
        for t in m.transforms:
            tr, q = t.transform.translation, t.transform.rotation
            self.static_edges[t.child_frame_id] = (t.header.frame_id, ((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w)))

    def _on_amcl(self, m):
        p = m.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        # Vi tri odom tai thoi diem AMCL cap nhat (mau gan nhat). Stamp 0 hoac khong co lich su: mau moi nhat
        if self.odom_hist:
            self.amcl_odom = min(self.odom_hist, key=lambda h: abs(h[0] - t))[1:] if t > 0 else self.odom_hist[-1][1:]
        else:
            self.amcl_odom = None

    def _on_scan(self, m):
        if self.lidar_tf is None:
            T = static_chain(self.static_edges, 'base_footprint', m.header.frame_id)
            if T is None:
                return
            self.lidar_tf = (T[0][0], T[0][1], yaw_q(T[1]))
            self.get_logger().info(f'Lidar {m.header.frame_id} trong base_footprint (tu /tf_static): '
                                   f'({self.lidar_tf[0]:.3f}, {self.lidar_tf[1]:.3f}, '
                                   f'{math.degrees(self.lidar_tf[2]):.1f}°)')
        r = np.asarray(m.ranges, dtype=np.float32)
        a = m.angle_min + np.arange(len(r), dtype=np.float32) * m.angle_increment
        ok = np.isfinite(r) & (r >= max(0.15, m.range_min)) & (r <= min(8.0, m.range_max))
        lx, ly, lyaw = self.lidar_tf
        # Diem cuoi trong khung base_footprint
        self.scan = (lx + r[ok] * np.cos(a[ok] + lyaw), ly + r[ok] * np.sin(a[ok] + lyaw))
        self.scan_tia = (a[ok] + lyaw, r[ok])

    def _on_imu_raw(self, data):
        self.n_imu += 1
        if self.n_imu % self.imu_decim == 0:
            self._on_imu(deserialize_message(data, Imu))

    def _on_odom_raw(self, data):
        self.n_odom += 1
        if self.n_odom % self.odom_decim == 0:
            self._on_odom(deserialize_message(data, Odometry))

    def _on_imu(self, m):
        a = m.linear_acceleration
        ax, ay, az = a.x, a.y, a.z
        self.acc_dev_now = abs(math.sqrt(ax * ax + ay * ay + az * az) - G)
        # Goc nghieng tu huong trong luc (gia toc da loc). Thay /imu/euler_deg cua module.
        # Module gan up (truc z huong xuong) thi roll quanh ±180°: chi dung do lech so voi nen (wrap_deg)
        now = time.monotonic()
        if self.acc_f is None:
            self.acc_f = (ax, ay, az)
        else:
            k = 1.0 - math.exp(-min(now - self.acc_t, 0.5) / self.tilt_tau)
            f = self.acc_f
            self.acc_f = (f[0] + k * (ax - f[0]), f[1] + k * (ay - f[1]), f[2] + k * (az - f[2]))
        self.acc_t = now
        fx, fy, fz = self.acc_f
        self.tilt = (math.degrees(math.atan2(fy, fz)), math.degrees(math.atan2(-fx, math.hypot(fy, fz))))

    def _on_odom(self, m):
        pp = m.pose.pose
        self.odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                               pp.position.x, pp.position.y, yaw_of(pp.orientation)))
        v = m.twist.twist
        self.moving = math.hypot(v.linear.x, v.linear.y) > 0.01 or abs(v.angular.z) > 0.03

    # ── cham diem khop ──
    def score(self, x, y, yaw_deg, fine=False):
        """Ti le tia lidar khop ban do khi xe dat tai (x, y, yaw) trong khung map."""
        if self.grid is None or self.scan is None or len(self.scan[0]) < 30:
            return None
        dil, res, ox, oy, w, h = self.grid
        if fine:
            dil = self.grid_fine
        c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        bx, by = self.scan
        mx = x + c * bx - s * by
        my = y + s * bx + c * by
        i = np.floor((mx - ox) / res).astype(np.int64)
        j = np.floor((my - oy) / res).astype(np.int64)
        inside = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        hit = np.zeros(len(mx), dtype=bool)
        hit[inside] = dil[j[inside], i[inside]]
        return float(hit.mean())

    def score_xuyen(self, x, y, yaw_deg):
        """Cach D: (D, so khop, so xuyen, so tia). D None khi bang chung it hon bang_chung_min."""
        if self.grid is None or self.occ is None or self.scan_tia is None or self.lidar_tf is None:
            return None
        dil, res, ox, oy, w, h = self.grid
        return cham_xuyen(self.occ, dil, res, ox, oy, x, y, yaw_deg, self.lidar_tf[:2],
                          self.scan_tia[0], self.scan_tia[1], self.xuyen_dau, self.xuyen_bo,
                          self.bang_chung_min)

    def best_near_home(self):
        """Tim (x, y, yaw) quanh home co diem khop cao nhat. Dat xe bang tay khong chinh xac."""
        hx, hy, hyaw = self.home
        best, best_key = (-1.0, hx, hy, hyaw), None
        for dx in np.linspace(-self.search_xy, self.search_xy, 5):
            for dy in np.linspace(-self.search_xy, self.search_xy, 5):
                for dyaw in np.arange(-self.search_yaw, self.search_yaw + 0.01, 2.5):
                    sc = self.score(hx + dx, hy + dy, hyaw + dyaw)
                    if sc is None:
                        continue
                    # Cung diem khop (lam tron 1 %): uu tien vi tri gan home hon
                    key = (round(sc, 2), -(dx * dx + dy * dy) - (dyaw / 100.0) ** 2)
                    if best_key is None or key > best_key:
                        best_key = key
                        best = (sc, float(hx + dx), float(hy + dy), float(hyaw + dyaw))
        if best[0] < 0 or self.grid_fine is None:
            return best
        # Buoc tinh quanh diem tho: dung sai 1 o, buoc 1 cm va 0.5°
        sc0, cx, cy, cyaw = best
        fbest, fkey = (cx, cy, cyaw), None
        for dx in np.arange(-0.05, 0.0501, 0.01):
            for dy in np.arange(-0.05, 0.0501, 0.01):
                for dyaw in np.arange(-2.5, 2.51, 0.5):
                    sf = self.score(cx + dx, cy + dy, cyaw + dyaw, fine=True)
                    if sf is not None and (fkey is None or sf > fkey):
                        fkey, fbest = sf, (float(cx + dx), float(cy + dy), float(cyaw + dyaw))
        return (sc0, *fbest)

    # ── hanh dong ──
    def _event(self, msg, warn=False):
        """Ghi log va phat len ~/event cho lift_monitor.py."""
        # rclpy cam cung 1 dong code ghi log lan info lan warn ("Logger severity cannot be changed
        # between calls", crash tren xe that 03/12/2026): tach 2 dong rieng
        if warn:
            self.get_logger().warn(msg)
        else:
            self.get_logger().info(msg)
        self.pub_event.publish(String(data=('! ' if warn else '  ') + msg))

    def _set_state(self, st, msg=None, warn=False):
        if st != self.state:
            self.state = st
            self._publish_state()
        if msg:
            self._event(msg, warn)

    def _publish_state(self):
        self.pub_state.publish(String(data=self.state))
        dev = '-' if self.dev_now is None else f'{self.dev_now:4.1f}°'
        sc = '-' if self.score_now is None else f'{self.score_now * 100:3.0f} %'
        # lost_mode khac 'cu' (30/12/2026): them D. Che do 'cu' dong trang thai giu nguyen nhu truoc
        dd = '' if self.lost_mode == 'cu' else (
            '  D     -' if self.d_now is None else f'  D {self.d_now * 100:3.0f} %')
        self.pub_status.publish(String(data=(
            f'{self.state:<12} nghieng {dev:>6}  |a-g| {self.acc_dev_now:4.1f}  '
            f'khop tai AMCL {sc:>5}{dd}  {"dang chay" if self.moving else "dung yen"}')))

    def _motors_off(self):
        if not self.disable_motors:
            return
        if self.cli_enable.service_is_ready():
            self.cli_enable.call_async(SetBool.Request(data=False))
            self._event('Da TAT dong co', warn=True)
        else:
            self._event('Khong goi duoc /base_bridge/enable de tat dong co', warn=True)

    def _publish_initialpose(self, x, y, yaw_deg):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        # Stamp 0: AMCL dung TF moi nhat. Stamp = now hay bao "extrapolation into the future"
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
        m.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.03 ** 2          # ± 3 cm
        cov[35] = math.radians(3.0) ** 2     # ± 3°
        m.pose.covariance = cov
        self.pub_init.publish(m)

    def _amcl_pose(self):
        """Vi tri xe trong map = AMCL lan cap nhat gan nhat + doan odom tu luc do (x, y, yaw do)."""
        if self.amcl is None:
            return None
        ax, ay, ath = self.amcl
        if self.amcl_odom is not None and self.odom_hist:
            ox0, oy0, oth0 = self.amcl_odom
            _, ox1, oy1, oth1 = self.odom_hist[-1]
            c0, s0 = math.cos(oth0), math.sin(oth0)
            dx, dy = c0 * (ox1 - ox0) + s0 * (oy1 - oy0), -s0 * (ox1 - ox0) + c0 * (oy1 - oy0)
            dth = oth1 - oth0
            c, s = math.cos(ath), math.sin(ath)
            ax, ay, ath = ax + c * dx - s * dy, ay + s * dx + c * dy, ath + dth
        return (ax, ay, math.degrees(math.atan2(math.sin(ath), math.cos(ath))))

    def relocalize(self):
        """Bat dau dinh vi lai tai home (khong chan). Tra ve (bat dau duoc, thong bao).
        Phan con lai (goi AMCL cap nhat, doc ket qua) chay trong _tick: _reloc_step()."""
        sc, x, y, yaw = self.best_near_home()
        if sc < 0:
            return False, 'Chua co /map hoac /scan'
        if sc < self.match_min:
            return False, (f'Khop {sc * 100:.0f} % < {self.match_min * 100:.0f} %: '
                           f'XE KHONG O HOME, dat xe ve home')
        self._publish_initialpose(x, y, yaw)
        self.reloc = {'t0': time.monotonic(), 'best': (sc, x, y, yaw), 'sent': 0}
        self._set_state('RELOCALIZING')
        return True, f'Khop {sc * 100:.0f} % tai ({x:.3f}, {y:.3f}, {yaw:.1f}°), dang cho AMCL'

    def _reloc_step(self):
        """Goi AMCL cap nhat tai cho 3 lan (0.3, 0.7, 1.1 s), doi reloc_wait_s roi doc ket qua."""
        r = self.reloc
        dt = time.monotonic() - r['t0']
        if r['sent'] < 3 and dt >= 0.3 + 0.4 * r['sent']:
            if self.cli_nomotion.service_is_ready():
                self.cli_nomotion.call_async(Empty.Request())
            r['sent'] += 1
            return
        if dt < self.reloc_wait_s:
            return
        sc, x, y, yaw = r['best']
        msg = f'DA DINH VI LAI TAI HOME: khop {sc * 100:.0f} %, uoc luong ({x:.3f}, {y:.3f}, {yaw:.1f}°)'
        pose = self._amcl_pose()
        if pose:
            sc2 = self.score(*pose)
            msg += f', AMCL ({pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.1f}°)'
            if sc2 is not None:
                msg += f' khop {sc2 * 100:.0f} %'
        if self.disable_motors:
            msg += '. Bat lai dong co: ros2 service call /base_bridge/enable std_srvs/srv/SetBool "{data: true}"'
        self.reloc = None
        self.base = None                  # lay lai goc nghieng nen
        self.lost_since = None
        self.grace_until = time.monotonic() + self.check_grace
        self._set_state('NORMAL', msg)

    def _srv_relocalize(self, _req, res):
        if self.reloc is not None:
            res.success, res.message = False, 'Dang dinh vi lai, doi xong roi goi lai'
            return res
        ok, msg = self.relocalize()
        if not ok:
            self._event(msg, warn=True)
        else:
            msg += '. Ket qua cuoi in o log va /lift_home/state ve NORMAL'
        res.success, res.message = ok, msg
        return res

    # ── vong lap ──
    def _lidar_check(self, now):
        """Kiem chung vi tri AMCL bang lidar. Tra ve True neu phat hien vi tri sai."""
        if now < self.next_lidar:
            return False
        self.next_lidar = now + self.check_period
        pose = self._amcl_pose()
        sc = self.score(*pose) if pose else None
        self.score_now = sc
        # Chi ket luan khi xe dung yen (dang chay AMCL tre hon vong quet) va AMCL da on dinh
        if sc is None or self.moving or now < self.grace_until:
            self.lost_since = None
            self.cu_since, self.cu_bao, self.d_now = None, False, None
            return False
        if self.lost_mode == 'cu':
            if sc >= self.lost_min:
                self.lost_since = None
                return False
            self.lost_since = self.lost_since or now
            if now - self.lost_since < self.lost_s:
                return False
            self._set_state('LOST', f'VI TRI SAI: khop {sc * 100:.0f} % < {self.lost_min * 100:.0f} % tai '
                            f'vi tri AMCL ({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.0f}°) trong {self.lost_s:.0f} s. '
                            'Xe bi doi cho ma AMCL khong theo kip', warn=True)
            return True
        return self._lidar_check_d(now, pose, sc)

    def _lidar_check_d(self, now, pose, sc):
        """lost_mode 'ghi' / 'xuyen' (30/12/2026). Xe dung yen, AMCL on dinh, sc da tinh."""
        cu_thap = sc < self.lost_min
        if cu_thap:
            self.cu_since = self.cu_since or now
        else:
            self.cu_since, self.cu_bao = None, False
        cu_se_tat = cu_thap and now - self.cu_since >= self.lost_s
        # 'xuyen': chi tinh D khi diem cu da thap. 'ghi': luon tinh de co so lieu so sanh
        r = self.score_xuyen(*pose) if (cu_thap or self.lost_mode == 'ghi') else None
        D, nk, nx, nt = r if r else (None, 0, 0, 0)
        self.d_now = D
        d_thap = D is not None and D < self.xuyen_min
        txt_d = (f'D {D * 100:.0f} %' if D is not None else 'D -') + f' (khop {nk}, xuyen {nx}, {nt} tia)'
        tat = False
        if self.lost_mode == 'xuyen' and cu_thap and d_thap:
            self.lost_since = self.lost_since or now
            tat = now - self.lost_since >= self.lost_s
        else:
            self.lost_since = None
        self._ghi_csv(pose, sc, D, nk, nx, nt, cu_se_tat, tat)
        vt = f'({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.0f}°)'
        if tat:
            self._set_state('LOST', f'VI TRI SAI: khop {sc * 100:.0f} % < {self.lost_min * 100:.0f} % va '
                            f'{txt_d} < {self.xuyen_min * 100:.0f} % tai vi tri AMCL {vt} trong '
                            f'{self.lost_s:.0f} s. Xe bi doi cho ma AMCL khong theo kip', warn=True)
            return True
        if cu_se_tat and not self.cu_bao:
            # Bao 1 lan moi dot: cach cu da tat dong co o day
            self.cu_bao = True
            if self.lost_mode == 'ghi':
                kl = ('cach D cung TAT' if d_thap else 'cach D GIU dong co' if D is not None
                      else 'cach D khong du bang chung')
                self._event(f'[GHI] Cach cu se TAT dong co: khop {sc * 100:.0f} % tai {vt}. {txt_d}: {kl}. '
                            'Lop lidar dang o che do chi ghi, KHONG tat', warn=True)
            elif not d_thap:
                self._event(f'Khop {sc * 100:.0f} % < {self.lost_min * 100:.0f} % tai {vt} nhung {txt_d} '
                            + (f'>= {self.xuyen_min * 100:.0f} %: vat moi khong co trong ban do' if D is not None
                               else ': khong du bang chung') + ', GIU dong co')
        return False

    def _ghi_csv(self, pose, sc, D, nk, nx, nt, cu_se_tat, tat):
        if self.csv_path is None:
            return
        try:
            moi = not self.csv_path.exists()
            if moi:
                self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.csv_path, 'a') as f:
                if moi:
                    f.write('thoi_gian,che_do,x,y,yaw_do,khop_cu_pct,D_pct,so_khop,so_xuyen,so_tia,'
                            'cu_se_tat,D_tat\n')
                f.write(f'{time.strftime("%Y-%m-%d %H:%M:%S")},{self.lost_mode},{pose[0]:.3f},{pose[1]:.3f},'
                        f'{pose[2]:.1f},{sc * 100:.1f},{"" if D is None else f"{D * 100:.1f}"},{nk},{nx},{nt},'
                        f'{int(cu_se_tat)},{int(tat)}\n')
        except OSError as e:
            self.get_logger().warn(f'Khong ghi duoc {self.csv_path}: {e}')
            self.csv_path = None

    def _tick(self):
        if self.reloc is not None:
            self._reloc_step()
            return
        now = time.monotonic()
        # IMU (xe that). Mo phong khong co IMU: coi nhu nghieng 0, chi dung lop lidar
        if self.tilt is not None:
            roll, pitch = self.tilt
            if self.base is None:
                self.base = (roll, pitch)
            dr, dp = wrap_deg(roll - self.base[0]), wrap_deg(pitch - self.base[1])
            dev = max(abs(dr), abs(dp))
            self.dev_now = dev
        else:
            dr = dp = dev = 0.0

        if self.state == 'NORMAL':
            lifted = self.tilt is not None and (
                dev > self.tilt_deg or (not self.moving and self.acc_dev_now > self.accel_dev))
            if lifted:
                self.lift_since = self.lift_since or now
                if now - self.lift_since >= self.lift_hold:
                    self._set_state('LIFTED', f'XE BI NHAC: nghieng {dev:.1f}°, |a - g| {self.acc_dev_now:.1f} m/s². '
                                    'Vi tri AMCL khong con tin duoc', warn=True)
                    self._motors_off()
                    self.settle_since = None
                return
            self.lift_since = None
            # Cap nhat cham goc nen khi xe dung yen tren san
            if self.tilt is not None and not self.moving and dev < 1.0:
                k = 0.01
                self.base = (self.base[0] + k * dr, self.base[1] + k * dp)
            if self._lidar_check(now):
                self._motors_off()
                self.settle_since = None
            return

        # LIFTED / LOST / NOT_HOME: cho xe nam yen tren san, on dinh, roi thu home
        settled = dev < self.settle_tilt and self.acc_dev_now < 0.5
        if not settled:
            self.settle_since = None
            if self.state == 'NOT_HOME':
                self._set_state('LIFTED')
            return
        self.settle_since = self.settle_since or now
        if now - self.settle_since < self.settle_s or now < self.next_check:
            return
        ok, msg = self.relocalize()
        if ok:
            self._event(msg)
        else:
            self._set_state('NOT_HOME', msg, warn=True)
            self.next_check = now + self.recheck_s


def save_home():
    """Luu vi tri AMCL hien tai lam home."""
    rclpy.init()
    node = Node('lift_home_save')
    got = []
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: got.append(m),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                        reliability=ReliabilityPolicy.RELIABLE))
    t0 = time.monotonic()
    while not got and time.monotonic() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        print('Khong nhan duoc /amcl_pose sau 5 s. AMCL co dang chay khong?')
        sys.exit(1)
    p = got[-1].pose.pose
    d = {'x': round(p.position.x, 4), 'y': round(p.position.y, 4),
         'yaw_deg': round(math.degrees(yaw_of(p.orientation)), 2)}
    HOME_FILE.parent.mkdir(parents=True, exist_ok=True)
    HOME_FILE.write_text(yaml.safe_dump(d))
    print(f'Da luu home {d} vao {HOME_FILE}')
    node.destroy_node()
    rclpy.shutdown()


def main():
    if '--save' in sys.argv:
        save_home()
        return
    rclpy.init(args=sys.argv)
    node = LiftHome()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
