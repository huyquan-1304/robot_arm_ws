#!/usr/bin/env python3
"""DOCK BANG CAMERA tai be thap (lidar khong thay be). Dung ket qua cua dock_vision.py.

Can chay truoc: camera (amm_vision vision.launch.py), dock_vision.py, real_base (EKF: TF odom).
Lenh nay tu bat / tat dock_vision.

  ros2 run amm_base_description dock_cam.py quan_sat A        # tien toi diem quan sat (camera cach mat be 0.30 m)
  ros2 run amm_base_description dock_cam.py gap A             # quan sat, chon hop (luat A), dich ngang, tien toi hop
  ros2 run amm_base_description dock_cam.py tha B --o 1       # quan sat, toi o tha thu 1 (0, 1, 2), chay mu doan cuoi
  ros2 run amm_base_description dock_cam.py lui --m 0.20      # lui thang 0.20 m (theo odom)
  ros2 run amm_base_description dock_cam.py luu A --file ~/maps/amm_lab4_stations.yaml --viec gap
        # quan sat roi luu tu the AMCL (diem quan sat) lam tram camera cho mission.py (can navigation.launch.py)

QUY TRINH (tai lieu project dock-camera-aruco-tram)
  [C1] Toi diem quan sat: mat be cach mep lidar --khe (0.30 m), xe vuong goc be, giua marker.
       NHIN ROI DI: dung yen do be (8 khung), chay theo odom toi dich CO DINH, dung lai do lai, toi da 5 lan.
       Ly do (xe that 05/12/2026, tram A): bam marker moi khung khi xe dang xoay thi xe lac qua lai 30 s.
       Goc 1 marker nhap nhang (2 nghiem doi xung, xe lech 6 do → +6 / -6 do): chon nghiem gan huong be
       da biet trong odom (mission: huong tram luu tren ban do. Lenh le: huong xe luc bat dau).
  [C2] Dung yen, lay trung binh --n_obs khung: vi tri, goc be va cac hop (khung odom).
  GAP: [C3] chon hop: |y| nho nhat so voi truc J1 (chenh < 1 cm thi lay |xoay| nho hon, |xoay| > 30 do bi loai).
       [C4] dich ngang (giu khoang cach toi be) cho tam hop vao y +7.5 mm tu J1.
       [C5] tien thang theo odom toi dich CO DINH: tam hop cach J1 346 mm (giua cua so 342 .. 350 mm).
       [C6] dung yen, do lai hop. Ngoai cua so thi tinh dich moi, chay lai (toi da --sua lan).
            Dung du (hop gan J1 hon, toi --du_mm 8) chap nhan, dung thieu (xa hon 350 mm) khong.
            Kiem tra vung gap x 340..360, y -60..+75 mm.
            Phat /dock_cam/hop_chon (JSON, giu lai cho node sau) de giao cho tay may.
  THA: [C4'] dich ngang toi o tha (lech --o_tha m doc mat be), [C5'] chay mu theo odom toi khi
       cho dat cua tay (--tha_x, --tha_y tu J1, mac dinh 330, 0 mm: tay vuon thang ra truoc) nam tren tam o,
       sau mep be --sau_tha.
  An toan: mep tam lidar phai cach mat be >= --khe_min (0.03 m) o vi tri cuoi, neu khong thi khong tien.
  --tay (11/12/2026): gap xong (DAT) thi xe dung yen --cho_tay giay (3 s), tat dock_vision, chay m6_track
       mot chu ky: TAY DOC LAI CAMERA va quy hoach theo toa do moi. Vd bai thu dau tien (gap va dat tai cho):
         ros2 run amm_base_description dock_cam.py gap A --tay --tay_args 'run --tai-cho' 

CAMERA THEO PHA (11/12/2026): neu co cam_manager.py (camera.launch.py on_demand:=true, mac dinh) thi lenh nay
  tu bat camera khi bat dau dock, bat aruco_detector ngay khi xe toi truoc hop (--tay, chay trong luc xe dung
  yen --cho_tay, khong mat them thoi gian), xong thi tra camera ve che do luc dau. Khong co cam_manager
  (camera chay suot) thi bo qua. --cpus auto: lenh nay va m6_track chay tren nhan 0-2 (nhan 3 cho ros2_control).

Xe lui ra (lui) truoc khi xoay di tram khac: xe dung sat be (khoang 11 den 13 cm), khong du cho xoay.

XEP CHONG 2 TANG (18/12/2026). Hop 45 (sau, x) x 40 (rong, y) x 40 mm (cao). dock_vision phat z tam marker hop.
  Do xe that (hop ID 1 duoi, ID 2 tren): diem quan sat 30 cm z 162.2 / 202.4 mm, vi tri gap z 161.0 / 201.4 mm,
  lech chuan 0.1 mm. Tang = 1 + round((z - --z_tang1) / 0.040).
  [C2] gom hop theo (ID, x, y, z): hai hop cung ID chong len nhau van la hai hop.
  [C3] bo hop BI DE: co hop khac cao hon 40 +-15 mm va |lech doc mat be| < 45, |lech ngang| < 40 mm (mat day
       hop tren chom len mat hop duoi). Xep thang hay so le (3 duoi, 2 tren) deu gap tang tren truoc.
       Trong cac hop con lai: |y| nho nhat, chenh < 1 cm thi tang cao hon roi |xoay| nho hon.
  [C5]/[C6] dock_vision CHE DO GAN (roi_top_gan 0): o vi tri gap marker tang 2 nam o hang anh 17..208.
       Hop tang >= 2: cua so dung lui ra --bu_tang2_mm (xe dung xa hon, marker cach mep anh xa hon),
       van bu --bu_c5_mm (18/12: khong bu thi C6 thay hop xa hon 7.7 mm). [C6] chi nhan khung cung ID, cung cho (3 cm) va cung z (2 cm).
  Giao tay them z, tang, h. 24/12/2026 (chieu): h = z hop do o [C6] - 0.5 mm (--gap_theo hop, mac dinh), moi do cao
       trong --h_min .. --h_max (100 .. 230 mm, 26/12: truoc 150 .. 205) deu gap duoc, khong can khai bao be. --gap_theo be: cach cu
       (mat be tram + 40 mm x (tang - 1)). x, y van theo mo hinh A: calib o 2 do cao thi moi dung o be khac 160 mm.
  THA: lap kin tang 1 het cac o --o_tha truoc, roi tang 2 tu o dau (mission: lan toi B thu k → o k % so_o,
       tang k // so_o + 1, toi da --so_tang). Tang >= 2: xe toi o nhu tang 1, dung yen do lai hop TANG DUOI
       gan cho dat (3 cm), giao tay dung x, y cua hop do (khong thay thi dat o cho dat mac dinh, canh bao).
       Thu tay: dock_cam.py tha B --o 0 --tang 2
"""

import argparse
import json
import math
import os
import shlex
import subprocess
import sys
import time

import rclpy
import yaml
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformException

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_goal import Dock, wrap, yaw_of  # noqa: E402

LIDAR_X = 0.2147                 # mep truoc tam lidar (URDF lidar_plate_x_max)
PICK = (0.350, 0.0075)           # tam hop mong muon, he tay may (giua vung gap)
REGION_X = (0.340, 0.360)        # vung gap cua m6_track (HUONG_DAN_03)
REGION_Y = (-0.060, 0.075)
# 11/12/2026: 3 so tren duoc GHI DE bang config/camera_arm_calib.yaml (pick_xy, region_x, region_y) neu co,
# do calib_sync.py chep tu m6_track.yaml (vung gap 310..355 x -45..45 mm, hop sau 45 mm). Xem load_tay().
PLACE = (0.330, 0.0)             # cho dat cua tay mac dinh: vuon thang ra truoc (m6_track.yaml 330, 120 chi de thu)
YAW_MAX_DEG = 30.0               # m6_track yaw_max_deg
HOP_SAU, HOP_RONG, HOP_CAO = 0.045, 0.040, 0.040     # 18/12/2026: kich thuoc hop (x doc mat be, y ngang, z)
DE_TOL = 0.015                   # hop tren cao hon HOP_CAO +- chung nay moi tinh la de len
# 24/12/2026: chieu cao be theo tung tram. z tam marker hop tang 1 cao hon mat be Z_TREN_BE (do 18/12: be 160 mm,
# z 161.5 mm). Moi tram co the khai bao cao_be (m) trong file tram, mac dinh --cao_be. Thay hop dat thang tren be
# (cum z thap nhat) lech khai bao qua BE_LECH thi dung chieu cao do duoc
Z_TREN_BE = 0.0015
BE_LECH = 0.006                  # A that 23/12: hop tang 1 z 160..166 mm, trung vi lech be <= 4.5 mm
# 24/12/2026 (chieu): DO CAO GAP THEO CHINH HOP (--gap_theo hop, mac dinh). h = z hop do o [C6] - Z_C6_TREN_MAT.
# Khong can biet be, khong can tang. z [C6] so voi mat cho hop nam (thuoc / be m6 160 mm):
#   18/12 A tang 1 161.0 (be 160), tang 2 201.4 (nap hop duoi 200) | 24/12 A 159.7 (be 160), C 189.8 / 190.1 (thuoc 190)
#   → lech -0.3 .. +1.4 mm, trung binh +0.4 mm. Lay 0.5 mm
Z_C6_TREN_MAT = 0.0005
H_LECH_CANH_BAO = 0.010          # h theo hop lech h theo be + tang qua muc nay thi in canh bao (van dung theo hop)
DZ_MAX = 0.010                   # 23/12/2026: bu do cao dat tang >= 2 theo z hop duoi, toi da +-10 mm


# ---------------------------------------------------------------- hinh hoc 2D
def kich_thuoc_be(a, name):
    """(rong mat truoc, sau) cua be name (m). --kich_thuoc 'A:0.39x0.24,B:0.315x0.24' (17/12: be moi, cao 16 cm),
    tram khong co trong danh sach thi dung --be_rong / --be_sau."""
    for muc in (a.kich_thuoc or '').split(','):
        if ':' in muc:
            ten, kt = muc.split(':', 1)
            if ten.strip() == name:
                r, d = kt.lower().split('x')
                return float(r), float(d)
    return a.be_rong, a.be_sau


def compose(a, b):
    """Tu the b (trong khung a) → khung cua a. a, b = (x, y, th)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def to_frame(p, ref):
    """Diem / tu the p (khung odom) trong khung xe ref."""
    dx, dy = p[0] - ref[0], p[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(p[2] - ref[2]) if len(p) > 2 else 0.0)


def mean_angle(a):
    return math.atan2(sum(math.sin(v) for v in a) / len(a), sum(math.cos(v) for v in a) / len(a))


def angle_median(a):
    """Trung vi goc (rad). Loai duoc khung goc nhay (1 marker nhap nhang), trung binh thi khong."""
    ref = mean_angle(a)
    return wrap(ref + median([wrap(v - ref) for v in a]))


def median(v):
    s = sorted(v)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


# ---------------------------------------------------------------- camera
class CamPower:
    """Bat / tat camera theo pha qua cam_manager.py (off | camera | arm). Khong co cam_manager thi bo qua het."""

    MODES = ('off', 'camera', 'arm')

    def __init__(self, node):
        self.node = node
        self.cli = {m: node.create_client(Trigger, f'/cam_manager/{m}') for m in self.MODES}
        self.state = None
        self.initial = None
        self._avail = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/cam_manager/state', self._cb, qos)

    def _cb(self, m):
        try:
            self.state = json.loads(m.data)
        except ValueError:
            pass

    def available(self):
        if self._avail is None:
            # 14/12/2026: 1 s khong du khi node vua tao (DDS chua kip thay dich vu): xe that 15:45 coi nhu khong
            # co cam_manager, khong bat camera, dock loi "khong nhan duoc khung nao". Cho toi 5 s va bao ro
            self._avail = self.cli['off'].wait_for_service(timeout_sec=5.0)
            if not self._avail:
                print('[CAM] CANH BAO: khong thay /cam_manager sau 5 s, coi nhu camera chay suot (khong bat / tat)')
            if self._avail:
                t0 = time.monotonic()
                while self.state is None and time.monotonic() - t0 < 1.0:
                    rclpy.spin_once(self.node, timeout_sec=0.05)
                self.initial = self.mode()
                print(f'[CAM] Co cam_manager, che do hien tai: {self.initial}')
        return self._avail

    def mode(self):
        return (self.state or {}).get('mode')

    def request(self, mode):
        """Goi khong cho ket qua (duoc goi trong callback, vd feedback Nav2)."""
        now = time.monotonic()
        if self._avail and self.mode() != mode and now - getattr(self, '_t_req', 0.0) > 2.0:
            self._t_req = now           # feedback Nav2 vai lan / s: khong goi lap lai
            self.cli[mode].call_async(Trigger.Request())
            print(f'[CAM] Bat som che do {mode} (gan toi tram)')

    def set(self, mode, wait=True, timeout=10.0):
        """Chuyen che do. wait: cho camera len (cam_manager da nhan /camera_info). True neu xong."""
        if not self.available():
            return True
        t0 = time.monotonic()
        if mode in ('off', 'camera') and not wait:
            # 18/12/2026: TAT KHONG CHO. cam_manager tat aruco_detector va usb_cam xong moi tra loi (SIGINT, cho toi
            # 3 s moi tien trinh): log mission co gio 18/12 12:57, xe dung 3.1 .. 3.5 s truoc moi lan lui khoi tram.
            # Gui roi di luon. cam_manager xu ly dich vu lan luot, lenh bat sau (gan tram ke) xep hang sau lenh nay
            # 23/12/2026: ca 'camera' khong cho (mission --giu_camera: arm → camera chi tat aruco_detector, usb_cam
            # van chay, camera_ready giu nguyen)
            if self.mode() != mode:
                self._fut_bg = self.cli[mode].call_async(Trigger.Request())
                self.state = dict(self.state or {}, mode=mode, **({'camera_ready': False} if mode == 'off' else {}))
            return True
        if self.mode() != mode:
            r = self.node.spin_until(self.cli[mode].call_async(Trigger.Request()))
            if r is None or not r.success:
                print(f'[CAM] LOI chuyen sang {mode}: {r.message if r else "khong tra loi"}')
                return False
        if mode == 'off' or not wait:
            return True
        while time.monotonic() - t0 < timeout:
            s = self.state or {}
            if s.get('mode') == mode and s.get('camera_ready'):
                if time.monotonic() - t0 > 0.2:
                    print(f'[CAM] {mode}: camera san sang sau {time.monotonic() - t0:.1f} s')
                return True
            rclpy.spin_once(self.node, timeout_sec=0.05)
        print(f'[CAM] LOI: camera chua len sau {timeout:.0f} s (cap USB? xem log cam_manager)')
        return False

    def restore(self):
        """Tra lai che do luc lenh bat dau (vd dang thu tay o che do arm)."""
        if self._avail and self.initial and self.mode() != self.initial:
            self.set(self.initial, wait=self.initial == 'off')   # 18/12: luc thoat, tat thi cho xong cho chac


class Cam:
    """Doc /dock_vision/ket_qua, bat tat dock_vision, tra vi tri odom luc chup anh."""

    def __init__(self, node):
        self.node = node
        self.frames = []
        self.n = 0          # dem khung tang dan (list frames bi cat bot, khong dung len() de dem)
        node.create_subscription(String, '/dock_vision/ket_qua', self._cb, 20)
        self.cli = node.create_client(SetBool, '/dock_vision/enable')
        self.cli_pause = node.create_client(SetBool, '/dock_vision/tam_dung')
        self.cli_gan = node.create_client(SetBool, '/dock_vision/gan')
        self.gan_ok = None          # None: chua biet dock_vision co ~/gan khong
        self.paused = False
        self.pause_ok = None        # None: chua biet dock_vision co ~/tam_dung khong
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_hop = node.create_publisher(String, '/dock_cam/hop_chon', qos)
        self.power = CamPower(node)

    def _cb(self, m):
        d = json.loads(m.data)
        d['_t'] = time.monotonic()
        d['_odom'] = odom_pose(self.node, d.get('stamp'))
        self.n += 1
        d['_k'] = self.n
        self.frames.append(d)
        if len(self.frames) > 200:
            del self.frames[:100]

    def enable(self, on, timeout=5.0):
        # Bat dock: camera o che do 'camera' (aruco_detector tat, tay chua can). Tat dock: giu camera, buoc sau
        # (tay gap, hoac nguoi goi) tu chuyen che do
        if on and not self.power.set('camera'):
            return False
        if not self.cli.wait_for_service(timeout_sec=timeout):
            print('Khong goi duoc /dock_vision/enable. dock_vision.py da chay chua?')
            return False
        fut = self.cli.call_async(SetBool.Request(data=on))
        self.node.spin_until(fut)
        if on:
            self.frames.clear()
        self.paused = False         # dock_vision bat / tat thi ve che do xu ly
        return True

    def xu_ly(self, on):
        """14/12/2026: bat (on) / tam dung xu ly anh cua dock_vision. Tam dung trong luc xe chay theo odom
        (khong dung anh), bat lai truoc moi lan do. dock_vision cu khong co ~/tam_dung thi bo qua."""
        if self.pause_ok is None:
            self.pause_ok = self.cli_pause.wait_for_service(timeout_sec=1.0)
            if not self.pause_ok:
                print('[CAM] dock_vision chua co ~/tam_dung (ban cu): xu ly anh suot luc dock')
        if not self.pause_ok or self.paused == (not on):
            return
        fut = self.cli_pause.call_async(SetBool.Request(data=not on))
        self.node.spin_until(fut)
        self.paused = not on

    def gan(self, on):
        """18/12/2026: che do gan cua dock_vision (roi_top_gan, thay hop tang 2 sat mep tren anh). Ban cu
        khong co ~/gan thi bo qua (tang 2 co the khong thay o [C6])."""
        if self.gan_ok is None:
            self.gan_ok = self.cli_gan.wait_for_service(timeout_sec=1.0)
            if not self.gan_ok:
                print('[CAM] dock_vision chua co ~/gan (ban cu): khong doi roi_top khi gap')
        if not self.gan_ok:
            return
        fut = self.cli_gan.call_async(SetBool.Request(data=bool(on)))
        self.node.spin_until(fut)

    def latest(self, max_age=0.5):
        if self.frames and time.monotonic() - self.frames[-1]['_t'] <= max_age and self.frames[-1]['_odom']:
            return self.frames[-1]
        return None

    def collect(self, n, timeout):
        """Cho n khung MOI. Tra ve list (co the it hon n neu het gio)."""
        # Truoc day dem bang len(frames): list bi cat tu 200 xuong 100 khung (khoang 7 s mot lan) thi
        # frames[start:] rong, collect tra 0 khung (mo phong 05/12/2026: C6 "chi thay hop 0/0 khung")
        self.xu_ly(True)            # thuong da bat truoc node.wait(0.3) o noi goi, day chi la du phong
        start = self.n
        t0 = time.monotonic()
        while self.n - start < n and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.xu_ly(False)           # do xong: tam dung toi lan do sau (xe sap chay theo odom)
        return [f for f in self.frames if f['_k'] > start and f['_odom']]


def odom_pose(node, stamp=None):
    """(x, y, yaw) cua base_footprint trong odom, tai thoi diem stamp (giay) neu co, khong thi moi nhat."""
    for t in ((Time(nanoseconds=int(stamp * 1e9)),) if stamp else ()) + (Time(),):
        try:
            tr = node.tf_buffer.lookup_transform('odom', 'base_footprint', t).transform
            return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        except TransformException:
            continue
    return None


def station_in(frame, name):
    for s in frame['tram']:
        if s['ten'] == name:
            return s
    return None


def station_odom(frame, name, ref=None):
    """Tam mat be va huong be (huong xe can quay toi) trong khung odom, tu mot khung anh.
    ref: huong be uoc luong (odom, rad). Khung nhap nhang co 2 nghiem goc: lay nghiem gan ref."""
    s = station_in(frame, name)
    if s is None:
        return None
    o = frame['_odom']
    yaw = math.radians(s['yaw_deg'])
    if ref is not None and s.get('yaw_alt_deg') is not None:
        alt = math.radians(s['yaw_alt_deg'])
        if abs(wrap(o[2] + alt - ref)) < abs(wrap(o[2] + yaw - ref)):
            yaw = alt
    return compose(o, (s['x'], s['y'], yaw))


def boxes_odom(frame):
    """[(id, x, y, xoay_rad, nhap_nhang, z)] tam hop trong khung odom. z: do cao tam marker he tay may
    (None neu dock_vision ban cu)."""
    o = frame['_odom']
    out = []
    for b in frame['hop']:
        p = compose(o, (b['x'], b['y'], math.radians(b['xoay_deg'])))
        out.append((b['id'], p[0], p[1], p[2], b['nhap_nhang'], b.get('z')))
    return out


def cung_z(z1, z2, tol=0.02):
    return z1 is None or z2 is None or abs(z1 - z2) < tol


def tang_of(z, a):
    """Tang cua hop tu z tam marker (1 = dat tren be). (tang, du mm) hoac (1, None) neu khong co z."""
    if z is None:
        return 1, None
    k = (z - a.z_tang1) / HOP_CAO
    t = max(1, int(round(k)) + 1)
    return t, (z - a.z_tang1 - (t - 1) * HOP_CAO) * 1000.0


# ---------------------------------------------------------------- dieu khien
def drive(node, get_target, o, tol_mm, tol_deg, timeout, lost_s=1.5):
    """Vong kin 50 Hz theo odom toi dich get_target() (khung odom, co the doi moi chu ky).
    get_target tra None khi mat dich (vd mat marker): xe dung, qua lost_s thi bo. Tra ve (dat, thoi gian, ly do)."""
    dt = 0.02
    tol, tol_yaw = tol_mm / 1000.0, math.radians(tol_deg)
    t0 = time.monotonic()
    t_in = None
    t_lost = None
    nxt = t0
    while rclpy.ok():
        nxt += dt
        rclpy.spin_once(node, timeout_sec=max(0.0, nxt - time.monotonic()))
        while time.monotonic() < nxt:
            rclpy.spin_once(node, timeout_sec=max(0.0, nxt - time.monotonic()))
        now = time.monotonic()
        tgt = get_target()
        p = odom_pose(node)
        if tgt is None or p is None:
            node.send(0.0, 0.0, 0.0, o.acc, o.alpha, dt)
            t_lost = t_lost or now
            if now - t_lost > lost_s:
                node.stop()
                return False, now - t0, 'mat dich (khong thay marker hoac khong co odom)'
            continue
        t_lost = None
        bx, by, eyaw = to_frame(tgt, p)
        d = math.hypot(bx, by)
        v = min(o.vmax, math.sqrt(2.0 * o.acc * 0.8 * d), getattr(o, 'duoi', 1.5) * d)
        v = max(v, o.vmin) if d > tol * o.stop_frac else 0.0
        w = min(o.wmax, math.sqrt(2.0 * o.alpha * 0.8 * abs(eyaw)), 2.0 * abs(eyaw))
        if abs(eyaw) > tol_yaw / 3.0 and d <= tol:
            w = max(w, 0.02)
        vx, vy = (v * bx / d, v * by / d) if d > 1e-6 else (0.0, 0.0)
        node.send(vx, vy, math.copysign(w, eyaw), o.acc, o.alpha, dt)
        if d <= tol and abs(eyaw) <= tol_yaw:
            t_in = t_in or now
            if now - t_in > getattr(o, 'giu', 0.3):
                node.stop()
                return True, now - t0, ''
        else:
            t_in = None
        if now - t0 > timeout:
            node.stop()
            return False, now - t0, f'qua {timeout:.0f} s (con {d * 1000:.0f} mm, {math.degrees(eyaw):.1f} do)'
    node.stop()
    return False, time.monotonic() - t0, 'Ctrl+C'


def obs_pose(st, khe):
    """Tu the xe (odom) de mat be cach mep tam lidar 'khe', giua marker, vuong goc be. st = (x, y, huong) odom."""
    c, s = math.cos(st[2]), math.sin(st[2])
    d = khe + LIDAR_X
    return (st[0] - d * c, st[1] - d * s, st[2])


def gap_of(robot, st):
    """Khe tu mep tam lidar toi mat be (theo huong be) khi xe o tu the robot (odom)."""
    return (st[0] - robot[0]) * math.cos(st[2]) + (st[1] - robot[1]) * math.sin(st[2]) - LIDAR_X


def lateral_first(robot_now, final):
    """Diem trung gian: cung huong final, cung khoang cach doc be voi xe hien tai, chi khac ngang."""
    c, s = math.cos(final[2]), math.sin(final[2])
    t = (robot_now[0] - final[0]) * c + (robot_now[1] - final[1]) * s     # am: xe dang o phia sau
    return (final[0] + t * c, final[1] + t * s, final[2])


def measure_station(node, cam, name, ref, n=8, timeout=4.0):
    """Dung yen, do be qua n khung. Tra ve ((x, y, huong) odom, so khung thay, so khung nhap nhang) hoac None.
    Goc: uu tien khung khong nhap nhang (>= 3 khung), con lai chon nghiem gan ref, roi lay trung vi."""
    cam.xu_ly(True)         # bat lai trong luc cho xe het lac: khong mat them thoi gian
    node.wait(0.3)
    fr = cam.collect(n, timeout)
    ok_, amb = [], []
    for f in fr:
        s = station_in(f, name)
        if s is None:
            continue
        (amb if s.get('nhap_nhang', False) else ok_).append(f)
    if len(ok_) + len(amb) < 3:
        return None
    if len(ok_) >= 3:
        ref = angle_median([station_odom(f, name)[2] for f in ok_])
    sts = [station_odom(f, name, ref) for f in ok_ + amb]
    st = (median([v[0] for v in sts]), median([v[1] for v in sts]), angle_median([v[2] for v in sts]))
    return st, len(sts), len(amb)


def approach_obs(node, cam, name, a):
    """[C1] Toi diem quan sat: nhin (dung yen) roi di (dich co dinh theo odom), lap toi khi do thay da dat.
    Ghi a.ref_yaw = huong be do duoc (odom) cho observe."""
    print(f'[C1] Toi diem quan sat tram {name} (khe {a.khe * 100:.0f} cm): dung do, chay theo odom, do lai')
    t0 = time.monotonic()
    ref = getattr(a, 'ref_yaw', None)
    if ref is None:
        p = odom_pose(node)
        ref = p[2] if p is not None else None
    tol, tol_yaw = a.tol_obs_mm / 1000.0, math.radians(a.tol_obs_deg)
    st_prev = None
    e = (1.0, 1.0, 1.0)
    for k in range(6):
        # lan dau: dock_vision vua bat, can vai khung de xac nhan ID → cho lau hon
        m = measure_station(node, cam, name, ref, n=8, timeout=8.0 if k == 0 else 4.0)
        # 23/12/2026 (xe that 19:10): camera vua len 1.2 s, tu chinh sang chua xong, 8 khung dau khong thay marker
        # tram → mission dung. Lan dau: do lai toi 3 lan, moi lan cach 1 s (them toi ~6 s)
        lai = 0
        while m is None and k == 0 and lai < 3:
            lai += 1
            print(f'     Chua thay marker tram {name} (camera co the vua len), cho 1 s roi do lai ({lai}/3)')
            node.wait(1.0)
            m = measure_station(node, cam, name, ref, n=8, timeout=4.0)
        if m is None:
            t = time.monotonic() - t0
            print(f'     LOI: khong thay marker tram {name} khi dung do (lan {k + 1}) sau {t:.1f} s')
            if not cam.frames:
                print('     Khong nhan duoc khung nao tu /dock_vision/ket_qua (camera, dock_vision co chay khong?)')
            return False, t
        st, n_st, n_amb = m
        if st_prev is not None:
            # Be dung yen: vi tri be trong odom doi giua 2 lan do = sai so odom cua doan vua chay
            # (truot banh Mecanum khi di ngang) cong sai so do. Can de chan doan khi khong hoi tu
            dv = to_frame(st, (st_prev[0], st_prev[1], st_prev[2]))
            print(f'       be (odom) doi so voi lan do truoc: doc {dv[0] * 1000:+.0f} mm, ngang {dv[1] * 1000:+.0f} mm, '
                  f'goc {math.degrees(dv[2]):+.1f} do')
        st_prev = st
        ref = st[2]
        a.ref_yaw = ref
        tgt = obs_pose(st, a.khe)
        e = to_frame(tgt, odom_pose(node))
        d = math.hypot(e[0], e[1])
        print(f'     Do {k + 1}: con {d * 1000:.0f} mm (doc {e[0] * 1000:+.0f}, ngang {e[1] * 1000:+.0f}), '
              f'{math.degrees(e[2]):+.1f} do '
              f'({n_st} khung{f", {n_amb} nhap nhang" if n_amb else ""})')
        if d <= tol and abs(e[2]) <= tol_yaw:
            t = time.monotonic() - t0
            print(f'     Xong sau {t:.1f} s')
            return True, t
        if k == 5:
            break
        if d > a.c1_xa:
            # 14/12/2026: o xa (xe that 2.2 m, 8/8 khung nhap nhang) GOC be do sai ~10 do: diem quan sat lech
            # ngang ~20 cm, xe chay xien, toi noi marker ra khoi khung hinh. VI TRI marker van dung → chi chay
            # THANG VE PHIA marker (mui xe huong vao marker), dung cach diem quan sat c1_lui, do lai goc o gan
            p = odom_pose(node)
            b = math.atan2(st[1] - p[1], st[0] - p[0])
            r = a.khe + LIDAR_X + a.c1_lui
            tgt = (st[0] - r * math.cos(b), st[1] - r * math.sin(b), b)
            print(f'       Xa {d:.2f} m > {a.c1_xa:.1f} m: chay thang ve marker, dung cach diem quan sat '
                  f'{a.c1_lui * 100:.0f} cm roi do lai (bo goc be do o xa)')
        ok, _, why = drive(node, lambda: tgt, a, a.tol_obs_mm / 2.0, a.tol_obs_deg / 2.0, a.timeout)
        if not ok:
            t = time.monotonic() - t0
            print(f'     LOI chay theo odom: {why} sau {t:.1f} s')
            return False, t
    t = time.monotonic() - t0
    d = math.hypot(e[0], e[1])
    if d * 1000 <= a.tol_obs_max_mm and abs(math.degrees(e[2])) <= a.tol_obs_max_deg:
        # Diem quan sat chi can de thay be va hop. [C2] do lai be so voi vi tri THAT cua xe, cac buoc sau
        # tinh tu so do do, nen lech vai cm o day khong lam sai vi tri gap / tha
        print(f'     Gan dat (con {d * 1000:.0f} mm, {math.degrees(e[2]):+.1f} do, cho phep {a.tol_obs_max_mm:.0f} mm, '
              f'{a.tol_obs_max_deg:.0f} do): TIEP TUC sau {t:.1f} s')
        return True, t
    print(f'     LOI: sau 6 lan do van chua dat dung sai {a.tol_obs_max_mm:.0f} mm, {a.tol_obs_max_deg:.0f} do ({t:.1f} s)')
    return False, t


def observe(node, cam, name, a, need_boxes=False):
    """[C2] Dung yen, trung binh n khung. Tra ve dict: st (odom), khe, ngang, goc, hop [(id, x, y, xoay, n)]."""
    cam.xu_ly(True)
    node.wait(0.3)
    # Cho toi da khoang 15 s. Pi tai nang thi khung ve cham: du 10 khung co tram la chap nhan
    fr = cam.collect(a.n_obs, max(6.0, a.n_obs / 5.0) + 9.0)
    sts, sts_ok = [], []
    ref = getattr(a, 'ref_yaw', None)       # huong be tu [C1]: chon nghiem goc cho khung nhap nhang
    for f in fr:
        so = station_odom(f, name, ref)
        if so is not None:
            sts.append(so)
            if not station_in(f, name).get('nhap_nhang', False):
                sts_ok.append(so)
    if len(sts) < min(a.n_obs, 10):
        print(f'[C2] LOI: chi thay marker tram {name} trong {len(sts)}/{len(fr)} khung')
        return None
    # Goc: chi lay khung KHONG nhap nhang neu du 5 khung, roi lay trung vi (khung nhay goc bi loai)
    yaw_src = sts_ok if len(sts_ok) >= 5 else sts
    st = (median([s[0] for s in sts]), median([s[1] for s in sts]), angle_median([s[2] for s in yaw_src]))
    std_deg = math.degrees(math.sqrt(sum(wrap(s[2] - st[2]) ** 2 for s in yaw_src) / len(yaw_src)))
    if len(sts_ok) < len(sts):
        print(f'     {len(sts) - len(sts_ok)}/{len(sts)} khung marker tram nhap nhang huong'
              + (', goc lay tu cac khung con lai' if yaw_src is sts_ok else ', KHONG du khung tot: goc kem tin cay'))
    robot = odom_pose(node)
    rel = to_frame(st, robot)
    # Gom hop qua cac khung theo (ID, vi tri trong odom)
    cl = []
    for f in fr:
        for b in boxes_odom(f):
            for c in cl:
                if c['id'] == b[0] and math.hypot(c['x'] - b[1], c['y'] - b[2]) < 0.03 and cung_z(c['z'], b[5]):
                    break
            else:
                c = {'id': b[0], 'xs': [], 'ys': [], 'ws': [], 'zs': [], 'amb': 0, 'x': b[1], 'y': b[2], 'z': b[5]}
                cl.append(c)
            c['xs'].append(b[1])
            c['ys'].append(b[2])
            c['ws'].append(b[3])
            if b[5] is not None:
                c['zs'].append(b[5])
                c['z'] = median(c['zs'])
            c['amb'] += int(b[4])
            c['x'], c['y'] = median(c['xs']), median(c['ys'])
    # 24/12/2026: chieu cao be tu hop dat thang tren be (cum z thap nhat, trong DE_TOL). Hop chong khong anh huong
    tot = [c for c in cl if len(c['xs']) >= max(3, len(fr) // 3) and c['z'] is not None]
    if tot:
        z0 = min(c['z'] for c in tot)
        z_be = median([c['z'] for c in tot if c['z'] - z0 <= DE_TOL]) - Z_TREN_BE
        cu = getattr(a, 'cao_be', a.z_tang1 - Z_TREN_BE)
        if abs(z_be - cu) > BE_LECH:
            print(f'[C2] Be {name}: hop thap nhat cho thay mat be cao {z_be * 1000:.0f} mm, khai bao '
                  f'{cu * 1000:.0f} mm → dung so do (them cao_be: {z_be:.3f} vao tram {name} neu be nay co dinh)')
            a.cao_be, a.z_tang1 = z_be, z_be + Z_TREN_BE
    hop = []
    for c in cl:
        if len(c['xs']) >= max(3, len(fr) // 3):
            t, du = tang_of(c['z'], a)
            hop.append({'id': c['id'], 'x': c['x'], 'y': c['y'], 'xoay': mean_angle(c['ws']),
                        'n': len(c['xs']), 'amb': c['amb'], 'z': c['z'], 'tang': t})
            if du is not None and abs(du) > DE_TOL * 1000:
                print(f'     CANH BAO: hop ID {c["id"]} z {c["z"] * 1000:.1f} mm lech tang {t} {du:+.0f} mm '
                      f'(--z_tang1 {a.z_tang1 * 1000:.1f}, moi tang {HOP_CAO * 1000:.0f} mm)')
    khe = gap_of(robot, st)
    print(f'[C2] Quan sat {len(sts)}/{len(fr)} khung: khe {khe * 1000:.1f} mm, ngang {rel[1] * 1000:+.1f} mm, '
          f'xe can xoay {math.degrees(rel[2]):+.2f} do (lech chuan khung {std_deg:.2f} do), {len(hop)} hop')
    if any(hh['tang'] > 1 for hh in hop):
        print('     Hop: ' + ', '.join(f'ID {hh["id"]} tang {hh["tang"]} (z {hh["z"] * 1000:.0f})' for hh in hop))
    if need_boxes and not hop:
        print('     LOI: khong thay hop nao')
        return None
    return {'st': st, 'khe': khe, 'rel': rel, 'hop': hop, 'robot': robot}


def box_target_pose(box_xy, st, px=PICK[0]):
    """Tu the xe (odom): huong vuong goc be, tam hop o (px, PICK y) tu J1 trong khung xe."""
    th = st[2]
    c, s = math.cos(th), math.sin(th)
    bx, by = px + J1[0], PICK[1] + J1[1]
    return (box_xy[0] - (c * bx - s * by), box_xy[1] - (s * bx + c * by), th)


def bi_de(h, hops, st):
    """18/12/2026: hop h bi hop khac de len (xep thang hoac so le). Tra ve hop de len hoac None."""
    if h.get('z') is None:
        return None
    c, s = math.cos(st[2]), math.sin(st[2])
    for o in hops:
        if o is h or o.get('z') is None or abs(o['z'] - h['z'] - HOP_CAO) > DE_TOL:
            continue
        dx, dy = o['x'] - h['x'], o['y'] - h['y']
        if abs(dx * c + dy * s) < HOP_SAU and abs(-dx * s + dy * c) < HOP_RONG:
            return o
    return None


def select_box(obs):
    """Luat A: |y| nho nhat so voi truc J1 tai tu the quan sat (khung be). Chenh < 1 cm: tang cao hon, roi
    |xoay| nho hon. 18/12/2026: bo hop bi de (xem dau file)."""
    st = obs['st']
    cands = []
    for h in obs['hop']:
        tren = bi_de(h, obs['hop'], st)
        if tren is not None:
            print(f'     Bo hop ID {h["id"]} tang {h["tang"]}: bi hop ID {tren["id"]} tang {tren["tang"]} de len')
            continue
        y_be = -(h['x'] - st[0]) * math.sin(st[2]) + (h['y'] - st[1]) * math.cos(st[2])   # ngang theo mat be
        robot_y_be = -(obs['robot'][0] - st[0]) * math.sin(st[2]) + (obs['robot'][1] - st[1]) * math.cos(st[2])
        y_j1 = y_be - robot_y_be - J1[1]
        xoay = math.degrees(wrap(h['xoay'] - st[2]))
        xoay = (xoay + 90.0) % 180.0 - 90.0          # hop khong vuong: quy ve +-90 (m6_track box_square false)
        if abs(xoay) > YAW_MAX_DEG:
            print(f'     Bo hop ID {h["id"]} (y {y_j1 * 1000:+.0f} mm): xoay {xoay:+.1f} do qua {YAW_MAX_DEG:.0f} do')
            continue
        cands.append((abs(y_j1), abs(xoay), h, y_j1, xoay))
    if not cands:
        return None
    cands.sort(key=lambda c: c[0])
    gan = [c for c in cands if c[0] - cands[0][0] < 0.010]
    best = min(gan, key=lambda c: (-c[2].get('tang', 1), c[1]))
    print(f'[C3] Chon hop ID {best[2]["id"]} tang {best[2].get("tang", 1)}: y {best[3] * 1000:+.1f} mm tu J1, '
          f'xoay {best[4]:+.1f} do (trong {len(cands)} hop hop le)')
    return best[2]


def pick(node, cam, name, a):
    """GAP: C1 → C6. Tra ve dict ket qua."""
    r = {'ket_qua': 'LOI'}
    ok, r['t_c1'] = approach_obs(node, cam, name, a)
    if not ok:
        return r
    obs = observe(node, cam, name, a)
    if obs is None:
        return r
    if not obs['hop']:
        # Tram con trong? Do lai 1 lan nua truoc khi ket luan (hop thieu khung hoac bi che 1 luc thi
        # khong duoc coi la het hop: mission se cho xe ve home)
        print('     Khong thay hop nao. Do lai lan 2 de chac chan')
        node.wait(1.0)
        obs = observe(node, cam, name, a)
        if obs is None:
            return r
        if not obs['hop']:
            print(f'[C2] Tram {name} HET HOP (2 lan quan sat, moi lan {a.n_obs} khung)')
            r['ket_qua'] = 'HET_HOP'
            return r
    h = select_box(obs)
    if h is None:
        print('LOI: khong co hop hop le')
        return r
    st = obs['st']
    final = box_target_pose((h['x'], h['y']), st)
    khe_cuoi = gap_of(final, st)
    print(f'     Vi tri cuoi du kien: mep lidar cach mat be {khe_cuoi * 1000:.0f} mm')
    if khe_cuoi < a.khe_min:
        print(f'DUNG: hop dat qua sau (khe cuoi {khe_cuoi * 1000:.0f} mm < {a.khe_min * 1000:.0f} mm). Khong tien.')
        r['ket_qua'] = 'LOI_HOP_SAU'
        return r
    # [C4] dich ngang
    mid = lateral_first(odom_pose(node), final)
    print(f'[C4] Dich ngang {to_frame(mid, odom_pose(node))[1] * 1000:+.0f} mm')
    ok, t, why = drive(node, lambda: mid, a, a.tol_mm, a.tol_deg, a.timeout)
    r['t_c4'] = round(t, 1)
    if not ok:
        print(f'     LOI: {why}')
        return r
    # [C5] tien thang toi dich CO DINH theo odom (vi tri hop do khi dung yen o [C2]), roi [C6] dung do lai.
    # Truoc day bam marker hop moi khung khi dang chay: xe that 05/12/2026 nhich toi lui 30 s quanh dich
    # (anh tre so voi odom, dung sai 3 mm). Nhin roi di giong [C1]
    # Doc: DUNG DU (hop gan J1 hon) chap nhan, DUNG THIEU (hop xa hon 350 mm) khong. Ngam giua cua so
    # [350 - du_mm, 350 + thieu_mm] de sai so do (khoang 1 mm) khong lam roi ra ngoai (yeu cau 05/12/2026)
    lo, hi = PICK[0] - a.du_mm / 1000.0, PICK[0] + a.thieu_mm / 1000.0
    tang = h.get('tang', 1)
    bu_c5 = a.bu_c5_mm
    if tang >= 2:
        # 18/12/2026: marker tang 2 sat mep tren anh. Xe dung xa hon --bu_tang2_mm
        lo = lo + a.bu_tang2_mm / 1000.0
        hi = min(hi + a.bu_tang2_mm / 1000.0, REGION_X[1] - 0.002)
        print(f'     Hop tang {tang}: cua so dung {lo * 1000:.0f} .. {hi * 1000:.0f} mm (lui {a.bu_tang2_mm:.0f} mm)')
    aim = 0.5 * (lo + hi)
    box = {'x': h['x'], 'y': h['y'], 'id': h['id'], 'z': h.get('z')}
    cam.gan(True)                   # 18/12/2026: [C6] do sat hop voi roi_top_gan (thay tang 2)
    if getattr(a, 'tay', False) and getattr(a, 'aruco_som', False) and not getattr(a, 'tay_muon', False):
        # 14/12/2026: aruco_detector khoi dong 2..3 s, bat ngay tu dau [C5] de luc xe dung la tay doc duoc.
        # Chay chong dock_vision ~5 s (them gan 1 nhan, tren nhan 0-2, nhan 3 van rieng cho ros2_control)
        cam.power.set('arm', wait=False)
        print('[CAM] Bat aruco tu dau [C5] cho tay')
    for k in range(1 + a.sua):
        # 14/12/2026: lan dau dich tinh tu so do [C2] (o 30 cm). Xe that: [C6] luon thay hop xa hon dich
        # +4.2 .. +8.4 mm (5 lan, hop thang): do o xa thay hop gan hon (doc 05/12: 9-11 mm), odom thieu ~0.5 %,
        # xe toi dich tu phia sau. Bu --bu_c5_mm cho xe tien them. Lan sau tinh tu [C6] (do sat): khong bu
        tgt = box_target_pose((box['x'], box['y']), st, aim - (bu_c5 / 1000.0 if k == 0 else 0.0))
        e = to_frame(tgt, odom_pose(node))
        print(f'[C5] Toi hop ID {box["id"]} theo odom (lan {k + 1}): doc {e[0] * 1000:+.0f} mm, ngang {e[1] * 1000:+.0f} mm')
        ok, t, why = drive(node, lambda: tgt, a, a.tol_box_mm, a.tol_deg, a.timeout)
        r['t_c5'] = round(r.get('t_c5', 0.0) + t, 1)
        if not ok:
            print(f'     LOI: {why}')
            return r
        # [C6] do lai khi dung yen
        cam.xu_ly(True)
        node.wait(0.3)
        # 18/12/2026: marker chap chon (xe that: hop tang 2 bi loa, 4/15 khung) thi do them 15 khung, toi da
        # 45 khung (~5 s), toi khi du 8 khung co hop. Truoc: co dinh 15 khung, can 5
        xs, ys, ws, zs, fr = [], [], [], [], []
        while len(fr) < 45 and len(xs) < 8:
            them = cam.collect(15, 10.0)
            if not them:
                break
            if fr:
                print(f'     [C6] moi thay hop {len(xs)}/{len(fr)} khung, do them 15 khung')
            fr += them
            for f in them:
                rob = f['_odom']
                for b in boxes_odom(f):
                    if b[0] == box['id'] and math.hypot(b[1] - box['x'], b[2] - box['y']) < 0.03 and cung_z(box['z'], b[5]):
                        rel = to_frame((b[1], b[2]), rob)
                        xs.append(rel[0] - J1[0])
                        ys.append(rel[1] - J1[1])
                        ws.append(math.degrees(wrap(b[3] - rob[2])))
                        if b[5] is not None:
                            zs.append(b[5])
        if len(xs) < 5:
            print(f'[C6] LOI: chi thay hop {len(xs)}/{len(fr)} khung')
            return r
        x, y = median(xs), median(ys)
        if zs:
            box['z'] = median(zs)
        ex, ey = (x - PICK[0]) * 1000, (y - PICK[1]) * 1000
        print(f'[C6] Tam hop tu J1: x {x * 1000:.1f} y {y * 1000:+.1f} mm (lech {ex:+.1f}, {ey:+.1f} mm)'
              + (f', z {box["z"] * 1000:.1f} mm' if box['z'] is not None else ''))
        if lo <= x <= hi and abs(ey) <= 2 * a.tol_box_mm:
            break
        print(f'     Chua dat: can x trong {lo * 1000:.0f} .. {hi * 1000:.0f} mm, |lech y| <= {2 * a.tol_box_mm:.0f} mm')
        box['x'], box['y'] = (compose(odom_pose(node), (x + J1[0], y + J1[1], 0.0))[:2])
    inside = REGION_X[0] <= x <= REGION_X[1] and REGION_Y[0] <= y <= REGION_Y[1]
    xoay = sum(ws) / len(ws)
    xoay_med = median(ws)
    xoay_std = (sum((w - xoay) ** 2 for w in ws) / len(ws)) ** 0.5
    msg = {'id': box['id'], 'x_j1': round(x, 4), 'y_j1': round(y, 4), 'xoay_deg': round(xoay, 1),
           'trong_vung': inside, 'stamp': round(time.time(), 3)}
    cam.pub_hop.publish(String(data=json.dumps(msg)))
    print(f'     {"TRONG" if inside else "NGOAI"} vung gap. Da phat /dock_cam/hop_chon: {msg}')
    r.update(ket_qua='DAT' if inside else 'LOI_VUNG', hop_id=box['id'], x_j1=x, y_j1=y,
             khe_cuoi=gap_of(odom_pose(node), st))
    # 14/12/2026: giao thang cho tay (gap_nhanh --cho_file), tay khong do lai
    r['hop'] = {'id': int(box['id']), 'x': round(x, 5), 'y': round(y, 5),
                'xoay_deg': round(xoay_med, 2), 'xoay_std': round(xoay_std, 2), 'n': len(xs)}
    tang, du = tang_of(box['z'], a)
    if box['z'] is not None:
        r['hop'].update(z=round(box['z'], 4), tang=tang)        # 18/12/2026: gap_nhanh gap o tang nay
    # 24/12/2026: do cao gap tuyet doi = mat be tram nay + 40 mm moi tang (khong con co dinh be 160 mm cua m6)
    h_be = getattr(a, 'cao_be', a.z_tang1 - Z_TREN_BE) + HOP_CAO * (tang - 1)
    h, nguon = h_be, f'be {(h_be - HOP_CAO * (tang - 1)) * 1000:.0f} mm + tang {tang}'
    if getattr(a, 'gap_theo', 'hop') == 'hop' and box['z'] is not None:
        # 24/12/2026 (chieu): do cao gap = mat cho hop nam, suy thang tu z hop do sat o [C6]. Moi do cao trong
        # [--h_min, --h_max] deu gap duoc, khong can khai bao be hay tang (truoc: be + 40 mm x (tang - 1))
        h = box['z'] - Z_C6_TREN_MAT
        nguon = f'z hop [C6] (theo be + tang: {h_be * 1000:.1f} mm, chenh {(h - h_be) * 1000:+.1f} mm)'
        if abs(h - h_be) > H_LECH_CANH_BAO:
            print(f'     CANH BAO: do cao theo hop {h * 1000:.1f} mm lech theo be + tang {h_be * 1000:.1f} mm '
                  f'qua {H_LECH_CANH_BAO * 1000:.0f} mm. Van dung theo hop (do sat), kiem tra hop co nghieng / dat lech')
    if not a.h_min <= h <= a.h_max:
        # Ngoai khoang camera thay va tay da kiem chung: khong giao tay
        print(f'[C6] LOI: do cao gap {h * 1000:.1f} mm ngoai khoang cho phep {a.h_min * 1000:.0f} .. '
              f'{a.h_max * 1000:.0f} mm (--h_min, --h_max)')
        r['ket_qua'] = 'LOI_CAO'
        r.pop('hop', None)
        return r
    r['hop']['h'] = round(h, 4)
    r['tang'] = tang
    print(f'     Do cao gap {h * 1000:.1f} mm, theo {nguon}')
    print(f'     Giao tay: tam ({x * 1000:.1f}, {y * 1000:+.1f}) mm, xoay {xoay_med:+.1f} do '
          f'(lech chuan {xoay_std:.1f} do, {len(xs)} khung), tang {tang}'
          + (f' (z lech {du:+.1f} mm)' if du is not None else ''))
    return r


def do_hop_duoi(cam, a, tang, xy):
    """18/12/2026: xe dung o o tha, do hop tang (tang - 1) gan cho dat xy (m, tu J1). Tra ve (x, y, dz) hoac None.
    23/12/2026: dz (m) = z do duoc cua hop duoi lech bao nhieu so voi tang danh nghia, gioi han +-DZ_MAX. gap_nhanh
    cong dz vao do cao dat (truoc: chi be + 40 mm x (tang - 1), khong dung z do duoc)"""
    cam.gan(True)
    fr = cam.collect(15, 10.0)      # khung moi sau khi doi roi (bo loc ID can 3 khung)
    xs, ys, zs, ids = [], [], [], set()
    for f in fr:
        for b in f['hop']:
            if b.get('z') is None or tang_of(b['z'], a)[0] != tang - 1:
                continue
            if math.hypot(b['x_j1'] - xy[0], b['y_j1'] - xy[1]) < 0.03:
                xs.append(b['x_j1'])
                ys.append(b['y_j1'])
                zs.append(b['z'])
                ids.add(b['id'])
    if len(xs) < 5:
        print(f'[C6] CANH BAO: khong thay hop tang {tang - 1} o cho dat ({len(xs)}/{len(fr)} khung). '
              f'Dat o cho mac dinh ({xy[0] * 1000:.0f}, {xy[1] * 1000:+.0f}) mm')
        return None
    x, y = median(xs), median(ys)
    _, du = tang_of(median(zs), a)
    dz = max(-DZ_MAX, min(DZ_MAX, du / 1000.0))
    print(f'[C6] Hop tang {tang - 1} (ID {sorted(ids)}) o ({x * 1000:.1f}, {y * 1000:+.1f}) mm tu J1, '
          f'lech cho dat {(x - xy[0]) * 1000:+.1f}, {(y - xy[1]) * 1000:+.1f} mm, z lech {du:+.1f} mm '
          f'(dat bu {dz * 1000:+.1f} mm). Dat tang {tang} len tren')
    return x, y, dz


def chon_o_tha(obs, slots, so_tang):
    """23/12/2026: dem hop DANG CO tren be tha (camera [C2]) theo tung o, chon o thap nhat (lap kin tang 1 roi tang 2,
    bang nhau thi theo thu tu --o_tha). Tra ve (slot_y, tang, chieu cao tung o) hoac (None, None, ...) neu day.
    Truoc: o / tang chi theo bo dem lan toi tram trong mission, hop de san tren be bi bo qua → tha de len (xe that
    23/12: hop de san o tang 1, tay ha xuong o do, ket)."""
    st = obs['st']
    c, s = math.cos(st[2]), math.sin(st[2])
    buoc = min((abs(u - v) for i, u in enumerate(slots) for v in slots[i + 1:]), default=0.16)
    tol = buoc / 2.0                # hop gan o nao nhat thi tinh cho o do, trong nua khoang cach 2 o
    cao = [0] * len(slots)
    for h in obs['hop']:
        y_be = -(h['x'] - st[0]) * s + (h['y'] - st[1]) * c
        t = int(h.get('tang', 1))
        gan = sorted(range(len(slots)), key=lambda i: abs(slots[i] - y_be))
        if abs(slots[gan[0]] - y_be) <= tol / 2.0:
            cao[gan[0]] = max(cao[gan[0]], t)
        else:
            # hop nam giua 2 o (dat tay lech): coi nhu chiem ca 2 o gan nhat cho an toan
            for k in gan[:2]:
                if abs(slots[k] - y_be) <= tol + 0.05:
                    cao[k] = max(cao[k], t)
            print(f'     CANH BAO: hop ID {h["id"]} lech {y_be * 100:+.1f} cm doc mat be, khong trung o nao '
                  f'(--o_tha): coi nhu chiem o ke ben')
    k = min(range(len(slots)), key=lambda i: (cao[i], i))
    if cao[k] >= so_tang:
        return None, None, cao
    return slots[k], cao[k] + 1, cao


def place(node, cam, name, slot_y, a, tang=1, tu_chon=False):
    """THA: C1, C2, roi chay mu theo odom toi o tha. slot_y: lech o tha doc mat be (m, + = trai).
    tang >= 2 (18/12/2026): xong thi do hop tang duoi, tra ve r['dat_xy'] cho tay.
    tu_chon (23/12/2026): bo qua slot_y / tang truyen vao, chon theo hop dang co tren be (chon_o_tha)."""
    r = {'ket_qua': 'LOI', 'tang': tang}
    # Tha khong can chinh xac (yeu cau 05/12/2026: chi tram A gap can chinh xac). Dung sai diem quan sat
    # rong hon: thuong dat ngay lan do thu 2, khong phai chinh di chinh lai
    o = argparse.Namespace(**vars(a))
    o.tol_obs_mm = max(a.tol_obs_mm, a.tol_obs_tha_mm)
    o.tol_obs_deg = max(a.tol_obs_deg, a.tol_obs_tha_deg)
    ok, r['t_c1'] = approach_obs(node, cam, name, o)
    a.ref_yaw = getattr(o, 'ref_yaw', None)
    if not ok:
        return r
    obs = observe(node, cam, name, a)
    if obs is None:
        return r
    if tu_chon:
        slots = [float(v) for v in a.o_tha.split(',')]
        y_tu, t_tu, cao = chon_o_tha(obs, slots, a.so_tang)
        print('[C3] Be tha dang co: ' + ', '.join(f'o {u * 100:+.0f} cm {h} tang' for u, h in zip(slots, cao)))
        if y_tu is None:
            print(f'DUNG: be {name} da day ({len(slots)} o x {a.so_tang} tang)')
            r['ket_qua'] = 'DAY'
            return r
        if (y_tu, t_tu) != (slot_y, tang):
            print(f'     Doi o tha theo hop dang co: {slot_y * 100:+.0f} cm tang {tang} → {y_tu * 100:+.0f} cm tang {t_tu}')
        slot_y, tang = y_tu, t_tu
        r['tang'] = tang
    st = obs['st']
    c, s = math.cos(st[2]), math.sin(st[2])
    # Diem tha tren be (odom): sau mep be sau_tha, lech slot_y doc mat be
    px = st[0] + a.sau_tha * c - slot_y * s
    py = st[1] + a.sau_tha * s + slot_y * c
    bx, by = a.tha_x + J1[0], a.tha_y + J1[1]            # cho dat cua tay, khung xe
    final = (px - (c * bx - s * by), py - (s * bx + c * by), st[2])
    khe_cuoi = gap_of(final, st)
    print(f'[C3] O tha lech {slot_y * 100:+.0f} cm doc mat be, tang {tang}, sau mep {a.sau_tha * 100:.0f} cm. '
          f'Mep lidar cach be {khe_cuoi * 1000:.0f} mm khi dung')
    if khe_cuoi < a.khe_min:
        print(f'DUNG: khe cuoi {khe_cuoi * 1000:.0f} mm < {a.khe_min * 1000:.0f} mm')
        r['ket_qua'] = 'LOI_KHE'
        return r
    mid = lateral_first(odom_pose(node), final)
    print(f'[C4] Dich ngang {to_frame(mid, odom_pose(node))[1] * 1000:+.0f} mm')
    ok, t, why = drive(node, lambda: mid, a, a.tol_mm, a.tol_deg, a.timeout)
    if not ok:
        print(f'     LOI: {why}')
        return r
    print(f'[C5] Chay mu {to_frame(final, odom_pose(node))[0] * 1000:.0f} mm theo odom')
    ok, t, why = drive(node, lambda: final, a, a.tol_mm, a.tol_deg, a.timeout)
    if not ok:
        print(f'     LOI: {why}')
        return r
    e = to_frame(final, odom_pose(node))
    print(f'     Xong. Lech odom con {math.hypot(e[0], e[1]) * 1000:.1f} mm, {math.degrees(e[2]):+.2f} do')
    r.update(ket_qua='DAT', khe_cuoi=khe_cuoi)
    if tang >= 2:
        node.stop()
        kq = do_hop_duoi(cam, a, tang, (a.tha_x, a.tha_y))
        if kq is not None:
            r['dat_xy'], r['dat_dz'] = kq[:2], kq[2]
    r['cao_be'] = getattr(a, 'cao_be', a.z_tang1 - Z_TREN_BE)     # 24/12/2026: tay dat theo mat be tram nay
    return r


def back_off(node, m, a):
    p = odom_pose(node)
    tgt = compose(p, (-m, 0.0, 0.0))
    o = argparse.Namespace(**vars(a))
    o.vmax = a.vmax_lui     # 14/12: tham so, truoc khoa cung 0.05
    ok, t, why = drive(node, lambda: tgt, o, 20.0, 2.0, 15.0)
    print(f'[L] Lui {m * 100:.0f} cm: {"xong" if ok else "LOI " + why} sau {t:.1f} s')
    return ok, t


def save_station(node, name, a, obs=None):
    """Luu tu the AMCL hien tai (diem quan sat) lam tram camera, kem 4 goc be (vung_be, map) cho vung cam Nav2.
    obs (ket qua observe): vi tri va huong be DO DUOC so voi xe (trung binh nhieu khung). Khong co thi gia dinh
    xe vuong goc, mat be cach mep lidar dung a.khe."""
    n, dp = node.settle_amcl(15)
    p = node.pose()
    if p is None:
        print('Khong doc duoc TF map → base_footprint. navigation.launch.py (AMCL) da chay chua?')
        return False
    if obs is not None:
        rob = odom_pose(node)
        rel = to_frame(obs['st'], rob) if rob is not None else obs['rel']   # tam mat be trong khung xe hien tai
        f = compose(p, rel)                                                   # tam mat be + huong be, khung map
        fx, fy, th = f
        nguon_be = f'do: khe {(rel[0] - LIDAR_X) * 1000:.0f} mm, ngang {rel[1] * 1000:+.0f} mm, goc {math.degrees(rel[2]):+.1f} do'
    else:
        th = p[2]
        d = a.khe + LIDAR_X
        fx, fy = p[0] + d * math.cos(th), p[1] + d * math.sin(th)
        nguon_be = 'gia dinh xe vuong goc be'
    c, s = math.cos(th), math.sin(th)
    rong, sau = kich_thuoc_be(a, name)
    corners = [[round(fx + u * sau * c - v * rong / 2 * s, 3),
                round(fy + u * sau * s + v * rong / 2 * c, 3)] for u, v in ((0, 1), (1, 1), (1, -1), (0, -1))]
    path = os.path.expanduser(a.file)
    data = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    data.setdefault('map', os.path.basename(path).replace('_stations.yaml', ''))
    data.setdefault('tram', {})
    data['tram'][name] = {'x': round(p[0], 4), 'y': round(p[1], 4), 'yaw': round(math.degrees(p[2]), 2),
                          'approach': 'thang', 'viec': a.viec, 'camera': name, 'khe': a.khe,
                          'vung_be': corners, 'luu': f'{time.strftime("%Y-%m-%d %H:%M")} (camera + AMCL)'}
    with open(path, 'w', encoding='utf-8') as f:
        f.write('# Tram cho mission.py. x, y (m), yaw (do) la vi tri XE DUNG, frame map.\n'
                '# camera: ten tram trong dock_vision (station_pairs). Tram camera: x, y, yaw la DIEM QUAN SAT.\n'
                '# vung_be: 4 goc be (map). vung_cam.py sinh mat na vung cam Nav2 tu cac goc nay\n')
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    print(f'AMCL cap nhat {n} lan. Da luu tram camera {name}: ({p[0]:.4f}, {p[1]:.4f}, {math.degrees(p[2]):.2f} do) → {path}')
    print(f'     Vung be ({nguon_be}): tam mat be ({fx:.3f}, {fy:.3f}), huong {math.degrees(th):.1f} do')
    return True


def nav_pre(node, target, a, power=None):
    """Nav2 toi diem cho (lui a.pre sau tu the quan sat), kiem tra vung chap nhan. Tra ve (dat, thoi gian).
    power (CamPower): bat camera SOM khi Nav2 con cach diem cho a.cam_som (m), camera len xong (2..3 s) truoc
    khi xe toi noi, dock bat dau ngay."""
    from dock_goal import fmt, in_frame, pre_pose
    pre = pre_pose(*target, 'thang', a.pre)
    t0 = time.monotonic()

    def warm(d):
        if power is not None and 0.0 < d < a.cam_som:
            power.request('camera')
    for k in range(1 + a.retry):
        print(f'[1] Nav2 → diem cho (lan {k + 1})')
        if getattr(node, 'thoat', None) is not None:
            node.thoat(pre)         # 16/12: xe khong xoay tai cho duoc thi di ngang / cheo ra truoc
        nav_ok = node.nav(*pre, on_dist=warm if power is not None else None)
        node.wait(0.5)
        p = node.pose()
        if p is None:
            continue
        e = in_frame(p, pre)
        # 16/12/2026: Nav2 DAT (dung sai goc 4°) nhung doc AMCL 0.5 s sau lech 5.03° > --win_deg 5 → mission hong o
        # lan 3. Tram camera: C1 do lai be va tu sua vi tri, goc → vung chap nhan rong hon (--win_cam_mm, --win_cam_deg)
        win_mm, win_deg = max(a.win_mm, a.win_cam_mm), max(a.win_deg, a.win_cam_deg)
        inside = math.hypot(e[0], e[1]) * 1000 <= win_mm and abs(math.degrees(e[2])) <= win_deg
        print(f'    Nav2 {"DAT" if nav_ok else "LOI"} | AMCL so voi diem cho: {fmt(e)} | '
              f'{"trong" if inside else "NGOAI"} vung ±{win_mm:.0f} mm ±{win_deg:.0f}°')
        if inside:
            return True, time.monotonic() - t0
        if k < a.retry:
            node.wait(3.0)              # Pi qua tai mot luc (Nav2 tu choi ngay): cho roi moi gui lai
    return False, time.monotonic() - t0


def run_cam_leg(node, cam, s, name, a, visit):
    """Mot chang toi tram camera trong mission.py. s: muc tram (x, y, yaw = diem quan sat, camera, viec).
    visit: lan thu may toi tram nay (0, 1, ...) de chon o tha. Tra ve row cho bang tong ket."""
    o = argparse.Namespace(**vars(a))
    cam_defaults(o)
    if 'khe' in s:
        o.khe = float(s['khe'])
    # 24/12/2026: chieu cao mat be cua tram (m). Khong khai bao: --cao_be (mac dinh 0.160, be A / B hien tai)
    o.cao_be = float(s.get('cao_be', getattr(a, 'cao_be', 0.160)))
    o.z_tang1 = o.cao_be + Z_TREN_BE
    if 'cao_be' in s:
        print(f'     Be {name}: mat be cao {o.cao_be * 1000:.0f} mm (file tram)')
    t0 = time.monotonic()
    row = {'ten': name, 'x': s['x'], 'y': s['y'], 'yaw_deg': s['yaw'], 'approach': 'camera', 'pre_m': a.pre}
    cam.power.available()
    ok, t_nav = nav_pre(node, (s['x'], s['y'], math.radians(s['yaw'])), a, cam.power)
    row['t_nav_s'] = round(t_nav, 1)
    if not ok:
        row['ket_qua'] = 'LOI_DIEM_CHO'
        return row
    # Huong be uoc luong trong odom (tu huong tram tren ban do + AMCL): chon nghiem goc khi marker nhap nhang
    pm, po = node.pose(), odom_pose(node)
    o.ref_yaw = wrap(math.radians(s['yaw']) + po[2] - pm[2]) if pm is not None and po is not None else None
    if not cam.enable(True):
        row['ket_qua'] = 'LOI_CAMERA'
        return row
    try:
        if s.get('viec') == 'tha':
            slots = [float(v) for v in o.o_tha.split(',')]
            r = place(node, cam, s['camera'], slots[visit % len(slots)], o, tang=visit // len(slots) + 1,
                      tu_chon=getattr(o, 'tu_chon_o', True))
        else:
            r = pick(node, cam, s['camera'], o)
    finally:
        cam.enable(False, timeout=1.0)
    row['ket_qua'] = r['ket_qua']
    row['t_tiep_can_s'] = r.get('t_c1')
    row['t_tinh_chinh_s'] = round(r.get('t_c4', 0.0) + r.get('t_c5', 0.0), 1)
    if 'hop' in r:
        row['_hop'] = r['hop']
    if 'tang' in r:
        row['tang'] = r['tang']
    if 'dat_xy' in r:
        row['_dat_xy'] = r['dat_xy']
    if 'dat_dz' in r:
        row['_dat_dz'] = r['dat_dz']
    if 'cao_be' in r:
        row['_cao_be'] = r['cao_be']
    if 'x_j1' in r:
        row['cuoi_doc'] = r['x_j1'] - PICK[0]
        row['cuoi_ngang'] = r['y_j1'] - PICK[1]
    row['t_tong_s'] = round(time.monotonic() - t0, 1)
    return row


TAY_OK = ('OK', 'DA_DAT')


def run_arm(a, name, power=None):
    """Cho xe dung yen, roi chay m6_track mot chu ky (tu doc lai camera). Tra ve (ket qua, giay).
    power (CamPower): bat aruco_detector NGAY, khoi dong (2..3 s) trong luc xe dung cho --cho_tay."""
    if power is not None:
        power.set('arm', wait=False)
    print(f'[TAY] Xe dung yen {a.cho_tay:.1f} s truoc khi doc lai camera')
    time.sleep(a.cho_tay)
    m6 = os.path.expanduser(a.m6)
    cmd = ['nice', '-n', '10', sys.executable, m6] + shlex.split(a.tay_args)
    print(f'[TAY] {" ".join(cmd)}')
    t0 = time.monotonic()
    ket_qua = 'LOI_TAY'
    p = None
    try:
        p = subprocess.Popen(cmd, cwd=os.path.dirname(os.path.dirname(os.path.dirname(m6))),
                             env=dict(os.environ, PYTHONUNBUFFERED='1'),   # in tung dong ngay khi m6 chay
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        for line in p.stdout:
            print(f'    [m6] {line}', end='')
            if line.startswith('Ket qua:'):
                ket_qua = line.split(':', 1)[1].split()[0].strip()
        p.wait(timeout=10)
    except KeyboardInterrupt:
        if p is not None:
            p.terminate()
        raise
    except Exception as e:  # noqa: BLE001
        print(f'[TAY] LOI chay m6_track: {e}')
    t = time.monotonic() - t0
    print(f'[TAY] {name}: {ket_qua} sau {t:.1f} s')
    return ket_qua, t


class ArmRunner:
    """Tay chay SAN (14/12/2026): khoi dong gap_nhanh ngay khi bat dau dock (nap m6_track, IK, mo kep, HOME
    mat ~10 s) trong luc xe dang chay C1..C6. gap_nhanh dung cho truoc khi detect hop (--cho_file). Xe toi
    noi: bat aruco (neu chua), cho --cho_tay, tao file -> tay detect va gap ngay.
    Chi dung voi gap_nhanh.py (m6_track goc khong co --cho_file). --tay_muon: nhu cu (run_arm).
    mang (16/12/2026): gap xong tay GIU HOP o CARRY_F, go() tra ve 'GIU'. Xe sang tram tha, dat(): tay dat hop.
    nhieu (16/12/2026): 1 tien trinh song suot mission (gap_nhanh --nhieu). Mission khoi dong luc xe con dung o
    home, cho_san_sang() roi moi chay. Moi hop: go() / dat() cho dong 'Ket qua' moi, tien trinh khong thoat.
    Ly do (xe that 16/12, top + vmstat): moi lan mo tien trinh ROS moi trong luc Nav2 chay, Pi nghet 100 % (bao
    discovery DDS, hang doi 50-84), planner khong xac nhan kip, Nav2 tu huy."""

    def __init__(self, a, name, mang=False, be_dat='', nhieu=False):
        self.a, self.name = a, name
        self.mang, self.be_dat, self.nhieu = mang, be_dat, nhieu
        self.n_kq = 0
        self.file = f'/tmp/gap_nhanh_go_{os.getpid()}'
        self.p = None
        self.ket_qua = 'LOI_TAY'
        self.ready = False
        self.giu = False
        self.t_start = None

    @staticmethod
    def supported(a):
        return a.tay and not a.tay_muon and os.path.basename(os.path.expanduser(a.m6)).startswith('gap_nhanh')

    def start(self):
        import threading
        try:
            os.remove(self.file)
        except OSError:
            pass
        m6 = os.path.expanduser(self.a.m6)
        # nice 19 (thap nhat): luc nap IK ~6 s trung luc xe chay C1. Xe that 14/12: 1 lan base_bridge bao
        # WATCHDOG (lenh toc do > 200 ms) va 1 lan Overrun dung luc nay
        cmd = ['nice', '-n', '19', sys.executable, m6, '--cho_file', self.file]
        if self.mang:
            cmd += ['--mang'] + (['--be_dat', self.be_dat] if self.be_dat else [])
        if self.nhieu:
            cmd += ['--nhieu']
        cmd += shlex.split(self.a.tay_args)
        print(f'[TAY] Khoi dong san (trong luc xe dock): {" ".join(cmd)}')
        self.t_start = time.monotonic()
        self.p = subprocess.Popen(cmd, cwd=os.path.dirname(os.path.dirname(os.path.dirname(m6))),
                                  env=dict(os.environ, PYTHONUNBUFFERED='1'),
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.th = threading.Thread(target=self._read, daemon=True)
        self.th.start()

    def _read(self):
        for line in self.p.stdout:
            print(f'    [m6] {line}', end='')
            if line.startswith('Ket qua:'):
                self.ket_qua = line.split(':', 1)[1].split()[0].strip()
                self.n_kq += 1
            if '[gap_nhanh] SAN SANG' in line:
                if not self.ready and (not self.nhieu or self.n_kq == 0):
                    print(f'[TAY] San sang sau {time.monotonic() - self.t_start:.1f} s, cho xe toi noi')
                self.ready = True
            if '[gap_nhanh] DANG GIU HOP' in line:
                self.giu = True

    def cho_san_sang(self, timeout=40.0):
        """(nhieu) Cho tay nap xong, ve HOME, cho lenh. True: san sang."""
        t0 = time.monotonic()
        while self.p is not None and self.p.poll() is None and not self.ready and time.monotonic() - t0 < timeout:
            time.sleep(0.1)
        return self.ready and self.p is not None and self.p.poll() is None

    def _cho_ket_qua(self, k0, giu_la_xong=False):
        """(nhieu) Cho dong 'Ket qua' moi (n_kq > k0), hoac tay bao DANG GIU HOP, hoac tien trinh thoat."""
        while self.p.poll() is None and self.n_kq <= k0 and not (giu_la_xong and self.giu):
            time.sleep(0.05)
        if self.p.poll() is not None:
            self.th.join(timeout=2.0)

    def go(self, power=None, hop=None):
        """Xe da dung truoc hop: cho --cho_tay, ra lenh gap, cho tay xong. Tra ve (ket qua, giay tu luc ra lenh).
        hop (tu [C6]): tay dung luon, khong do lai (14/12/2026). None hoac --tay_do_lai: tay tu do bang aruco."""
        if power is not None:
            power.set('arm', wait=False)
        if self.p is None or self.p.poll() is not None:
            print('[TAY] LOI: tay khoi dong san da thoat truoc khi co lenh gap')
            return 'LOI_TAY', 0.0
        if not self.ready:
            print('[TAY] Tay chua san sang (dang nap / ve HOME), lenh gap se cho tay xong buoc do')
        dung_c6 = hop is not None and not getattr(self.a, 'tay_do_lai', False)
        if dung_c6:
            # Tay khong doc camera luc bat dau: khong can cho. aruco van bat (o tren) cho buoc kiem tra
            # gap hut o CARRY_F va kiem tra cho dat, khoi dong trong luc tay ha xuong gap
            noi_dung = json.dumps(dict(hop, lenh='go'))
            print(f'[TAY] Giao toa do [C6] cho tay, khong do lai: {noi_dung}')
        else:
            print(f'[TAY] Xe dung yen {self.a.cho_tay:.1f} s truoc khi tay doc camera')
            time.sleep(self.a.cho_tay)
            noi_dung = 'go'
        t0 = time.monotonic()
        k0, self.giu, self.ready = self.n_kq, False, False
        with open(self.file + '.tmp', 'w') as f:
            f.write(noi_dung + '\n')
        os.replace(self.file + '.tmp', self.file)     # ghi xong moi xuat hien, gap_nhanh khong doc do dang
        print('[TAY] Lenh gap da gui')
        try:
            if self.nhieu:
                self._cho_ket_qua(k0, giu_la_xong=self.mang)
                t = time.monotonic() - t0
                if self.mang and self.giu and self.n_kq == k0:
                    print(f'[TAY] {self.name}: DANG GIU HOP sau {t:.1f} s, xe mang sang tram tha')
                    return 'GIU', t
                kq = self.ket_qua if self.n_kq > k0 else 'LOI_TAY'
                print(f'[TAY] {self.name}: {kq} sau {t:.1f} s (tu luc ra lenh gap)')
                return kq, t
            if self.mang:
                # Gap xong tay giu hop va cho lenh dat: khong cho tien trinh thoat
                while self.p.poll() is None and not self.giu:
                    time.sleep(0.05)
                if self.giu:
                    t = time.monotonic() - t0
                    print(f'[TAY] {self.name}: DANG GIU HOP sau {t:.1f} s, xe mang sang tram tha')
                    return 'GIU', t
            self.p.wait()
            self.th.join(timeout=2.0)
        except KeyboardInterrupt:
            self.cancel()
            raise
        t = time.monotonic() - t0
        print(f'[TAY] {self.name}: {self.ket_qua} sau {t:.1f} s (tu luc ra lenh gap)')
        return self.ket_qua, t

    def dat(self, power, xy, be='', name='', tang=1, dz=0.0, h_be=None):
        """(mang) Xe da toi o tha: tay dat hop o xy (m, tu J1) len be 'be'. Tra ve (ket qua, giay)."""
        if power is not None:
            power.set('arm', wait=False)            # camera kiem tra cho dat sau khi tay ve HOME
        if self.p is None or self.p.poll() is not None or not self.giu:
            print('[TAY] LOI: tay khong con giu hop / da thoat truoc lenh dat')
            return 'LOI_TAY', 0.0
        lenh = {'lenh': 'dat', 'x': round(xy[0], 4), 'y': round(xy[1], 4)}
        if be:
            lenh['be'] = be
        if h_be is not None:
            lenh['h'] = round(float(h_be), 4)   # 24/12/2026: mat be tram tha (m), gap_nhanh uu tien hon 'be'
        if tang > 1:
            lenh['tang'] = int(tang)            # 18/12/2026: gap_nhanh dat cao them 40 mm moi tang
            if dz:
                lenh['dz'] = round(float(dz), 4)    # 23/12/2026: bu theo z do duoc cua hop duoi
        t0 = time.monotonic()
        k0 = self.n_kq
        with open(self.file + '.tmp', 'w') as f:
            f.write(json.dumps(lenh) + '\n')
        os.replace(self.file + '.tmp', self.file)
        print(f'[TAY] Lenh dat tai {name or "tram tha"}: {json.dumps(lenh)}')
        try:
            if self.nhieu:
                self._cho_ket_qua(k0)
                self.giu = False
                t = time.monotonic() - t0
                kq = self.ket_qua if self.n_kq > k0 else 'LOI_TAY'
                print(f'[TAY] {name or "tram tha"}: {kq} sau {t:.1f} s (tu luc ra lenh dat)')
                return kq, t
            self.p.wait()
            self.th.join(timeout=2.0)
        except KeyboardInterrupt:
            self.cancel()
            raise
        t = time.monotonic() - t0
        print(f'[TAY] {name or "tram tha"}: {self.ket_qua} sau {t:.1f} s (tu luc ra lenh dat)')
        return self.ket_qua, t

    def cancel(self):
        """Dock khong dat: dung tay dang cho (tay o HOME, chua gap)."""
        import signal
        if self.p is not None and self.p.poll() is None:
            print('[TAY] Huy tay dang cho, TAY VAN GIU HOP o CARRY_F: lay hop ra' if self.giu
                  else '[TAY] Huy tay dang cho (dock khong dat)')
            try:
                with open(self.file + '.tmp', 'w') as f:   # gap_nhanh doc 'huy' thi tu thoat, dong ROS dung cach
                    f.write('huy\n')
                os.replace(self.file + '.tmp', self.file)
                self.p.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                self.p.send_signal(signal.SIGINT)
                try:
                    self.p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.p.terminate()
        try:
            os.remove(self.file)
        except OSError:
            pass


def add_cam_args(ap):
    ap.add_argument('--khe', type=float, default=0.30, help='diem quan sat: mep tam lidar cach mat be (m)')
    ap.add_argument('--khe_min', type=float, default=0.03, help='khe nho nhat cho phep o vi tri cuoi (m)')
    # 14/12/2026: 30 -> 15. [C6] do lai sat hop va chinh neu lech, nen [C2] khong can 30 khung (bot ~1 s).
    # Lenh luu tram van dung 30 (xem main)
    ap.add_argument('--n_obs', type=int, default=15, help='so khung trung binh khi quan sat [C2]')
    ap.add_argument('--tol_box_mm', type=float, default=3.0,
                    help='dung sai chay odom toi hop, va lech ngang chap nhan = 2 lan gia tri nay')
    # 11/12/2026: vung gap rong 310..355 mm (truoc 340..360), cho dung du / thieu 10 mm quanh tam vung
    ap.add_argument('--du_mm', type=float, default=10.0,
                    help='cho phep DUNG DU: tam hop gan J1 hon PICK x toi da bao nhieu (mm)')
    ap.add_argument('--thieu_mm', type=float, default=10.0,
                    help='cho phep DUNG THIEU: tam hop xa J1 hon PICK x toi da bao nhieu (mm)')
    # 14/12/2026: 10 → 15. [C2] do lai be so voi vi tri THAT cua xe nen vai mm o day khong anh huong cho gap.
    # Xe that: con 13 mm o lan do 3 thi 10 mm bat chay them 1 lan (~2 s)
    ap.add_argument('--tol_obs_mm', type=float, default=15.0, help='dung sai diem quan sat (mm)')
    ap.add_argument('--tol_obs_deg', type=float, default=1.0, help='dung sai goc diem quan sat (do)')
    ap.add_argument('--tol_obs_max_mm', type=float, default=40.0,
                    help='het 5 lan do ma con lech duoi muc nay thi van tiep tuc (C2 do lai be)')
    ap.add_argument('--tol_obs_max_deg', type=float, default=2.0)
    ap.add_argument('--c1_xa', type=float, default=1.0,
                    help='[C1] con xa hon chung nay (m) thi chi chay thang ve marker, khong dung goc be do o xa')
    ap.add_argument('--c1_lui', type=float, default=0.5,
                    help='[C1] khi o xa: dung cach diem quan sat chung nay (m) roi do lai')
    ap.add_argument('--tol_obs_tha_mm', type=float, default=40.0, help='dung sai diem quan sat o tram THA (mm)')
    ap.add_argument('--tol_obs_tha_deg', type=float, default=2.0, help='dung sai goc diem quan sat o tram THA (do)')
    ap.add_argument('--win_cam_mm', type=float, default=150.0,
                    help='(tram camera) vung chap nhan diem cho, mm. C1 tu sua tiep nen rong hon --win_mm')
    ap.add_argument('--win_cam_deg', type=float, default=10.0, help='(tram camera) vung chap nhan diem cho, do')
    ap.add_argument('--lui_cam', type=float, default=0.20, help='(mission) lui sau gap / tha o tram camera (m)')
    # 14/12/2026: toc do khi dock bang camera (truoc khoa cung 0.05 m/s, 0.20 rad/s, lui 0.05 m/s).
    # Gan dich xe van tu cham: v = min(vmax, sqrt(2 acc 0.8 d), 1.5 d), nen vmax chi tac dung khi con xa.
    ap.add_argument('--vmax_cam', type=float, default=0.05, help='toc do toi da khi dock camera (m/s, <= 0.14)')
    ap.add_argument('--wmax_cam', type=float, default=0.20, help='toc do xoay toi da khi dock camera (rad/s, <= 0.35)')
    ap.add_argument('--vmax_lui', type=float, default=0.05, help='toc do lui khoi be (m/s, <= 0.14)')
    # 14/12/2026: rut duoi tiep can. Mo phong (tre banh 0.1-0.2 s): gia toc 0.08 -> 0.11 va giu 0.3 -> 0.15 s
    # bot 0.5-1.5 s moi doan, vuot dich <= 3 mm. He so duoi 2.0-2.5 nhanh hon nhung vuot toi 9 mm neu tre 0.2 s
    # 18/12/2026: xep chong. Xem dau file, muc XEP CHONG 2 TANG
    ap.add_argument('--z_tang1', type=float, default=0.1615,
                    help='z tam marker hop tang 1 (m, he tay may). Do 18/12: 161.0 (sat) .. 162.2 (30 cm). '
                         '24/12: mission tinh lai = cao_be cua tram + 1.5 mm')
    ap.add_argument('--cao_be', type=float, default=0.160,
                    help='(24/12) chieu cao mat be mac dinh (m) cho tram khong khai bao cao_be trong file tram')
    ap.add_argument('--gap_theo', choices=('hop', 'be'), default='hop',
                    help='(24/12) do cao gap: hop = z hop do o [C6] (moi do cao), be = mat be tram + 40 mm x (tang - 1)')
    # 26/12/2026: 0.150 -> 0.100 va 0.205 -> 0.230, bang gioi han gap_nhanh --bo_be (thu tai cho 25/12 dat o
    # nhieu do cao, mo hinh 17/12 dung o 160 va 190 mm)
    ap.add_argument('--h_min', type=float, default=0.100,
                    help='(24/12) do cao gap thap nhat cho phep (m). Ngoai khoang: [C6] bao LOI_CAO, tay khong chay')
    ap.add_argument('--h_max', type=float, default=0.230,
                    help='(24/12) do cao gap cao nhat (m). Truoc 0.205: camera o vi tri gap con thay marker (A tang 2 = 200)')
    ap.add_argument('--bu_tang2_mm', type=float, default=10.0,
                    help='hop tang >= 2: cua so dung [C5] lui ra chung nay mm (marker xa mep tren anh)')
    ap.add_argument('--so_tang', type=int, default=2,
                    help='(mission tha) so tang toi da moi o. Lap kin tang 1 het cac o roi moi chong tang 2')
    ap.add_argument('--bu_c5_mm', type=float, default=6.0,
                    help='[C5] lan dau cho xe tien them chung nay mm (bu do hop tu xa thay gan hon, 0 = tat)')
    ap.add_argument('--acc_cam', type=float, default=0.11,
                    help='gia toc khi dock camera (m/s2, firmware toi da ~0.117)')
    ap.add_argument('--duoi_cam', type=float, default=1.5,
                    help='he so giam toc cuoi: v <= he_so x quang con lai (1/s)')
    ap.add_argument('--giu_cam', type=float, default=0.15,
                    help='dung trong dung sai bao lau moi tinh la toi (s)')
    ap.add_argument('--sua', type=int, default=2, help='so lan chinh them sau khi do lai hop')
    ap.add_argument('--tha_x', type=float, default=PLACE[0], help='cho dat cua tay: phia truoc J1 (m)')
    ap.add_argument('--tha_y', type=float, default=PLACE[1], help='cho dat cua tay: lech trai J1 (m, + = trai)')
    ap.add_argument('--sau_tha', type=float, default=0.06, help='tam o tha cach mep be (m)')
    ap.add_argument('--o_tha', default='-0.10,0.0,0.10', help='lech cac o tha doc mat be (m, + = trai)')
    ap.add_argument('--tay', action='store_true',
                    help='gap xong (DAT) thi xe dung yen --cho_tay giay roi canh tay gap that (m6_track)')
    # 14/12/2026: 3.0 -> 1.0 s. Xe da dung yen suot luc [C6] do. aruco khoi dong ~3 s chay chong luc cho nay
    ap.add_argument('--cho_tay', type=float, default=1.0, help='(--tay) xe dung yen bao lau truoc khi tay doc camera (s)')
    ap.add_argument('--tay_muon', action='store_true',
                    help='(--tay) nhu truoc 14/12: chi khoi dong tay sau khi xe toi noi, aruco bat luc do, cho 3 s')
    # 14/12/2026 do tren xe: bat som thi C5 + C6 cham them 3.2 s (Pi xu ly anh cham, 1 Overrun) ma tay detect
    # chi nhanh hon 2.9 s → hoa. Mac dinh KHONG bat som (it tai hon)
    ap.add_argument('--tay_do_lai', action='store_true',
                    help='(--tay) tay tu do lai hop bang aruco (nhu truoc 14/12). Mac dinh: dung toa do [C6]')
    ap.add_argument('--aruco_som', action='store_true',
                    help='(--tay) bat aruco tu dau [C5] (mac dinh: bat khi xe da toi truoc hop)')
    ap.add_argument('--m6', default='~/amm_ws/prototype/tools/m6_track.py', help='(--tay) duong dan m6_track.py')
    ap.add_argument('--tay_args', default='run', help="(--tay) tham so m6_track, vd 'run --tai-cho'")
    ap.add_argument('--cam_som', type=float, default=1.0,
                    help='(mission, cam_manager) bat camera khi Nav2 con cach diem cho bao nhieu (m)')
    ap.add_argument('--cpus', default='auto',
                    help='nhan CPU cho lenh nay va m6_track. auto: may tu 4 nhan → tru nhan cuoi (cho ros2_control)')
    ap.add_argument('--be_rong', type=float, default=0.405)
    ap.add_argument('--be_sau', type=float, default=0.32)
    ap.add_argument('--kich_thuoc', default='A:0.39x0.24,B:0.315x0.24',
                    help='(luu) tung be RONG_MAT_TRUOCxSAU (m). Be khac: --be_rong/--be_sau')


def pin_cpus(spec):
    """Ghim tien trinh nay (va moi tien trinh con, vd m6_track) vao cac nhan spec. auto: tru nhan cuoi."""
    n = os.cpu_count() or 1
    spec = str(spec).strip()
    if spec.lower() == 'auto':
        cpus = set(range(n - 1)) if n >= 4 else set()
    else:
        cpus = set()
        for part in filter(None, (v.strip() for v in spec.split(','))):
            lo, _, hi = part.partition('-')
            cpus.update(range(int(lo), int(hi or lo) + 1))
        cpus &= set(range(n))
    if cpus:
        try:
            os.sched_setaffinity(0, cpus)
        except OSError as e:
            print(f'Khong ghim duoc CPU {sorted(cpus)}: {e}')


def check_cam_speed(ap, a):
    # 25/12/2026: tran 0.13 -> 0.14 m/s, theo gioi han xe that (amm_base_controllers_real.yaml max_velocity 0.14
    # tu 18/12). Tranh 0.09 .. 0.11 (cong huong con lan)
    if not 0.02 <= a.vmax_cam <= 0.14:
        ap.error('--vmax_cam phai trong 0.02 .. 0.14 m/s')
    if not 0.05 <= a.wmax_cam <= 0.35:
        ap.error('--wmax_cam phai trong 0.05 .. 0.35 rad/s')
    if not -10.0 <= a.bu_c5_mm <= 15.0:
        ap.error('--bu_c5_mm phai trong -10 .. 15 mm')
    if not 0.03 <= a.acc_cam <= 0.117:
        ap.error('--acc_cam phai trong 0.03 .. 0.117 m/s2 (gioi han ramp firmware)')
    if not 0.5 <= a.duoi_cam <= 4.0:
        ap.error('--duoi_cam phai trong 0.5 .. 4.0')
    if not 0.02 <= a.vmax_lui <= 0.14:      # 25/12/2026: 0.13 -> 0.14 nhu --vmax_cam
        ap.error('--vmax_lui phai trong 0.02 .. 0.14 m/s')
    if not 0.10 <= a.h_min < a.h_max <= 0.30:
        ap.error('--h_min, --h_max phai thoa 0.10 <= h_min < h_max <= 0.30 m')


def cam_defaults(a):
    """Toc do gan be (rieng cho camera, ghi de tham so dock). 14/12/2026: truoc khoa cung 0.05 m/s,
    0.20 rad/s. Nay lay tu --vmax_cam / --wmax_cam (mac dinh giu nhu cu)."""
    a.vmax = a.vmax_cam
    a.wmax = a.wmax_cam
    a.acc = a.acc_cam
    a.duoi = a.duoi_cam
    a.giu = a.giu_cam


def load_j1():
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('amm_base_description'), 'config', 'camera_arm_calib.yaml')
        with open(p, encoding='utf-8') as f:
            d = yaml.safe_load(f)
        return (float(d.get('j1_x', 0.055)), float(d.get('j1_y', 0.0)))
    except Exception:  # noqa: BLE001
        return (0.055, 0.0)


J1 = load_j1()


def load_tay():
    """Dich toi hop va vung gap tu camera_arm_calib.yaml (calib_sync.py chep tu m6_track.yaml)."""
    global PICK, REGION_X, REGION_Y
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('amm_base_description'), 'config', 'camera_arm_calib.yaml')
        with open(p, encoding='utf-8') as f:
            d = yaml.safe_load(f) or {}
    except Exception:  # noqa: BLE001
        return
    if 'pick_xy' in d:
        PICK = tuple(float(v) for v in d['pick_xy'])
    if 'region_x' in d:
        REGION_X = tuple(float(v) for v in d['region_x'])
    if 'region_y' in d:
        REGION_Y = tuple(float(v) for v in d['region_y'])


load_tay()


def main():
    from dock_goal import add_dock_args
    ap = argparse.ArgumentParser(description='Dock bang camera (dock_vision)')
    ap.add_argument('lenh', choices=['quan_sat', 'gap', 'tha', 'lui', 'luu'])
    ap.add_argument('tram', nargs='?', default='A')
    ap.add_argument('--o', type=int, default=1, help='(tha) so thu tu o tha trong --o_tha')
    ap.add_argument('--tang', type=int, default=1, help='(tha) tang dat (2: do hop tang 1 o o do, in vi tri)')
    ap.add_argument('--m', type=float, default=0.20, help='(lui) quang lui (m)')
    ap.add_argument('--file', default='', help='(luu) file tram')
    ap.add_argument('--viec', default='', help='(luu) gap | tha')
    add_dock_args(ap)
    add_cam_args(ap)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if a.lenh == 'luu':
        a.n_obs = max(a.n_obs, 30)      # luu tram: can chinh xac, giu 30 khung
    check_cam_speed(ap, a)
    cam_defaults(a)
    pin_cpus(a.cpus)
    rclpy.init(args=sys.argv)
    node = Dock()
    cam = Cam(node)
    enabled = False
    try:
        # Node moi can vai giay de nhan TF (05/12: Pi tai nang, /odometry/filtered co luc ngat 0.4 s)
        t_wait = time.monotonic()
        while odom_pose(node) is None and time.monotonic() - t_wait < 8.0:
            node.wait(0.2)
        if odom_pose(node) is None:
            print('Khong co TF odom → base_footprint sau 8 s. real_base (EKF) da chay chua?')
            return
        node.wait(0.5)
        if a.lenh == 'lui':
            back_off(node, a.m, a)
            return
        cam.power.available()
        t0 = time.monotonic()
        if not cam.enable(True):
            return
        enabled = True
        if a.lenh == 'quan_sat':
            ok, _ = approach_obs(node, cam, a.tram, a)
            if ok:
                observe(node, cam, a.tram, a)
        elif a.lenh == 'gap':
            runner = ArmRunner(a, a.tram) if ArmRunner.supported(a) else None
            if runner is not None:
                runner.start()
            try:
                r = pick(node, cam, a.tram, a)
            except BaseException:
                if runner is not None:
                    runner.cancel()
                raise
            print(f'\nKET QUA: {r["ket_qua"]} | tong {time.monotonic() - t0:.1f} s')
            if r['ket_qua'] in ('DAT', 'LOI_VUNG'):
                print('Do bang thuoc: mep tam lidar toi mat marker hop, tam hop lech so voi duong giua xe.')
            if a.tay and r['ket_qua'] == 'DAT':
                node.stop()
                cam.enable(False)            # tat dock_vision cho nhe Pi: tay dung aruco_detector cua nhom
                enabled = False
                kq, _ = runner.go(cam.power, r.get('hop')) if runner is not None else run_arm(a, a.tram, cam.power)
                print(f'\nKET QUA TAY: {kq}' + ('' if kq in TAY_OK else '  → kiem tra tay truoc khi chay xe'))
            elif runner is not None:
                runner.cancel()
        elif a.lenh == 'tha':
            slots = [float(v) for v in a.o_tha.split(',')]
            r = place(node, cam, a.tram, slots[a.o % len(slots)], a, tang=a.tang)
            print(f'\nKET QUA: {r["ket_qua"]} | tong {time.monotonic() - t0:.1f} s')
        elif a.lenh == 'luu':
            if not a.file:
                print('Can --file')
                return
            ok, _ = approach_obs(node, cam, a.tram, a)
            obs = observe(node, cam, a.tram, a) if ok else None
            if obs is not None:
                save_station(node, a.tram, a, obs)
    except KeyboardInterrupt:
        print('\nCtrl+C: dung')
    finally:
        node.stop()
        if enabled:
            cam.enable(False, timeout=1.0)
        cam.power.restore()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
