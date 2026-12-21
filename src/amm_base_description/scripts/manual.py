#!/usr/bin/env python3
"""CHE DO MANUAL bang tay cam (21/12/2026): lai xe va chay tung khop tay may.

CHAY 1 LENH (21/12): ros2 launch amm_base_description manual.launch.py   (Bluetooth, xem launch/manual.launch.py)

Tay cam Machenike G3 V2 cam bo thu 2.4G vao MAY TINH (VM), joy_linux chay tren VM phat /joy qua wifi.
Node nay chay tren PI (gan xe): watchdog nam o phia xe, wifi mat thi xe va tay tu dung.

  VM:  ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js1 -p autorepeat_rate:=20.0 -p deadzone:=0.05
  Pi:  ros2 run amm_base_description manual.py

  BLUETOOTH (21/12, tay cam X+HOME ghep thang vao Pi, khong qua wifi). Pi can module joydev + uhid
  (/etc/modules-load.d/tay-cam.conf). joy_linux chay TREN PI, tat joy tren VM (2 nguon /joy se tranh nhau):
  Pi:  ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js0 -p autorepeat_rate:=20.0 -p deadzone:=0.05
  Pi:  ros2 run amm_base_description manual.py --ros-args -p ket_noi:=bt
  So do BT (hid-generic): nut 0 A 1 B 3 X 4 Y 6 LB 7 RB 11 START 13 L3 14 R3 (BACK, HOME khong co)
                          truc 0/1 can trai, 2/3 can phai, 4 RT, 5 LT, 6/7 D-pad

21/12: joy_node (SDL) khong mo duoc tay cam tren VM (khong in 'Opened joystick'), jstest /dev/input/js1 doc
duoc (ZhiXu Controller, 8 truc, 11 nut, kieu xpad). Dung joy_linux doc thang /dev/input/js1. So do joy_linux:
  nut  0 A  1 B  2 X  3 Y  4 LB  5 RB  6 BACK  7 START  8 HOME  9 L3  10 R3
  truc 0 can trai ngang  1 can trai doc  2 LT  3 can phai ngang  4 can phai doc  5 RT  6 D-pad ngang  7 D-pad doc
  joy_linux doi dau: day len / sang trai = +. Co: nha = +1, bop het = -1, chua cham lan nao = 0 (coi la nha).
  D-pad la TRUC (trai = +1, len = +1), khong phai nut.

AN TOAN
  - Phai GIU LB (deadman) thi xe / tay moi chay. Buong ra: xe ve 0, tay dung tai cho.
  - Watchdog: > 0.5 s khong co /joy (wifi mat, tay cam tat) thi coi nhu buong LB.
  - Xe di qua /cmd_vel → collision_monitor: vung dung lidar van con khi lai tay.
  - Chi phat /cmd_vel khi dang giu LB (va 0.3 s sau khi buong de dua ve 0), con lai IM LANG:
    khong tranh lenh voi Nav2 / mission khi khong dung tay cam.
  - DUNG KHAN: bam 2 nut can (L3 + R3) cung luc o bat ky che do nao: tat banh xe (/base_bridge/enable
    false) va ESTOP tay (/stm32_bridge/estop). Bat lai: giu LB + bam START.

CHE DO (BACK, hoac START khi KHONG giu LB, doi XE ↔ TAY. Terminal in che do moi)
  XE   can trai doc: tien / lui     can trai ngang: di ngang (mecanum)     can phai ngang: xoay
       RT (co phai): ga, nha = cham (--v_cham), bop het = toi da (--v_max)
  TAY  (21/12, cach 1: giu nut chon khop, moi luc 1 khop) Moi thao tac tay deu phai dang giu LB.
       giu X + can trai ngang: J1 xoay de      giu Y + can trai doc: J2 vai
       giu B + can trai doc:   J3 khuyu        giu A + can trai doc: J4 co tay
       (chieu khop theo can: tham so dau_khop, 21/12 dao J1 va J3. Toc do theo do day can, day het = khop_dps)
       LT / RT: J5 xoay kep (bop cang sau cang nhanh)
       RB: kep <-> mo (moi lan bam doi)      D-pad len: ve HOME (J1..J5 = 0, cham)
       D-pad trai / phai: nhich khop dang giu (X/Y/B/A) -1 / +1 do
  Ca 2 che do: so do nut / truc o tham so (mac dinh theo joy_linux + tay cam kieu xpad, xem tren).

TAY MAY
  J1..J4 qua /arm_stream_controller/joint_trajectory, J5 qua /wrist_controller, kep qua /gripper_controller
  (chu de joint_trajectory cua JointTrajectoryController: moi tin nhan moi thay quy dao cu). Lenh = goc dang
  lenh + toc do x dt, gioi han trong [--min, --max] moi khop (mac dinh hep hon gioi han firmware +-90 do).
  Goc dang lenh lay tu /joint_states luc bat dau giu LB.
"""

import math
import time

import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import UInt16
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['JOINT_1', 'JOINT_2', 'JOINT_3', 'JOINT_4']
KHOP = ARM + ['JOINT_5']
GRIP = 'GRIPPER_JOINT'


def song_ngang(x, dz):
    """Vung chet + bac 2 (tinh o giua can, nhay o mep)."""
    if abs(x) < dz:
        return 0.0
    s = (abs(x) - dz) / (1.0 - dz)
    return math.copysign(s * s, x)


def tien_toi(cur, tgt, step):
    return tgt if abs(tgt - cur) <= step else cur + math.copysign(step, tgt - cur)


def buoc_khop(q, v, dich, a, lo, hi, dt):
    """Mot buoc dt cua 1 khop (do, do/s): toc do tien dan toi dich voi gia toc a, ham som de dung truoc
    gioi han [lo, hi]. Tra ve (q, v, cham_gioi_han)."""
    if v > 0 and hi - q <= v * v / (2 * a) + abs(v) * dt:
        dich = 0.0
    elif v < 0 and q - lo <= v * v / (2 * a) + abs(v) * dt:
        dich = 0.0
    if dich > 0 and q >= hi or dich < 0 and q <= lo:
        dich = 0.0
    v = tien_toi(v, dich, a * dt)
    q2 = max(lo, min(hi, q + v * dt))
    cham = q2 != q + v * dt
    if cham:
        v = 0.0
    return q2, v, cham


class Manual(Node):
    def __init__(self):
        super().__init__('manual')
        p = self.declare_parameter
        # So do nut / truc theo cach ket noi (21/12, xem dau file). Tung nut van doi duoc bang -p nut_x:=...
        #   bo_thu: bo thu 2.4G, kieu xpad (11 nut). bt: Bluetooth X+HOME "Xbox Wireless Controller" qua
        #   hid-generic (15 nut, do bang js0 tren Pi). BT: BACK va HOME la phim da phuong tien, KHONG co trong js
        kieu = p('ket_noi', 'bo_thu').value
        nut0 = dict(bo_thu=dict(a=0, b=1, x=2, y=3, lb=4, rb=5, back=6, start=7, l3=9, r3=10),
                    bt=dict(a=0, b=1, x=3, y=4, lb=6, rb=7, back=-1, start=11, l3=13, r3=14))
        truc0 = dict(bo_thu=dict(lx=0, ly=1, lt=2, rx=3, ry=4, rt=5, dpad_x=6, dpad_y=7),
                     bt=dict(lx=0, ly=1, rx=2, ry=3, rt=4, lt=5, dpad_x=6, dpad_y=7))
        if kieu not in nut0:
            raise ValueError(f'ket_noi phai la bo_thu hoac bt, nhan {kieu}')
        self.b = {k: p(f'nut_{k}', v).value for k, v in nut0[kieu].items()}
        self.ax = {k: p(f'truc_{k}', v).value for k, v in truc0[kieu].items()}
        self.co_nha = p('co_nha', 1.0).value         # gia tri truc co luc nha (joy_linux +1)
        self.dau = {k: p(f'dau_{k}', v).value for k, v in dict(lx=1.0, ly=1.0, rx=1.0).items()}
        self.v_max = p('v_max', 0.13).value          # m/s tien lui (gioi han xe that)
        self.vy_max = p('vy_max', 0.08).value        # m/s ngang (banh kim loai di ngang hay troi)
        self.w_max = p('w_max', 0.35).value          # rad/s
        self.v_cham = p('v_cham', 0.35).value        # ti le khi nha RT
        self.a_lin = p('a_lin', 0.25).value          # m/s2
        self.a_ang = p('a_ang', 0.8).value           # rad/s2
        # 21/12: cham hon (truoc 20/10/12/20) va co gia toc: bat dau / dung khong giat
        self.khop_dps = p('khop_dps', [15.0, 8.0, 10.0, 15.0, 60.0]).value
        # 21/12 (3): gia toc gap doi (quy dao tinh truoc da em, 25/12/15/30 thi dat toc do mat 0.6 s → cam giac tre)
        self.khop_dps2 = p('khop_dps2', [50.0, 25.0, 30.0, 60.0, 200.0]).value
        # 21/12 xe that: J1 va J3 chay nguoc chieu can → dao dau (can / D-pad → goc khop)
        self.dau_khop = p('dau_khop', [-1.0, 1.0, -1.0, 1.0, 1.0]).value
        self.lo = p('min', [-85.0, -85.0, -85.0, -85.0, -80.0]).value
        self.hi = p('max', [85.0, 30.0, 30.0, 85.0, 80.0]).value
        self.kep = p('kep_rad', 0.538).value         # 820 us (m6_track grip_hold)
        self.mo = p('mo_rad', 1.141).value           # GRIPPER_OPEN
        self.dz = p('vung_chet', 0.12).value
        self.cho_joy = p('watchdog_s', 0.5).value
        self.chu_ky = 0.05

        self.pub_v = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.pub_arm = self.create_publisher(JointTrajectory, '/arm_stream_controller/joint_trajectory', 10)
        self.pub_wr = self.create_publisher(JointTrajectory, '/wrist_controller/joint_trajectory', 10)
        self.pub_gr = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.cli_base = self.create_client(SetBool, '/base_bridge/enable')
        self.cli_arm_en = self.create_client(SetBool, '/stm32_bridge/enable')
        self.cli_estop = self.create_client(Trigger, '/stm32_bridge/estop')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Joy, '/joy', self.on_joy, qos)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        # 21/12 (3): theo doi trang thai STM32. Tay dung yen lau → WATCHDOG / tat dong co (18/12 gap_nhanh cung gap):
        # lenh gui ma tay khong chay, phai bam nhieu lan. Giu LB o che do TAY ma tay dang tat thi tu bat lai
        self.st_tay = None
        self.t_bat_tay = 0.0
        self.da_dung_khan = False
        self.create_subscription(UInt16, '/stm32_bridge/status', self.on_status, 10)

        self.joy, self.t_joy, self.truoc = None, 0.0, None
        self.js = {}
        self.che_do = 'XE'
        self.v = [0.0, 0.0, 0.0]
        self.t_buong = None          # luc buong LB (phat 0 them 0.3 s)
        self.da_lai = False          # vua giu LB o che do XE (buong thi phai dua ve 0)
        self.q = None                # goc dang lenh J1..J5 (rad), None = chua lay
        self.vk = [0.0] * 5          # toc do khop dang lenh (do/s), tang / giam dan theo khop_dps2
        self.khoa_gui, self.t_gui, self.dai_gui = None, 0.0, 0.0     # quy dao J1..J4 da gui (21/12)
        self.dang_kep = False
        self.create_timer(self.chu_ky, self.tick)
        self.get_logger().info('MANUAL san sang. Giu LB de chay, BACK doi XE/TAY, L3+R3 dung khan. Che do: XE')

    # ---------------- vao ----------------
    def on_status(self, m):
        st = int(m.data)
        if st != self.st_tay:
            ten = [t for b, t in ((0, 'ENABLED'), (1, 'WATCHDOG'), (2, 'CAN_ERROR'), (7, 'NOT_HOMED'), (8, 'LIMIT'),
                                  (9, 'ESTOP'), (10, 'HOMING')) if st & (1 << b)]
            self.get_logger().info(f'STM32 tay: {ten or ["TAT"]}')
        self.st_tay = st

    def tay_san_sang(self):
        """True neu tay dang bat. Khong thi goi bat lai (toi da 1 lan / 2 s), tru khi vua dung khan."""
        if self.st_tay is None or self.st_tay & 1:
            return True
        if self.da_dung_khan:
            self.get_logger().warning('Tay dang tat sau DUNG KHAN: giu LB + bam START de bat lai',
                                      throttle_duration_sec=2.0)
            return False
        now = time.monotonic()
        if now - self.t_bat_tay > 2.0:
            self.t_bat_tay = now
            self.get_logger().warning('Tay dang TAT (watchdog / dung lau): tu bat lai')
            self.goi(self.cli_arm_en, SetBool.Request(data=True), '/stm32_bridge/enable')
        return False

    def on_js(self, m):
        for n, x in zip(m.name, m.position):
            self.js[n] = x

    def on_joy(self, m):
        self.joy, self.t_joy = m, time.monotonic()
        nhan = self.nhan_moi(m)
        if nhan('l3') and self.nut(m, 'r3') or nhan('r3') and self.nut(m, 'l3'):
            self.dung_khan()
            return
        giu = self.nut(m, 'lb')
        # 21/12: BT khong co BACK → bam START (khong giu LB) cung doi che do. Giu LB + START: bat lai
        if nhan('back') or (nhan('start') and not giu):
            self.che_do = 'TAY' if self.che_do == 'XE' else 'XE'
            if not any(self.vk):
                self.q = None             # khop con dang ham thi giu goc lenh, ham xong moi doc lai
            self.get_logger().info(f'Che do: {self.che_do}' + (
                ' (giu LB + X/Y/B/A: J1/J2/J3/J4, LT/RT: J5, RB: kep/mo, D-pad len: HOME)' if self.che_do == 'TAY' else ''))
        if nhan('start') and giu:
            self.bat_lai()
        if self.che_do == 'TAY' and giu:
            if nhan('rb'):
                self.dang_kep = not self.dang_kep
                self.gripper(self.kep if self.dang_kep else self.mo, 'KEP' if self.dang_kep else 'MO')
            k = self.khop_giu(m)
            if k is not None and (nhan('trai') or nhan('phai')):
                self.nhich(k, (1.0 if nhan('phai') else -1.0) * self.dau_khop[k])
            if nhan('len'):
                self.ve_home()
        self.truoc = m

    def nut(self, m, k):
        if self.b.get(k, 0) < 0:
            return False                                      # nut khong co (BACK qua Bluetooth)
        if k in ('len', 'xuong', 'trai', 'phai'):            # D-pad la truc (joy_linux)
            i = self.ax['dpad_y' if k in ('len', 'xuong') else 'dpad_x']
            v = m.axes[i] if i < len(m.axes) else 0.0
            return v > 0.5 if k in ('len', 'trai') else v < -0.5
        i = self.b[k]
        return i < len(m.buttons) and m.buttons[i] == 1

    def nhan_moi(self, m):
        def f(k):
            return self.nut(m, k) and not (self.truoc is not None and self.nut(self.truoc, k))
        return f

    def truc(self, k):
        i = self.ax[k]
        return self.joy.axes[i] if self.joy is not None and i < len(self.joy.axes) else 0.0

    def ga(self, k='rt'):
        """Co 0 (nha) .. 1 (bop het). joy_linux: nha +1, bop het -1. Dung 0.0 = chua cham lan nao = nha."""
        v = self.truc(k)
        if v == 0.0:
            return 0.0
        return max(0.0, min(1.0, abs(v - self.co_nha) / 2.0))

    def khop_giu(self, m):
        """Khop dang chon bang nut giu: X J1, Y J2, B J3, A J4. None neu khong giu nut nao."""
        for nut, i in (('x', 0), ('y', 1), ('b', 2), ('a', 3)):
            if self.nut(m, nut):
                return i
        return None

    # ---------------- vong 20 Hz ----------------
    def tick(self):
        con_joy = self.joy is not None and time.monotonic() - self.t_joy < self.cho_joy
        giu = con_joy and self.nut(self.joy, 'lb')
        if self.joy is not None and not con_joy and self.t_buong is None and any(self.v):
            self.get_logger().warning('Mat tin hieu tay cam > %.1f s: dung' % self.cho_joy)
        if self.che_do == 'XE' and giu:
            self.t_buong, self.da_lai = None, True
            k = self.v_cham + (1.0 - self.v_cham) * self.ga()
            tx = self.dau['ly'] * song_ngang(self.truc('ly'), self.dz) * self.v_max * k
            ty = self.dau['lx'] * song_ngang(self.truc('lx'), self.dz) * self.vy_max * k
            tw = self.dau['rx'] * song_ngang(self.truc('rx'), self.dz) * self.w_max * k
            self.lai(tx, ty, tw)
        else:
            if self.t_buong is None and (any(self.v) or self.da_lai):
                self.t_buong, self.da_lai = time.monotonic(), False
            if self.t_buong is not None and (time.monotonic() - self.t_buong < 0.3 or any(self.v)):
                self.lai(0.0, 0.0, 0.0)          # ham ve 0 roi phat them 0.3 s, sau do im lang
        if self.che_do == 'TAY' or any(self.vk):
            self.chay_khop(giu and self.che_do == 'TAY')

    def lai(self, tx, ty, tw):
        k = 2.0 if tx == ty == tw == 0.0 else 1.0       # buong / dung: ham gap doi
        dl, da = k * self.a_lin * self.chu_ky, k * self.a_ang * self.chu_ky
        self.v = [tien_toi(self.v[0], tx, dl), tien_toi(self.v[1], ty, dl), tien_toi(self.v[2], tw, da)]
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist = Twist()
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = self.v
        self.pub_v.publish(m)

    # ---------------- tay may ----------------
    def lay_q(self):
        if self.q is None:
            if not all(n in self.js for n in KHOP):
                self.get_logger().warning('Chua co /joint_states du J1..J5', throttle_duration_sec=2.0)
                return False
            self.q = [self.js[n] for n in KHOP]
        return True

    def gui(self, chi_so, t):
        """Gui goc lenh cua khop chi_so (0..4), toi trong t giay."""
        if chi_so < 4:
            self.pub_traj(self.pub_arm, ARM, self.q[:4], t)
        else:
            self.pub_traj(self.pub_wr, ['JOINT_5'], [self.q[4]], t)

    def pub_traj(self, pub, names, pos, t):
        m = JointTrajectory()
        m.joint_names = list(names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in pos]
        pt.time_from_start.sec = int(t)
        pt.time_from_start.nanosec = int((t - int(t)) * 1e9)
        m.points = [pt]
        pub.publish(m)

    def kep_gioi_han(self, i, deg):
        return max(self.lo[i], min(self.hi[i], deg))

    def chay_khop(self, giu):
        """21/12: toc do khop tang / giam dan (khop_dps2) thay vi bat / tat: dung va bat dau khong giat.
        Buong can / nut khop: ham ve 0 theo gia toc. Buong LB (hoac mat tay cam): ham gap doi."""
        dich = [0.0] * 5
        if giu:
            i = self.khop_giu(self.joy)
            if i is not None:
                # 21/12 (3): bac 1 (truoc bac 2: day nhe gan nhu khong chay, phai day > 43 % moi qua muc dau)
                x = self.truc('lx' if i == 0 else 'ly')
                s = 0.0 if abs(x) < self.dz else math.copysign((abs(x) - self.dz) / (1.0 - self.dz), x)
                dich[i] = s * self.dau_khop[i] * self.khop_dps[i]
            # J5: RT tang goc, LT giam. Bac 1, vung chet 5 %
            s5 = self.ga('rt') - self.ga('lt')
            if abs(s5) > 0.05:
                dich[4] = s5 * self.dau_khop[4] * self.khop_dps[4]
        if not any(dich) and not any(self.vk):
            if not giu:
                self.q = None             # lan giu LB sau doc lai goc that tu /joint_states
            return
        if any(dich) and not any(self.vk) and not self.tay_san_sang():
            self.q = None                 # tay tat: chua chay, bat lai xong doc lai goc that
            return
        if not self.lay_q():
            self.vk = [0.0] * 5
            return
        # 21/12 (2): J1..J4 gui CA QUY DAO tinh truoc (diem 50 ms, co toc do), chi gui lai khi doi dich hoac
        # sap het. Truoc: moi 50 ms gui 1 diem moi, JTC bat dau lai doan moi tu goc DO DUOC (tre hon goc lenh vi
        # tre phan hoi STM32) → lenh giat lui moi 50 ms, khop rung. J5 (servo, trang thai = lenh) giu cach cu
        he = [1.0 if giu else 2.0] * 5
        for j in range(4):
            # 21/12 (3): 10 muc, toi thieu 20 % (truoc 4 muc 25/50/75/100, can nho bi lam tron ve 0)
            r = dich[j] / self.khop_dps[j]
            if r:
                r = math.copysign(max(0.2, round(abs(r) * 10.0) / 10.0), r)
            dich[j] = r * self.khop_dps[j]
        khoa = tuple(round(x, 3) for x in dich[:4]) + (giu,)
        now = time.monotonic()
        if any(dich[:4]) or any(self.vk[:4]):
            if khoa != self.khoa_gui or (any(dich[:4]) and now - self.t_gui > self.dai_gui - 1.0):
                self.gui_ke_hoach(dich, he)
                self.khoa_gui, self.t_gui = khoa, now
        else:
            self.khoa_gui = None
        co_tay = False
        for j in range(5):
            qd, v0 = math.degrees(self.q[j]), self.vk[j]
            if not dich[j] and not v0:
                continue
            qd, self.vk[j], cham = buoc_khop(qd, v0, dich[j], self.khop_dps2[j] * he[j], self.lo[j], self.hi[j],
                                             self.chu_ky)
            if cham or (dich[j] and not self.vk[j] and not v0):
                self.get_logger().warning(f'J{j + 1} cham gioi han {qd:+.0f} do', throttle_duration_sec=1.0)
            self.q[j] = math.radians(qd)
            co_tay = co_tay or j == 4
        if co_tay:
            self.gui(4, 2.0 * self.chu_ky)

    def gui_ke_hoach(self, dich, he, toi_da=6.0):
        """Mo phong J1..J4 tu (q, vk) hien tai theo buoc_khop, gui 1 quy dao nhieu diem cho arm_stream_controller."""
        q = [math.degrees(x) for x in self.q[:4]]
        v = list(self.vk[:4])
        m = JointTrajectory()
        m.joint_names = list(ARM)
        # 21/12 (5): NOI TIEP tu goc LENH, khong tu goc do. JTC nhan quy dao moi co moc 0 thi chen diem dau = goc DO
        # (tre hon goc lenh ~1.8 do khi dang chay 15 do/s): moi lan doi can / buong can, lenh nhay ~1.8 do trong 50 ms
        # (~36 do/s) → J1, J2 giat ban khi dung. Nay: header.stamp = luc nay - 5 ms, diem dau (5 ms) = goc lenh hien
        # tai + toc do hien tai. Khi JTC nhan thi diem dau da qua, JTC noi suy thang tren quy dao moi, khong chen goc do
        tre = 0.005
        m.header.stamp = (self.get_clock().now() - Duration(nanoseconds=int(tre * 1e9))).to_msg()
        p0 = JointTrajectoryPoint()
        p0.positions = [math.radians(x) for x in q]
        p0.velocities = [math.radians(x) for x in v]
        p0.time_from_start.nanosec = int(tre * 1e9)
        m.points.append(p0)
        t, dt = 0.0, self.chu_ky
        # 21/12 (4): diem CUOI phai co toc do 0. JTC (Jazzy, allow_nonzero_velocity_at_trajectory_end mac dinh
        # false) TU CHOI quy dao ket thuc khi khop con chay: xe that 14:24, J1 chieu duong khong chay (toi gioi
        # han +85 phai > 6 s nen diem cuoi con 15 do/s), chieu am chay duoc (cham gioi han trong 6 s, dung o 0).
        # Nay: chay toi toi_da roi ham ve 0 o cuoi. Gui lai truoc khi het 1 s nen khi giu can khop khong ham giua chung
        dich_cuoi = [0.0] * 4
        while True:
            het = t >= toi_da - 1e-9
            if het and not any(v):
                break
            for j in range(4):
                q[j], v[j], _ = buoc_khop(q[j], v[j], dich_cuoi[j] if het else dich[j],
                                          self.khop_dps2[j] * he[j], self.lo[j], self.hi[j], dt)
            t += dt
            pt = JointTrajectoryPoint()
            pt.positions = [math.radians(x) for x in q]
            pt.velocities = [math.radians(x) for x in v]
            ns = int(round((t + tre) * 1e9))
            pt.time_from_start.sec, pt.time_from_start.nanosec = ns // 1000000000, ns % 1000000000
            m.points.append(pt)
            if not any(v) and not any(dich[:4]):
                break
        self.dai_gui = min(t, toi_da)
        self.pub_arm.publish(m)
        chay = [f'J{j + 1} {dich[j]:+.1f}' for j in range(4) if dich[j]]
        self.get_logger().info('Tay: ' + (', '.join(chay) + ' do/s' if chay else 'ham dung'),
                               throttle_duration_sec=0.5)

    def nhich(self, i, d):
        if not self.tay_san_sang() or not self.lay_q() or any(self.vk):
            return
        moi = self.kep_gioi_han(i, math.degrees(self.q[i]) + d)
        self.q[i] = math.radians(moi)
        self.gui(i, max(0.3, abs(d) / self.khop_dps[i]))
        self.get_logger().info(f'J{i + 1} -> {moi:+.1f} do')

    def ve_home(self):
        if not self.tay_san_sang() or not self.lay_q() or any(self.vk):
            return
        t = max(2.0, max(abs(math.degrees(self.q[i])) / (0.5 * self.khop_dps[i]) for i in range(5)))
        self.q = [0.0] * 5
        self.pub_traj(self.pub_arm, ARM, self.q[:4], t)
        self.pub_traj(self.pub_wr, ['JOINT_5'], [0.0], t)
        self.get_logger().info(f'Ve HOME trong {t:.1f} s (giu LB, buong thi tay van chay tiep toi HOME)')

    def gripper(self, q, ten):
        if not self.tay_san_sang():
            return
        self.pub_traj(self.pub_gr, [GRIP], [q], 0.3)
        self.get_logger().info(f'Kep -> {ten}')

    # ---------------- dung khan ----------------
    def goi(self, cli, req, ten):
        if not cli.service_is_ready():
            self.get_logger().error(f'Khong thay dich vu {ten}')
            return
        cli.call_async(req)

    def dung_khan(self):
        self.lai(0.0, 0.0, 0.0)
        self.v = [0.0, 0.0, 0.0]
        self.goi(self.cli_estop, Trigger.Request(), '/stm32_bridge/estop')
        self.goi(self.cli_base, SetBool.Request(data=False), '/base_bridge/enable')
        self.q, self.vk = None, [0.0] * 5
        self.da_dung_khan = True
        self.get_logger().error('DUNG KHAN: tat banh xe, ESTOP tay. Bat lai: giu LB + bam START')

    def bat_lai(self):
        self.goi(self.cli_arm_en, SetBool.Request(data=True), '/stm32_bridge/enable')
        self.goi(self.cli_base, SetBool.Request(data=True), '/base_bridge/enable')
        self.q, self.da_dung_khan = None, False
        self.get_logger().info('Bat lai banh xe va tay')


def main():
    rclpy.init()
    n = Manual()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.lai(0.0, 0.0, 0.0)
        except Exception:  # noqa: BLE001
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
