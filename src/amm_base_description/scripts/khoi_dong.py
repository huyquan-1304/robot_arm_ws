#!/usr/bin/env python3
"""Dieu phoi khoi dong mot lenh (amm_full.launch.py, 14/12/2026).

Chay tuan tu tung giai doan, giai doan dat moi sang giai doan sau. Bat dong co la buoc CUOI.
Mot giai doan khong dat trong thoi han: dung lai, bao LOI, KHONG bat dong co. Sua xong goi
  ros2 service call /khoi_dong/chay_lai std_srvs/srv/Trigger
de chay tiep tu dung giai doan loi.

Hai lan chay (launch goi):
  khoi_dong.py nen     giai doan 1..6 (phan cung, cam bien, an toan). Dat het thi THOAT 0,
                       launch moi bat Nav2 (home_xe) hoac camera, va lan chay thu 2
  khoi_dong.py chinh   [ban do, xe o home, Nav2 neu home_xe], home tay, dong bo controller, bat dong co

Theo doi: ros2 topic echo /khoi_dong/trang_thai
"""

import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String, UInt16
from std_srvs.srv import SetBool, Trigger

from dong_bo_tay import KhoiDongLaiController, goi_dich_vu

# Bit status tay (ros_link.h)
A_ENABLED, A_NOT_HOMED, A_HOMING = 1 << 0, 1 << 7, 1 << 10
A_LOI = (0b11111 << 2) | (1 << 9)          # CAN_ERROR, STALL_J1..J4, ESTOP
A_ESTOP = 1 << 9
A_LOI_CUNG = 0b11111 << 2                  # 17/12: loi that (CAN, ket truc). ESTOP chi la co mem, xem b_home_tay
# Bit status xe (base_bridge_node.py)
B_ENABLED = 1 << 0
B_LOI = (0b1111 << 2) | (1 << 7) | (1 << 8)   # FAULT 4 banh, I2C_ERROR, ESTOP


class Loi(Exception):
    pass


class KhoiDong(Node):
    def __init__(self, pha):
        super().__init__('khoi_dong_nen' if pha == 'nen' else 'khoi_dong')
        p = lambda n, v: self.declare_parameter(n, v).value   # noqa: E731
        self.pha = pha
        self.home_xe = bool(p('home_xe', False))
        self.home_tay = str(p('home_tay', 'luon'))          # luon | neu_can
        self.arm_ctrl = str(p('arm_controller', 'arm_stream_controller'))
        self.dem_nguoc = float(p('dem_nguoc_s', 5.0))         # canh bao truoc khi tay tu home

        # Du lieu nhan duoc
        self.a_st = self.b_st = None
        self.t_imu = self.t_ekf = None
        self.scan_t = []
        self.lift_state = None
        # 14/12/2026 (top tren xe that): node nay 23-36 % mot nhan SUOT sau SAN SANG vi van giai ma 4 luong 50 Hz
        # bang Python. Xong het thi huy moi dang ky (luong chinh, xem main), chi giu topic trang thai va dich vu
        self.subs = [
            self.create_subscription(UInt16, '/stm32_bridge/status', lambda m: setattr(self, 'a_st', m.data), 10),
            self.create_subscription(UInt16, '/base_bridge/status', lambda m: setattr(self, 'b_st', m.data), 10),
            self.create_subscription(Imu, '/imu/corrected', self._on_imu, qos_profile_sensor_data),
            self.create_subscription(Odometry, '/odometry/filtered', self._on_ekf, 10),
            self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data),
            self.create_subscription(String, '/lift_home/state', lambda m: setattr(self, 'lift_state', m.data), 10),
        ]

        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, '/khoi_dong/trang_thai', q)
        self.create_service(Trigger, '/khoi_dong/chay_lai', self._srv_chay_lai)
        self.cli = {}
        self.kdl = KhoiDongLaiController(self)

        buoc_nen = [
            ('Ket noi STM32 (tay + xe)', self.b_ket_noi),
            ('Controller (5 cai active)', self.b_controller),
            ('IMU do bias (xe DUNG YEN)', self.b_imu),
            ('Lidar /scan on dinh', self.b_lidar),
            ('EKF /odometry/filtered', self.b_ekf),
            ('Dung an toan (collision_monitor)', self.b_an_toan),
        ]
        buoc_xe = [
            ('Ban do + AMCL', self.b_dinh_vi),
            ('Xe o HOME (lift_home dinh vi lai)', self.b_xe_home),
            ('Nav2 active', self.b_nav2),
        ] if self.home_xe else []
        buoc_tay = [
            ('Home tay', self.b_home_tay),
            ('Dong bo controller tay', self.b_dong_bo),
            ('Bat dong co tay va xe', self.b_bat_dong_co),
        ]
        tong = len(buoc_nen) + len(buoc_xe) + len(buoc_tay)
        if pha == 'nen':
            self.buoc, self.so_dau = buoc_nen, 1
        else:
            self.buoc, self.so_dau = buoc_xe + buoc_tay, len(buoc_nen) + 1
        self.tong = tong
        self.i = 0
        self.dang_chay = False
        self.xong = False
        self.lock = threading.Lock()
        self._bao(f'Bat dau ({"co" if self.home_xe else "KHONG"} home xe, home tay {self.home_tay})')
        self._chay()

    # ---------- nhan du lieu ----------
    def _on_imu(self, _m):
        self.t_imu = time.monotonic()

    def _on_ekf(self, _m):
        self.t_ekf = time.monotonic()

    def _on_scan(self, _m):
        now = time.monotonic()
        self.scan_t = [t for t in self.scan_t if now - t < 3.0] + [now]

    # ---------- tien ich ----------
    def _bao(self, msg, loi=False):
        self.pub.publish(String(data=msg))
        (self.get_logger().error if loi else self.get_logger().info)(msg)

    def _c(self, typ, name):
        if name not in self.cli:
            self.cli[name] = self.create_client(typ, name)
        return self.cli[name]

    def _cho(self, dk, timeout, mo_ta, nhac=10.0):
        """Cho dk() dung. Qua timeout: Loi. Moi nhac giay in lai dang cho gi."""
        t0 = time.monotonic()
        t_nhac = t0 + nhac
        while True:
            r = dk()
            if r:
                return r
            now = time.monotonic()
            if now - t0 > timeout:
                raise Loi(f'{mo_ta} (qua {timeout:.0f} s)')
            if now > t_nhac:
                self.get_logger().info(f'  ... dang cho: {mo_ta} ({now - t0:.0f} s)')
                t_nhac = now + nhac
            time.sleep(0.2)

    def _lifecycle_active(self, mgr, timeout):
        cli = self._c(Trigger, f'/{mgr}/is_active')

        def dk():
            try:
                return goi_dich_vu(cli, Trigger.Request(), 2.0).success
            except RuntimeError:
                return False
        self._cho(dk, timeout, f'{mgr} chua active')
        return 'active'

    # ---------- chay tuan tu ----------
    def _chay(self):
        with self.lock:
            if self.dang_chay or self.xong:
                return False
            self.dang_chay = True
        threading.Thread(target=self._vong, daemon=True).start()
        return True

    def _vong(self):
        try:
            while self.i < len(self.buoc):
                ten, f = self.buoc[self.i]
                so = f'[{self.so_dau + self.i}/{self.tong}]'
                self._bao(f'{so} {ten}: DANG CHO')
                t0 = time.monotonic()
                try:
                    chi_tiet = f()
                except Loi as e:
                    self._bao(f'{so} {ten}: LOI: {e}. Dong co KHONG bat. Sua xong goi: '
                              'ros2 service call /khoi_dong/chay_lai std_srvs/srv/Trigger', loi=True)
                    return
                except Exception as e:   # noqa: BLE001
                    self._bao(f'{so} {ten}: LOI bat ngo: {e!r}. Goi /khoi_dong/chay_lai de thu lai', loi=True)
                    return
                self._bao(f'{so} {ten}: DAT ({time.monotonic() - t0:.1f} s){" " + chi_tiet if chi_tiet else ""}')
                self.i += 1
            self.xong = True
            if self.pha == 'nen':
                self._bao('Phan cung va cam bien DAT. Bat ' + ('Nav2' if self.home_xe else 'camera') + ' ...')
            else:
                self._bao('=== SAN SANG: tay da home va bat, xe da bat' +
                          (', Nav2 active, xe o home' if self.home_xe else ' (khong Nav2, home_xe:=false)') + ' ===')
        finally:
            with self.lock:
                self.dang_chay = False

    def _srv_chay_lai(self, _req, res):
        if self.xong:
            res.success, res.message = False, 'Da xong het, khong co gi chay lai'
        elif self._chay():
            res.success, res.message = True, f'Chay lai tu buoc {self.so_dau + self.i}: {self.buoc[self.i][0]}'
        else:
            res.success, res.message = False, 'Dang chay, xem /khoi_dong/trang_thai'
        return res

    # ---------- giai doan nen ----------
    def b_ket_noi(self):
        self._cho(lambda: self.a_st is not None, 20, 'chua co /stm32_bridge/status (cap USB, nguon STM32)')
        self._cho(lambda: self.b_st is not None, 20, 'chua co /base_bridge/status')
        return f'(tay {self.a_st}, xe {self.b_st})'

    def b_controller(self):
        can = ['joint_state_broadcaster', 'mecanum_drive_controller', self.arm_ctrl,
               'wrist_controller', 'gripper_controller']
        thieu = []

        def dk():
            nonlocal thieu
            try:
                st = self.kdl.trang_thai()
            except RuntimeError:
                thieu = ['(controller_manager chua tra loi)']
                return False
            thieu = [c for c in can if st.get(c) != 'active']
            return not thieu
        try:
            self._cho(dk, 60, 'controller chua active')
        except Loi as e:
            raise Loi(f'{e}: {", ".join(thieu)}')
        return ''

    def b_imu(self):
        self._cho(lambda: self.t_imu is not None, 90,
                  'chua co /imu/corrected: IMU chua do xong bias, giu xe DUNG YEN, xem log imu_bias_calibrator')
        return ''

    def b_lidar(self):
        t_dat = None

        def dk():
            nonlocal t_dat
            now = time.monotonic()
            hz = len([t for t in self.scan_t if now - t < 2.0]) / 2.0
            if hz >= 5.0:
                t_dat = t_dat or now
                return now - t_dat >= 5.0 and hz
            t_dat = None
            return False
        hz = self._cho(dk, 60, '/scan duoi 5 Hz (rplidar_guard dang reset? kiem tra cap lidar)')
        return f'({hz:.1f} Hz)'

    def b_ekf(self):
        self._cho(lambda: self.t_ekf is not None and time.monotonic() - self.t_ekf < 1.0, 30,
                  'chua co /odometry/filtered (EKF)')
        return ''

    def b_an_toan(self):
        self._lifecycle_active('lifecycle_manager_safety', 60)
        self._cho(lambda: len(self.scan_t) > 0, 5, 'collision_monitor khong co /scan')
        return ''

    # ---------- giai doan chinh ----------
    def b_dinh_vi(self):
        return self._lifecycle_active('lifecycle_manager_localization', 60) and ''

    def b_xe_home(self):
        self._cho(lambda: self.b_st is not None, 10, 'khong co /base_bridge/status')
        self._cho(lambda: self.lift_state is not None, 30, 'chua co /lift_home/state (lift_home chua chay)')
        time.sleep(2.0)                       # cho lift_home nhan /map va vai vong quet
        res = goi_dich_vu(self._c(Trigger, '/lift_home/relocalize'), Trigger.Request(), 10.0)
        if not res.success:
            raise Loi(f'{res.message}. Dat xe ve HOME roi chay lai')
        self.get_logger().info(f'  {res.message}')
        time.sleep(0.5)
        self._cho(lambda: self.lift_state == 'NORMAL', 15, f'lift_home chua ve NORMAL (dang {self.lift_state})')
        return f'({res.message.split(" tai ")[0]})'

    def b_nav2(self):
        return self._lifecycle_active('lifecycle_manager_navigation', 120) and ''

    def b_home_tay(self):
        # Node vua chay (lan 'chinh'): cho tin status dau tien (14/12: doc ngay thi a_st con None)
        self._cho(lambda: self.a_st is not None, 10, 'khong co /stm32_bridge/status')
        st = self.a_st
        if self.home_tay == 'neu_can' and not st & (A_NOT_HOMED | A_HOMING):
            return '(da home san, bo qua: home_tay:=neu_can)'
        # 17/12/2026: co ESTOP con sot tu lan chay truoc (Ctrl+C, proxy dung khan) khong con chan home.
        # STM32 tu xoa ESTOP khi bat dau home (ros_link.c run_home). Chi loi that (CAN, ket truc) moi chan.
        if st & A_LOI_CUNG:
            raise Loi(f'tay dang bao loi (status {st}). Ket truc / CAN, xem log stm32_bridge')
        if st & A_ESTOP:
            self.get_logger().warn(f'  Tay con co ESTOP tu lan truoc (status {st}), home se xoa co nay')
        if st & A_ENABLED:
            goi_dich_vu(self._c(SetBool, '/stm32_bridge/enable'), SetBool.Request(data=False), 5.0)
            self._cho(lambda: not self.a_st & A_ENABLED, 5, 'tat tay truoc khi home khong duoc')
        for k in range(int(self.dem_nguoc), 0, -1):
            self._bao(f'  !!! TAY SE TU HOME SAU {k} s, TRANH XA TAY !!!')
            time.sleep(1.0)
        res = goi_dich_vu(self._c(Trigger, '/stm32_bridge/home'), Trigger.Request(), 5.0)
        if not res.success:
            raise Loi(f'/stm32_bridge/home tu choi: {res.message}')
        t0 = time.monotonic()
        thay_homing = False

        def dk():
            nonlocal thay_homing
            s = self.a_st
            if s & A_HOMING:
                thay_homing = True
                return False
            # Het HOMING: xong (dat hay loi). Chua thay HOMING thi doi 3 s cho chac STM32 da nhan lenh
            return thay_homing or time.monotonic() - t0 > 3.0
        self._cho(dk, 90, 'tay home chua xong')
        if self.a_st & A_NOT_HOMED:
            raise Loi(f'home LOI, con khop chua home (status {self.a_st}). Xem den opto / console STM32')
        return f'({time.monotonic() - t0:.0f} s)'

    def b_dong_bo(self):
        time.sleep(1.0)                       # cho goc sau home ve toi controller
        ctrls = [self.arm_ctrl, 'wrist_controller', 'gripper_controller']
        try:
            active, missing = self.kdl.chay(ctrls)
        except RuntimeError as e:
            raise Loi(str(e))
        if missing:
            raise Loi(f'controller khong active: {", ".join(missing)}')
        return ''

    def b_bat_dong_co(self):
        self._cho(lambda: self.a_st is not None and self.b_st is not None, 10, 'khong co status tay / xe')
        st = self.a_st
        if st & (A_LOI_CUNG | A_NOT_HOMED | A_HOMING):
            raise Loi(f'tay chua san sang (status {st})')
        if st & A_ESTOP:
            # 17/12: chi con co ESTOP (vd home_tay:=neu_can bo qua home). Lenh bat dong co ben duoi xoa co
            # nay (ros_link.c on_enable), tay giu nguyen vi tri.
            self.get_logger().warn(f'  Tay con co ESTOP tu lan truoc (status {st}), bat dong co se xoa co nay')
        res = goi_dich_vu(self._c(SetBool, '/stm32_bridge/enable'), SetBool.Request(data=True), 5.0)
        if not res.success:
            raise Loi(f'bat tay bi tu choi: {res.message}')
        self._cho(lambda: self.a_st & A_ENABLED, 3, 'tay chua bao ENABLED')
        if self.home_xe and self.lift_state != 'NORMAL':
            raise Loi(f'lift_home dang {self.lift_state}, khong bat xe (tay DA bat)')
        if self.b_st is None or self.b_st & B_LOI:
            raise Loi(f'xe bao loi (status {self.b_st}), khong bat xe (tay DA bat)')
        res = goi_dich_vu(self._c(SetBool, '/base_bridge/enable'), SetBool.Request(data=True), 5.0)
        if not res.success:
            raise Loi(f'bat xe bi tu choi: {res.message} (tay DA bat)')
        self._cho(lambda: self.b_st & B_ENABLED, 3, 'xe chua bao ENABLED (tay DA bat)')
        return f'(tay {self.a_st}, xe {self.b_st})'


def main():
    pha = 'chinh'
    for a in sys.argv[1:]:
        if a in ('nen', 'chinh'):
            pha = a
    rclpy.init(args=sys.argv)
    node = KhoiDong(pha)
    code = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if pha == 'nen' and node.xong:
                time.sleep(0.3)       # cho tin trang thai cuoi gui di
                break
            if node.xong and node.subs:
                for sub in node.subs:
                    node.destroy_subscription(sub)
                node.subs = []
                node.get_logger().info('Xong: huy dang ky cam bien, node chi con giu trang thai (gan 0 % CPU)')
    except KeyboardInterrupt:
        code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
