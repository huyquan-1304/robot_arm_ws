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

Diem khop = ti le tia lidar (0.15 den 8 m) co diem cuoi cach o chiem cho tren ban do <= match_tol m.
Tim 2 buoc (thu mo phong 03/12/2026: buoc 5 cm voi dung sai 10 cm cho nhieu vi tri cung 100 %):
  tho  ± search_xy (buoc 5 cm), ± search_yaw_deg (buoc 2.5°), cham voi dung sai match_tol
  tinh ± 5 cm (buoc 1 cm), ± 2.5° (buoc 0.5°) quanh diem tho, cham voi dung sai 1 o ban do (5 cm)

Chay (can AMCL dang chay: localization.launch.py, va IMU wit_imu tren xe that):
  ros2 run amm_base_description lift_home.py
Theo doi:
  ros2 topic echo /lift_home/state
Dinh vi lai ve home bang tay (vd luc moi bat, hoac thu tren mo phong):
  ros2 service call /lift_home/relocalize std_srvs/srv/Trigger
Luu vi tri AMCL hien tai lam home (xe dang dung DUNG o home), ghi ~/.ros/amm_home_pose.yaml:
  ros2 run amm_base_description lift_home.py --save
"""

import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_ros import Buffer, TransformListener

HOME_FILE = Path.home() / '.ros' / 'amm_home_pose.yaml'
G = 9.81


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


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
        self.match_min = p('match_min', 0.70).value       # ti le khop toi thieu
        self.search_xy = p('search_xy', 0.10).value       # m, tim quanh home (dat tay khong chinh xac)
        self.search_yaw = p('search_yaw_deg', 10.0).value
        self.recheck_s = p('recheck_s', 2.0).value
        self.reloc_wait_s = p('reloc_wait_s', 2.5).value  # doi AMCL xu ly vong quet sau initialpose
        self.odom_topic = p('odom_topic', '/odometry/filtered').value
        self.disable_motors = p('disable_motors', True).value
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

        self.tf_buf = Buffer()
        # Luong rieng: relocalize() co sleep, TF van phai cap nhat trong luc do
        self.tf_listener = TransformListener(self.tf_buf, self, spin_thread=True)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, '/imu/euler_deg', self._on_euler, 20)
        self.create_subscription(Imu, '/imu/data_raw', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.pub_state = self.create_publisher(String, '~/state', 10)
        self.cli_nomotion = self.create_client(Empty, '/request_nomotion_update')
        self.cli_enable = self.create_client(SetBool, '/base_bridge/enable')
        self.create_service(Trigger, '~/relocalize', self._srv_relocalize)
        self.create_timer(0.05, self._tick)
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info(
            f'Home = ({self.home[0]:.3f}, {self.home[1]:.3f}, {self.home[2]:.1f}°). '
            f'Nhac: nghieng > {self.tilt_deg}° hoac |a - g| > {self.accel_dev} m/s². '
            f'Khop toi thieu {self.match_min * 100:.0f} %')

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
        fine = np.zeros_like(occ)
        pad1 = np.pad(occ, 1)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                fine |= pad1[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
        self.grid_fine = fine
        self.get_logger().info(f'Nhan ban do {w} x {h} o, {res} m/o')

    def _on_scan(self, m):
        if self.lidar_tf is None:
            try:
                t = self.tf_buf.lookup_transform('base_footprint', m.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            self.lidar_tf = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        r = np.asarray(m.ranges, dtype=np.float32)
        a = m.angle_min + np.arange(len(r), dtype=np.float32) * m.angle_increment
        ok = np.isfinite(r) & (r >= max(0.15, m.range_min)) & (r <= min(8.0, m.range_max))
        lx, ly, lyaw = self.lidar_tf
        # Diem cuoi trong khung base_footprint
        self.scan = (lx + r[ok] * np.cos(a[ok] + lyaw), ly + r[ok] * np.sin(a[ok] + lyaw))

    def _on_euler(self, m):
        self.tilt = (m.vector.x, m.vector.y)

    def _on_imu(self, m):
        a = m.linear_acceleration
        self.acc_dev_now = abs(math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z) - G)

    def _on_odom(self, m):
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
    def _set_state(self, st, msg=None, warn=False):
        if st != self.state:
            self.state = st
            self._publish_state()
        if msg:
            # rclpy cam cung 1 dong code ghi log lan info lan warn ("Logger severity cannot be changed
            # between calls", crash tren xe that 03/12/2026): tach 2 dong rieng
            if warn:
                self.get_logger().warn(msg)
            else:
                self.get_logger().info(msg)

    def _publish_state(self):
        self.pub_state.publish(String(data=self.state))

    def _motors_off(self):
        if not self.disable_motors:
            return
        if self.cli_enable.service_is_ready():
            self.cli_enable.call_async(SetBool.Request(data=False))
            self.get_logger().warn('Da TAT dong co')
        else:
            self.get_logger().warn('Khong goi duoc /base_bridge/enable de tat dong co')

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
        try:
            t = self.tf_buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                math.degrees(yaw_of(t.transform.rotation)))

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
        self._set_state('NORMAL', msg)

    def _srv_relocalize(self, _req, res):
        if self.reloc is not None:
            res.success, res.message = False, 'Dang dinh vi lai, doi xong roi goi lai'
            return res
        ok, msg = self.relocalize()
        if not ok:
            self.get_logger().warn(msg)
        else:
            msg += '. Ket qua cuoi in o log va /lift_home/state ve NORMAL'
        res.success, res.message = ok, msg
        return res

    # ── vong lap ──
    def _tick(self):
        if self.reloc is not None:
            self._reloc_step()
            return
        if self.tilt is None:
            return
        now = time.monotonic()
        roll, pitch = self.tilt
        if self.base is None:
            self.base = (roll, pitch)
        dr, dp = wrap_deg(roll - self.base[0]), wrap_deg(pitch - self.base[1])
        dev = max(abs(dr), abs(dp))

        if self.state == 'NORMAL':
            lifted = dev > self.tilt_deg or (not self.moving and self.acc_dev_now > self.accel_dev)
            if lifted:
                self.lift_since = self.lift_since or now
                if now - self.lift_since >= self.lift_hold:
                    self._set_state('LIFTED', f'XE BI NHAC: nghieng {dev:.1f}°, |a - g| {self.acc_dev_now:.1f} m/s². '
                                    'Vi tri AMCL khong con tin duoc', warn=True)
                    self._motors_off()
                    self.settle_since = None
            else:
                self.lift_since = None
                # Cap nhat cham goc nen khi xe dung yen tren san
                if not self.moving and dev < 1.0:
                    k = 0.01
                    self.base = (self.base[0] + k * dr, self.base[1] + k * dp)
            return

        # LIFTED / NOT_HOME: cho xe duoc dat xuong, on dinh, roi thu home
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
            self.get_logger().info(msg)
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
