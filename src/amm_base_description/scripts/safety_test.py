#!/usr/bin/env python3
"""Do khoang cach dung cua collision_monitor: cho xe chay thang vao vat can.

Can chay voi safety:=true (gazebo.launch.py hoac real_base.launch.py).
Script phat lenh len /cmd_vel. collision_monitor quyet dinh giam toc hoac dung.

Chay (MOI LAN 1 LENH, doi in xong ket qua):
  # Mo phong (world amm_room). --start dat xe ve (0, 0) truoc moi bai, ket qua khong phu thuoc bai truoc
  ros2 run amm_base_description safety_test.py forward --sim --start 0,0
  ros2 run amm_base_description safety_test.py back    --sim --start 0,0
  ros2 run amm_base_description safety_test.py left    --sim --start 0,0
  ros2 run amm_base_description safety_test.py right   --sim --start 0,0
  # Footprint co canh tay (phai khop arm:=true luc launch)
  ros2 run amm_base_description safety_test.py forward --sim --start 0,0 --arm
  # Xe that (KHONG co --start, dat xe bang tay)
  ros2 run amm_base_description safety_test.py forward --arm

Huong: forward | left | back | right
Script tu dung khi: xe da dung han sau khi collision_monitor bao STOP,
hoac da di --max_dist (mac dinh 5 m), hoac qua --timeout giay that (mac dinh 180 s).
Nhan Ctrl+C bat ky luc nao: phat lenh 0 roi thoat.

Ket qua in ra va ghi them 1 dong vao safety_test.csv (thu muc dang dung):
  v_lenh      toc do lenh (m/s). Lui bi controller gioi han 0.03 m/s
  hl_giam     khoang ho (mep footprint → vat can) luc vao vung giam toc (m)
  hl_dung     khoang ho luc collision_monitor bao STOP (m)
  v_dung      toc do thuc te luc bao STOP (m/s, tu odometry)
  t_tre       tu luc bao STOP den luc xe bat dau giam toc (s)
  s_tre       quang duong trong t_tre (m)
  t_ham       tu luc bat dau giam toc den luc dung han (s)
  s_ham       quang duong trong t_ham (m)
  a_ham       gia toc ham = v_dung² / (2 s_ham) (m/s²). Dien vao d_dung = v·t_tre + v²/(2a)
  hl_cuoi     khoang ho cuoi cung khi xe da dung (m). Phai > 0
Thoi diem bat dau giam toc: noi suy tuyen tinh toc do trong khoang 80 % → 20 % v_dung, keo nguoc ve v_dung.

Khoang ho do bang lidar: diem gan nhat nam trong hanh lang rong bang than xe phia truoc mat,
tru mep footprint doc tu config/safety_zones.yaml (giong vung cua collision_monitor).
Lidar mo phong nhieu ±1.5 cm: cac cot khoang ho chinh xac khoang 1 cm.
"""

import argparse
import csv
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:  # chua cai nav2_msgs
    CollisionMonitorState = None

PACKAGE_NAME = 'amm_base_description'
DIRS = {
    'forward': (1.0, 0.0),
    'back': (-1.0, 0.0),
    'left': (0.0, 1.0),
    'right': (0.0, -1.0),
}
ACTION = {0: 'DO_NOTHING', 1: 'STOP', 2: 'SLOWDOWN', 3: 'APPROACH', 4: 'LIMIT'}
V_REST = 0.005       # m/s, duoi muc nay coi nhu dung han
WORLD = 'amm_world'  # ten <world> trong file .sdf
ROBOT = 'amm_base'


def load_footprint(arm):
    """(rear, front, half_width) tu safety_zones.yaml: ban da cai, khong co thi ban canh script."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory(PACKAGE_NAME)) / 'config' / 'safety_zones.yaml')
    except Exception:
        pass
    candidates.append(Path(__file__).resolve().parent.parent / 'config' / 'safety_zones.yaml')
    for f in candidates:
        if f.exists():
            z = yaml.safe_load(f.read_text(encoding='utf-8'))
            fp = z['footprint']
            front = max(fp['front'], z['arm']['front']) if arm else fp['front']
            return fp['rear'], front, fp['half_width']
    raise FileNotFoundError('Khong tim thay config/safety_zones.yaml')


def teleport(x, y, yaw):
    """Dat xe ve (x, y, yaw) trong Gazebo Harmonic."""
    req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: 0.01}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    cmd = ['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req]
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
    if 'true' not in out.stdout:
        raise RuntimeError(f'Khong dat duoc vi tri xe: {out.stdout} {out.stderr}')


class SafetyTest(Node):
    def __init__(self, a):
        super().__init__('safety_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, a.sim)])
        self.a = a
        self.rear, self.front, self.hw = load_footprint(a.arm)
        ux, uy = DIRS[a.direction]
        self.vx, self.vy = ux * a.speed, uy * a.speed

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.scan_tf = None          # (x, y, yaw) lidar_link trong base_footprint
        self.clear = None            # khoang ho hien tai (m)
        self.pose = None             # (x, y) tu odometry
        self.speed_meas = 0.0
        self.state = 'DO_NOTHING'

        self.start_pose = None
        self.slow = None             # dict luc vao vung giam toc
        self.stop = None             # dict luc bao STOP
        self.samples = []            # (t, toc do, pose) sau STOP
        self.rest_since = None
        self.done = False
        self.wall0 = time.monotonic()   # chi de bao loi va timeout
        self.t0 = None                  # dong ho ROS (mo phong: sim time) luc bat dau chay

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, a.odom, self._on_odom, 10)
        if CollisionMonitorState is not None:
            self.create_subscription(
                CollisionMonitorState, '/collision_monitor_state', self._on_state, 10)
        else:
            self.get_logger().warn('Khong import duoc nav2_msgs: khong biet luc STOP')
        self.create_timer(0.05, self._tick)   # 20 Hz, giong teleop

    def _now(self):
        """Giay theo dong ho ROS tinh tu luc bat dau. Mo phong cham hon thuc van do dung."""
        return self.get_clock().now().nanoseconds * 1e-9 - self.t0

    # ── du lieu vao ──
    def _on_scan(self, msg):
        if self.scan_tf is None:
            try:
                t = self.tf_buf.lookup_transform('base_footprint', msg.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.scan_tf = (t.transform.translation.x, t.transform.translation.y, yaw)
        lx, ly, lyaw = self.scan_tf
        best = math.inf
        for i, r in enumerate(msg.ranges):
            if not (msg.range_min <= r <= msg.range_max):
                continue
            ang = msg.angle_min + i * msg.angle_increment + lyaw
            d = self._corridor(lx + r * math.cos(ang), ly + r * math.sin(ang))
            if d is not None and d < best:
                best = d
        self.clear = best

    def _corridor(self, x, y):
        """Khoang ho theo huong chay neu diem nam trong hanh lang truoc mat xe, nguoc lai None."""
        dname, F, R, W = self.a.direction, self.front, self.rear, self.hw
        if dname == 'forward' and x > F and abs(y) <= W:
            return x - F
        if dname == 'back' and x < R and abs(y) <= W:
            return R - x
        if dname == 'left' and y > W and R <= x <= F:
            return y - W
        if dname == 'right' and y < -W and R <= x <= F:
            return -W - y
        return None

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)
        v = msg.twist.twist.linear
        self.speed_meas = math.hypot(v.x, v.y)
        if self.stop is not None and self.t0 is not None and not self.done:
            self.samples.append((self._now(), self.speed_meas, self.pose))

    def _on_state(self, msg):
        self.state = ACTION.get(msg.action_type, str(msg.action_type))
        if self.t0 is None:
            return
        now = self._now()
        self.get_logger().info(f'[{now:5.2f} s] collision_monitor: {self.state} ({msg.polygon_name})')
        snap = {'t': now, 'clear': self.clear, 'pose': self.pose, 'v': self.speed_meas}
        if self.state == 'SLOWDOWN' and self.slow is None:
            self.slow = snap
        if self.state == 'STOP' and self.stop is None:
            self.stop = snap
        # STOP thoang qua roi chay lai (vd nguoi di ngang qua vung dung): bo, cho lan STOP sau
        if self.state != 'STOP' and self.stop is not None and 'pose_rest' not in self.stop:
            self.get_logger().warn('STOP thoang qua, xe chay lai: bo so lieu lan STOP nay')
            self.stop = None
            self.samples = []
            self.rest_since = None

    # ── vong lap ──
    def _tick(self):
        if self.done:
            return
        if self.pose is None or self.clear is None:
            if time.monotonic() - self.wall0 > 5.0 and not hasattr(self, '_warned'):
                self._warned = True
                self.get_logger().warn('Chua co /scan, odometry hoac TF lidar_link sau 5 s')
            return
        if self.start_pose is None:
            self.start_pose = self.pose
            self.t0 = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(
                f'Bat dau {self.a.direction} {self.a.speed:.3f} m/s, footprint x [{self.rear}, {self.front}] '
                f'y ±{self.hw}, khoang ho {self.clear:.3f} m')

        if math.dist(self.pose, self.start_pose) > self.a.max_dist or \
                time.monotonic() - self.wall0 > self.a.timeout:
            self.get_logger().warn('Het quang duong hoac thoi gian ma chua dung han')
            self._finish()
            return

        if self.stop is not None:
            if self.speed_meas < V_REST:
                if self.rest_since is None:
                    self.rest_since = self._now()
                    self.stop['t_rest'] = self.rest_since
                    self.stop['pose_rest'] = self.pose
                # Giu lenh them 1.5 s: xe phai dung yen du lenh van doi chay
                elif self._now() - self.rest_since > 1.5:
                    self._finish()
                    return
            else:
                self.rest_since = None

        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.linear.y = self.vx, self.vy
        self.pub.publish(m)

    def _finish(self):
        if self.done:
            return
        self.done = True
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(m)
        self.report()

    # ── ket qua ──
    def _brake_split(self):
        """(t_bat_dau_giam, pose_bat_dau_giam) noi suy tu cac mau toc do sau STOP."""
        s = self.stop
        v = s['v']
        if v <= V_REST or not self.samples:
            return None
        win = [(t, sp) for t, sp, _ in self.samples if 0.2 * v < sp < 0.8 * v and t <= s.get('t_rest', 1e9)]
        if len(win) >= 2:
            n = len(win)
            mt = sum(t for t, _ in win) / n
            ms = sum(sp for _, sp in win) / n
            den = sum((t - mt) ** 2 for t, _ in win)
            slope = sum((t - mt) * (sp - ms) for t, sp in win) / den if den > 0 else 0.0
            t_dec = mt + (v - ms) / slope if slope < 0 else win[0][0]
        else:
            # Ham qua nhanh, it mau: lay mau dau tien da giam duoi 80 %
            below = [t for t, sp, _ in self.samples if sp < 0.8 * v]
            if not below:
                return None
            t_dec = below[0]
        t_dec = min(max(t_dec, s['t']), s.get('t_rest', t_dec))
        # Vi tri luc bat dau giam: mau gan t_dec nhat
        pose = min(self.samples, key=lambda e: abs(e[0] - t_dec))[2]
        return t_dec, pose

    def report(self):
        a = self.a

        def f(v, n=3):
            return '' if v is None or (isinstance(v, float) and math.isinf(v)) else f'{v:.{n}f}'

        row = {
            'huong': a.direction, 'tay': 'co' if a.arm else 'khong', 'v_lenh': f(a.speed),
            'hl_giam': f(self.slow['clear']) if self.slow else '',
            'hl_dung': '', 'v_dung': '', 't_tre': '', 's_tre': '', 't_ham': '', 's_ham': '', 'a_ham': '',
            'hl_cuoi': f(self.clear),
        }
        s = self.stop
        if s:
            row['hl_dung'] = f(s['clear'])
            row['v_dung'] = f(s['v'])
            split = self._brake_split() if 'pose_rest' in s else None
            if split:
                t_dec, pose_dec = split
                s_tre = math.dist(s['pose'], pose_dec)
                s_ham = math.dist(pose_dec, s['pose_rest'])
                row.update(t_tre=f(t_dec - s['t'], 2), s_tre=f(s_tre),
                           t_ham=f(s['t_rest'] - t_dec, 2), s_ham=f(s_ham))
                if s_ham > 0.0005:
                    row['a_ham'] = f(s['v'] ** 2 / (2.0 * s_ham), 2)

        print('\n══ KET QUA DUNG AN TOAN ══')
        for k, v in row.items():
            print(f'  {k:<8} {v if v != "" else "-"}')
        if not s:
            print('  collision_monitor KHONG bao STOP')
        elif 'pose_rest' not in s:
            print('  Chua thay xe dung han (het gio): cac cot t_/s_/a_ bo trong')
        if self.clear is not None and self.clear <= 0.0:
            print('  CANH BAO: khoang ho cuoi <= 0, xe da cham vat can')

        out = Path(a.csv)
        new = not out.exists()
        with out.open('a', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)
        print(f'  Da ghi them vao {out.resolve()}')


def main():
    rclpy.init(args=sys.argv)
    p = argparse.ArgumentParser(description='Do khoang cach dung cua collision_monitor')
    p.add_argument('direction', choices=list(DIRS))
    p.add_argument('--speed', type=float, default=0.10, help='m/s (mac dinh 0.10, gioi han xe that)')
    p.add_argument('--sim', action='store_true', help='dung dong ho mo phong')
    p.add_argument('--arm', action='store_true', help='footprint co canh tay (khop arm:=true luc launch)')
    p.add_argument('--start', default=None,
                   help='chi mo phong: "x,y" hoac "x,y,yaw_do", dat xe ve vi tri nay truoc khi chay')
    p.add_argument('--odom', default='/odometry/filtered',
                   help='topic odometry (mac dinh EKF). Khong co EKF: /odom')
    p.add_argument('--max_dist', type=float, default=5.0, help='m, chay qua muc nay thi tu dung')
    p.add_argument('--timeout', type=float, default=180.0, help='s, dong ho that')
    p.add_argument('--csv', default='safety_test.csv')
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    if a.start:
        if not a.sim:
            p.error('--start chi dung voi --sim')
        v = [float(t) for t in a.start.split(',')]
        x, y, yaw = v[0], v[1], math.radians(v[2]) if len(v) > 2 else 0.0
        teleport(x, y, yaw)
        print(f'Da dat xe ve ({x}, {y}, {math.degrees(yaw):.0f}°), cho 2 s cho xe on dinh')
        time.sleep(2.0)

    node = SafetyTest(a)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node._finish()
    finally:
        # Phat lenh 0 them vai lan cho chac
        for _ in range(3):
            m = TwistStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            node.pub.publish(m)
            time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
