#!/usr/bin/env python3
"""Cho xe TU CHAY toi dich (khong teleop), dung chinh xac, in ket qua de so voi thuoc do.

Vi tri: amm_base_description/scripts/goto_test.py
Can: real_base.launch.py use_ekf:=true (phan hoi vi tri + huong tu /odometry/filtered).
TAT teleop truoc khi chay (2 nguon lenh se tranh nhau).

NGUON VI TRI (--pose): ekf (mac dinh) | odom (chi banh) | map (AMCL, TF map → base_footprint,
can localization.launch.py). Node luon GHI ca 4 nguon neu co: ekf, odom, map, va
truth = /ground_truth/odom (vi tri THAT, chi co trong Gazebo).
MO PHONG: them --ros-args -p use_sim_time:=true vao CUOI lenh.

MOC TOA DO = vi tri + huong xe LUC CHAY LENH.  x = tien, y = sang TRAI, yaw = xoay trai (+).

LENH
  ros2 run amm_base_description goto_test.py goto 1.0 0 0        di toi (x=1 m, y=0), huong 0°
  ros2 run amm_base_description goto_test.py goto 0 0.5 90       sang trai 0.5 m, xoay trai 90°
  ros2 run amm_base_description goto_test.py line 1.0             tien 1 m, dung, lui ve 0
  ros2 run amm_base_description goto_test.py turn 360             xoay tai cho 360° (am = xoay phai)
  ros2 run amm_base_description goto_test.py square 1.0 ccw       hinh vuong 1 m, CO xoay o goc (UMBmark)
  ros2 run amm_base_description goto_test.py square 1.0 cw
  ros2 run amm_base_description goto_test.py square_holo 0.5     hinh vuong KHONG xoay (tien, ngang, lui, ngang)

  ros2 run amm_base_description goto_test.py square 1.0 ccw --repeat 3 --pose map   chay 3 vong, bam theo AMCL

  Tuy chon (dat SAU lenh): --vmax 0.06  --wmax 0.3  --tol_mm 5  --tol_deg 0.5  --pose ekf|odom|map
                           --pause 1.0  --repeat 1
                           --vmin 0.006 --stop_frac 0.333   toc do toi thieu khi toi dich, dung khi con
                                                            stop_frac x dung sai (1.0 = dung ngay mep)

CACH DO KET QUA
  Dan bang keo danh dau GOC TRUOC-TRAI va GOC SAU-TRAI cua khung luc xuat phat.
  Sau moi dich (hoac cuoi bai), node in vi tri EKF va odom. Do vi tri THAT cua 2 goc do bang thuoc.
  Cac bai quay ve diem xuat phat (line, square): sai lech that = khoang cach tu 2 goc luc dau toi luc cuoi.

  Node dieu khien vong kin theo EKF, nen "sai so dieu khien" (EKF so voi dich) luon nho (~mm).
  Sai lech THAT do bang thuoc = sai so DINH VI (odom + IMU). Day moi la con so can kiem chung.

LOG: ~/goto_log_<thoi gian>.csv (t, dich, EKF x y yaw, odom x y yaw, lenh vx vy wz, map x y yaw, truth x y yaw).
Gui file nay de phan tich.
"""

import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

SOURCES = ('ekf', 'odom', 'map', 'truth')
LABEL = {'ekf': 'EKF', 'odom': 'odom', 'map': 'AMCL', 'truth': 'THAT'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def parse(argv):
    opts = {'vmax': 0.06, 'wmax': 0.30, 'tol_mm': 5.0, 'tol_deg': 0.5, 'pose': 'ekf', 'pause': 1.0,
            'acc': 0.08, 'alpha': 0.30, 'timeout': 40.0, 'repeat': 1, 'vmin': 0.006, 'stop_frac': 0.333}
    pos = []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a.startswith('--'):
            k = a[2:]
            if k not in opts:
                sys.exit(f'Tuy chon la: {a}')
            opts[k] = argv[i + 1] if k == 'pose' else float(argv[i + 1])
            i += 2
        else:
            pos.append(a)
            i += 1
    if not pos:
        sys.exit(__doc__)
    cmd, args = pos[0], pos[1:]
    D = math.radians
    if cmd == 'goto':
        x, y = float(args[0]), float(args[1])
        yaw = D(float(args[2])) if len(args) > 2 else 0.0
        goals = [(x, y, yaw)]
    elif cmd == 'line':
        d = float(args[0])
        goals = [(d, 0.0, 0.0), (0.0, 0.0, 0.0)]
    elif cmd == 'turn':
        deg = float(args[0])
        n = max(1, int(math.ceil(abs(deg) / 90.0)))      # chia nho de khong cat qua ±180°
        goals = [(0.0, 0.0, D(deg * (k + 1) / n)) for k in range(n)]
    elif cmd == 'square':
        s = float(args[0])
        ccw = (args[1] if len(args) > 1 else 'ccw').lower() == 'ccw'
        sg = 1.0 if ccw else -1.0
        corners = [(s, 0.0), (s, sg * s), (0.0, sg * s), (0.0, 0.0)]
        goals, yaw = [], 0.0
        for (cx, cy) in corners:
            goals.append((cx, cy, yaw))                  # chay thang toi goc (dau xe theo canh)
            yaw += sg * math.pi / 2.0
            goals.append((cx, cy, yaw))                  # xoay 90° tai goc
    elif cmd == 'square_holo':
        s = float(args[0])
        goals = [(s, 0.0, 0.0), (s, s, 0.0), (0.0, s, 0.0), (0.0, 0.0, 0.0)]
    else:
        sys.exit(f'Lenh la: {cmd}\n' + __doc__)
    if opts['pose'] not in ('ekf', 'odom', 'map'):
        sys.exit(f'--pose phai la ekf, odom hoac map, nhan duoc {opts["pose"]}')
    # Lap lai bai: moi vong cong them goc cuoi cua vong truoc (hinh vuong co xoay: +360° moi vong,
    # xe tiep tuc xoay cung chieu chu khong quay nguoc lai)
    n_rep = max(1, int(opts['repeat']))
    lap_yaw = goals[-1][2]
    goals = [(x, y, yaw + k * lap_yaw) for k in range(n_rep) for (x, y, yaw) in goals]
    return cmd, goals, opts


class GotoTest(Node):

    def __init__(self, name, goals, o):
        super().__init__('goto_test')
        self.name, self.goals, self.o = name, goals, o
        self.src = o['pose']
        self.vmax, self.wmax = o['vmax'], o['wmax']
        self.acc, self.alpha = o['acc'], o['alpha']
        self.tol, self.tol_yaw = o['tol_mm'] / 1000.0, math.radians(o['tol_deg'])
        self.pose = {s: None for s in SOURCES}      # (x, y, yaw) moi nhat cua tung nguon, khung goc cua nguon
        self.start = {}                             # pose luc bat dau, theo tung nguon
        self.yaw_un = {}                            # yaw cong don (khong nhay ±180°), theo tung nguon
        self.prev_yaw = {}
        self.k = 0
        self.phase = 'wait'
        self.t_phase = 0.0
        self.t_in_tol = None
        self.cmd = [0.0, 0.0, 0.0]
        self.results = []
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: self._pose(m, 'ekf'), 20)
        self.create_subscription(Odometry, '/odom', lambda m: self._pose(m, 'odom'), 20)
        self.create_subscription(Odometry, '/ground_truth/odom', lambda m: self._pose(m, 'truth'), 20)
        # AMCL khong phat lien tuc /amcl_pose (chi khi xe di du update_min_d). Lay TF map → base_footprint
        # (= AMCL map → odom ghep EKF odom → base_footprint) de co vi tri moi chu ky.
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        path = os.path.expanduser(time.strftime('~/goto_log_%Y%m%d_%H%M%S.csv'))
        self.log_f = open(path, 'w', newline='')
        self.log = csv.writer(self.log_f)
        self.log.writerow(['t', 'dich', 'ekf_x', 'ekf_y', 'ekf_yaw_deg', 'odom_x', 'odom_y', 'odom_yaw_deg',
                           'vx', 'vy', 'wz', 'map_x', 'map_y', 'map_yaw_deg', 'truth_x', 'truth_y', 'truth_yaw_deg'])
        self.log_path = path
        self.dt = 0.02
        self.t0 = self._now()
        self.create_timer(self.dt, self._tick)
        src = {'ekf': '/odometry/filtered (EKF)', 'odom': '/odom (chi banh)',
               'map': 'TF map → base_footprint (AMCL)'}[self.src]
        self.get_logger().info(f'Bai "{name}": {len(goals)} dich | phan hoi: {src} | vmax {self.vmax} m/s, '
                               f'wmax {self.wmax} rad/s | dung khi < {o["tol_mm"]:.0f} mm, < {o["tol_deg"]}°')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose(self, m, src):
        p = m.pose.pose
        self.pose[src] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _update_map(self):
        try:
            t = self.tf_buf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return
        tr = t.transform
        self.pose['map'] = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def _rel(self, pose, start):
        """Pose trong khung XUAT PHAT."""
        dx, dy = pose[0] - start[0], pose[1] - start[1]
        c, s = math.cos(start[2]), math.sin(start[2])
        return (c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - start[2]))

    def _rel_src(self, s):
        """Pose cua nguon s trong khung xuat phat, yaw cong don. None neu nguon khong co."""
        if s not in self.start or self.pose[s] is None:
            return None
        rx, ry, _ = self._rel(self.pose[s], self.start[s])
        return (rx, ry, self.yaw_un[s])

    def _send(self, vx, vy, wz):
        # gioi han gia toc (de firmware khong phai tu cat, xe khong truot)
        lim = (self.acc * self.dt, self.acc * self.dt, self.alpha * self.dt)
        tgt = (vx, vy, wz)
        self.cmd = [c + max(-l, min(l, t - c)) for c, t, l in zip(self.cmd, tgt, lim)]
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = self.cmd
        self.pub.publish(m)

    def _tick(self):
        now = self._now()
        self._update_map()
        fb = self.pose[self.src]
        if self.phase == 'wait':
            # Doi toi khi co ca EKF va odom (toi thieu 1.5 s, toi da 5 s) de moi nguon kip gui tin dau tien,
            # neu khong nguon nao den sau se bi bo khoi bang ket qua. Truth / AMCL co thi lay, khong bat buoc.
            have_all = self.pose['ekf'] is not None and self.pose['odom'] is not None
            if fb is None or now - self.t0 < 1.5 or (not have_all and now - self.t0 < 5.0):
                if now - self.t0 > 5.0:
                    hint = {'ekf': '/odometry/filtered: chay launch use_ekf:=true chua?',
                            'odom': '/odom: controller da chay chua?',
                            'map': 'TF map → base_footprint: chay localization.launch.py chua?'}[self.src]
                    self.get_logger().error(f'Chua co {hint}', throttle_duration_sec=5.0)
                return
            # Moc xuat phat cho moi nguon dang co (nguon xuat hien sau thi bo qua)
            for s in SOURCES:
                if self.pose[s] is not None:
                    self.start[s] = self.pose[s]
                    self.yaw_un[s] = 0.0
                    self.prev_yaw[s] = self.pose[s][2]
            self.get_logger().info('Nguon ghi nhan: ' + ', '.join(LABEL[s] for s in SOURCES if s in self.start))
            self.phase, self.t_phase = 'move', now
            self._announce()
            return
        if self.phase == 'done':
            return

        # yaw cong don cho tung nguon (de xoay > 180°)
        for s in self.start:
            if self.pose[s] is not None:
                self.yaw_un[s] += wrap(self.pose[s][2] - self.prev_yaw[s])
                self.prev_yaw[s] = self.pose[s][2]
        rx, ry, ryaw = self._rel_src(self.src)
        gx, gy, gyaw = self.goals[self.k]

        if self.phase == 'pause':
            self._send(0.0, 0.0, 0.0)
            if now - self.t_phase > self.o['pause']:
                self._record()
                self.k += 1
                if self.k >= len(self.goals):
                    self._finish()
                    return
                self.phase, self.t_phase, self.t_in_tol = 'move', now, None
                self._announce()
            return

        # sai so trong khung XE
        ex, ey = gx - rx, gy - ry
        d = math.hypot(ex, ey)
        eyaw = gyaw - ryaw
        c, s = math.cos(ryaw), math.sin(ryaw)
        bx, by = c * ex + s * ey, -s * ex + c * ey

        # Bien dang toc do: v = min(vmax, sqrt(2 a d), k d). Gan dich them toc do toi thieu de thang ma sat,
        # tiep tuc tien sat dich (toi 1/3 dung sai) roi moi tha, de dung GIUA vung dung sai chu khong o mep.
        v = min(self.vmax, math.sqrt(2.0 * self.acc * 0.8 * d), 1.5 * d)
        # vmin / stop_frac: banh quay qua cham (< ~0.5 rad/s) thi PID banh bam kem, banh kim loai de truot.
        # Tang vmin va dung o mep dung sai (stop_frac 1.0) de khong bo lau o toc do thap.
        if d > self.tol * self.o['stop_frac']:
            v = max(v, self.o['vmin'])
        else:
            v = 0.0
        # Huong: luon bu ti le (ke ca khi dang tinh tien), toc do toi thieu chi khi lech qua 1/3 dung sai
        w = min(self.wmax, math.sqrt(2.0 * self.alpha * 0.8 * abs(eyaw)), 2.0 * abs(eyaw))
        if abs(eyaw) > self.tol_yaw / 3.0 and d <= self.tol:
            w = max(w, 0.02)
        vx, vy = (v * bx / d, v * by / d) if d > 1e-6 else (0.0, 0.0)
        wz = math.copysign(w, eyaw)
        self._send(vx, vy, wz)
        self.log.writerow([f'{now - self.t0:.3f}', self.k + 1, *self._fmt(self.pose['ekf']),
                           *self._fmt(self.pose['odom']), *(f'{x:.4f}' for x in self.cmd),
                           *self._fmt(self.pose['map']), *self._fmt(self.pose['truth'])])

        if d <= self.tol and abs(eyaw) <= self.tol_yaw:
            if self.t_in_tol is None:
                self.t_in_tol = now
            elif now - self.t_in_tol > 0.3:
                self.phase, self.t_phase = 'pause', now
        else:
            self.t_in_tol = None
        if now - self.t_phase > self.o['timeout']:
            self.get_logger().error(f'Dich {self.k + 1}: qua {self.o["timeout"]:.0f} s chua toi '
                                    f'(con {d * 1000:.0f} mm, {math.degrees(eyaw):.1f}°). Bo qua dich nay')
            self.phase, self.t_phase = 'pause', now

    def _fmt(self, p):
        return (f'{p[0]:.4f}', f'{p[1]:.4f}', f'{math.degrees(p[2]):.2f}') if p else ('', '', '')

    @staticmethod
    def _txt(p):
        return f'{p[0] * 1000:+7.1f} {p[1] * 1000:+7.1f} {math.degrees(p[2]):+7.2f}' if p else f'{"-":^23}'

    def _announce(self):
        gx, gy, gyaw = self.goals[self.k]
        self.get_logger().info(f'→ Dich {self.k + 1}/{len(self.goals)}: x {gx * 1000:+.0f} mm, y {gy * 1000:+.0f} mm, '
                               f'yaw {math.degrees(gyaw):+.1f}°')

    def _record(self):
        r = dict(k=self.k + 1, goal=self.goals[self.k], **{s: self._rel_src(s) for s in SOURCES})
        self.results.append(r)
        msg = f'✓ Dich {self.k + 1}:'
        for s in SOURCES:
            if r[s]:
                msg += f' | {LABEL[s]} {self._txt(r[s])}'
        self.get_logger().info(msg)

    def _finish(self):
        self.phase = 'done'
        for _ in range(5):
            self._send(0.0, 0.0, 0.0)
        self.log_f.close()
        cols = [s for s in SOURCES if any(r[s] for r in self.results)]
        print('\n================ KET QUA ================')
        print(f'Bai: {self.name} | so dich: {len(self.goals)} | phan hoi: {LABEL[self.src]}')
        print('Don vi: mm, mm, do. Moc = vi tri xe luc bat dau bai.')
        print(' dich |       muc tieu          | ' + ' | '.join(f'{LABEL[s]:^23}' for s in cols))
        for r in self.results:
            print(f'  {r["k"]:3d} | {self._txt(r["goal"])} | ' + ' | '.join(self._txt(r[s]) for s in cols))
        last = self.results[-1] if self.results else None
        if last and last['truth']:
            # Chi co trong mo phong: so moi nguon voi vi tri THAT cuoi bai
            t, g = last['truth'], last['goal']
            print('\nSAI SO CUOI BAI (chi mo phong, so voi vi tri THAT trong Gazebo):')
            print(f'  Xe that so voi dich : dx {(t[0] - g[0]) * 1000:+7.1f} mm  dy {(t[1] - g[1]) * 1000:+7.1f} mm  '
                  f'dyaw {math.degrees(t[2] - g[2]):+6.2f}°   ← sai so THAT khi bam theo {LABEL[self.src]}')
            for s in cols:
                if s != 'truth' and last[s]:
                    e = last[s]
                    print(f'  {LABEL[s]:>5} uoc luong - that: dx {(e[0] - t[0]) * 1000:+7.1f} mm  '
                          f'dy {(e[1] - t[1]) * 1000:+7.1f} mm  dyaw {math.degrees(e[2] - t[2]):+6.2f}°')
        else:
            print('Do bang thuoc vi tri THAT cua goc truoc-trai va goc sau-trai, gui kem bang nay.')
        print(f'Log: {self.log_path}')
        print('==========================================')
        raise SystemExit(0)


def main():
    rclpy.init()
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    name, goals, opts = parse(argv)
    node = GotoTest(name, goals, opts)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        for _ in range(3):
            try:
                node._send(0.0, 0.0, 0.0)
                node.cmd = [0.0, 0.0, 0.0]
                m = TwistStamped()
                m.header.stamp = node.get_clock().now().to_msg()
                node.pub.publish(m)
            except Exception:
                pass
        if not node.log_f.closed:
            node.log_f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
