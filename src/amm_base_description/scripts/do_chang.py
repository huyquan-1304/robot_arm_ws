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

  Mo phong:
    ros2 run amm_base_description do_chang.py --a -1.2,0,0 --b 2.0,0,0 --n 3 --sim --nhan nen_khe07
  Xe that (tay hold, khong camera / dock): bo --sim
    ros2 run amm_base_description do_chang.py --a 0.5,0.3,0 --b 2.4,-0.6,180 --n 3 --nhan nen_lab14

CSV ghi them vao ~/ket_qua_do/do_chang.csv (--csv), moi dong 1 chang, cot nhan de so cac lan thu.
"""

import argparse
import csv
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog, CollisionMonitorState
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

PHUC_HOI = {'Spin', 'Wait', 'ClearLocalCostmap-Subtree', 'ClearGlobalCostmap-Subtree'}
COT = ['nhan', 'gio', 'luot', 'chang', 't_s', 'ket_qua', 'quang_m', 'n_plan', 'n_stop', 't_stop_s',
       't_stop_xoay_s', 'n_slow', 't_slow_s', 't_xoay_s', 'n_phuc_hoi', 'scan_min_m']


def pose3(s):
    x, y, yaw = (float(v) for v in s.split(','))
    return x, y, yaw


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
        self.do = None
        self.cm = (0, '', None)          # action_type, polygon, t bat dau
        self.odom_cu = None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def bat_dau(self):
        self.do = dict(n_plan=0, n_stop=0, t_stop_s=0.0, t_stop_xoay_s=0.0, n_slow=0, t_slow_s=0.0,
                       t_xoay_s=0.0, n_phuc_hoi=0, quang_m=0.0, scan_min_m=float('inf'))
        self.cm = (self.cm[0], self.cm[1], self.now())

    def _plan(self, _):
        if self.do is not None:
            self.do['n_plan'] += 1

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
        if (m.action_type, m.polygon_name) == self.cm[:2]:
            return
        self._dong_cm(t)
        if self.do is not None:
            if m.action_type == CollisionMonitorState.STOP:
                self.do['n_stop'] += 1
            elif m.action_type == CollisionMonitorState.SLOWDOWN:
                self.do['n_slow'] += 1
        self.cm = (m.action_type, m.polygon_name, t)

    def _odom(self, m):
        t = self.now()
        p = m.pose.pose.position
        if self.do is not None and self.odom_cu is not None:
            x0, y0, t0 = self.odom_cu
            dt = t - t0
            self.do['quang_m'] += math.hypot(p.x - x0, p.y - y0)
            v = m.twist.twist.linear
            if math.hypot(v.x, v.y) < 0.02 and abs(m.twist.twist.angular.z) > 0.05 and 0 < dt < 0.5:
                self.do['t_xoay_s'] += dt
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
        yaw = math.radians(dich[2])
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        han = time.monotonic() + self.a.t_max
        fut = self.client.send_goal_async(g)
        if not self.spin_toi(fut, han) or not fut.result().accepted:
            return 'LOI', 0.0
        self.bat_dau()
        t0 = self.now()
        h = fut.result()
        res = h.get_result_async()
        if not self.spin_toi(res, han):
            c = h.cancel_goal_async()
            self.spin_toi(c, time.monotonic() + 5.0)
            kq = 'HET_GIO'
        else:
            kq = 'DAT' if res.result().status == GoalStatus.STATUS_SUCCEEDED else 'LOI'
        t = self.now()
        self._dong_cm(t)
        return kq, t - t0


def main():
    ap = argparse.ArgumentParser(description='Do chang Nav2 A ↔ B, ghi CSV')
    ap.add_argument('--a', type=pose3, required=True, help='x,y,yaw_do diem A (map)')
    ap.add_argument('--b', type=pose3, required=True, help='x,y,yaw_do diem B (map)')
    ap.add_argument('--n', type=int, default=3, help='so luot di ve')
    ap.add_argument('--nhan', default='', help='nhan cho lan thu, vd nen_khe07, smac_khe07')
    ap.add_argument('--sim', action='store_true', help='mo phong: dung sim time')
    ap.add_argument('--t_max', type=float, default=180.0, help='gioi han moi chang (s thuc)')
    ap.add_argument('--odom', default='/odometry/filtered', help='topic odom')
    ap.add_argument('--plan_topic', default='/plan')
    ap.add_argument('--csv', default='~/ket_qua_do/do_chang.csv')
    ap.add_argument('--khong_ve_a', action='store_true', help='xe da o A: khong chay chang dau ve A')
    a = ap.parse_args()

    rclpy.init()
    node = DoChang(a)
    if not node.client.wait_for_server(timeout_sec=10.0):
        print('Khong thay action navigate_to_pose. Chay navigation.launch.py truoc')
        return
    f_csv = os.path.expanduser(a.csv)
    os.makedirs(os.path.dirname(f_csv), exist_ok=True)
    moi = not os.path.isfile(f_csv)
    rows = []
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
                           ket_qua=kq, **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()})
                rows.append(row)
                print(f'[{luot} {ten}] {kq} {t:.1f} s | {d["quang_m"]:.2f} m | plan {d["n_plan"]} | '
                      f'STOP {d["n_stop"]} lan {d["t_stop_s"]:.1f} s (xoay {d["t_stop_xoay_s"]:.1f} s) | '
                      f'SLOW {d["t_slow_s"]:.1f} s | xoay {d["t_xoay_s"]:.1f} s | phuc hoi {d["n_phuc_hoi"]} | '
                      f'scan min {d["scan_min_m"]:.2f} m')
                with open(f_csv, 'a', newline='', encoding='utf-8') as f:
                    w = csv.DictWriter(f, fieldnames=COT)
                    if moi:
                        w.writeheader()
                        moi = False
                    w.writerow(row)
    except KeyboardInterrupt:
        print('Dung')
    if rows:
        print(f'\nTong {a.nhan or ""}: {len(rows)} chang, dat {sum(r["ket_qua"] == "DAT" for r in rows)}')
        for ten in ('A→B', 'B→A'):
            rs = [r for r in rows if r['chang'] == ten]
            if rs:
                tb = lambda k: sum(r[k] for r in rs) / len(rs)
                print(f'  {ten}: t {tb("t_s"):.1f} s | STOP {tb("t_stop_s"):.1f} s (xoay {tb("t_stop_xoay_s"):.1f}) | '
                      f'SLOW {tb("t_slow_s"):.1f} s | xoay {tb("t_xoay_s"):.1f} s | plan {tb("n_plan"):.0f} | '
                      f'phuc hoi {tb("n_phuc_hoi"):.1f}')
        print(f'CSV: {f_csv}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
