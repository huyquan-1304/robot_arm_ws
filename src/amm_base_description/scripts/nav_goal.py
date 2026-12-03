#!/usr/bin/env python3
"""Gui dich cho Nav2 (action navigate_to_pose), cho xe toi, DO SAI SO tai dich, ghi CSV.

Can: navigation.launch.py dang chay (Nav2 active).

  ros2 run amm_base_description nav_goal.py X Y YAW [X Y YAW ...] [tuy chon]
    X, Y (m) va YAW (do) tren ban do (frame map). Nhieu bo = di lan luot tung dich.

MO PHONG: them --ros-args -p use_sim_time:=true vao CUOI lenh.
  ros2 run amm_base_description nav_goal.py 1.5 0 0 --ros-args -p use_sim_time:=true
  ros2 run amm_base_description nav_goal.py 1.5 0.8 90  0 0 0 --repeat 3 --ros-args -p use_sim_time:=true

Tuy chon (dat TRUOC --ros-args):
  --repeat N     lap ca chuoi dich N lan (mac dinh 1)
  --settle S     dung yen S giay sau khi toi roi moi do (mac dinh 1.0)
  --pause S      nghi giua 2 dich (mac dinh 1.0)

Ket qua moi dich:
  - Trang thai (DAT / HUY / LOI), so lan phuc hoi, quang duong di, van toc trung binh
  - Thoi gian theo dong ho ROS (mo phong: thoi gian Gazebo) va dong ho that.
    Giai doan cuoi: tu luc con < 5 cm toi dich den khi Nav2 bao dat (xoay chinh huong, bo cham)
  - Sai so theo AMCL (TF map → base_footprint): xe NGHI minh o dau
  - Sai so THAT (chi Gazebo, /ground_truth/odom): xe thuc su o dau
      Gia thiet: ban do ve tu luc xe o diem xuat phat Gazebo (0, 0, 0°), nen map trung goc Gazebo
  - Sai so tach theo huong dich: DOC (truoc sau) va NGANG (trai phai), dung de biet canh tay phai bu bao nhieu

Ctrl+C: huy dich dang chay, xe dung.
LOG: ~/nav_log_<thoi gian>.csv
"""

import argparse
import csv
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'DAT', GoalStatus.STATUS_CANCELED: 'HUY',
          GoalStatus.STATUS_ABORTED: 'LOI'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class NavGoal(Node):
    def __init__(self):
        super().__init__('nav_goal')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.truth = None
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_truth, 10)
        self.last_fb = 0.0
        self.n_rec = 0

    def _on_truth(self, m):
        p = m.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def amcl_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until(self, future):
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result()

    def _on_feedback(self, msg):
        fb = msg.feedback
        self.n_rec = fb.number_of_recoveries
        # Feedback dau tien co distance_remaining = 0 (chua co duong di): chi tinh sau khi da thay > 0.10 m
        if fb.distance_remaining > 0.10:
            self.seen_far = True
        if self.t_near is None and self.seen_far and fb.distance_remaining < 0.05:
            self.t_near = self.get_clock().now()
        now = time.monotonic()
        if now - self.last_fb < 1.0:
            return
        self.last_fb = now
        t = fb.navigation_time.sec + fb.navigation_time.nanosec * 1e-9
        sys.stdout.write(f'\r  con {fb.distance_remaining:5.2f} m   {t:5.1f} s   '
                         f'phuc hoi {fb.number_of_recoveries}   ')
        sys.stdout.flush()

    def go(self, x, y, yaw_deg):
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x, y
        yaw = math.radians(yaw_deg)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal.pose = ps

        start_pose = self.amcl_pose()
        self.n_rec = 0
        self.t_near = None
        self.seen_far = False
        handle = self.spin_until(self.client.send_goal_async(goal, feedback_callback=self._on_feedback))
        if handle is None or not handle.accepted:
            self.get_logger().error('Nav2 TU CHOI dich (Nav2 chua active? dich ngoai ban do?)')
            return None
        t0 = time.monotonic()
        t0_ros = self.get_clock().now()   # dong ho mo phong neu use_sim_time:=true
        dist, prev = 0.0, start_pose
        res_future = handle.get_result_async()
        try:
            while rclpy.ok() and not res_future.done():
                rclpy.spin_once(self, timeout_sec=0.05)
                p = self.amcl_pose()
                if p and prev:
                    dist += math.hypot(p[0] - prev[0], p[1] - prev[1])
                prev = p or prev
        except KeyboardInterrupt:
            print('\n  Ctrl+C: huy dich')
            self.spin_until(handle.cancel_goal_async())
            raise
        result = res_future.result()
        elapsed = time.monotonic() - t0
        t_end = self.get_clock().now()
        elapsed_ros = (t_end - t0_ros).nanoseconds * 1e-9
        t_final = (t_end - self.t_near).nanoseconds * 1e-9 if self.t_near else float('nan')
        print()
        status = STATUS.get(result.status, str(result.status))
        return {'status': status, 'time': elapsed, 'time_ros': elapsed_ros, 't_final': t_final, 'dist': dist, 'error_code': result.result.error_code,
                'error_msg': result.result.error_msg, 'n_rec': self.n_rec}


def errors(goal, pose):
    """Sai so pose so voi dich: (dx, dy, khoang cach, doc, ngang, dyaw do) trong frame map."""
    if pose is None:
        return None
    gx, gy, gyaw = goal[0], goal[1], math.radians(goal[2])
    dx, dy = pose[0] - gx, pose[1] - gy
    along = dx * math.cos(gyaw) + dy * math.sin(gyaw)       # + = vuot qua dich theo huong dich
    across = -dx * math.sin(gyaw) + dy * math.cos(gyaw)     # + = lech sang trai
    return (dx, dy, math.hypot(dx, dy), along, across, math.degrees(wrap(pose[2] - gyaw)))


def fmt(e):
    if e is None:
        return 'khong co'
    return (f'lech {e[2] * 1000:6.1f} mm (doc {e[3] * 1000:+6.1f}, ngang {e[4] * 1000:+6.1f})  '
            f'goc {e[5]:+5.2f}°')


def main():
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser(description='Gui dich Nav2 va do sai so')
    ap.add_argument('goal', nargs='+', type=float, help='X Y YAW(do) [X Y YAW ...]')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--settle', type=float, default=1.0)
    ap.add_argument('--pause', type=float, default=1.0)
    args = ap.parse_args(argv)
    if len(args.goal) % 3:
        ap.error('Moi dich can 3 so: X Y YAW')
    goals = [tuple(args.goal[i:i + 3]) for i in range(0, len(args.goal), 3)]

    rclpy.init(args=sys.argv)
    node = NavGoal()
    log_path = os.path.expanduser(f'~/nav_log_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    rows = []
    try:
        print('Cho action server navigate_to_pose ...')
        if not node.client.wait_for_server(timeout_sec=30.0):
            print('Khong thay navigate_to_pose. navigation.launch.py da chay va active chua?')
            return
        node.wait(1.0)   # nhan TF va ground truth
        for rep in range(1, args.repeat + 1):
            for i, g in enumerate(goals, 1):
                print(f'[{rep}/{args.repeat}] Dich {i}/{len(goals)}: x {g[0]:.3f}  y {g[1]:.3f}  yaw {g[2]:.1f}°')
                r = node.go(*g)
                if r is None:
                    continue
                node.wait(args.settle)
                e_amcl = errors(g, node.amcl_pose())
                e_true = errors(g, node.truth)
                v_tb = r['dist'] / r['time_ros'] if r['time_ros'] > 0 else float('nan')
                print(f'  {r["status"]}  {r["time_ros"]:.1f} s ROS ({r["time"]:.1f} s dong ho that)  '
                      f'quang duong {r["dist"]:.2f} m  v TB {v_tb:.3f} m/s  phuc hoi {r["n_rec"]}'
              + (f'  ma loi {r["error_code"]} {r["error_msg"]}' if r['error_code'] else ''))
                print(f'  Giai doan cuoi (tu luc con < 5 cm den khi dat): {r["t_final"]:.1f} s ROS')
                print(f'  AMCL : {fmt(e_amcl)}')
                print(f'  THAT : {fmt(e_true)}' + ('' if e_true else '  (chi co trong Gazebo)'))
                if e_amcl and e_true:
                    print(f'  AMCL so voi THAT (sai so dinh vi): '
                          f'{math.hypot(e_amcl[0] - e_true[0], e_amcl[1] - e_true[1]) * 1000:.1f} mm')
                nan = (float('nan'),) * 6
                rows.append([rep, i, *g, r['status'], round(r['time'], 2), round(r['time_ros'], 2), round(r['t_final'], 2), round(r['dist'], 3), r['n_rec'], r['error_code'],
                             *[round(v, 4) for v in (e_amcl or nan)], *[round(v, 4) for v in (e_true or nan)]])
                node.wait(args.pause)
    except KeyboardInterrupt:
        pass
    finally:
        if rows:
            with open(log_path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['lan', 'dich', 'x', 'y', 'yaw_deg', 'ket_qua', 't_that_s', 't_ros_s', 't_cuoi_ros_s', 'quang_duong_m', 'phuc_hoi', 'ma_loi',
                            'amcl_dx', 'amcl_dy', 'amcl_lech', 'amcl_doc', 'amcl_ngang', 'amcl_dyaw_deg',
                            'that_dx', 'that_dy', 'that_lech', 'that_doc', 'that_ngang', 'that_dyaw_deg'])
                w.writerows(rows)
            ok = [r for r in rows if r[5] == 'DAT']
            print(f'\nDat {len(ok)}/{len(rows)} dich. Log: {log_path}')
            print('  Thoi gian ROS = dong ho mo phong (use_sim_time). Gazebo cham (RTF < 1) thi dong ho that dai hon')
            for col, name in ((14, 'AMCL'), (20, 'THAT')):
                v = [r[col] for r in ok if not math.isnan(r[col])]
                if v:
                    print(f'  Lech vi tri {name}: TB {sum(v) / len(v) * 1000:.1f} mm, lon nhat {max(v) * 1000:.1f} mm')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
