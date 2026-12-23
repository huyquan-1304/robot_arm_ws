#!/usr/bin/env python3
"""LOC DIEM LIDAR TRUNG THAN XE / CANH TAY cho SLAM va AMCL (22/12/2026).

Van de: canh tay dat sau lidar che khoang 60 do phia sau. min_range 0.15 m chi cat phan sat lidar, cac diem trung
than tay xa hon 0.15 m van vao slam_toolbox va AMCL nhu mot vat can di theo xe: ban do co vet nhieu doc duong
xe chay, ghep scan sai.

Cach loc: diem nao roi VAO TRONG footprint xe (co tay, safety_zones.yaml) cong le --le (m) thi chac chan la xe tu
quet trung minh (khong vat that nao nam trong than xe), dat range = inf. Khong can do goc che.
  /scan (driver lidar) → loc_scan_tay → /scan_loc → slam_toolbox, AMCL
collision_monitor VAN dung /scan goc (an toan, khong loc).

  ros2 run amm_base_description loc_scan_tay.py                  # thuong do launch tu chay (loc_tay:=true)
  ros2 run amm_base_description loc_scan_tay.py --ros-args -p le:=0.05
Kiem tra: ros2 topic hz /scan_loc  |  RViz them LaserScan /scan_loc canh /scan, diem quanh tay phai mat.
"""

import math
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LocScanTay(Node):
    def __init__(self):
        super().__init__('loc_scan_tay')
        self.declare_parameter('le', 0.03)            # m, nong footprint
        self.declare_parameter('arm', True)           # True: footprint co tay nho ra truoc
        self.declare_parameter('base_frame', 'base_footprint')
        z = yaml.safe_load((Path(get_package_share_directory('amm_base_description')) / 'config'
                            / 'safety_zones.yaml').read_text(encoding='utf-8'))
        fp = z['footprint']
        le = self.get_parameter('le').value
        front = z['arm']['front'] if self.get_parameter('arm').value else fp['front']
        self.hop = (fp['rear'] - le, front + le, fp['half_width'] + le)
        self.base = self.get_parameter('base_frame').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.T = None                                 # lidar → base (x, y, yaw), tinh (static TF)
        self.pub = self.create_publisher(LaserScan, 'scan_loc', 5)
        self.create_subscription(LaserScan, 'scan', self._scan, qos_profile_sensor_data)
        self.n_loc = 0
        self.n_tong = 0
        self.create_timer(10.0, self._bao)
        self.get_logger().info(f'Loc diem trong hop x [{self.hop[0]:.2f}, {self.hop[1]:.2f}] m, |y| <= '
                               f'{self.hop[2]:.2f} m quanh {self.base}: /scan → /scan_loc')

    def _bao(self):
        if self.n_tong:
            self.get_logger().info(f'10 s: loc {self.n_loc} / {self.n_tong} diem '
                                   f'({100.0 * self.n_loc / self.n_tong:.1f} %)')
        self.n_loc = self.n_tong = 0

    def _scan(self, m):
        if self.T is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base, m.header.frame_id, Time()).transform
                self.T = (t.translation.x, t.translation.y, _yaw(t.rotation))
            except TransformException:
                return
        tx, ty, th = self.T
        c, s = math.cos(th), math.sin(th)
        x0, x1, hw = self.hop
        r = list(m.ranges)
        a = m.angle_min
        for i, v in enumerate(r):
            if math.isfinite(v) and v > 0.0:
                lx, ly = v * math.cos(a), v * math.sin(a)
                bx, by = tx + c * lx - s * ly, ty + s * lx + c * ly
                self.n_tong += 1
                if x0 <= bx <= x1 and -hw <= by <= hw:
                    r[i] = float('inf')
                    self.n_loc += 1
            a += m.angle_increment
        m.ranges = r
        self.pub.publish(m)


def main():
    rclpy.init()
    n = LocScanTay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
