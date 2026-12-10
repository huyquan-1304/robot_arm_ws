#!/usr/bin/env python3
"""Lai xe AMM Mecanum bang ban phim.

HAI CHE DO (tham so che_do):
  giu (mac dinh): GIU phim de chay, tha phim thi xe dung (sau key_timeout giay).
  bam (10/12/2026, lai MUOT, nen dung khi quet SLAM): BAM phim de tang / giam toc do muc tieu,
       xe GIU toc do do ma khong can giu phim. Ket hop duoc tien + xoay (chay vong cung).
       Khong phu thuoc do tre lap phim cua he dieu hanh (giu phim qua SSH hay bi giat cuc).

  W / S : tien / lui            A / D : di ngang trai / phai
  Q / E : xoay trai / phai      Space : dung (giam toc em ve 0)
  + / - : tang / giam toc do toi da    Ctrl+C: thoat
  Che do bam: moi lan bam doi toc do muc tieu 1 nac = buoc x toc do toi da (mac dinh 1/4).
              Bam phim nguoc chieu de giam. Bam du nac ve 0 hoac Space de dung.

TANG TOC EM (ca 2 che do): toc do phat ra tien dan ve muc tieu voi gia toc accel_lin / accel_ang,
khong nhay bac. Tranh giat than xe (tay may lac) va giam meo vong quet lidar khi quet SLAM.

Chay:
  ros2 run amm_base_description amm_teleop_key.py
  Xe that, quet SLAM (muot):
  ros2 run amm_base_description amm_teleop_key.py --ros-args -p use_sim:=false -p che_do:=bam -p linear:=0.08 -p angular:=0.25

Tham so:
  che_do      (giu)   : giu | bam
  stamped     (true)  : true = TwistStamped (mecanum_drive_controller), false = Twist
  topic       (/cmd_vel)
  linear      (0.2)   : m/s toi da khi tien, lui, di ngang
  angular     (0.8)   : rad/s toi da khi xoay
  buoc        (0.25)  : che do bam: 1 nac = buoc x toc do toi da
  accel_lin   (0.10)  : m/s², gia toc tien, lui, ngang (STM32 con gioi han them 0.117 m/s²)
  accel_ang   (0.40)  : rad/s², gia toc xoay
  rate        (20.0)  : Hz, tan so phat lenh
  key_timeout (0.7)   : s, che do giu: khong co phim moi trong khoang nay thi coi nhu da tha phim.
                        Phai lon hon do tre lap phim cua he dieu hanh (thuong 0.5 s).
  use_sim     (true)  : dung dong ho mo phong /clock. Xe that: false

Luu y toc do xe that (do rung 10/12/2026): tranh chay deu 0.09 den 0.11 m/s (cong huong lac doc 4.3 Hz).
Quet SLAM: linear 0.08, angular 0.25 (lidar 7 Hz, xoay nhanh lam meo vong quet).
"""

import select
import sys
import termios
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter

# phim: (he so vx, he so vy, he so wz)
KEY_BINDINGS = {
    'w': (1, 0, 0), 's': (-1, 0, 0),
    'a': (0, 1, 0), 'd': (0, -1, 0),
    'q': (0, 0, 1), 'e': (0, 0, -1),
}
SPEED_STEP = 1.1
HELP = __doc__.split('TANG TOC EM')[0]


def approach(cur, target, step):
    """Tien cur ve target, moi lan toi da step."""
    if target > cur:
        return min(target, cur + step)
    return max(target, cur - step)


class TeleopKey(Node):
    def __init__(self):
        super().__init__('amm_teleop_key')
        self.mode = str(self.declare_parameter('che_do', 'giu').value).lower()
        if self.mode not in ('giu', 'bam'):
            raise ValueError(f'che_do = {self.mode}: chi nhan giu hoac bam')
        self.stamped = self.declare_parameter('stamped', True).value
        topic = self.declare_parameter('topic', '/cmd_vel').value
        self.linear = float(self.declare_parameter('linear', 0.2).value)
        self.angular = float(self.declare_parameter('angular', 0.8).value)
        self.buoc = float(self.declare_parameter('buoc', 0.25).value)
        self.accel_lin = float(self.declare_parameter('accel_lin', 0.10).value)
        self.accel_ang = float(self.declare_parameter('accel_ang', 0.40).value)
        rate = float(self.declare_parameter('rate', 20.0).value)
        self.key_timeout = float(self.declare_parameter('key_timeout', 0.7).value)

        # Tem thoi gian theo dong ho mo phong: mecanum_drive_controller so tem nay voi
        # dong ho cua no de kiem tra reference_timeout. Xe that: -p use_sim:=false
        if self.declare_parameter('use_sim', True).value:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        msg_type = TwistStamped if self.stamped else Twist
        self.pub = self.create_publisher(msg_type, topic, 10)
        self.period = 1.0 / rate

        self.factors = (0, 0, 0)          # che do giu: phim dang giu
        self.notch = [0, 0, 0]            # che do bam: so nac muc tieu (vx, vy, wz)
        self.cur = [0.0, 0.0, 0.0]        # toc do dang phat (da qua tang toc em)
        self.last_key_time = 0.0
        self.lock = threading.Lock()

    def max_notch(self):
        return max(1, int(round(1.0 / self.buoc)))

    def on_key(self, factors):
        with self.lock:
            if self.mode == 'giu':
                self.factors = factors
                self.last_key_time = time.monotonic()
                return
            n = self.max_notch()
            for i in range(3):
                self.notch[i] = max(-n, min(n, self.notch[i] + factors[i]))

    def stop(self, hard=False):
        """Muc tieu ve 0. hard: phat 0 ngay (luc thoat)."""
        with self.lock:
            self.factors = (0, 0, 0)
            self.notch = [0, 0, 0]
            self.last_key_time = 0.0
            if hard:
                self.cur = [0.0, 0.0, 0.0]

    def target(self):
        if self.mode == 'giu':
            if time.monotonic() - self.last_key_time > self.key_timeout:
                self.factors = (0, 0, 0)
            f = self.factors
            return (f[0] * self.linear, f[1] * self.linear, f[2] * self.angular)
        n = self.max_notch()
        return (self.notch[0] / n * self.linear, self.notch[1] / n * self.linear,
                self.notch[2] / n * self.angular)

    def status(self):
        with self.lock:
            tx, ty, tz = self.target()
        return f'muc tieu vx {tx:+.3f} vy {ty:+.3f} m/s, wz {tz:+.2f} rad/s   '

    def publish(self):
        with self.lock:
            tx, ty, tz = self.target()
            dl, da = self.accel_lin * self.period, self.accel_ang * self.period
            self.cur = [approach(self.cur[0], tx, dl), approach(self.cur[1], ty, dl),
                        approach(self.cur[2], tz, da)]
            vx, vy, wz = self.cur
        twist = Twist()
        twist.linear.x = vx
        twist.linear.y = vy
        twist.angular.z = wz
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_footprint'
            msg.twist = twist
        else:
            msg = twist
        self.pub.publish(msg)


def read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    rclpy.init()
    node = TeleopKey()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    print(f'Che do: {node.mode}. Toc do toi da: {node.linear:.2f} m/s, {node.angular:.2f} rad/s. '
          f'Gia toc: {node.accel_lin:.2f} m/s², {node.accel_ang:.2f} rad/s²')
    try:
        tty.setraw(sys.stdin.fileno())
        next_pub = time.monotonic()
        while rclpy.ok():
            key = read_key(max(0.0, next_pub - time.monotonic())).lower()
            if key == '\x03':  # Ctrl+C
                break
            if key in KEY_BINDINGS:
                node.on_key(KEY_BINDINGS[key])
                if node.mode == 'bam':
                    print('\r' + node.status(), end='', flush=True)
            elif key == ' ':
                node.stop()
                print('\r' + node.status(), end='', flush=True)
            elif key in ('+', '='):
                node.linear *= SPEED_STEP
                node.angular *= SPEED_STEP
                print(f'\rToc do toi da: {node.linear:.2f} m/s, {node.angular:.2f} rad/s   ', end='', flush=True)
            elif key in ('-', '_'):
                node.linear /= SPEED_STEP
                node.angular /= SPEED_STEP
                print(f'\rToc do toi da: {node.linear:.2f} m/s, {node.angular:.2f} rad/s   ', end='', flush=True)

            if time.monotonic() >= next_pub:
                node.publish()
                next_pub += node.period
                if next_pub < time.monotonic():
                    next_pub = time.monotonic() + node.period
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.stop(hard=True)
        node.publish()  # gui lenh dung truoc khi thoat (STM32 van giam toc theo ramp)
        print('\nDa dung xe.')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
