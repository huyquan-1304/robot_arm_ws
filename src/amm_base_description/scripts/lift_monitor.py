#!/usr/bin/env python3
"""Theo doi lift_home trong 1 terminal rieng (khong khoi dong gi, mo hay tat luc nao cung duoc).

  ros2 run amm_base_description lift_monitor.py

Hien thi:
  - Dong trang thai cap nhat moi giay (ghi de tai cho):
      NORMAL  nghieng  0.4°  |a-g|  0.1  khop tai AMCL  78 %  dung yen
  - Moi su kien in 1 dong co gio: XE BI NHAC, VI TRI SAI, Da TAT dong co, XE KHONG O HOME,
    DA DINH VI LAI TAI HOME... (dong bat dau '!' la canh bao)
"""

import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

RED, YEL, GRN, RST = '\033[31m', '\033[33m', '\033[32m', '\033[0m'
STATE_COLOR = {'NORMAL': GRN, 'RELOCALIZING': YEL, 'LIFTED': RED, 'LOST': RED, 'NOT_HOME': RED}


class LiftMonitor(Node):
    def __init__(self):
        super().__init__('lift_monitor')
        self.last_status = 0.0
        self.warned = False
        self.color = sys.stdout.isatty()
        self.create_subscription(String, '/lift_home/status', self._on_status, 10)
        self.create_subscription(String, '/lift_home/event', self._on_event, 50)
        self.create_timer(1.0, self._check_alive)
        print('Theo doi lift_home (Ctrl+C de thoat). Dong cuoi = trang thai hien tai.', flush=True)

    def _c(self, text, color):
        return f'{color}{text}{RST}' if self.color else text

    def _on_status(self, m):
        self.last_status = time.monotonic()
        self.warned = False
        state = m.data.split()[0] if m.data else ''
        line = self._c(m.data, STATE_COLOR.get(state, ''))
        sys.stdout.write('\r\033[K' + line if self.color else line + '\n')
        sys.stdout.flush()

    def _on_event(self, m):
        warn = m.data.startswith('!')
        stamp = time.strftime('%H:%M:%S')
        text = f'[{stamp}] {m.data}'
        # Xuong dong truoc de khong ghi de dong trang thai
        sys.stdout.write(('\r\033[K' if self.color else '') + self._c(text, RED if warn else GRN) + '\n')
        sys.stdout.flush()

    def _check_alive(self):
        if not self.warned and time.monotonic() - self.last_status > 3.0:
            self.warned = True
            sys.stdout.write(('\r\033[K' if self.color else '') + self._c(
                'Chua nhan /lift_home/status: lift_home chua chay? (localization.launch.py)', YEL) + '\n')
            sys.stdout.flush()


def main():
    rclpy.init(args=sys.argv)
    node = LiftMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
