#!/usr/bin/env python3
"""Dong bo controller tay voi vi tri that ngay sau khi home xong (14/12/2026).

Ly do: controller (JTC tay, wrist, gripper) lay tu the giu khi duoc bat. Neu bat truoc khi home, tu the giu
la goc cu. Home xong goc that nhay sang gia tri moi, bat tay luc nay thi tay giat ve tu the cu.
Truoc day phai go tay 3 cap lenh set_controller_state inactive / active sau home.

Node nay nghe /stm32_bridge/status (UInt16). Khi thay chuyen tu "chua home" (bit NOT_HOMED hoac HOMING)
sang "da home", cho delay_s roi tat va bat lai cac controller dang chay trong danh sach.
Home truoc khi chay launch (go "home" tren console) thi khong can lam gi: controller bat sau, lay dung goc.
amm_full.launch.py khong chay node nay: khoi_dong.py tu dong bo (dung lop KhoiDongLaiController o duoi).

Dong bo bang tay bat cu luc nao:
  ros2 service call /dong_bo_tay/dong_bo std_srvs/srv/Trigger
"""

import threading
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from std_msgs.msg import UInt16
from std_srvs.srv import Trigger

ST_ENABLED = 1 << 0
ST_NOT_HOMED = 1 << 7
ST_HOMING = 1 << 10
BEST_EFFORT = 1


def goi_dich_vu(cli, req, timeout=5.0):
    """Goi dich vu va cho ket qua. Dung trong luong rieng, luong chinh van spin."""
    if not cli.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f'khong thay dich vu {cli.srv_name}')
    done = threading.Event()
    fut = cli.call_async(req)
    fut.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout):
        raise RuntimeError(f'{cli.srv_name} khong tra loi sau {timeout:.0f} s')
    return fut.result()


class KhoiDongLaiController:
    """Tat roi bat lai cac controller dang active (lay lai tu the giu = goc that)."""

    def __init__(self, node, cm='/controller_manager'):
        self.cli_list = node.create_client(ListControllers, f'{cm}/list_controllers')
        self.cli_switch = node.create_client(SwitchController, f'{cm}/switch_controller')

    def trang_thai(self):
        """{ten: state} cua moi controller."""
        res = goi_dich_vu(self.cli_list, ListControllers.Request())
        return {c.name: c.state for c in res.controller}

    def _switch(self, activate, deactivate):
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = BEST_EFFORT
        req.timeout.sec = 3
        return goi_dich_vu(self.cli_switch, req).ok

    def chay(self, ctrls):
        """Tra ve (danh sach da khoi dong lai, danh sach bo qua vi chua active). Loi thi raise."""
        states = self.trang_thai()
        active = [c for c in ctrls if states.get(c) == 'active']
        missing = [c for c in ctrls if c not in active]
        if active:
            ok1 = self._switch([], active)
            ok2 = self._switch(active, [])
            if not (ok1 and ok2):
                raise RuntimeError(f'switch_controller that bai (tat {ok1}, bat {ok2})')
            states = self.trang_thai()
            con_lai = [c for c in active if states.get(c) != 'active']
            if con_lai:
                raise RuntimeError(f'chua active lai: {", ".join(con_lai)}')
        return active, missing


class DongBoTay(Node):
    def __init__(self):
        super().__init__('dong_bo_tay')
        self.declare_parameter('controllers', ['arm_stream_controller', 'wrist_controller', 'gripper_controller'])
        self.declare_parameter('controller_manager', '/controller_manager')
        self.declare_parameter('delay_s', 1.0)
        self.ctrls = list(self.get_parameter('controllers').value)
        self.kdl = KhoiDongLaiController(self, self.get_parameter('controller_manager').value)
        self.delay = float(self.get_parameter('delay_s').value)

        self.create_subscription(UInt16, '/stm32_bridge/status', self._on_status, 10)
        self.create_service(Trigger, '~/dong_bo', self._srv)

        self.status = None
        self.saw_unhomed = False
        self.lock = threading.Lock()
        self.busy = False
        self.get_logger().info(f'Cho home xong de dong bo: {", ".join(self.ctrls)}')

    # ---------- phat hien home xong ----------
    def _on_status(self, msg):
        st = msg.data
        unhomed = bool(st & (ST_NOT_HOMED | ST_HOMING))
        if self.status is None and not unhomed:
            self.get_logger().info('Tay da home san tu truoc, khong can dong bo')
        self.status = st
        if unhomed:
            if not self.saw_unhomed:
                self.get_logger().info('Tay chua home. Home xong se tu dong bo controller')
            self.saw_unhomed = True
            return
        if self.saw_unhomed:
            self.saw_unhomed = False
            self.get_logger().info(f'Home xong, dong bo controller sau {self.delay:.1f} s')
            self._start(self.delay)

    def _srv(self, req, res):
        if self.status is not None and self.status & (ST_NOT_HOMED | ST_HOMING):
            res.success, res.message = False, 'Tay chua home xong'
            return res
        res.success = self._start(0.0)
        res.message = 'Dang dong bo, xem log' if res.success else 'Dang dong bo do lan truoc'
        return res

    def _start(self, delay):
        with self.lock:
            if self.busy:
                return False
            self.busy = True
        threading.Thread(target=self._run, args=(delay,), daemon=True).start()
        return True

    def _run(self, delay):
        try:
            time.sleep(delay)
            active, missing = self.kdl.chay(self.ctrls)
            if missing:
                # Chua bat (spawner chua chay) thi luc bat se tu lay goc dung, khong can lam gi
                self.get_logger().info(f'Bo qua (chua active): {", ".join(missing)}')
            if active:
                en = self.status is not None and self.status & ST_ENABLED
                self.get_logger().info(f'Da dong bo {", ".join(active)} voi vi tri that. '
                                       + ('Tay DANG BAT.' if en else 'Bat tay duoc: /stm32_bridge/enable'))
        except Exception as e:   # noqa: BLE001
            self.get_logger().error(f'Dong bo LOI: {e}. Go tay set_controller_state, '
                                    'KHONG bat tay truoc khi controller active')
        finally:
            with self.lock:
                self.busy = False


def main():
    rclpy.init()
    node = DongBoTay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
