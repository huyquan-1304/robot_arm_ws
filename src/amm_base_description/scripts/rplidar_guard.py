#!/usr/bin/env python3
"""Giu lidar RPLIDAR A1M8 chay on dinh: reset lidar qua serial truoc moi lan chay driver.

Van de (thu 01 va 02/12/2026): driver rplidar_composition hay bao
  "Cannot start scan: 80008000" hoac "RESULT_OPERATION_TIMEOUT" roi thoat (exit 1).
Nguyen nhan chinh: lan truoc driver bi tat dot ngot (pkill, launch tat giua chung, driver tu thoat)
nen lidar van dang phat du lieu quet. Driver moi gui lenh nhung chi nhan ve du lieu cu.
Driver tu khoi dong lai (respawn) khong go duoc, chi rut cam USB moi go duoc.
Nguon da kiem tra on: throttled = 0x0, usb_max_current_enable = 1.

Script nay lam thay viec rut cam USB, moi lan truoc khi chay driver:
  1. Mo cong serial, giu DTR thap (A1M8: DTR thap = motor QUAY, DTR cao = motor dung)
  2. Gui STOP (A5 25): lidar ngung phat du lieu quet
  3. Gui RESET (A5 40): lidar khoi dong lai loi, doi 2 s
  4. Hoi suc khoe (A5 52): kiem tra lidar tra loi dung. Sai thi reset lai, toi da 3 lan
  5. Dong cong, doi motor quay du toc (1.5 s), roi moi chay driver
Truoc buoc 1: tat moi driver rplidar_composition con sot (vd driver mo coi cua lan launch truoc,
hoac driver chay tay o terminal khac). 2 driver cung doc 1 cong se gianh du lieu cua nhau:
/scan ~13 Hz, vong quet vun (thu 02/12/2026).
Driver duoc chay TRUC TIEP (khong qua lop vo "ros2 run") de script chet thi driver chet theo.
Theo doi /scan (03/12/2026): driver con song nhung lidar ngung gui du lieu thi driver KHONG thoat,
chi lap loi timeout. Driver chay qua --scan-grace giay ma khong co /scan trong --scan-timeout giay:
tat driver, reset lidar, chay lai. --scan-timeout 0 de tat theo doi.
Driver thoat loi: quay lai buoc 1. Ctrl+C: gui SIGINT cho driver de no dung lidar dung cach.

Chay (thuong qua real_base.launch.py lidar:=true):
  ros2 run amm_base_description rplidar_guard.py
  ros2 run amm_base_description rplidar_guard.py --port /dev/ttyUSB0
Chi reset lidar roi thoat (thay rut cam USB):
  ros2 run amm_base_description rplidar_guard.py --reset-only
"""

import argparse
import ctypes
import os
import signal
import subprocess
import sys
import time

import serial

DEFAULT_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
CMD_STOP = bytes([0xA5, 0x25])
CMD_RESET = bytes([0xA5, 0x40])
CMD_HEALTH = bytes([0xA5, 0x52])
HEALTH_DESC = bytes([0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06])
HEALTH_TEXT = {0: 'tot', 1: 'canh bao', 2: 'LOI'}


def log(msg):
    print(f'[rplidar_guard] {msg}', flush=True)


def motor_on(s):
    """DTR thap = motor A1M8 quay. Cong khong ho tro DTR (thu bang cong ao) thi bo qua."""
    try:
        s.dtr = False
    except OSError:
        pass


def open_port(port, baud):
    """Mo cong ma KHONG keo DTR len (keo len se lam motor A1M8 dung)."""
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, baud, 0.5
    s.dtr = False          # chua mo cong: chi ghi nho, pyserial ap dung khi mo
    s.rts = False
    try:
        s.open()
    except OSError:
        # Cong khong ho tro DTR/RTS: mo lai khong dat 2 chan nay
        s = serial.Serial(port, baud, timeout=0.5)
    motor_on(s)
    return s


def health(s):
    """Tra ve ma suc khoe (0 tot) hoac None neu lidar khong tra loi dung."""
    s.reset_input_buffer()
    s.write(CMD_HEALTH)
    s.flush()
    deadline = time.monotonic() + 1.0
    buf = b''
    while time.monotonic() < deadline and len(buf) < 64:
        buf += s.read(s.in_waiting or 1)
        k = buf.find(HEALTH_DESC)
        if k >= 0 and len(buf) >= k + len(HEALTH_DESC) + 3:
            return buf[k + len(HEALTH_DESC)]
    return None


def reset_lidar(port, baud, tries=3):
    """STOP + RESET + kiem tra suc khoe. True neu lidar tra loi tot."""
    for i in range(1, tries + 1):
        try:
            s = open_port(port, baud)
        except serial.SerialException as e:
            log(f'Khong mo duoc {port}: {e}. Doi 2 s')
            time.sleep(2.0)
            continue
        try:
            s.write(CMD_STOP)
            s.flush()
            time.sleep(0.1)
            s.reset_input_buffer()
            s.write(CMD_RESET)
            s.flush()
            time.sleep(2.0)            # A1M8 khoi dong lai loi, in dong chu firmware
            s.reset_input_buffer()
            h = health(s)
        finally:
            motor_on(s)                # giu motor quay khi dong cong
            s.close()
        if h == 0:
            log(f'Reset lan {i}: lidar tra loi, suc khoe {HEALTH_TEXT[h]}')
            return True
        log(f'Reset lan {i}: lidar {"khong tra loi" if h is None else "bao " + HEALTH_TEXT.get(h, str(h))}')
    return False


def _die_with_parent():
    """Chay trong tien trinh con: script nay chet dot ngot (SIGKILL) thi driver nhan SIGINT, khong bi bo roi."""
    try:
        ctypes.CDLL('libc.so.6').prctl(1, signal.SIGINT)   # PR_SET_PDEATHSIG = 1
    except OSError:
        pass


DRIVER_NAME = 'rplidar_composition'


def driver_path():
    """Duong dan file chay cua driver. Chay truc tiep, khong qua 'ros2 run': lop vo do khong
    chuyen tin hieu cho driver ben trong, script chet thi driver thanh mo coi (thu 02/12/2026)."""
    try:
        from ament_index_python.packages import get_package_prefix
        path = os.path.join(get_package_prefix('rplidar_ros'), 'lib', 'rplidar_ros', DRIVER_NAME)
        if os.access(path, os.X_OK):
            return [path]
    except Exception:
        pass
    return ['ros2', 'run', 'rplidar_ros', DRIVER_NAME]


def stale_drivers(skip=()):
    """PID cac driver rplidar_composition dang chay (tru 'skip')."""
    out = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) in skip or int(pid) == os.getpid():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as fh:
                argv = fh.read().split(b'\0')
        except OSError:
            continue
        # Chi bat file chay that hoac lop vo 'ros2 run rplidar_ros rplidar_composition'
        if any(x.endswith(DRIVER_NAME.encode()) for x in argv[:6]):
            out.append(int(pid))
    return out


def kill_stale(skip=()):
    """Tat driver con sot: SIGINT (driver tu dung lidar), 3 s sau con thi SIGKILL."""
    pids = stale_drivers(skip)
    if not pids:
        return
    log(f'Tat driver lidar con sot: {pids}')
    for pid in pids:
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and stale_drivers(skip):
        time.sleep(0.2)
    for pid in stale_drivers(skip):
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def driver_cmd(a):
    return driver_path() + ['--ros-args',
            '-r', '__node:=rplidar_node',
            '-p', 'channel_type:=serial',
            '-p', f'serial_port:={a.port}',
            '-p', f'serial_baudrate:={a.baud}',
            '-p', f'frame_id:={a.frame}',
            '-p', 'inverted:=false',
            '-p', 'angle_compensate:=true',
            # Lidar lap nguoc: goc 0 cua driver chi ve SAU xe (thu 01/12/2026). Xoay du lieu 180 do
            '-p', f'flip_x_axis:={"true" if a.flip else "false"}']


def start_scan_watch(last_scan):
    """Node ROS nho chay o luong rieng, ghi lai luc nhan /scan. Khong co rclpy thi bo qua theo doi."""
    try:
        import threading
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import LaserScan
    except ImportError as e:
        log(f'Khong co rclpy ({e}): bo qua theo doi /scan')
        return
    # Khong de rclpy chiem SIGINT: script tu xu ly Ctrl+C de dung driver dung cach
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('rplidar_guard')

    def on_scan(_msg):
        last_scan[0] = time.monotonic()

    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)

    def spin():
        try:
            rclpy.spin(node)
        except Exception:
            pass

    threading.Thread(target=spin, daemon=True).start()


def main():
    p = argparse.ArgumentParser(description='Reset RPLIDAR A1M8 roi chay driver, tu chay lai khi loi')
    p.add_argument('--port', default=DEFAULT_PORT)
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--frame', default='lidar_link')
    p.add_argument('--no-flip', dest='flip', action='store_false', help='tat flip_x_axis (mac dinh bat)')
    p.add_argument('--spinup', type=float, default=1.5, help='s, doi motor quay du toc truoc khi chay driver')
    p.add_argument('--reset-only', action='store_true', help='chi reset lidar roi thoat')
    p.add_argument('--scan-timeout', type=float, default=3.0,
                   help='s khong co /scan thi coi driver treo (0: tat theo doi)')
    p.add_argument('--scan-grace', type=float, default=10.0,
                   help='s cho driver khoi dong truoc khi bat dau theo doi /scan')
    a, _ = p.parse_known_args()      # bo qua --ros-args do launch them vao

    if a.reset_only:
        kill_stale()
        sys.exit(0 if reset_lidar(a.port, a.baud) else 1)

    last_scan = [0.0]                 # monotonic luc nhan /scan gan nhat
    if a.scan_timeout > 0:
        start_scan_watch(last_scan)

    child = None
    stopping = False

    def on_signal(signum, _frame):
        nonlocal stopping
        if stopping:                   # Ctrl+C o terminal + launch cung gui: chi chuyen 1 lan
            return
        stopping = True
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)   # driver tu gui STOP cho lidar roi thoat

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    attempt = 0
    while not stopping:
        attempt += 1
        kill_stale()
        if not reset_lidar(a.port, a.baud):
            log('Lidar van khong tra loi sau 3 lan reset. Kiem tra cap USB. Thu lai sau 3 s')
            time.sleep(3.0)
            continue
        time.sleep(a.spinup)
        if stopping:
            break
        log(f'Chay driver (lan {attempt})')
        # Nhom tien trinh rieng: Ctrl+C o terminal khong danh thang vao driver, script chuyen 1 lan SIGINT
        child = subprocess.Popen(driver_cmd(a), start_new_session=True, preexec_fn=_die_with_parent)
        t_start = time.monotonic()
        hung = False
        while child.poll() is None and not stopping:
            time.sleep(0.5)
            now = time.monotonic()
            if (a.scan_timeout > 0 and now - t_start > a.scan_grace
                    and now - max(last_scan[0], t_start) > a.scan_timeout):
                log(f'Driver chay nhung khong co /scan qua {a.scan_timeout:.0f} s (lidar treo). Tat driver')
                hung = True
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                break
        code = child.wait()
        if stopping:
            break
        log(f'Driver {"treo" if hung else f"thoat (ma {code})"}. Reset lidar roi chay lai')
        time.sleep(1.0)

    if child is not None and child.poll() is None:
        try:
            child.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            child.kill()
    log('Da dung')


if __name__ == '__main__':
    main()
