#!/usr/bin/env python3
"""QUAN LY CAMERA THEO PHA (11/12/2026): chi chay usb_cam va aruco_detector khi can, de Pi khong qua tai.

Do tren Pi 5 (11/12/2026): usb_cam khoang 23 % mot nhan, aruco_detector cua nhom khoang 76 %. Chay suot
ca luc xe di Nav2 la phi. Chi pha dock (camera + dock_vision) va pha tay gap (camera + aruco_detector) can.

  Pha            Che do     Chay
  Nav2 giua tram off        khong camera
  Dock           camera     usb_cam (dock_vision tu bat / tat rieng)
  Tay gap        arm        usb_cam + aruco_detector (m6_track doc)

Dich vu (std_srvs/Trigger, tra ve NGAY, khong cho camera len):
  /cam_manager/off      tat usb_cam va aruco_detector
  /cam_manager/camera   chi usb_cam
  /cam_manager/arm      usb_cam + aruco_detector
Trang thai: /cam_manager/state (String JSON, giu lai cho node vao sau):
  {"mode": "off|camera|arm", "camera_ready": true khi da nhan /camera_info tu lan bat camera nay, ...}

dock_cam.py va mission.py tu goi (bat camera som khi Nav2 con cach diem cho 1 m, bat aruco ngay khi xe toi
truoc hop, tat khi xong). Lenh tay:
  ros2 service call /cam_manager/arm std_srvs/srv/Trigger
  ros2 topic echo /cam_manager/state --once

Tham so giong vision.launch.py cua nhom (usb_cam: config/astra_rgb_usb_cam.yaml, ten node 'camera',
aruco_detector: DICT_4X4_50, camera_optical_frame). camera.launch.py on_demand:=true chay node nay.
  start_mode   off | camera | arm   che do luc khoi dong
  cpus         0-2                  tien trinh con chi chay tren cac nhan nay (nhan 3 cho ros2_control, mux,
                                    cau noi STM32). Rong: khong gioi han
Node nay chet (ke ca bi kill) thi tien trinh con tu tat (PR_SET_PDEATHSIG): khong de usb_cam giu /dev/video0.
"""

import ctypes
import json
import os
import signal
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger

PR_SET_PDEATHSIG = 1
MODES = ('off', 'camera', 'arm')


def parse_cpus(s):
    """'0-2' hoac '0,1,2' → {0, 1, 2}, chi giu nhan co that. Rong → set()."""
    out = set()
    for part in str(s).split(','):
        part = part.strip()
        if not part:
            continue
        if '-' in part:
            a, b = part.split('-', 1)
            out.update(range(int(a), int(b) + 1))
        else:
            out.add(int(part))
    return out & set(range(os.cpu_count() or 1))


def _preexec(cpus):
    def f():
        os.setsid()                      # nhom tien trinh rieng: Ctrl+C terminal khong toi thang, node nay tu tat
        try:
            ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
        except Exception:  # noqa: BLE001
            pass
        if cpus:
            try:
                os.sched_setaffinity(0, cpus)
            except OSError:
                pass
    return f


class Child:
    """Mot tien trinh con (usb_cam hoac aruco_detector)."""

    def __init__(self, node, name, cmd, env, cpus):
        self.node, self.name, self.cmd, self.env, self.cpus = node, name, cmd, env, cpus
        self.p = None
        self.t_start = 0.0
        self.restarts = []

    def alive(self):
        return self.p is not None and self.p.poll() is None

    def start(self):
        if self.alive():
            return True
        if not os.path.exists(self.cmd[0]):
            self.node.get_logger().error(f'{self.name}: khong thay {self.cmd[0]}')
            return False
        self.p = subprocess.Popen(self.cmd, env=self.env, preexec_fn=_preexec(self.cpus))
        self.t_start = time.monotonic()
        self.node.get_logger().info(f'Bat {self.name} (pid {self.p.pid})')
        return True

    def stop(self):
        if self.p is None:
            return
        if self.p.poll() is None:
            t0 = time.monotonic()
            for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(self.p.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.p.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
            self.node.get_logger().info(f'Tat {self.name} sau {time.monotonic() - t0:.1f} s')
        self.p = None


class CamManager(Node):
    def __init__(self):
        super().__init__('cam_manager')
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        p = self.declare_parameter
        p('start_mode', 'off')
        p('video_device', '/dev/video0')
        p('framerate', 15.0)
        p('marker_length_m', 0.0285)
        p('confirm_frames', 5)
        p('debug_image', False)
        p('cpus', '0-2')
        p('camera_info_topic', '/camera_info')
        p('ready_timeout_s', 8.0)
        g = lambda n: self.get_parameter(n).value
        cpus = parse_cpus(g('cpus'))
        env = dict(os.environ, OPENCV_FOR_THREADS_NUM='1')

        cam_params = os.path.join(get_package_share_directory('amm_vision'), 'config', 'astra_rgb_usb_cam.yaml')
        usb_exe = os.path.join(get_package_prefix('usb_cam'), 'lib', 'usb_cam', 'usb_cam_node_exe')
        aruco_exe = os.path.join(get_package_prefix('amm_vision'), 'lib', 'amm_vision', 'aruco_detector_node')
        # 23/12/2026: dung lenh usb_cam moi lan bat (doc lai framerate): doi FPS khong can chay lai launch,
        #   ros2 param set /cam_manager framerate 10.0   (luc camera dang tat, vd truoc khi chay mission)
        self._usb_cmd = lambda: [
            usb_exe, '--ros-args', '-r', '__node:=camera', '--params-file', cam_params,
            '-p', f'video_device:={g("video_device")}', '-p', f'framerate:={float(g("framerate"))}']
        self.cam = Child(self, 'usb_cam', self._usb_cmd(), env, cpus)
        self.aruco = Child(self, 'aruco_detector', [
            aruco_exe, '--ros-args', '-r', '__node:=aruco_detector',
            '-p', f'marker_length_m:={float(g("marker_length_m"))}', '-p', 'dictionary:=DICT_4X4_50',
            '-p', 'camera_frame:=camera_optical_frame', '-p', f'confirm_frames:={int(g("confirm_frames"))}',
            '-p', f'publish_debug_image:={str(bool(g("debug_image"))).lower()}'], env, cpus)

        self.mode = 'off'
        self.ready = False
        self.warned_slow = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '~/state', qos)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, 5)
        for m in MODES:
            self.create_service(Trigger, f'~/{m}', self._srv(m))
        self.create_timer(1.0, self.watch)

        if self.count_publishers(g('camera_info_topic')) > 0:
            self.get_logger().warn('Da co node khac phat /camera_info (vision.launch.py / camera.launch.py '
                                   'on_demand:=false dang chay?). Tat no truoc, chi chay MOT usb_cam')
        start = str(g('start_mode')).lower()
        self.set_mode(start if start in MODES else 'off')
        self.get_logger().info(f'cam_manager san sang, che do {self.mode}, tien trinh con chay tren CPU '
                               f'{sorted(cpus) if cpus else "bat ky"}')

    def _srv(self, mode):
        def cb(req, resp):
            resp.success, resp.message = self.set_mode(mode)
            return resp
        return cb

    def set_mode(self, mode):
        t0 = time.monotonic()
        want_cam, want_aruco = mode in ('camera', 'arm'), mode == 'arm'
        if not want_aruco:
            self.aruco.stop()
        if not want_cam:
            self.cam.stop()
            self.ready = False
        ok = True
        if want_cam and not self.cam.alive():
            self.ready = False
            self.warned_slow = False
            self.cam.cmd = self._usb_cmd()
            ok = self.cam.start()
        if want_aruco and not self.aruco.alive():
            ok = self.aruco.start() and ok     # aruco tu cho anh, khong can cho camera len
        old, self.mode = self.mode, mode
        self.publish()
        msg = (f'{old} → {mode} ({time.monotonic() - t0:.1f} s)'
               + ('' if mode == 'off' else f', camera {"san sang" if self.ready else "dang khoi dong"}'))
        if old != mode:
            self.get_logger().info(msg)
        return ok, msg

    def on_info(self, _):
        if self.cam.alive() and not self.ready:
            self.ready = True
            self.get_logger().info(f'Camera san sang sau {time.monotonic() - self.cam.t_start:.1f} s')
            self.publish()

    def publish(self):
        self.pub.publish(String(data=json.dumps({
            'mode': self.mode, 'camera_ready': self.ready, 'camera': self.cam.alive(),
            'aruco': self.aruco.alive(), 't': round(time.time(), 2)})))

    def watch(self):
        """Tien trinh con chet ngoai y muon thi bat lai (toi da 3 lan / phut)."""
        now = time.monotonic()
        for child, need in ((self.cam, self.mode in ('camera', 'arm')), (self.aruco, self.mode == 'arm')):
            if not need or child.alive():
                continue
            code = child.p.poll() if child.p is not None else None
            child.restarts = [t for t in child.restarts if now - t < 60.0]
            if len(child.restarts) >= 3:
                continue
            child.restarts.append(now)
            self.get_logger().warn(f'{child.name} da thoat (ma {code}), bat lai lan {len(child.restarts)}/3')
            child.p = None
            if child is self.cam:
                self.ready = False
            child.start()
            self.publish()
        if self.cam.alive() and not self.ready and not self.warned_slow \
                and now - self.cam.t_start > float(self.get_parameter('ready_timeout_s').value):
            self.warned_slow = True
            self.get_logger().warn('Camera bat qua lau ma chua co /camera_info. Kiem tra cap USB, video_device')

    def shutdown(self):
        self.aruco.stop()
        self.cam.stop()


def main():
    rclpy.init()
    node = CamManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
