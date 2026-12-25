#!/usr/bin/env python3
"""XEM CAMERA TRUC TIEP QUA TRINH DUYET (25/12/2026). Pi chay qua SSH khong co man hinh.

Doc anh nen (CompressedImage) tu ROS, phat lai dang MJPEG tai http://<ip Pi>:8080. Chuyen thang byte JPEG,
KHONG giai ma lai: gan nhu khong ton CPU Pi. Can T1 dang chay va camera dang bat (cam_manager arm hoac camera).

Tu chon topic theo thu tu uu tien (2 s xet lai mot lan, co topic uu tien hon thi doi sang):
  1. /m6_track/view/compressed              anh co thong so hop (m6_track.py watch --view, can debug_image)
  2. /aruco_detector/debug_image/compressed anh co ve khung marker (debug_image:=true)
  3. topic CompressedImage co 'image_raw'   anh tho cua camera
  --topic TEN: chi dung topic nay.

Cach dung:
  python3 ~/ros2_ws/src/amm_base_description/scripts/xem_cam.py [--cong 8080] [--fps 5] [--topic ...]
  Mo trinh duyet: http://192.168.0.156:8080
  Tat truoc khi chay mission / dock (anh nen di qua wifi va DDS).
"""
import argparse
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

UU_TIEN = ['/m6_track/view/compressed', '/aruco_detector/debug_image/compressed']
KIEU = 'sensor_msgs/msg/CompressedImage'


class XemCam(Node):
    def __init__(self, a):
        super().__init__('xem_cam')
        self.a = a
        self.jpg, self.t_jpg, self.khoa = None, 0.0, threading.Lock()
        self.n_khung, self.topic, self.sub = 0, None, None
        self.chon_topic()
        self.create_timer(2.0, self.chon_topic)
        self.create_timer(5.0, self.bao)

    def danh_sach(self):
        """Cac topic anh nen dang co nguoi phat."""
        co = []
        for ten, kieu in self.get_topic_names_and_types():
            if KIEU in kieu and self.count_publishers(ten) > 0:
                co.append(ten)
        return co

    def chon_topic(self):
        if self.a.topic:
            muon = self.a.topic
        else:
            co = self.danh_sach()
            muon = next((t for t in UU_TIEN if t in co), None)
            if muon is None:
                muon = next((t for t in co if 'image_raw' in t), None)
            if muon is None and co:
                muon = co[0]
        if muon is None or muon == self.topic:
            if muon is None and self.topic is None and not getattr(self, 'da_bao_chua_co', False):
                print('Chua co topic anh nen nao. Kiem tra T1 dang chay va camera da bat:\n'
                      '  ros2 service call /cam_manager/arm std_srvs/srv/Trigger')
                self.da_bao_chua_co = True
            return
        if self.sub is not None:
            self.destroy_subscription(self.sub)
        self.topic = muon
        self.sub = self.create_subscription(CompressedImage, muon, self.nhan, qos_profile_sensor_data)
        print(f'Dang xem topic {muon}')

    def nhan(self, m):
        now = time.monotonic()
        if now - self.t_jpg < 1.0 / max(self.a.fps, 0.5):
            return
        with self.khoa:
            self.jpg, self.t_jpg = bytes(m.data), now
        self.n_khung += 1

    def bao(self):
        if self.topic is not None and self.n_khung == 0:
            print(f'Chua nhan khung nao tu {self.topic} (camera dang tat?)')
        self.n_khung = 0


def mo_web(xem, cong, fps):
    class XuLy(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path.startswith('/stream'):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=khung')
                self.end_headers()
                gui_luc = 0.0
                try:
                    while True:
                        with xem.khoa:
                            jpg, t = xem.jpg, xem.t_jpg
                        if jpg is not None and t != gui_luc:
                            gui_luc = t
                            self.wfile.write(b'--khung\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                        time.sleep(0.5 / max(fps, 0.5))
                except (BrokenPipeError, ConnectionResetError):
                    return
            else:
                trang = ('<html><body style="margin:0;background:#222"><img src="/stream" style="width:100%">'
                         f'<p style="color:#ccc;font:16px sans-serif;padding:8px">Topic: {xem.topic}. '
                         'Tai lai trang neu doi topic.</p></body></html>').encode()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.end_headers()
                self.wfile.write(trang)

    sv = ThreadingHTTPServer(('0.0.0.0', cong), XuLy)
    sv.daemon_threads = True
    threading.Thread(target=sv.serve_forever, daemon=True).start()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1))
        ip = s.getsockname()[0]
        s.close()
    except OSError:
        ip = '<ip Pi>'
    print(f'XEM CAMERA: mo trinh duyet http://{ip}:{cong}   (Ctrl+C de tat)')
    return sv


def main():
    ap = argparse.ArgumentParser(description='Xem camera truc tiep qua trinh duyet (MJPEG)')
    ap.add_argument('--cong', type=int, default=8080, help='cong web (mac dinh 8080)')
    ap.add_argument('--fps', type=float, default=5.0, help='so khung/giay gui len trinh duyet (mac dinh 5)')
    ap.add_argument('--topic', default='', help='chi dung topic nay (CompressedImage)')
    a = ap.parse_args()
    rclpy.init()
    xem = XemCam(a)
    try:
        sv = mo_web(xem, a.cong, a.fps)
    except OSError as e:
        print(f'LOI mo cong {a.cong}: {e}. Co chuong trinh khac dang dung cong (xem: fuser {a.cong}/tcp), '
              f'hoac chay voi --cong 8081')
        xem.destroy_node()
        rclpy.shutdown()
        return
    try:
        rclpy.spin(xem)
    except KeyboardInterrupt:
        pass
    finally:
        sv.shutdown()
        xem.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
