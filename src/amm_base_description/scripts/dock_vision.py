#!/usr/bin/env python3
"""NODE THI GIAC CHO DOCK: do marker TRAM (60 mm) va marker HOP (28.5 mm) trong MOT lan do.

Chi chay khi duoc bat (dich vu ~/enable). Tat thi huy dang ky anh, khong ton CPU.
Dung chung anh /image_raw cua usb_cam (launch amm_vision vision.launch.py). KHONG mo camera.
Khong thay the aruco_detector cua nhom: node do van chay cho canh tay.

  ros2 run amm_base_description dock_vision.py
  ros2 service call /dock_vision/enable std_srvs/srv/SetBool "{data: true}"
  ros2 topic echo /dock_vision/ket_qua          # JSON moi khung
  ros2 run amm_base_description dock_vision_check.py   # bat, lay trung binh 30 khung, in bang, tat

PHAT RA
  ~/ket_qua  std_msgs/String  JSON moi khung da xu ly (chi khi dang bat):
     tram: [{ten, du_2, x, y, yaw_deg, khe_lidar_m, cach_2_marker_m}]  (he xe base_footprint)
            yaw_deg: xe can xoay bao nhieu de vuong goc be (duong = trai). khe_lidar_m: tam mat be
            cach mep tam lidar (0.2147) theo truc x xe
     hop:  [{id, x_j1, y_j1, z, x, y, xoay_deg, nhap_nhang, kc_m}]  tam hop (he tay may va he xe).
            z: do cao tam marker he tay may (18/12: phan tang khi xep chong, 2 tang cach nhau 40 mm).
            Moi hop mot muc, KE CA hai hop cung ID
     marker: tung marker da xac nhan. id_la: ID bi loai. t_ms: thoi gian do
  ~/tram     geometry_msgs/PoseStamped  tam mat be (base_footprint) de xem tren RViz

THAM SO
  extrinsic    calib (mac dinh): config/camera_arm_calib.yaml (mo hinh A cua m6_track)
               urdf: TF base_footprint <- camera_optical_frame (so CAD)
  roi_top      160: bo cac hang anh phia tren (khong co marker tram/hop)
  roi_top_gan  0: roi_top khi o CHE DO GAN (dich vu ~/gan true). 18/12 do xe that: o vi tri gap (hop x 334 mm)
               marker hop tang 2 nam o hang 17..208, roi_top 160 va 40 deu cat mat. Diem quan sat 30 cm thay du
               2 tang voi 160 (25.9 ms/khung, roi 40 la 37.2 ms). dock_cam bat gan o [C5]/[C6], ~/enable tra ve thuong
  station_pairs 'A:10;B:12': moi tram 1 marker dan giua mat truoc be (mac dinh).
               'A:10,11;B:12,13': 2 marker trai, phai (nhin tu xe), cach nhau station_spacing_m
  station_marker_m 0.060 (canh DEN do bang thuoc) | box_marker_m 0.0285 | confirm_frames 3 | opencv_threads 1
  auto_enable  false: true thi bat ngay khi khoi dong (de thu)
"""

import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import SetBool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dock_vision_core import DockVision, Extrinsic, frame_to_dict, parse_pairs  # noqa: E402

CHANNELS = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class DockVisionNode(Node):
    def __init__(self):
        super().__init__('dock_vision')
        share = get_package_share_directory('amm_base_description')
        p = self.declare_parameter
        p('image_topic', '/image_raw')
        # true: nhan anh NEN (image_topic + '/compressed', JPEG khoang 0.15 MB) va giai nen thang ra anh xam.
        # Ly do (Pi 5, 05/12/2026): khi chay cung Nav2, anh tho 2.8 MB/khung chi toi node Python 1 den 3 khung/s
        # (camera_info van 15 Hz). usb_cam chi nen JPEG khi co node dang ky, tuc chi luc dock_vision bat
        p('compressed', True)
        p('camera_info_topic', '/camera_info')
        p('extrinsic', 'calib')
        p('calib_file', os.path.join(share, 'config', 'camera_arm_calib.yaml'))
        p('base_frame', 'base_footprint')
        p('camera_frame', 'camera_optical_frame')
        p('roi_top', 160)
        p('roi_top_gan', 0)
        p('station_pairs', 'A:10;B:12;C:14')     # 24/12/2026: them tram C, marker ID 14
        p('station_spacing_m', 0.20)
        p('station_marker_m', 0.060)
        p('box_marker_m', 0.0285)
        p('object_table_path', '')
        p('confirm_frames', 3)
        p('opencv_threads', 1)
        p('auto_enable', False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        cv2.setNumThreads(int(g('opencv_threads')))
        with open(g('calib_file'), encoding='utf-8') as f:
            self.calib = yaml.safe_load(f)
        self.j1 = (float(self.calib.get('j1_x', 0.055)), float(self.calib.get('j1_y', 0.0)))
        self.box_depth = float(self.calib.get('box_depth_m', 0.060))
        self.mode = str(g('extrinsic')).lower()
        if self.mode not in ('calib', 'urdf'):
            raise ValueError('extrinsic phai la calib hoac urdf')
        self.pairs = parse_pairs(g('station_pairs'), float(g('station_spacing_m')))
        self.box_ids = self._box_ids(g('object_table_path'))

        self.tf_buf = None
        if self.mode == 'urdf':
            from tf2_ros import Buffer, TransformListener
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)

        self.info = None
        self.dv = None
        self.ext = None
        self.sub_img = None
        self.sub_info = self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, 10)
        self.pub = self.create_publisher(String, '~/ket_qua', 10)
        self.pub_tram = self.create_publisher(PoseStamped, '~/tram', 10)
        self.create_service(SetBool, '~/enable', self.on_enable)
        # 14/12/2026: tam dung xu ly anh (giu dang ky, giu bo loc ID) trong luc xe chay theo odom. dock_cam chi
        # dung anh khi xe dung yen do. Do tren xe that: dock_vision 55-62 % mot nhan suot luc dock.
        # Khong dung ~/enable de tat / bat moi lan do: tao lai dang ky + bo loc ID mat vai khung va gay bao DDS
        self.paused = False
        self.create_service(SetBool, '~/tam_dung', self.on_pause)
        # 18/12/2026: che do gan (roi_top_gan) cho [C5]/[C6], xem dau file
        self.gan = False
        self.create_service(SetBool, '~/gan', self.on_gan)
        self.n_frames = 0
        self.t_sum = 0.0
        self.t_last_log = time.monotonic()
        self.n_last_log = 0
        self.create_timer(5.0, self.log_stats)
        self.get_logger().info(
            f'San sang. Ngoai tham {self.mode}, J1 ({self.j1[0]:.3f}, {self.j1[1]:.3f}), ID hop {sorted(self.box_ids)}, '
            f'tram {[(s.name, s.left_id, s.right_id) for s in self.pairs]}, roi_top {g("roi_top")}. '
            'Bat bang ~/enable')
        if g('auto_enable'):
            self.set_enabled(True)

    def _box_ids(self, path):
        if not path:
            path = os.path.join(get_package_share_directory('amm_vision'), 'config', 'object_table.yaml')
        from amm_vision.object_table import ObjectTable
        return sorted(ObjectTable.from_yaml(path).ids())

    # ------------------------------------------------------------------ bat / tat
    def on_enable(self, req, resp):
        ok, msg = self.set_enabled(bool(req.data))
        resp.success, resp.message = ok, msg
        return resp

    def on_gan(self, req, resp):
        on = bool(req.data)
        if on != self.gan:
            self.gan = on
            self.dv = None          # tao lai voi roi moi o khung sau (bo loc ID dem lai tu 0, 3 khung)
            self.get_logger().info(f'Che do {"GAN" if on else "THUONG"}: roi_top {self.roi_top()}')
        resp.success, resp.message = True, f'roi_top {self.roi_top()}'
        return resp

    def roi_top(self):
        return int(self.get_parameter('roi_top_gan' if self.gan else 'roi_top').value)

    def on_pause(self, req, resp):
        self.paused = bool(req.data)
        resp.success, resp.message = True, 'tam dung' if self.paused else 'xu ly'
        return resp

    def set_enabled(self, on):
        if on and self.sub_img is None:
            self.dv = None      # tao lai: bo dem khung cua bo loc ID bat dau tu 0
            self.gan = False    # moi lan bat: roi thuong (dock_cam bat gan khi toi truoc hop)
            self.t_last_log, self.n_last_log, self.t_sum = time.monotonic(), self.n_frames, 0.0
            topic = self.get_parameter('image_topic').value
            if self.get_parameter('compressed').value:
                self.sub_img = self.create_subscription(
                    CompressedImage, topic + '/compressed', self.on_compressed, QoSProfile(depth=1))
            else:
                self.sub_img = self.create_subscription(Image, topic, self.on_image, QoSProfile(depth=1))
            self.get_logger().info('BAT: nhan anh' + (' nen (JPEG)' if self.get_parameter('compressed').value else ' tho')
                                   + f', roi_top {self.roi_top()}')
            return True, 'bat'
        if not on:
            self.paused = False             # lan bat sau bat dau o che do xu ly
        if not on and self.sub_img is not None:
            self.destroy_subscription(self.sub_img)
            self.sub_img = None
            self.get_logger().info('TAT: huy nhan anh')
            return True, 'tat'
        return True, 'khong doi'

    # ------------------------------------------------------------------ camera
    def on_info(self, msg):
        self.info = msg

    def _extrinsic(self):
        if self.mode == 'calib':
            return Extrinsic.from_calib(self.calib['model_a'], self.j1, self.calib.get('bu_cao'))
        from rclpy.time import Time
        base, cam = self.get_parameter('base_frame').value, self.get_parameter('camera_frame').value
        try:
            tf = self.tf_buf.lookup_transform(base, cam, Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Chua co TF {base} <- {cam}: {e}', throttle_duration_sec=5.0)
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return Extrinsic.from_base_tf(quat_to_R(q.x, q.y, q.z, q.w), [t.x, t.y, t.z], self.j1)

    def _make(self):
        if self.info is None:
            self.get_logger().warn('Chua co /camera_info', throttle_duration_sec=5.0)
            return None
        ext = self._extrinsic()
        if ext is None:
            return None
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        K = np.array(self.info.k, float).reshape(3, 3)
        D = np.array(self.info.d, float)
        self.ext = ext
        self.get_logger().info(
            f'Camera {self.info.width}x{self.info.height} fx {K[0, 0]:.1f}. Ngoai tham {ext.source}: camera xoay '
            f'{ext.camera_yaw_deg():+.2f} do, chuc xuong {ext.camera_pitch_deg():+.2f} do')
        return DockVision(K, D, (self.info.width, self.info.height), self.roi_top(), ext, self.pairs,
                          self.box_ids, float(g('station_marker_m')), float(g('box_marker_m')),
                          self.box_depth, int(g('confirm_frames')))

    def on_compressed(self, msg):
        if self.paused:
            return
        t0 = time.perf_counter()
        if self.dv is None:
            self.dv = self._make()
            if self.dv is None:
                return
        gray = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            self.get_logger().error(f'Khong giai nen duoc anh ({msg.format})', throttle_duration_sec=5.0)
            return
        if (gray.shape[1], gray.shape[0]) != self.dv.image_size:
            self.get_logger().warn(f'Anh {gray.shape[1]}x{gray.shape[0]} khac camera_info {self.dv.image_size}',
                                   throttle_duration_sec=5.0)
            return
        self._handle(gray[self.dv.roi_top:], msg.header, t0)

    def on_image(self, msg):
        if self.paused:
            return
        t0 = time.perf_counter()
        if self.dv is None:
            self.dv = self._make()
            if self.dv is None:
                return
        if msg.encoding not in CHANNELS:
            self.get_logger().error(f'Ma hoa {msg.encoding} chua ho tro (rgb8, bgr8, mono8)',
                                    throttle_duration_sec=5.0)
            return
        if (msg.width, msg.height) != self.dv.image_size:
            self.get_logger().warn(f'Anh {msg.width}x{msg.height} khac camera_info {self.dv.image_size}',
                                   throttle_duration_sec=5.0)
            return
        ch = CHANNELS[msg.encoding]
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        if ch == 1:
            img = img[:, :, 0]
        self._handle(self.dv.gray_from_rgb(img, msg.encoding), msg.header, t0)

    def _handle(self, gray_roi, header, t0):
        res = self.dv.process(gray_roi)
        d = frame_to_dict(res, self.ext)
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        d['stamp'] = round(stamp, 3)
        self.n_frames += 1
        d['khung'] = self.n_frames
        self.pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        for s in d['tram']:
            ps = PoseStamped()
            ps.header.stamp = header.stamp
            ps.header.frame_id = self.get_parameter('base_frame').value
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = s['x'], s['y'], s['z']
            yaw = math.radians(s['yaw_deg'])
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.pub_tram.publish(ps)
        if res.unknown_ids:
            self.get_logger().warn(f'Loai ID {res.unknown_ids} (khong phai tram/hop, nghi doc sai)',
                                   throttle_duration_sec=2.0)
        self.t_sum += time.perf_counter() - t0

    def log_stats(self):
        if self.sub_img is None:
            return
        now = time.monotonic()
        n = self.n_frames - self.n_last_log
        if n > 0:
            self.get_logger().info(f'{n / (now - self.t_last_log):.1f} khung/s, xu ly trung binh '
                                   f'{self.t_sum / n * 1000:.1f} ms/khung')
        self.t_last_log, self.n_last_log, self.t_sum = now, self.n_frames, 0.0


def main():
    rclpy.init()
    node = DockVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
