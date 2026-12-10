#!/usr/bin/env python3
"""DO RUNG THAN XE bang IMU (gia toc ke + con quay trong /imu/data_raw, 50 Hz).

Muc dich (10/12/2026): xe chay rung, tay may lac. Tim nguon rung truoc khi sua:
  - Con lan banh kim loai (10 con lan, co khe ho): rung o tan so f_con_lan = 10 x vong banh/s,
    TI LE voi toc do (0.10 m/s → 4.3 Hz, 0.13 m/s → 5.6 Hz)
  - Cong huong tay may / nap xe: tan so CO DINH, khong doi theo toc do
  - Dieu khien (PID, lenh Nav2 giat): con rung ca khi nhac banh khoi san

Chay song song voi bai chay (terminal rieng), Ctrl+C de dung va in bao cao:
  ros2 run amm_base_description rung_imu.py
  ros2 run amm_base_description rung_imu.py --time 25        tu dung sau 25 s
Luu du lieu tho vao ~/rung_<gio>.csv de so sanh sau.

Bao cao tach 2 doan:
  DUNG YEN   toc do < 0.01 m/s (nen nhieu cua IMU)
  CHAY DEU   toc do >= 85 % toc do lon nhat trong lan ghi (bo doan tang toc, giam toc)
Moi doan: RMS gia toc 3 truc (mg, da bo trong luc bang loc trung binh 1 s), RMS con quay quanh
truc x, y (do/s, xe lac doc va lac ngang, la thu lam tay may dao), va 3 dinh pho lon nhat.
"""

import argparse
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

R_WHEEL = 0.0372
N_ROLLER = 10
G = 9.81


class Recorder(Node):
    def __init__(self, odom_topic):
        super().__init__('rung_imu')
        self.rows = []                     # t, ax, ay, az, gx, gy, gz, v
        self.v = 0.0
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)

    def on_odom(self, m):
        t = m.twist.twist
        self.v = math.hypot(t.linear.x, t.linear.y)

    def on_imu(self, m):
        st = m.header.stamp
        t = st.sec + st.nanosec * 1e-9 if st.sec else time.monotonic()
        a, w = m.linear_acceleration, m.angular_velocity
        self.rows.append((t, a.x, a.y, a.z, w.x, w.y, w.z, self.v))


def chunks(mask, min_len):
    """Cac doan lien tuc mask = True, dai >= min_len mau. Tra ve list (dau, cuoi)."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        elif not m and start is not None:
            if i - start >= min_len:
                out.append((start, i))
            start = None
    if start is not None and len(mask) - start >= min_len:
        out.append((start, len(mask)))
    return out


def highpass(x, fs):
    """Bo thanh phan cham (trong luc, nghieng) bang tru trung binh truot 1 s."""
    n = max(3, int(round(fs)))
    k = np.ones(n) / n
    pad = np.pad(x, (n // 2, n - 1 - n // 2), mode='edge')
    return x - np.convolve(pad, k, mode='valid')


def welch(x, fs, nseg=128):
    """Pho cong suat (don vi^2/Hz) trung binh cac cua so Hann chong 50 %."""
    if len(x) < nseg:
        return None, None
    w = np.hanning(nseg)
    scale = 2.0 / (fs * np.sum(w * w))
    ps, step = [], nseg // 2
    for i in range(0, len(x) - nseg + 1, step):
        seg = x[i:i + nseg] - np.mean(x[i:i + nseg])
        ps.append(np.abs(np.fft.rfft(seg * w)) ** 2 * scale)
    return np.fft.rfftfreq(nseg, 1.0 / fs), np.mean(ps, axis=0)


def peaks(f, p, n=3, fmin=0.8):
    """n dinh lon nhat (tan so, RMS trong dai ±1 o)."""
    if f is None:
        return []
    df = f[1] - f[0]
    idx = [i for i in range(1, len(p) - 1) if f[i] >= fmin and p[i] >= p[i - 1] and p[i] >= p[i + 1]]
    idx.sort(key=lambda i: p[i], reverse=True)
    return [(f[i], math.sqrt(np.sum(p[max(0, i - 1):i + 2]) * df)) for i in idx[:n]]


def report(rows, fs_hint=50.0):
    d = np.array(rows)
    if len(d) < 100:
        print(f'Qua it mau ({len(d)}). IMU co dang phat /imu/data_raw khong?')
        return
    t, v = d[:, 0], d[:, 7]
    dt = np.median(np.diff(t))
    fs = 1.0 / dt if dt > 0 else fs_hint
    acc = {ax: highpass(d[:, i], fs) for ax, i in (('x', 1), ('y', 2), ('z', 3))}
    gyr = {ax: np.degrees(d[:, i] - np.mean(d[:, i])) for ax, i in (('x', 4), ('y', 5), ('z', 6))}
    vmax = float(np.max(v))
    print(f'\n=========== BAO CAO RUNG ({len(d)} mau, {fs:.1f} Hz, {t[-1] - t[0]:.1f} s) ===========')
    print('Truc theo IMU (gan up: z huong xuong). x ~ doc xe, y ~ ngang, z ~ dung.')
    segs = [('DUNG YEN', v < 0.01, 25)]
    if vmax >= 0.03:
        segs.append(('CHAY DEU', v >= 0.85 * vmax, int(2 * fs)))
    for name, mask, min_len in segs:
        cs = chunks(mask, min_len)
        idx = np.concatenate([np.arange(a, b) for a, b in cs]) if cs else np.array([], dtype=int)
        if len(idx) == 0:
            print(f'\n{name}: khong co doan nao du dai')
            continue
        vm = float(np.mean(v[idx]))
        print(f'\n{name}: {len(idx) / fs:.1f} s, toc do trung binh {vm:.3f} m/s')
        print('  RMS gia toc (mg)  x {:6.1f}   y {:6.1f}   z {:6.1f}'.format(
            *[np.sqrt(np.mean(acc[a][idx] ** 2)) / G * 1000 for a in 'xyz']))
        print('  RMS con quay (°/s) x {:6.2f}   y {:6.2f}   (lac ngang, lac doc)'.format(
            *[np.sqrt(np.mean(gyr[a][idx] ** 2)) for a in 'xy']))
        print('  Dinh gia toc (mg) / con quay (°/s) toan doan: x {:5.0f} y {:5.0f} z {:5.0f} | gx {:5.1f} gy {:5.1f}'.format(
            *[np.max(np.abs(acc[a][idx])) / G * 1000 for a in 'xyz'],
            *[np.max(np.abs(gyr[a][idx])) for a in 'xy']))
        if name != 'CHAY DEU':
            continue
        f_roll = N_ROLLER * vm / (2 * math.pi * R_WHEEL)
        print(f'  Tan so con lan du kien: {f_roll:.1f} Hz (gap doi {2 * f_roll:.1f} Hz). '
              f'Vong banh {f_roll / N_ROLLER:.2f} Hz')
        for label, sig, unit, mul in (('gia toc z', acc['z'], 'mg', 1000 / G),
                                      ('gia toc x', acc['x'], 'mg', 1000 / G),
                                      ('con quay y (lac doc)', gyr['y'], '°/s', 1.0),
                                      ('con quay x (lac ngang)', gyr['x'], '°/s', 1.0)):
            fp, pp = None, None
            for a, b in cs:
                f, p = welch(sig[a:b], fs)
                if f is not None:
                    fp, pp = f, (p if pp is None else pp + p)
            pk = peaks(fp, pp)
            if not pk:
                print(f'  {label}: doan chay deu ngan hon 2.6 s, khong tinh pho')
                continue
            txt = []
            for fq, amp in pk:
                tag = ''
                if abs(fq - f_roll) <= 0.15 * f_roll + 0.4:
                    tag = ' = con lan'
                elif abs(fq - 2 * f_roll) <= 0.15 * 2 * f_roll + 0.4:
                    tag = ' = 2 x con lan'
                txt.append(f'{fq:4.1f} Hz ({amp * mul:.1f} {unit}{tag})')
            print(f'  Pho {label:<22}: ' + ', '.join(txt))
    print('\nDoc ket qua: dinh trung tan so con lan va tang theo toc do → con lan / mat san.')
    print('Dinh co dinh khi doi toc do → cong huong tay may hoac nap xe. Con rung khi nhac banh → dieu khien.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--time', type=float, default=0.0, help='s, tu dung (0 = doi Ctrl+C)')
    ap.add_argument('--odom', default='/odometry/filtered')
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args.odom)
    node.get_logger().info('Dang ghi IMU. Chay bai thu o terminal khac, Ctrl+C de dung va in bao cao')
    t0 = time.monotonic()
    try:
        while rclpy.ok() and (args.time <= 0 or time.monotonic() - t0 < args.time):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    rows = list(node.rows)
    out = Path.home() / time.strftime('rung_%Y%m%d_%H%M%S.csv')
    with open(out, 'w') as f:
        f.write('t,ax,ay,az,gx,gy,gz,v\n')
        for r in rows:
            f.write(','.join(f'{x:.5f}' for x in r) + '\n')
    report(rows)
    print(f'Du lieu tho: {out}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
