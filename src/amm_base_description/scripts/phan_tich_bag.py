#!/usr/bin/env python3
"""PHAN TICH BAG DOCK (28/12/2026): rung IMU, thoi gian lang rung sau khi xe dung, dao dong camera khi dung yen.

Ghi bag moi lan dock (terminal rieng, Ctrl+C khi xong):
  ros2 bag record -o ~/bag_dock/P1_v1 /imu/corrected /dock_vision/ket_qua /odometry/filtered
Ten bag '<nhom>_<so>' (vd P1_v1): phan '<nhom>' dung de gom thong ke.

Cach tinh:
  Xe CHAY / DUNG: theo /odometry/filtered, chay khi |v| > --v_chay (m/s) hoac |wz| > --w_chay (rad/s).
  Rung IMU (/imu/corrected):
    lac  = |(gx, gy)| (do/s): xe lac doc / ngang (bo gz vi gz chua ca lenh xoay cua xe)
    rung = |a - trung binh truot 0.5 s| (m/s2): gia toc rung (bo trong luc va gia toc chay cham)
    Ca hai lay RMS truot cua so --cua_so (0.2 s).
  Nen tinh = trung vi RMS khi xe da dung yen hon 2 s. Nguong = max(--he_so x nen, san) (san: lac 0.3 do/s,
    rung 0.03 m/s2).
  Thoi gian lang rung (moi lan dung >= 1 s): tu luc dung toi khi CA lac va rung duoi nguong lien tuc 0.3 s.
  Camera (/dock_vision/ket_qua, JSON): moi lan dung >= 1.5 s, voi moi HOP thay >= 5 khung (marker tram bo qua:
    chi hop quyet dinh cho gap):
    lech chuan x, y (mm, he xe) va goc (do). Tach 2 doan: 0..--cho s sau khi dung (dang lang) va sau --cho s
    (--cho mac dinh 1.0 = dock_cam --cho_tay). Ti le khung thay hop khi dung yen.

Cach dung:
  python3 ~/ros2_ws/src/amm_base_description/scripts/phan_tich_bag.py ~/bag_dock          # moi bag trong thu muc
  python3 ~/ros2_ws/src/amm_base_description/scripts/phan_tich_bag.py ~/bag_dock/P1_v1 --hinh ~/rung_P1_v1.png
Ghi: <thu muc>/tong_hop_bag.csv (moi bag 1 dong). --chuoi: ghi them chuoi thoi gian CSV de ve o may khac.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

import numpy as np

TOPIC_IMU, TOPIC_ODOM, TOPIC_CAM = '/imu/corrected', '/odometry/filtered', '/dock_vision/ket_qua'


# ---------------------------------------------------------------- doc bag
def doc_bag(path):
    """-> {'imu': (t, g[N,3] rad/s, a[N,3]), 'odom': (t, vx, vy, wz), 'cam': [(t, dict)]}. t: giay tu dau bag."""
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    sid = ''
    meta = os.path.join(path, 'metadata.yaml')
    if os.path.exists(meta):
        with open(meta, encoding='utf-8') as f:
            sid = (yaml.safe_load(f) or {}).get('rosbag2_bagfile_information', {}).get('storage_identifier', '')
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=sid),
           rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    kieu = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()
            if t.name in (TOPIC_IMU, TOPIC_ODOM, TOPIC_CAM)}
    imu, odom, cam, t0 = [], [], [], None
    while r.has_next():
        topic, data, tns = r.read_next()
        if topic not in kieu:
            continue
        t0 = tns if t0 is None else t0
        t = (tns - t0) * 1e-9
        m = deserialize_message(data, kieu[topic])
        if topic == TOPIC_IMU:
            g, a = m.angular_velocity, m.linear_acceleration
            imu.append((t, g.x, g.y, g.z, a.x, a.y, a.z))
        elif topic == TOPIC_ODOM:
            v = m.twist.twist
            odom.append((t, v.linear.x, v.linear.y, v.angular.z))
        else:
            try:
                cam.append((t, json.loads(m.data)))
            except ValueError:
                pass
    out = {'cam': cam}
    if imu:
        x = np.array(imu)
        out['imu'] = (x[:, 0], x[:, 1:4], x[:, 4:7])
    if odom:
        x = np.array(odom)
        out['odom'] = (x[:, 0], x[:, 1], x[:, 2], x[:, 3])
    return out


# ---------------------------------------------------------------- phan tich
def rms_truot(t, x, w):
    """RMS truot cua so w (giay), cua so ket thuc tai moi mau."""
    c = np.concatenate([[0.0], np.cumsum(x * x)])
    j = np.searchsorted(t, t - w, side='left')
    n = np.arange(1, len(t) + 1) - j
    return np.sqrt((c[1:] - c[j]) / np.maximum(n, 1))


def tb_truot(t, x, w):
    """Trung binh truot (cua so w giay, ket thuc tai moi mau), x [N, k]."""
    c = np.vstack([np.zeros((1, x.shape[1])), np.cumsum(x, axis=0)])
    j = np.searchsorted(t, t - w, side='left')
    n = (np.arange(1, len(t) + 1) - j)[:, None]
    return (c[1:] - c[j]) / np.maximum(n, 1)


def doan_dung(t_odom, chay, t_het):
    """-> [(t_dung, t_chay_lai)] cac doan xe dung (sau khi da chay). Doan cuoi ket thuc o t_het."""
    out, i = [], 0
    n = len(chay)
    while i < n:
        if chay[i]:
            i += 1
            continue
        j = i
        while j < n and not chay[j]:
            j += 1
        if i > 0:                                         # chi tinh dung SAU khi chay
            out.append((t_odom[i], t_odom[j] if j < n else t_het))
        i = j
    return out


def phan_tich(d, a):
    kq = {}
    if 'odom' not in d or 'imu' not in d:
        kq['loi'] = 'thieu ' + ', '.join(k for k in ('odom', 'imu') if k not in d)
        return kq, None
    to, vx, vy, wz = d['odom']
    chay_o = (np.hypot(vx, vy) > a.v_chay) | (np.abs(wz) > a.w_chay)
    ti, g, acc = d['imu']
    lac = rms_truot(ti, np.degrees(np.hypot(g[:, 0], g[:, 1])), a.cua_so)
    rung = rms_truot(ti, np.linalg.norm(acc - tb_truot(ti, acc, 0.5), axis=1), a.cua_so)
    # trang thai chay tai moi mau IMU (mau odom gan nhat truoc do)
    k = np.clip(np.searchsorted(to, ti, side='right') - 1, 0, len(to) - 1)
    chay = chay_o[k]
    t_het = max(ti[-1], to[-1])
    dungs = doan_dung(to, chay_o, t_het)
    # nen tinh: mau dung yen da hon 2 s
    yen = np.zeros(len(ti), bool)
    for t1, t2 in dungs:
        yen |= (ti >= t1 + 2.0) & (ti < t2)
    if yen.sum() < 20:
        yen = ~chay
    nen_lac, nen_rung = float(np.median(lac[yen])), float(np.median(rung[yen]))
    ng_lac, ng_rung = max(a.he_so * nen_lac, 0.3), max(a.he_so * nen_rung, 0.03)
    kq.update(t_bag_s=round(float(t_het), 1), so_lan_dung=len(dungs),
              lac_chay_rms=round(float(np.sqrt(np.mean(lac[chay] ** 2))), 2) if chay.any() else '',
              lac_dung_rms=round(nen_lac, 3), rung_chay_rms=round(float(np.sqrt(np.mean(rung[chay] ** 2))), 3)
              if chay.any() else '', rung_dung_rms=round(nen_rung, 4),
              nguong_lac=round(ng_lac, 2), nguong_rung=round(ng_rung, 3))
    # thoi gian lang rung
    duoi = (lac < ng_lac) & (rung < ng_rung)
    lang = []
    for t1, t2 in dungs:
        if t2 - t1 < 1.0:
            continue
        idx = np.where((ti >= t1) & (ti < t2))[0]
        tl = None
        for ii, i0 in enumerate(idx):
            if not duoi[i0]:
                continue
            jj = idx[ii:]
            het = jj[ti[jj] <= ti[i0] + 0.3]
            if duoi[het].all() and ti[het[-1]] - ti[i0] >= 0.25:
                tl = ti[i0] - t1
                break
        lang.append((t1, t2, tl))
    tls = [x[2] for x in lang if x[2] is not None]
    kq.update(lang_tb_s=round(float(np.mean(tls)), 2) if tls else '',
              lang_max_s=round(float(np.max(tls)), 2) if tls else '',
              lang_khong_dat=sum(1 for x in lang if x[2] is None))
    # camera
    sd = {'dau': {'x': [], 'y': [], 'g': []}, 'sau': {'x': [], 'y': [], 'g': []}}
    thay = [0, 0]
    for t1, t2, _ in lang:
        if t2 - t1 < 1.5:
            continue
        for doan, (u1, u2) in (('dau', (t1, t1 + a.cho)), ('sau', (t1 + a.cho, t2))):
            nhom = {}
            for t, f in d['cam']:
                if not u1 <= t < u2:
                    continue
                if doan == 'sau':
                    thay[0] += 1
                    thay[1] += 1 if f.get('hop') else 0
                for b in f.get('hop', []):
                    nhom.setdefault(('hop', b.get('id')), []).append((b['x'], b['y'], b.get('xoay_deg', 0.0)))
            for v in nhom.values():
                if len(v) < 5:
                    continue
                v = np.array(v)
                sd[doan]['x'].append(np.std(v[:, 0], ddof=1) * 1000)
                sd[doan]['y'].append(np.std(v[:, 1], ddof=1) * 1000)
                gg = np.radians(v[:, 2])
                gm = math.atan2(np.mean(np.sin(gg)), np.mean(np.cos(gg)))
                sd[doan]['g'].append(math.degrees(np.std(np.angle(np.exp(1j * (gg - gm))), ddof=1)))
    for doan in ('dau', 'sau'):
        for k2, ten in (('x', 'mm'), ('y', 'mm'), ('g', 'do')):
            v = sd[doan][k2]
            kq[f'cam_{doan}_{k2}_sd_{ten}'] = round(float(np.median(v)), 2) if v else ''
    kq['cam_ti_le_thay_hop'] = round(thay[1] / thay[0], 3) if thay[0] else ''
    chuoi = {'ti': ti, 'lac': lac, 'rung': rung, 'chay': chay, 'to': to, 'v': np.hypot(vx, vy), 'wz': wz,
             'lang': lang, 'ng_lac': ng_lac, 'ng_rung': ng_rung}
    return kq, chuoi


# ---------------------------------------------------------------- xuat
def ve(chuoi, ten, out):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('Khong co matplotlib (sudo apt install python3-matplotlib), dung --chuoi de ve o may khac')
        return
    fig, ax = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    ax[0].plot(chuoi['to'], chuoi['v'] * 100, color='#1f5fa8', lw=1.2, label='v (cm/s)')
    ax[0].plot(chuoi['to'], np.degrees(chuoi['wz']), color='#c46a00', lw=1.2, label='wz (do/s)')
    ax[0].set_ylabel('van toc xe')
    ax[1].plot(chuoi['ti'], chuoi['lac'], color='#1f5fa8', lw=1.0)
    ax[1].axhline(chuoi['ng_lac'], color='#888', ls='--', lw=1, label=f'nguong {chuoi["ng_lac"]:.2f}')
    ax[1].set_ylabel('lac RMS (do/s)')
    ax[2].plot(chuoi['ti'], chuoi['rung'], color='#1f5fa8', lw=1.0)
    ax[2].axhline(chuoi['ng_rung'], color='#888', ls='--', lw=1, label=f'nguong {chuoi["ng_rung"]:.3f}')
    ax[2].set_ylabel('rung RMS (m/s2)')
    ax[2].set_xlabel('thoi gian (s)')
    for t1, t2, tl in chuoi['lang']:
        for x in ax:
            x.axvspan(t1, t2, color='#999', alpha=0.12, lw=0)
            if tl is not None:
                x.axvline(t1 + tl, color='#2a8a3a', lw=1)
    for x in ax:
        x.grid(alpha=0.3)
        x.legend(loc='upper right', fontsize=8, frameon=False)
    ax[0].set_title(f'{ten}: vung xam = xe dung, vach xanh = het rung')
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f'Da ve {out}')


def ghi_chuoi(chuoi, out):
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'lac_rms_dos', 'rung_rms_ms2', 'xe_chay'])
        for row in zip(chuoi['ti'], chuoi['lac'], chuoi['rung'], chuoi['chay']):
            w.writerow([f'{row[0]:.3f}', f'{row[1]:.3f}', f'{row[2]:.4f}', int(row[3])])
    print(f'Da ghi chuoi {out}')


def tk(v):
    v = [float(x) for x in v if x != '' and x is not None]
    if not v:
        return '-'
    tb = sum(v) / len(v)
    lc = math.sqrt(sum((x - tb) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else 0.0
    return f'{tb:7.2f} ±{lc:5.2f} (max {max(v):6.2f}, n {len(v)})'


def main():
    ap = argparse.ArgumentParser(description='Phan tich bag dock: rung IMU, lang rung, dao dong camera')
    ap.add_argument('duong_dan', nargs='+', help='thu muc bag, hoac thu muc chua nhieu bag')
    ap.add_argument('--v_chay', type=float, default=0.01, help='|v| > (m/s) la xe chay')
    ap.add_argument('--w_chay', type=float, default=0.03, help='|wz| > (rad/s) la xe chay')
    ap.add_argument('--cua_so', type=float, default=0.2, help='cua so RMS truot (s)')
    ap.add_argument('--he_so', type=float, default=2.0, help='nguong lang rung = he_so x nen tinh')
    ap.add_argument('--cho', type=float, default=1.0, help='tach camera 0..cho / sau cho giay sau khi dung')
    ap.add_argument('--hinh', default='', help='ve PNG (chi khi phan tich 1 bag)')
    ap.add_argument('--chuoi', action='store_true', help='ghi chuoi thoi gian <bag>_chuoi.csv')
    ap.add_argument('--csv', default='', help='file tong hop (mac dinh <thu muc>/tong_hop_bag.csv)')
    a = ap.parse_args()
    bags = []
    for p in a.duong_dan:
        p = os.path.expanduser(p).rstrip('/')
        if os.path.exists(os.path.join(p, 'metadata.yaml')):
            bags.append(p)
        else:
            bags += sorted(os.path.dirname(m) for m in glob.glob(os.path.join(p, '*', 'metadata.yaml')))
    if not bags:
        sys.exit('Khong thay bag nao (can thu muc co metadata.yaml)')
    rows = []
    for b in bags:
        ten = os.path.basename(b)
        try:
            kq, chuoi = phan_tich(doc_bag(b), a)
        except Exception as e:  # noqa: BLE001
            print(f'{ten}: LOI {e}')
            continue
        kq = {'bag': ten, 'nhom': ten.split('_')[0], **kq}
        rows.append(kq)
        if 'loi' in kq:
            print(f'{ten}: {kq["loi"]}')
            continue
        print(f'{ten}: dung {kq["so_lan_dung"]} lan, lac chay/dung {kq["lac_chay_rms"]}/{kq["lac_dung_rms"]} do/s, '
              f'rung chay/dung {kq["rung_chay_rms"]}/{kq["rung_dung_rms"]} m/s2, lang rung tb {kq["lang_tb_s"]} '
              f'max {kq["lang_max_s"]} s, camera sd sau {a.cho:.1f} s: x {kq["cam_sau_x_sd_mm"]} '
              f'y {kq["cam_sau_y_sd_mm"]} mm, goc {kq["cam_sau_g_sd_do"]} do')
        if chuoi is not None and a.chuoi:
            ghi_chuoi(chuoi, os.path.join(os.path.dirname(b), f'{ten}_chuoi.csv'))
        if chuoi is not None and a.hinh and len(bags) == 1:
            ve(chuoi, ten, os.path.expanduser(a.hinh))
    ok = [r for r in rows if 'loi' not in r]
    if not ok:
        return
    out = os.path.expanduser(a.csv) if a.csv else os.path.join(os.path.dirname(bags[0]), 'tong_hop_bag.csv')
    cot = list(dict.fromkeys(k for r in rows for k in r))
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cot)
        w.writeheader()
        w.writerows(rows)
    print(f'\nDa ghi {out}')
    nhoms = list(dict.fromkeys(r['nhom'] for r in ok))
    print('\nTHONG KE (trung binh ± lech chuan, max):')
    for n in nhoms + (['TAT CA'] if len(nhoms) > 1 else []):
        rr = ok if n == 'TAT CA' else [r for r in ok if r['nhom'] == n]
        print(f'\n  [{n}] {len(rr)} bag')
        for k, ten in (('lac_chay_rms', 'lac khi chay (do/s)'), ('lac_dung_rms', 'lac khi dung (do/s)'),
                       ('rung_chay_rms', 'rung khi chay (m/s2)'), ('rung_dung_rms', 'rung khi dung (m/s2)'),
                       ('lang_tb_s', 'lang rung tb (s)'), ('lang_max_s', 'lang rung max (s)'),
                       ('cam_dau_x_sd_mm', f'camera x sd 0..{a.cho:.1f} s (mm)'),
                       ('cam_sau_x_sd_mm', f'camera x sd sau {a.cho:.1f} s (mm)'),
                       ('cam_sau_y_sd_mm', f'camera y sd sau {a.cho:.1f} s (mm)'),
                       ('cam_sau_g_sd_do', f'camera goc sd sau {a.cho:.1f} s (do)'),
                       ('cam_ti_le_thay_hop', 'ti le khung thay hop')):
            print(f'    {ten:<30}{tk([r.get(k) for r in rr])}')


if __name__ == '__main__':
    main()
