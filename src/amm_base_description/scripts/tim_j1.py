#!/usr/bin/env python3
"""TIM TRUC J1 VA HUONG TRUC x CUA TAY MAY tu cac diem cham but tren gia (25/12/2026).

Dung cho buoc 2 cua calib camera -> tay bang ChArUco (huong-dan-calib-charuco.md, muc 4).

CHUAN BI TREN GIAY (dan phang, nam ngang tren gia, kep but vao tay):
  1. CHI QUAY J1, ve mot cung cang dai cang tot, cham >= 5 diem tren cung. Moi lan quay toi diem tu CUNG MOT PHIA
     (J1 ro 0.6-0.8 do).
  2. J1 = 0 va J5 = 0: cham 2 diem o 2 tam voi khac nhau, cach nhau >= 150 mm. Ghi diem GAN truoc, XA sau.
     Duong noi 2 diem SONG SONG truc x tay (khong di qua tam J1: o J1 = 0 dau kep lech phai truc x khoang 7.4 mm).
  3. Ke he truc tren giay: X_giay huong ra TRUOC xe, Y_giay sang TRAI xe (nhin tu tren xuong). Do toa do cac diem
     bang thuoc (mm). Do them cac diem moc cua gia (vd 2 dau mep truoc khung nhom, tam chot) trong CUNG he truc.

CACH DUNG:
  python3 tim_j1.py --cung 12,80 30,60 55,45 82,38 110,40 --truc 140,95 300,93 \\
                    --diem mat_trai:120,170 mat_phai:120,-50
  (--y_phai neu Y_giay cua ban huong sang PHAI xe)

KET QUA: tam J1 tren giay, sai so khop duong tron, goc truc x, va toa do cac diem moc trong HE TAY (x ra truoc tu J1,
y sang trai). Neu co 2 diem tren cung mot mep gia: in goc xoay cua mep so voi truc y tay.
"""

import argparse
import math
import sys

import numpy as np


def doc_diem(chuoi):
    try:
        x, y = chuoi.split(',')
        return float(x), float(y)
    except ValueError:
        sys.exit(f'Diem "{chuoi}" sai dinh dang, can x,y (mm), vd 12.5,80')


def khop_duong_tron(p):
    """Khop duong tron: dai so (Kasa) roi Gauss-Newton theo khoang cach hinh hoc. Tra ve tam, ban kinh, sai so tung diem."""
    x, y = p[:, 0], p[:, 1]
    A = np.c_[2 * x, 2 * y, np.ones(len(p))]
    c = np.linalg.lstsq(A, x ** 2 + y ** 2, rcond=None)[0]
    cx, cy = c[0], c[1]
    r = math.sqrt(c[2] + cx ** 2 + cy ** 2)
    for _ in range(50):
        d = np.hypot(x - cx, y - cy)
        J = np.c_[(cx - x) / d, (cy - y) / d, -np.ones(len(p))]
        e = d - r
        buoc = np.linalg.lstsq(J, -e, rcond=None)[0]
        cx, cy, r = cx + buoc[0], cy + buoc[1], r + buoc[2]
        if np.abs(buoc).max() < 1e-9:
            break
    e = np.hypot(x - cx, y - cy) - r
    return np.array([cx, cy]), r, e


def main():
    ap = argparse.ArgumentParser(description='Tim truc J1 va huong truc x tay may tu diem cham but')
    ap.add_argument('--cung', nargs='+', required=True, help='>= 5 diem tren cung J1, moi diem x,y (mm)')
    ap.add_argument('--truc', nargs=2, required=True, help='2 diem o J1 = 0, J5 = 0: GAN truoc, XA sau')
    ap.add_argument('--diem', nargs='*', default=[], help='diem moc cua gia: ten:x,y')
    ap.add_argument('--y_phai', action='store_true', help='Y_giay huong sang PHAI xe (doi dau y)')
    a = ap.parse_args()

    dau_y = -1.0 if a.y_phai else 1.0
    cung = np.array([doc_diem(s) for s in a.cung])
    cung[:, 1] *= dau_y
    if len(cung) < 5:
        print(f'CANH BAO: chi {len(cung)} diem tren cung (nen >= 5)')
    if len(cung) < 3:
        sys.exit('Can it nhat 3 diem de khop duong tron')
    tam, r, e = khop_duong_tron(cung)
    goc = np.degrees(np.arctan2(cung[:, 1] - tam[1], cung[:, 0] - tam[0]))
    print('================ TRUC J1 ================')
    print(f'Tam J1 tren giay: ({tam[0]:.2f}, {tam[1] * dau_y:.2f}) mm   ban kinh cung {r:.1f} mm')
    print(f'Sai so khop: RMS {np.sqrt((e ** 2).mean()):.2f} mm, lon nhat {np.abs(e).max():.2f} mm '
          f'(tot: < 0.3 mm). Cung dai {goc.max() - goc.min():.0f} do')
    for i, (p, ei) in enumerate(zip(cung, e)):
        print(f'  diem cung {i + 1}: ({p[0]:.1f}, {p[1] * dau_y:.1f}) lech {ei:+.2f} mm')
    if goc.max() - goc.min() < 40:
        print('  CANH BAO: cung ngan (< 40 do), tam kem chinh xac. Ve cung dai hon')

    p1, p2 = (np.array(doc_diem(s)) for s in a.truc)
    p1[1] *= dau_y
    p2[1] *= dau_y
    v = p2 - p1
    if np.linalg.norm(v) < 150:
        print(f'CANH BAO: 2 diem truc chi cach {np.linalg.norm(v):.0f} mm (nen >= 150)')
    ex = v / np.linalg.norm(v)                       # huong truc x tay tren giay
    ey = np.array([-ex[1], ex[0]])                   # y tay = x xoay 90 do nguoc chieu kim dong ho (sang trai)
    goc_x = math.degrees(math.atan2(ex[1], ex[0]))
    # Khoang cach tu tam J1 toi duong noi 2 diem: do lech ngang cua dau but o J1 = 0 (URDF: khoang 7.4 mm ben phai)
    lech = float(np.dot(p1 - tam, ey))
    print('\n================ TRUC x TAY MAY ================')
    print(f'Huong truc x tren giay: {goc_x:+.2f} do so voi X_giay (doi chieu: truc x tay lech X_giay goc nay)')
    print(f'Duong noi 2 diem nam {"ben TRAI" if lech > 0 else "ben PHAI"} truc x {abs(lech):.1f} mm '
          f'(URDF: dau kep lech phai khoang 7.4 mm o J1 = 0)')
    if abs(goc_x) > 20:
        print('  CANH BAO: lech qua 20 do. Kiem tra lai: diem GAN ghi truoc, X_giay huong ra truoc xe')

    def sang_tay(p):
        d = p - tam
        return np.array([np.dot(d, ex), np.dot(d, ey)])

    if a.diem:
        print('\n================ DIEM MOC CUA GIA (he tay, mm) ================')
        moc = {}
        for s in a.diem:
            if ':' not in s:
                sys.exit(f'Diem moc "{s}" can dang ten:x,y')
            ten, xy = s.split(':', 1)
            p = np.array(doc_diem(xy))
            p[1] *= dau_y
            moc[ten] = sang_tay(p)
            print(f'  {ten:12s} x = {moc[ten][0]:8.2f}   y = {moc[ten][1]:+8.2f}')
        ten = list(moc)
        if len(ten) >= 2:
            a1, a2 = moc[ten[0]], moc[ten[1]]
            d = a2 - a1
            xoay = math.degrees(math.atan2(d[0], -d[1])) if abs(d[1]) > abs(d[0]) else None
            if xoay is not None:
                # Mep song song truc y tay thi x hai dau bang nhau. xoay > 0: dau ben phai (y am) nhoi ra truoc hon
                print(f'  Mep {ten[0]} - {ten[1]}: goc xoay so voi truc y tay {xoay:+.3f} do '
                      f'(muc tieu |goc| <= 0.15 do), x trung binh {(a1[0] + a2[0]) / 2:.2f} mm')


if __name__ == '__main__':
    main()
