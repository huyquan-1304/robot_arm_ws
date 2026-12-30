#!/usr/bin/env python3
"""VE QUY DAO NAV2 (29/12/2026): doc ~/ket_qua_do/quy_dao/<nhan>_L<luot>[_<gio>]_<AB|BA>.csv (do_chang.py ghi), ve 2 hinh:

  1. <nhan>_xy.png: duong planner lap dau tien (net dut xam) va duong xe di that theo AMCL (A→B xanh, B→A cam),
     tren nen ban do (--map <ten>.yaml, tuy chon). Truc x, y (m) cung ty le.
  2. <nhan>_lech.png: lech ngang toi duong lap (mm, + = xe ben trai duong theo chieu di) theo quang da di (m).
     2 o: A→B va B→A, moi luot mot duong mong, duong dam = trung binh cac luot. Hinh 1 khong thay duoc lech vai cm
     tren quang vai met, hinh 2 moi la hinh danh gia bam quy dao.

  python3 ~/ros2_ws/src/amm_base_description/scripts/ve_quy_dao.py --nhan thang5m
  python3 ~/ros2_ws/src/amm_base_description/scripts/ve_quy_dao.py --nhan thang5m --map ~/maps/map_lab_c304.yaml
  python3 ~/ros2_ws/src/amm_base_description/scripts/ve_quy_dao.py --nhan thang5m --map ... --toan_ban_do

Can matplotlib (Pi: sudo apt install python3-matplotlib). Hoac chep thu muc quy_dao sang may ao roi ve o do.
Anh ghi vao thu muc quy_dao (--ra de doi).
"""
import argparse
import csv
import glob
import math
import os
import re
import sys

XANH, CAM, XAM, CHU, CHU2 = '#257de0', '#f47230', '#666666', '#191919', '#666666'   # bang mau mac dinh (dataviz)


def doc(f):
    plan, xe = [], []
    with open(f, encoding='utf-8') as fh:
        for r in csv.DictReader(fh):
            if r['loai'] == 'plan':
                plan.append((float(r['x_m']), float(r['y_m'])))
            else:
                xe.append((float(r['t_s']), float(r['x_m']), float(r['y_m']), float(r['lech_mm'])))
    return plan, xe


def nen_ban_do(ax, yaml_path):
    """Ve ban do (pgm) lam nen nhat. Loi thi bo qua."""
    try:
        import yaml
        import numpy as np
        from PIL import Image
        with open(os.path.expanduser(yaml_path), encoding='utf-8') as fh:
            m = yaml.safe_load(fh)
        img_p = m['image'] if os.path.isabs(m['image']) else os.path.join(
            os.path.dirname(os.path.expanduser(yaml_path)), m['image'])
        img = np.asarray(Image.open(img_p).convert('L'), dtype=float)
        res, (ox, oy) = float(m['resolution']), m['origin'][:2]
        h, w = img.shape
        # Lam nhat: tuong xam vua, o trong trang
        nhat = 255 - (255 - img) * 0.45
        ax.imshow(nhat, cmap='gray', vmin=0, vmax=255, origin='upper',
                  extent=(ox, ox + w * res, oy, oy + h * res), zorder=0, interpolation='nearest')
        return True
    except Exception as e:  # noqa: BLE001
        print(f'Khong ve duoc ban do nen ({e}), ve khong nen')
        return False


def main():
    ap = argparse.ArgumentParser(description='Ve quy dao do_chang.py')
    ap.add_argument('--nhan', required=True, help='nhan lan thu (vd thang5m)')
    ap.add_argument('--thu_muc', default='~/ket_qua_do/quy_dao')
    ap.add_argument('--map', default='', help='ban do <ten>.yaml lam nen (tuy chon)')
    ap.add_argument('--toan_ban_do', action='store_true', help='hien ca ban do (mac dinh: chi vung xe chay)')
    ap.add_argument('--ra', default='', help='thu muc ghi anh (mac dinh = --thu_muc)')
    a = ap.parse_args()
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit('Can matplotlib: sudo apt install python3-matplotlib')
    td = os.path.expanduser(a.thu_muc)
    # Ten <nhan>_L<luot>_<gio>_<AB|BA>.csv (29/12, ban dau khong co <gio>): xep theo gio roi luot
    files = sorted(glob.glob(os.path.join(td, f'{a.nhan}_L*_*.csv')),
                   key=lambda f: (os.path.getmtime(f), int(re.search(r'_L(\d+)_', f).group(1))))
    if not files:
        sys.exit(f'Khong co {td}/{a.nhan}_L*_*.csv (chay do_chang.py ban 29/12 voi --nhan {a.nhan})')
    ra = os.path.expanduser(a.ra) if a.ra else td
    os.makedirs(ra, exist_ok=True)
    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': CHU2,
                         'xtick.color': CHU2, 'ytick.color': CHU2, 'axes.titlecolor': CHU})
    data = [(f, *doc(f)) for f in files]

    # ---- Hinh 1: XY
    fig, ax = plt.subplots(figsize=(8, 6), dpi=140)
    co_nen = nen_ban_do(ax, a.map) if a.map else False
    da_plan = set()
    xs_all, ys_all = [], []
    for f, plan, xe in data:
        ab = f.endswith('_AB.csv')
        mau = XANH if ab else CAM
        if plan:
            ten_plan = 'duong lap dau tien'
            ax.plot([p[0] for p in plan], [p[1] for p in plan], ls=(0, (4, 3)), lw=1.2, color=XAM, zorder=2,
                    label=ten_plan if ten_plan not in da_plan else None)
            da_plan.add(ten_plan)
            xs_all += [p[0] for p in plan]
            ys_all += [p[1] for p in plan]
        if xe:
            nhan = 'xe di (A→B)' if ab else 'xe di (B→A)'
            ax.plot([p[1] for p in xe], [p[2] for p in xe], lw=2, color=mau, alpha=0.85, zorder=3,
                    solid_capstyle='round', label=nhan if nhan not in da_plan else None)
            da_plan.add(nhan)
            ax.plot(xe[-1][1], xe[-1][2], 'o', ms=8, color=mau, mec='white', mew=2, zorder=4)
            xs_all += [p[1] for p in xe]
            ys_all += [p[2] for p in xe]
    ax.set_aspect('equal')
    if xs_all and not (co_nen and a.toan_ban_do):
        bien = 0.6
        x0, x1, y0, y1 = min(xs_all) - bien, max(xs_all) + bien, min(ys_all) - bien, max(ys_all) + bien
        # Duong gan thang: noi khung cho ty le khung ~ ty le hinh (truc cung ty le, khong de trong qua nhieu)
        tl = 0.62
        if (y1 - y0) < tl * (x1 - x0):
            c, h = (y0 + y1) / 2, tl * (x1 - x0) / 2
            y0, y1 = c - h, c + h
        elif (x1 - x0) < (y1 - y0) / tl:
            c, h = (x0 + x1) / 2, (y1 - y0) / tl / 2
            x0, x1 = c - h, c + h
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
    ax.set_xlabel('x ban do (m)')
    ax.set_ylabel('y ban do (m)')
    ax.set_title(f'{a.nhan}: duong lap va duong xe di (AMCL), cham tron = diem dung\n'
                 'lech vai cm khong thay duoc o ty le nay: xem hinh _lech.png', loc='left', fontsize=10)
    ax.grid(color='#e6e6e6', lw=0.6, zorder=1)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    lg = ax.legend(frameon=True, loc='upper left', fontsize=9)
    lg.get_frame().set(edgecolor='none', facecolor='white', alpha=0.85)
    fig.tight_layout()
    f1 = os.path.join(ra, f'{a.nhan}_xy.png')
    fig.savefig(f1)
    plt.close(fig)

    # ---- Hinh 2: lech ngang co dau theo quang da di, 2 o (A→B, B→A), truc y chung
    def chuoi(xe):
        s, q = [0.0], 0.0
        for p0, p1 in zip(xe, xe[1:]):
            q += math.hypot(p1[1] - p0[1], p1[2] - p0[2])
            s.append(q)
        return s, [p[3] for p in xe]

    nhom = {'A→B': [], 'B→A': []}
    for f, plan, xe in data:
        if len(xe) >= 2:
            nhom['A→B' if f.endswith('_AB.csv') else 'B→A'].append(chuoi(xe))
    o = [k for k in nhom if nhom[k]]
    fig, axs = plt.subplots(len(o), 1, figsize=(8, 2.6 * len(o) + 0.6), dpi=140, sharex=True, sharey=True,
                            squeeze=False)
    lim = max((abs(v) for k in o for _, ys in nhom[k] for v in ys), default=10.0)
    for ax, k in zip(axs[:, 0], o):
        mau = XANH if k == 'A→B' else CAM
        for s_, ys in nhom[k]:
            ax.plot(s_, ys, lw=1.0, color=mau, alpha=0.45)
        # trung binh cac luot tren luoi quang chung
        smax = min(s_[-1] for s_, _ in nhom[k])
        if len(nhom[k]) > 1 and smax > 0.2:
            luoi = [smax * i / 100 for i in range(101)]
            tb = []
            for x in luoi:
                v = []
                for s_, ys in nhom[k]:
                    for i in range(1, len(s_)):
                        if s_[i] >= x:
                            u = 0.0 if s_[i] == s_[i - 1] else (x - s_[i - 1]) / (s_[i] - s_[i - 1])
                            v.append(ys[i - 1] + u * (ys[i] - ys[i - 1]))
                            break
                tb.append(sum(v) / len(v) if v else float('nan'))
            ax.plot(luoi, tb, lw=2, color=mau, label='trung binh cac luot')
        ax.axhline(0, color='#999999', lw=0.8)
        tat_ca = [abs(v) for _, ys in nhom[k] for v in ys]
        rms = math.sqrt(sum(v * v for v in tat_ca) / len(tat_ca)) if tat_ca else 0.0
        ax.set_title(f'{k}: {len(nhom[k])} luot, lech max {max(tat_ca):.0f} mm, RMS {rms:.0f} mm',
                     loc='left', fontsize=10)
        ax.set_ylabel('lech (mm)\n+ trai, - phai')
        ax.set_ylim(-lim * 1.15, lim * 1.15)
        ax.grid(color='#e6e6e6', lw=0.6)
        for sp in ('top', 'right'):
            ax.spines[sp].set_visible(False)
        if len(nhom[k]) > 1:
            ax.legend(frameon=False, fontsize=8, loc='upper right')
    axs[-1, 0].set_xlabel('quang da di (m)')
    fig.suptitle(f'{a.nhan}: do bam quy dao (AMCL so voi duong lap dau tien)', x=0.01, ha='left', fontsize=11,
                 color=CHU)
    fig.tight_layout()
    f2 = os.path.join(ra, f'{a.nhan}_lech.png')
    fig.savefig(f2)
    plt.close(fig)
    print(f'Da ve {len(files)} chang:\n  {f1}\n  {f2}')


if __name__ == '__main__':
    main()
