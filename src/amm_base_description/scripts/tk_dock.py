#!/usr/bin/env python3
"""THONG KE DOCK (28/12/2026): doc log dock_cam.py (ghi bang tee -a), xuat CSV moi lan chay va bang thong ke.

Moi lan chay: tu dong '[C1] Toi diem quan sat tram X' toi dong 'KET QUA: ... | tong ... s'. Lay tu log:
  C1: so lan do ('Do k:'), thoi gian (Xong / Gan dat ... sau t s), truot odom moi lan chay
      ('be (odom) doi so voi lan do truoc': be dung yen ma odom thay be dich = sai so odom doan vua chay)
  C2: khe, ngang, goc can xoay o diem quan sat. 'Vi tri cuoi du kien'.
  C5: so lan chay toi hop (1 = khong phai sua). C6: dong 'Tam hop tu J1' CUOI (x, y, lech, z).
  KET QUA, tong thoi gian. --tay: '[TAY] ...' / 'KET QUA TAY' in SAU 'KET QUA:' cua lan do.

Nhom theo vi tri xuat phat: truoc moi lan (hoac moi nhom) ghi '# <ten>' vao log, vd:
  echo "# P1" >> ~/danh_gia_dock.log
Khong co dong '#': tat ca chung nhom 'chung'.

SO THUOC (do tay sau moi lan, dien vao CSV roi chay lai, so da dien duoc giu lai):
  khe_trai_mm / khe_phai_mm: goc truoc trai / phai THAN XE toi mat be (cach nhau --rong_mm, mac dinh 260)
  thuoc_y_mm: tam hop lech duong giua xe (+ = hop lech sang TRAI xe, cung chieu y cua log)
  thuoc_x_mm: (khong bat buoc) truc J1 toi tam hop
Tu so thuoc tinh: goc xe, khe trung binh tai mep lidar (noi suy 2 goc than xe ra mep lidar khong can:
mep lidar nam giua, khe giua = trung binh), sai so khe so voi khe ly tuong, lech ngang so voi dich y.
  Khe ly tuong = x_dich + bu_tay - (LIDAR_X - J1_X) - d, voi d = mat be toi tam hop (--d_mm, do 1 lan),
  x_dich = dich C6 (mac dinh 346 mm, --x_dich), bu_tay 6 mm (mo hinh 28/12: tay toi xa hon so camera ~6 mm).
  CHU Y: khe do o GOC THAN XE (x 175 mm), mep lidar o x 214.7 mm: khe than xe = khe lidar + 39.7 mm.

Cach dung:
  python3 ~/ros2_ws/src/amm_base_description/scripts/tk_dock.py                       # ~/danh_gia_dock.log
  python3 ~/ros2_ws/src/amm_base_description/scripts/tk_dock.py --d_mm 25             # them sai so khe
"""
import argparse
import csv
import math
import os
import re
import sys

LIDAR_X = 0.2147        # mep truoc tam lidar tu base_footprint (dock_cam.py)
BODY_X = 0.175          # mat truoc than xe (amm_base.urdf.xacro body_x_max)
J1_X = 0.055            # truc J1 tu base_footprint (camera_arm_calib.yaml j1_x)
NUM = r'([+-]?\d+(?:\.\d+)?)'
RE = {
    'nhom': re.compile(r'^#\s*(.+?)\s*$'),
    'c1': re.compile(r'^\[C1\] Toi diem quan sat tram (\S+)'),
    'c1do': re.compile(r'^Do (\d+): con'),
    # Ket thuc C1: Xong / Gan dat / LOI chay odom / LOI sau 6 lan. KHONG tinh 'LOI: khong thay marker (lan k)'
    'c1t': re.compile(rf'^(?:Xong sau|Gan dat .*TIEP TUC sau|LOI chay theo odom: .* sau) {NUM} s'),
    'c1loi': re.compile(rf'^LOI: sau 6 lan .*\({NUM} s\)'),
    'truot': re.compile(rf'^be \(odom\) doi so voi lan do truoc: doc {NUM} mm, ngang {NUM} mm, goc {NUM} do'),
    'c2': re.compile(rf'^\[C2\] Quan sat .*?khe {NUM} mm, ngang {NUM} mm, xe can xoay {NUM} do'),
    'cuoi': re.compile(rf'Vi tri cuoi du kien: mep lidar cach mat be {NUM} mm'),
    'c5': re.compile(r'^\[C5\] Toi hop'),
    'c6': re.compile(rf'^\[C6\] Tam hop tu J1: x {NUM} y {NUM} mm \(lech {NUM}, {NUM} mm\)(?:, z {NUM} mm)?'),
    'tay': re.compile(rf'^\[TAY\] [^:]+: (\S+) sau {NUM} s'),
    'kq': re.compile(rf'^KET QUA: (.+?) \| tong {NUM} s'),
    'kqtay': re.compile(r'^KET QUA TAY: (\S+)'),
}
COT_LOG = ['lan', 'dieu_kien', 'tram', 'ket_qua', 'tong_s', 'so_lan_c1', 't_c1_s', 'truot_tb_mm', 'truot_max_mm',
           'truot_goc_max_do', 'khe_c2_mm', 'ngang_c2_mm', 'xoay_c2_do', 'khe_cuoi_dk_mm', 'so_lan_c5',
           'x_c6_mm', 'y_c6_mm', 'lech_x_mm', 'lech_y_mm', 'z_c6_mm', 'tay', 'tay_s']
COT_THUOC = ['khe_trai_mm', 'khe_phai_mm', 'thuoc_y_mm', 'thuoc_x_mm']
COT_TINH = ['goc_xe_do', 'khe_lidar_mm', 'sai_khe_mm', 'sai_ngang_mm']


def doc_log(path):
    runs, cur, nhom, last, pha_c1 = [], None, 'chung', None, False
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            s = line.strip()
            m = RE['nhom'].match(s)
            if m and cur is None:
                nhom = m.group(1)
                continue
            m = RE['c1'].match(s)
            if m:
                if cur is not None:                     # lan truoc khong co KET QUA (bi Ctrl+C)
                    cur['ket_qua'] = cur.get('ket_qua') or 'DUNG GIUA CHUNG'
                    runs.append(cur)
                cur = {'dieu_kien': nhom, 'tram': m.group(1), 'so_lan_c5': 0, 'so_lan_c1': 0, '_truot': []}
                pha_c1 = True
                continue
            if cur is None:
                # Tay chay SAU dong 'KET QUA:' (dock_cam --tay): gan vao lan vua xong
                if last is not None:
                    m = RE['tay'].match(s)
                    if m:
                        last['tay'], last['tay_s'] = m.groups()
                    m = RE['kqtay'].match(s)
                    if m:
                        last['tay'] = m.group(1)
                continue
            if pha_c1:
                m = RE['c1do'].match(s)
                if m:
                    cur['so_lan_c1'] = max(cur['so_lan_c1'], int(m.group(1)))
                m = RE['truot'].match(s)
                if m:
                    cur['_truot'].append(tuple(float(v) for v in m.groups()))
                m = RE['c1t'].match(s) or RE['c1loi'].match(s)
                if m:
                    cur['t_c1_s'] = m.group(1)
                    pha_c1 = False
            m = RE['c2'].match(s)
            if m:
                pha_c1 = False
                cur['khe_c2_mm'], cur['ngang_c2_mm'], cur['xoay_c2_do'] = m.groups()
            m = RE['cuoi'].search(s)
            if m:
                cur['khe_cuoi_dk_mm'] = m.group(1)
            if RE['c5'].match(s):
                cur['so_lan_c5'] += 1
            m = RE['c6'].match(s)
            if m:                                       # giu dong [C6] cuoi cung
                cur['x_c6_mm'], cur['y_c6_mm'], cur['lech_x_mm'], cur['lech_y_mm'], cur['z_c6_mm'] = \
                    [g if g is not None else '' for g in m.groups()]
            m = RE['kq'].match(s)
            if m:
                cur['ket_qua'], cur['tong_s'] = m.group(1).strip(), m.group(2)
                runs.append(cur)
                last, cur = cur, None
    if cur is not None:
        cur['ket_qua'] = cur.get('ket_qua') or 'DUNG GIUA CHUNG'
        runs.append(cur)
    for i, r in enumerate(runs, 1):
        r['lan'] = i
        tr = r.pop('_truot')
        if tr:
            d = [math.hypot(a, b) for a, b, _ in tr]
            r['truot_tb_mm'] = f'{sum(d) / len(d):.1f}'
            r['truot_max_mm'] = f'{max(d):.1f}'
            r['truot_goc_max_do'] = f'{max(abs(g) for _, _, g in tr):.1f}'
    return runs


def so(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def tinh_thuoc(r, a):
    """Tu so thuoc: goc xe, khe tai mep lidar, sai so khe so voi khe ly tuong, lech ngang so voi dich."""
    tr, ph, ty = so(r.get('khe_trai_mm')), so(r.get('khe_phai_mm')), so(r.get('thuoc_y_mm'))
    if tr is not None and ph is not None:
        r['goc_xe_do'] = f'{math.degrees(math.atan2(tr - ph, a.rong_mm)):+.2f}'
        khe = (tr + ph) / 2.0 - (LIDAR_X - BODY_X) * 1000.0
        r['khe_lidar_mm'] = f'{khe:.1f}'
        if a.d_mm is not None:
            ly_tuong = a.x_dich + a.bu_tay - (LIDAR_X - J1_X) * 1000.0 - a.d_mm
            r['sai_khe_mm'] = f'{khe - ly_tuong:+.1f}'
    if ty is not None:
        r['sai_ngang_mm'] = f'{ty - a.y_dich:+.1f}'


def tk(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None
    tb = sum(v) / len(v)
    lc = math.sqrt(sum((x - tb) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else 0.0
    return f'{tb:+7.1f} ±{lc:5.1f}  (max|| {max(abs(x) for x in v):6.1f}, n {len(v)})'


def dong(ten, vals, don_vi=''):
    s = tk(vals)
    if s:
        print(f'    {ten:<24}{s} {don_vi}')


def in_bang(runs, a):
    print(f'{"lan":>3} {"nhom":<8} {"ket qua":<8} {"tong":>5} {"C1":>2} {"tC1":>5} {"truot":>5} {"C5":>2} '
          f'{"lech x":>6} {"lech y":>6} {"tay":<4} {"goc":>5} {"khe":>6} {"saikhe":>6} {"saingang":>8}')
    for r in runs:
        print(f'{r["lan"]:>3} {r["dieu_kien"][:8]:<8} {str(r.get("ket_qua", ""))[:8]:<8} {r.get("tong_s", ""):>5} '
              f'{r["so_lan_c1"]:>2} {r.get("t_c1_s", ""):>5} {r.get("truot_max_mm", ""):>5} {r["so_lan_c5"]:>2} '
              f'{r.get("lech_x_mm", ""):>6} {r.get("lech_y_mm", ""):>6} {r.get("tay", ""):<4} '
              f'{r.get("goc_xe_do", ""):>5} {r.get("khe_lidar_mm", ""):>6} {r.get("sai_khe_mm", ""):>6} '
              f'{r.get("sai_ngang_mm", ""):>8}')
    print('\nTHONG KE theo nhom (trung binh ± lech chuan, max |gia tri|, so lan co so lieu):')
    nhoms = list(dict.fromkeys(r['dieu_kien'] for r in runs))
    for n in nhoms + (['TAT CA'] if len(nhoms) > 1 else []):
        rr = runs if n == 'TAT CA' else [r for r in runs if r['dieu_kien'] == n]
        dat = [r for r in rr if str(r.get('ket_qua', '')).startswith('DAT')]
        co_tay = [r for r in rr if r.get('tay')]
        print(f'\n  [{n}] dock DAT {len(dat)}/{len(rr)}'
              + (f', tay gap + dat OK {sum(1 for r in co_tay if r["tay"] == "OK")}/{len(co_tay)}' if co_tay else ''))
        dong('so lan do C1', [float(r['so_lan_c1']) for r in rr if r['so_lan_c1']])
        dong('thoi gian C1', [so(r.get('t_c1_s')) for r in rr], 's')
        dong('truot odom max / lan', [so(r.get('truot_max_mm')) for r in rr], 'mm')
        if not dat:
            continue
        dong('so lan chay C5', [float(r['so_lan_c5']) for r in dat])
        dong('tong thoi gian dock', [so(r.get('tong_s')) for r in dat], 's')
        dong('lech x C6 (camera)', [so(r.get('lech_x_mm')) for r in dat], 'mm')
        dong('lech y C6 (camera)', [so(r.get('lech_y_mm')) for r in dat], 'mm')
        dong('goc xe (thuoc)', [so(r.get('goc_xe_do')) for r in dat], 'do')
        dong('khe mep lidar (thuoc)', [so(r.get('khe_lidar_mm')) for r in dat], 'mm')
        dong('sai khe (thuoc)', [so(r.get('sai_khe_mm')) for r in dat], 'mm')
        dong('sai ngang (thuoc)', [so(r.get('sai_ngang_mm')) for r in dat], 'mm')
    if a.d_mm is None:
        print('\n(Them --d_mm <mat be toi tam hop> de tinh sai khe so voi khe ly tuong.)')
    else:
        lt = a.x_dich + a.bu_tay - (LIDAR_X - J1_X) * 1000.0 - a.d_mm
        print(f'\nKhe ly tuong mep lidar = {a.x_dich:.0f} + {a.bu_tay:.0f} - {(LIDAR_X - J1_X) * 1000:.1f} - '
              f'{a.d_mm:.0f} = {lt:.1f} mm (than xe: {lt + (LIDAR_X - BODY_X) * 1000:.1f} mm).')


def main():
    ap = argparse.ArgumentParser(description='Thong ke log dock_cam.py')
    ap.add_argument('--log', default='~/danh_gia_dock.log')
    ap.add_argument('--csv', default='~/danh_gia_dock.csv')
    ap.add_argument('--ghi_de', action='store_true', help='ghi de CSV da co (MAT so thuoc da dien)')
    # 260 mm = 2 x body_half_w (amm_base.urdf.xacro): do khe o 2 goc truoc than xe
    ap.add_argument('--rong_mm', type=float, default=260.0, help='khoang cach 2 diem do khe trai / phai (mm)')
    ap.add_argument('--d_mm', type=float, default=None, help='mat be toi tam hop (mm), do 1 lan')
    ap.add_argument('--x_dich', type=float, default=346.0, help='dich x tam hop tu J1 o C6 (mm, theo camera)')
    ap.add_argument('--y_dich', type=float, default=7.5, help='dich y tam hop tu J1 o C6 (mm)')
    ap.add_argument('--bu_tay', type=float, default=6.0,
                    help='thuoc - camera theo x (mm). Mo hinh 28/12: tay toi xa hon so camera ~6 mm')
    a = ap.parse_args()
    log, out = os.path.expanduser(a.log), os.path.expanduser(a.csv)
    if not os.path.exists(log):
        sys.exit(f'Khong co {log}')
    runs = doc_log(log)
    if not runs:
        sys.exit(f'{log}: khong co lan chay nao (can dong "[C1] Toi diem quan sat tram ...")')
    if os.path.exists(out) and not a.ghi_de:
        # Da co CSV: lay lai so thuoc da dien tay theo cot 'lan'
        with open(out, encoding='utf-8') as f:
            cu = {row['lan']: row for row in csv.DictReader(f)}
        for r in runs:
            for k in COT_THUOC:
                v = cu.get(str(r['lan']), {}).get(k)
                if v:
                    r[k] = v
    for r in runs:
        tinh_thuoc(r, a)
    cot = COT_LOG + COT_THUOC + COT_TINH
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cot, extrasaction='ignore')
        w.writeheader()
        for r in runs:
            w.writerow({k: r.get(k, '') for k in cot})
    in_bang(runs, a)
    print(f'\nDa ghi {out} ({len(runs)} lan). Dien {", ".join(COT_THUOC)} roi chay lai.')


if __name__ == '__main__':
    main()
