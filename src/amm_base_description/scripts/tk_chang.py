#!/usr/bin/env python3
"""THONG KE CHANG NAV2 (29/12/2026): doc CSV cua do_chang.py, in bang theo nhan (thi nghiem) va chieu chang.

30/12: 'thoi gian Nav2' = tong thoi gian - thoi gian buoc tinh (t_tinh_s). Buoc tinh gom khoi dong dock_goal
(tien trinh rieng, 2-4 s tren Pi), tiep can, AMCL cap nhat tai cho. Khong chay --tinh thi bang tong thoi gian.

Moi lan chay do_chang.py dat --nhan khac nhau, vd tn1_trong, tn2_vatcan, tn3_batngo. Lenh nay gom cac chang cung
nhan va cung chieu (A→B, B→A), in trung binh ± lech chuan (max) cua:
  thoi gian, quang di (odom), duong dau tien planner lap, di them (quang - duong dau), so lan lap duong,
  STOP (so lan, thoi gian), SLOW (thoi gian), so lan phuc hoi BT, lidar gan nhat, sai so toi dich (mm, do).

  python3 ~/ros2_ws/src/amm_base_description/scripts/tk_chang.py                  # moi nhan
  python3 ~/ros2_ws/src/amm_base_description/scripts/tk_chang.py --nhan tn1_trong tn2_vatcan
  python3 ~/ros2_ws/src/amm_base_description/scripts/tk_chang.py --tung_chang     # in them tung chang
"""
import argparse
import csv
import math
import os
import sys


def so(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def tk(v, nho=False, tuyet_doi=False):
    v = [x for x in v if x is not None]
    if not v:
        return '-'
    tb = sum(v) / len(v)
    lc = math.sqrt(sum((x - tb) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else 0.0
    if tuyet_doi:                             # sai so co dau: max |gia tri|
        return f'{tb:+8.2f} ±{lc:6.2f} (max|| {max(abs(x) for x in v):7.2f})'
    if nho:                                   # lidar gan nhat: quan tam gia tri NHO nhat
        return f'{tb:8.2f} ±{lc:6.2f} (min {min(v):8.2f})'
    return f'{tb:8.2f} ±{lc:6.2f} (max {max(v):8.2f})'


DONG = [('_t_nav2', 'thoi gian Nav2 (s)'), ('t_s', 'tong thoi gian (s) [Nav2 + buoc tinh]'), ('quang_m', 'quang di odom (m) [tong]'),
        ('quang_nav2_m', '  trong do Nav2 (m)'), ('_quang_bu_mm', '  trong do doan bu cuoi (mm)'),
        ('quang_plan_dau_m', 'duong dau tien (m)'),
        ('_di_them', 'di them = quang - duong dau (m)'), ('n_plan', 'so lan lap duong'),
        ('n_stop', 'STOP (lan)'), ('t_stop_s', 'STOP (s)'), ('n_slow', 'SLOW (lan)'), ('t_slow_s', 'SLOW (s)'),
        ('n_phuc_hoi', 'phuc hoi BT (lan)'), ('n_go_ket', 'go ket (lan)'), ('n_dao_tai_cho', 'doi chieu tai cho'),
        ('scan_min_m', 'lidar gan nhat (m)'),
        ('lech_duong_max_mm', 'bam duong: lech max (mm)'), ('lech_duong_rms_mm', 'bam duong: lech rms (mm)'), ('lech_dich_mm', 'lech dich AMCL (mm)'),
        ('_lech_goc_abs', '|lech goc| AMCL (do)'),
        ('t_tinh_s', 'buoc tinh (s) [--mission]'), ('lech_cuoi_mm', 'lech cuoi AMCL sau buoc tinh (mm)'),
        ('_lech_cuoi_goc_abs', '|lech goc| cuoi AMCL (do)'),
        ('thuoc_khe_mm', 'THUOC khe mep lidar (mm)'), ('_sai_khe', 'THUOC sai khe = khe - dich (mm)'),
        ('thuoc_ngang_mm', 'THUOC lech ngang (mm)'), ('_goc_thuoc', 'THUOC goc xe (do)')]


def main():
    ap = argparse.ArgumentParser(description='Thong ke CSV do_chang.py')
    ap.add_argument('--csv', default='~/ket_qua_do/do_chang.csv')
    ap.add_argument('--nhan', nargs='*', default=None, help='chi cac nhan nay (mac dinh: tat ca)')
    ap.add_argument('--tung_chang', action='store_true', help='in them tung chang')
    ap.add_argument('--khe_dich', type=float, default=300.0,
                    help='gia tri dung cua cot thuoc_khe_mm (mm). Tram: khe 300. Bai chay thang 5 m: 5000 '
                         '(thuoc_khe_mm = quang thuoc HOME → xe)')
    ap.add_argument('--khe_ve', type=float, default=0.0,
                    help='gia tri dung cua thuoc_khe_mm o chang ve B→A (bai chay thang: lech so voi vach HOME = 0)')
    ap.add_argument('--rong_mm', type=float, default=260.0, help='khoang cach 2 goc truoc than xe (mm)')
    a = ap.parse_args()
    f = os.path.expanduser(a.csv)
    if not os.path.exists(f):
        sys.exit(f'Khong co {f}')
    with open(f, encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))
    if a.nhan:
        rows = [r for r in rows if r.get('nhan') in a.nhan]
    if not rows:
        sys.exit('Khong co chang nao')
    for r in rows:
        # 30/12: thoi gian rieng Nav2 = tong - buoc tinh (--tinh / --mission). Khong co buoc tinh: = tong
        tt, ti = so(r.get('t_s')), so(r.get('t_tinh_s'))
        r['_t_nav2'] = (tt - ti) if tt is not None and ti is not None else tt
        # 30/12: doan bu cuoi (buoc tinh) do bang odom. Ban truoc 30/12 khong ghi: uoc luong = lech sau Nav2 + 50 mm
        qt = so(r.get('quang_tinh_m'))
        r['_quang_bu_mm'] = qt * 1000 if qt is not None else None
        q, p = so(r.get('quang_m')), so(r.get('quang_plan_dau_m'))
        r['_di_them'] = q - p if q is not None and p is not None else None
        g = so(r.get('lech_goc_do'))
        r['_lech_goc_abs'] = abs(g) if g is not None else None
        g2 = so(r.get('lech_cuoi_goc_do'))
        r['_lech_cuoi_goc_abs'] = abs(g2) if g2 is not None else None
        k = so(r.get('thuoc_khe_mm'))
        r['_sai_khe'] = k - (a.khe_ve if r.get('chang') == 'B→A' else a.khe_dich) if k is not None else None
        tr, ph = so(r.get('thuoc_goc_trai_mm')), so(r.get('thuoc_goc_phai_mm'))
        r['_goc_thuoc'] = math.degrees(math.atan2(tr - ph, a.rong_mm)) if tr is not None and ph is not None else None
    if a.tung_chang:
        print(f'{"nhan":<14} {"luot":>4} {"chang":<5} {"kq":<7} {"tNav2":>6} {"t":>6} {"quang":>6} {"dau":>6} {"plan":>4} '
              f'{"STOP":>4} {"tSTOP":>6} {"tSLOW":>6} {"ph":>3} {"lidar":>6} {"lech":>6} {"goc":>6} {"khe":>6} {"ngang":>6}')
        for r in rows:
            tn = '' if r['_t_nav2'] is None else f'{r["_t_nav2"]:.1f}'
            print(f'{r["nhan"][:14]:<14} {r["luot"]:>4} {r["chang"]:<5} {r["ket_qua"]:<7} {tn:>6} {r["t_s"]:>6} '
                  f'{r["quang_m"]:>6} {r.get("quang_plan_dau_m", ""):>6} {r["n_plan"]:>4} {r["n_stop"]:>4} '
                  f'{r["t_stop_s"]:>6} {r["t_slow_s"]:>6} {r["n_phuc_hoi"]:>3} {r["scan_min_m"]:>6} '
                  f'{r.get("lech_dich_mm", ""):>6} {r.get("lech_goc_do", ""):>6} {r.get("thuoc_khe_mm", ""):>6} '
                  f'{r.get("thuoc_ngang_mm", ""):>6}')
        print()
    nhans = list(dict.fromkeys(r['nhan'] for r in rows))
    for n in nhans:
        for ch in list(dict.fromkeys(r['chang'] for r in rows if r['nhan'] == n)):
            rr = [r for r in rows if r['nhan'] == n and r['chang'] == ch]
            dat = [r for r in rr if r['ket_qua'].startswith('DAT')]
            co_tinh = [r for r in rr if r.get('ket_qua_tinh')]
            print(f'[{n} | {ch}] Nav2 dat {len(dat)}/{len(rr)}'
                  + (f' (go rung o dich {sum(r["ket_qua"] == "DAT_GO" for r in rr)})' if dat else '')
                  + (f', buoc tinh dat {sum(r["ket_qua_tinh"] == "DAT" for r in co_tinh)}/{len(co_tinh)}'
                     if co_tinh else ''))
            for k, ten in DONG:
                v = [so(r.get(k)) if not k.startswith('_') else r[k] for r in dat]
                print(f'    {ten:<34}{tk(v, nho=(k == "scan_min_m"), tuyet_doi=k in ("_sai_khe", "thuoc_ngang_mm", "_goc_thuoc"))}')
            print()


if __name__ == '__main__':
    main()
