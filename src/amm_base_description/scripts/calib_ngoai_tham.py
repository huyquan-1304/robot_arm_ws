#!/usr/bin/env python3
"""CALIB CAMERA -> TAY MAY bang bang ChArUco tren gia co dinh (25/12/2026).

Tim R, t de p_tay = R * p_cam + t (mo hinh A), dung o moi do cao trong tam nhin. Theo huong-dan-calib-charuco.md
(muc 5-7). Bang: charuco-7x5-18mm (7 x 5 o, o 18 mm, marker 13 mm, DICT_5X5_100). Noi tham: file camera_info cu
(da qua phep thu doi 100 mm ngay 25/12).

BUOC 1. Tao file vi tri (9 vi tri theo ban ve, roi SUA theo so DO THAT):
  python3 calib_ngoai_tham.py mau ~/calib_ngoai/vi_tri.yaml

BUOC 2. Chup: xe va gia dung yen, chi doi lo chot cua bang. Moi vi tri bam Space (trung binh 30 khung).
  python3 calib_ngoai_tham.py chup ~/calib_ngoai
  Phim (trong terminal SSH, xem anh o http://<ip Pi>:8080): Space chup vi tri tiep theo | r chup lai vi tri vua roi
  | q thoat. Vi tri danh so 1, 2, 3 ... theo thu tu chup, PHAI trung so trong vi_tri.yaml.

CACH DON GIAN (25/12/2026, mac dinh): KHONG can tim truc J1 bang but, KHONG can do gia so voi J1. Vi tri bang chi can
dung TUONG DOI voi nhau (theo ban ve gia). Goc xoay R lay tu bang. Tinh tien t NEO vao be A: chinh t de mo hinh moi cho
DUNG ket qua cua mo hinh dang dung tai diem gap o be A (dang gap dung tam). Nho vay z van hieu la mat dat hop nhu cu,
khong phai sua dock_cam. Ghi camera_arm_calib_moi.yaml (chep de file xe la dung). --khong_neo: cach day du theo huong dan.

BUOC 3. Giai:
  python3 calib_ngoai_tham.py giai ~/calib_ngoai ~/calib_ngoai/vi_tri.yaml
  In sai so tung vi tri (giai tren tat ca), sai so khi BO vi tri do ra (kiem cheo), R, t, vi tri va goc camera, so
  voi mo hinh A dang dung. Ghi ~/calib_ngoai/ket_qua_R_t.yaml. KHONG tu ghi de file nao cua xe hay cua nhom.

HE TOA DO (huong dan muc 1): tay x ra truoc, y sang trai, z len, goc tren truc J1. z_tay = z_de + do cao so voi MAT
TREN TAM NAP (z_de = 200 theo URDF tay, kiem lai). Bang: u sang phai, v xuong duoi, nhin tu camera, goc tren trai
vung o. Mat in huong ve camera.
"""

import argparse
import datetime
import glob
import math
import os
import sys

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_noi_tham as cnt      # noqa: E402  (dung lai BoDoBang, mo_camera, XemWeb, PhimTerminal)

# Ban ve charuco-7x5-18mm (ban moi): x tu J1 toi MAT IN, y tam (+ sang trai), z tam so voi mat tren tam nap
VI_TRI_BAN_VE = [
    (310, 13, -22.2), (310, -2, -25.2), (310, 28, -19.2),
    (350, 13, -22.2), (350, -17, -34.2), (350, 43, -10.2),
    (400, 13, -22.2), (400, -32, -46.2), (400, 58, 1.8),
]


def tim_noi_tham(duong_dan):
    if duong_dan:
        return os.path.expanduser(duong_dan)
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.realpath(os.path.join(get_package_share_directory('amm_vision'), 'config',
                                             'astra_rgb_calibration.yaml'))
    except Exception:
        return os.path.expanduser('~/ros2_ws/src/amm_vision/config/astra_rgb_calibration.yaml')


def lam_bo_do(a):
    sx = a.vung_rong_mm / (cnt.SO_O_NGANG * a.o_mm)
    sy = a.vung_cao_mm / (cnt.SO_O_DOC * a.o_mm)
    return cnt.BoDoBang(a.o_mm / 1000.0, a.marker_mm / 1000.0, sx, sy)


# ------------------------------------------------------------------------------------------------ mau
def lenh_mau(a):
    f = os.path.expanduser(a.file)
    if os.path.exists(f) and not a.ghi_de:
        sys.exit(f'{f} da co. Them --ghi_de neu muon tao lai')
    os.makedirs(os.path.dirname(f) or '.', exist_ok=True)
    with open(f, 'w') as g:
        g.write('# Vi tri tam vung o (mm), SUA theo so DO THAT tren xe. x: tu truc J1 toi MAT IN. y: + sang trai.\n'
                '# z_nap: do cao tam vung o so voi mat tren tam nap (am la thap hon nap). z_tay = z_de + z_nap.\n'
                '# xoay_deg: goc xoay mat bang quanh truc dung so voi truc y tay (do tim_j1.py), + la dau phai\n'
                '#   (y am) nhoi ra truoc. kiem: true thi KHONG dua vao phep giai, chi de kiem tra.\n'
                'z_de: 200.0\n'
                'xoay_deg: 0.0          # goc xoay chung cua gia, dung cho moi vi tri khong ghi rieng\n'
                'vi_tri:\n')
        chon = [int(c) for c in a.chon.split(',')] if a.chon else list(range(1, len(VI_TRI_BAN_VE) + 1))
        for k, so_ban_ve in enumerate(chon, 1):
            x, y, z = VI_TRI_BAN_VE[so_ban_ve - 1]
            g.write(f'  {k}: {{x: {x:.1f}, y: {y:+.1f}, z_nap: {z:+.1f}}}     # ban ve so {so_ban_ve}\n')
        g.write('  # 10: {x: 330.0, y: +13.0, z_nap: -22.2, kiem: true}\n')
    print(f'Da tao {f}. Sua so do that roi moi giai.')


# ------------------------------------------------------------------------------------------------ chup
def lenh_chup(a):
    thu_muc = os.path.expanduser(a.thu_muc)
    os.makedirs(thu_muc, exist_ok=True)
    bo_do = lam_bo_do(a)
    co = sorted(int(os.path.basename(f)[3:-4]) for f in glob.glob(os.path.join(thu_muc, 'vt_*.npz')))
    k = (max(co) + 1) if co else 1
    if co:
        print(f'Thu muc da co vi tri {co}. Chup tiep tu vi tri {k} (bam r de chup lai vi tri {k - 1}).')
    cap = cnt.mo_camera(a.dev, 1280, 720, 15)
    web, phim_tm = cnt.XemWeb(a.web), cnt.PhimTerminal()
    import atexit
    atexit.register(phim_tm.tra_lai)
    print(f'Cam bang vao vi tri {k}, buong tay, bam Space. r: chup lai vi tri vua roi. q: thoat.')
    while True:
        ok, khung = cap.read()
        if not ok:
            continue
        g, ids = bo_do.do(cv2.cvtColor(khung, cv2.COLOR_BGR2GRAY))
        n = 0 if ids is None else len(ids)
        hien = khung.copy()
        if g is not None:
            for p in g:
                cv2.circle(hien, (int(p[0]), int(p[1])), 5, (0, 255, 255), 2)
        cv2.putText(hien, f'Vi tri tiep: {k}   Goc thay: {n}/24', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 255, 0) if n >= 20 else (0, 0, 255), 2)
        web.gui(cv2.resize(hien, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
        phim = phim_tm.doc(0.0)
        if phim in (ord('q'), 27):
            break
        if phim not in (ord(' '), ord('r')):
            continue
        so = k if phim == ord(' ') else k - 1
        if so < 1:
            continue
        gom, anh_mau = {}, None
        for _ in range(a.so_khung):
            ok, kh = cap.read()
            if not ok:
                continue
            anh_mau = kh
            g2, i2 = bo_do.do(cv2.cvtColor(kh, cv2.COLOR_BGR2GRAY))
            if g2 is None:
                continue
            for i, p in zip(i2, g2):
                gom.setdefault(int(i), []).append(p)
        ids_tb = sorted(i for i, v in gom.items() if len(v) >= a.so_khung * 0.6)
        if len(ids_tb) < 12:
            print(f'  Vi tri {so} bi bo: chi on dinh {len(ids_tb)} goc')
            continue
        pts = np.array([np.mean(gom[i], axis=0) for i in ids_tb])
        lech = np.array([np.std(gom[i], axis=0).max() for i in ids_tb])
        np.savez(os.path.join(thu_muc, f'vt_{so}.npz'), ids=np.array(ids_tb), pts=pts, lech=lech,
                 thoi_gian=str(datetime.datetime.now()))
        cv2.imwrite(os.path.join(thu_muc, f'vt_{so}.png'), anh_mau)
        canh_bao = '   CANH BAO: rung (> 0.3 px), bang chua dung yen?' if lech.max() > 0.3 else ''
        print(f'  Da luu vi tri {so}: {len(ids_tb)} goc, rung lon nhat {lech.max():.2f} px{canh_bao}')
        if phim == ord(' '):
            k += 1
            print(f'Doi bang sang vi tri {k}, buong tay, bam Space.')
    cap.release()
    phim_tm.tra_lai()


# ------------------------------------------------------------------------------------------------ giai
def kabsch(P, Q):
    """R, t sao cho Q ≈ R P + t."""
    c, d = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - c).T @ (Q - d))
    R = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return R, d - R @ c


def goc_euler(R):
    """Camera trong he tay: truc quang (z camera) theo R[:, 2]. Tra ve (lech trai/phai, chuc xuong, nghieng) do."""
    z = R[:, 2]
    lech = math.degrees(math.atan2(z[1], z[0]))          # + la quay sang trai
    chuc = math.degrees(math.atan2(-z[2], math.hypot(z[0], z[1])))   # + la chuc xuong
    x = R[:, 0]                                           # truc x camera (sang phai anh)
    nghieng = math.degrees(math.asin(np.clip(x[2], -1, 1)))
    return lech, chuc, nghieng


def lenh_giai(a):
    thu_muc = os.path.expanduser(a.thu_muc)
    cau_hinh = yaml.safe_load(open(os.path.expanduser(a.vi_tri)))
    z_de = float(cau_hinh.get('z_de', 200.0))
    xoay_chung = float(cau_hinh.get('xoay_deg', 0.0))
    f_nt = tim_noi_tham(a.noi_tham)
    K, D = cnt.doc_noi_tham_cu(f_nt)
    if K is None:
        sys.exit(f'Khong doc duoc noi tham {f_nt}')
    print(f'Noi tham: {f_nt} (fx {K[0, 0]:.2f}, fy {K[1, 1]:.2f})')
    bo_do = lam_bo_do(a)
    W2, H2 = bo_do.tam[0], bo_do.tam[1]

    P_cam, P_tay, nhan, la_kiem = [], [], [], []
    for k, v in sorted(cau_hinh['vi_tri'].items()):
        f = os.path.join(thu_muc, f'vt_{k}.npz')
        if not os.path.exists(f):
            print(f'  Vi tri {k}: chua chup ({f}), bo qua')
            continue
        d = np.load(f)
        ids, pts = d['ids'], d['pts'].astype(np.float64)
        obj = bo_do.goc_3d[ids].astype(np.float64)
        _, rv, tv = cv2.solvePnP(obj, pts, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        Rb = cv2.Rodrigues(rv)[0]
        chieu, _ = cv2.projectPoints(obj, rv, tv, K, D)
        loi_px = np.sqrt(((chieu.reshape(-1, 2) - pts) ** 2).sum(1).mean())
        pc = obj @ Rb.T + tv.ravel()
        # Toa do that cua goc o trong he tay (m)
        psi = math.radians(float(v.get('xoay_deg', xoay_chung)))
        e_u = np.array([math.sin(psi), -math.cos(psi), 0.0])      # u (sang phai anh) = -y tay khi khong xoay
        e_v = np.array([0.0, 0.0, -1.0])                         # v (xuong) = -z tay
        tam = np.array([float(v['x']), float(v['y']), z_de + float(v['z_nap'])]) / 1000.0
        pt = tam + np.outer(obj[:, 0] - W2, e_u) + np.outer(obj[:, 1] - H2, e_v)
        P_cam.append(pc)
        P_tay.append(pt)
        nhan += [k] * len(ids)
        la_kiem += [bool(v.get('kiem', False))] * len(ids)
        print(f'  Vi tri {k}: {len(ids)} goc, tai chieu PnP {loi_px:.2f} px, rung {d["lech"].max():.2f} px, '
              f'cach camera {np.linalg.norm(tv) * 1000:.0f} mm{"  (KIEM, khong giai)" if v.get("kiem") else ""}')
    if not P_cam:
        sys.exit('Khong co vi tri nao')
    P_cam, P_tay = np.vstack(P_cam), np.vstack(P_tay)
    nhan, la_kiem = np.array(nhan), np.array(la_kiem)
    giai = ~la_kiem
    if len(set(nhan[giai])) < 3:
        sys.exit('Can it nhat 3 vi tri de giai')
    R, t = kabsch(P_cam[giai], P_tay[giai])
    sai = (P_cam @ R.T + t - P_tay) * 1000

    print('\n================ SAI SO TUNG VI TRI (mm, du doan - that) ================')
    print('  vi tri |  giai tren tat ca: x      y      z  |  bo vi tri nay ra:  x      y      z    lon nhat')
    for k in sorted(set(nhan)):
        m = nhan == k
        tb = sai[m].mean(0)
        if la_kiem[m][0]:
            cheo = tb
            lon = np.abs(sai[m]).max()
        else:
            g2 = giai & ~m
            R2, t2 = kabsch(P_cam[g2], P_tay[g2])
            s2 = (P_cam[m] @ R2.T + t2 - P_tay[m]) * 1000
            cheo, lon = s2.mean(0), np.abs(s2).max()
        print(f'  {k:6} | {tb[0]:+7.2f} {tb[1]:+7.2f} {tb[2]:+7.2f} | {cheo[0]:+7.2f} {cheo[1]:+7.2f} {cheo[2]:+7.2f}'
              f'  {lon:6.2f}{"   KIEM" if la_kiem[m][0] else ""}')
    rms = np.sqrt((sai[giai] ** 2).mean(0))
    print(f'RMS (vi tri dung de giai) x y z: {rms[0]:.2f} {rms[1]:.2f} {rms[2]:.2f} mm')

    lech, chuc, nghieng = goc_euler(R)
    print('\n================ KET QUA ================')
    print('R =', np.array2string(R, precision=6, suppress_small=True).replace('\n', '\n    '))
    print(f't = [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}] m  (= vi tri tam quang camera trong he tay)')
    print(f'Camera: truoc J1 {t[0] * 1000:.1f} mm, {"trai" if t[1] > 0 else "phai"} {abs(t[1]) * 1000:.1f} mm, '
          f'cao {t[2] * 1000:.1f} mm (he tay, z_de {z_de:.0f})')
    print(f'Huong camera: quay {"trai" if lech > 0 else "phai"} {abs(lech):.2f} do, '
          f'chuc {"xuong" if chuc > 0 else "len"} {abs(chuc):.2f} do, nghieng {nghieng:+.2f} do')
    print('Doi chieu huong dan: t nen gan (0.159, 0.0125, 0.180) m')

    f_cu = os.path.expanduser(a.so_voi)
    if not a.khong_neo:
        neo_mo_hinh(a, f_cu, R, t)
        return
    try:
        cu = yaml.safe_load(open(f_cu))['model_a']
        R0, t0 = np.array(cu['R'], float), np.array(cu['t'], float)
        s0 = (P_cam @ R0.T + t0 - P_tay) * 1000
        print(f'\nMo hinh A dang dung ({f_cu}): sai trung binh x y z so voi vi tri that '
              f'{s0[:, 0].mean():+.1f} {s0[:, 1].mean():+.1f} {s0[:, 2].mean():+.1f} mm')
        print('  (z cu hieu la mat dat hop, nen lech z khoang 20 mm la binh thuong. x, y moi dang so sanh)')
        d_goc = math.degrees(math.acos(np.clip((np.trace(R @ R0.T) - 1) / 2, -1, 1)))
        print(f'  Khac goc giua hai mo hinh {d_goc:.2f} do, khac t {np.linalg.norm(t - t0) * 1000:.1f} mm')
    except Exception as e:
        print(f'\n(Khong so duoc voi mo hinh cu {f_cu}: {e})')

    ra = os.path.join(thu_muc, 'ket_qua_R_t.yaml')
    with open(ra, 'w') as g:
        g.write(f'# calib_ngoai_tham.py {datetime.datetime.now():%Y-%m-%d %H:%M}, {len(set(nhan[giai]))} vi tri, '
                f'{int(giai.sum())} goc o. RMS x y z {rms[0]:.2f} {rms[1]:.2f} {rms[2]:.2f} mm\n'
                f'# Noi tham: {f_nt}\n# p_tay = R p_cam + t (m). z: z_de {z_de:.0f} + do cao so voi mat nap\n'
                f'# CHUA DUNG CHO XE: phai doi cach hieu z trong dock_cam truoc (xem huong dan muc 8)\n'
                'model_a:\n  R:\n')
        for r in R:
            g.write(f'  - [{r[0]:.6f}, {r[1]:.6f}, {r[2]:.6f}]\n')
        g.write(f'  t: [{t[0]:.6f}, {t[1]:.6f}, {t[2]:.6f}]\n')
    print(f'\nDa ghi {ra}')


def neo_mo_hinh(a, f_cu, R, t, bu=None):
    """25/12/2026: neo tinh tien vao be A. Mo hinh dang dung (R0, t0) gap dung tam o be A, nen tai diem tham chieu
    p_ref (he tay theo nghia CU: z = mat dat hop) giu nguyen ket qua: t_moi = t + (p_ref - (R R0^T (p_ref - t0) + t)).
    Goc xoay lay theo bang ChArUco (dung o moi do cao), nen khac nhau giua cac do cao duoc sua."""
    try:
        cu = yaml.safe_load(open(f_cu))
        R0, t0 = np.array(cu['model_a']['R'], float), np.array(cu['model_a']['t'], float)
    except Exception as e:
        sys.exit(f'Khong doc duoc mo hinh dang dung {f_cu}: {e}')
    p_ref = np.array([float(v) for v in a.neo_diem.split(',')])
    moi_cung = lambda R_, t_, p: R_ @ (R0.T @ (p - t0)) + t_     # noqa: E731  diem cu -> camera -> mo hinh moi
    t_neo = t + (p_ref - moi_cung(R, t, p_ref))
    if bu is not None:
        bu = dict(bu, z_ref=round(float(p_ref[2]), 4))             # bu bang 0 dung o do cao neo

    def moi(R_, t_, p):
        q = moi_cung(R_, t_, p)
        if bu is not None:
            q = q + np.array([bu['kx'], bu['ky'], 0.0]) * (q[2] - bu['z_ref'])
        return q

    d_goc = math.degrees(math.acos(np.clip((np.trace(R @ R0.T) - 1) / 2, -1, 1)))
    lech, chuc, nghieng = goc_euler(R)
    lech0, chuc0, nghieng0 = goc_euler(R0)
    print('\n================ NEO VAO BE A ================')
    print(f'Mo hinh dang dung: {f_cu}')
    print(f'Diem neo (he tay, nghia cu): x {p_ref[0] * 1000:.0f}, y {p_ref[1] * 1000:+.0f}, z {p_ref[2] * 1000:.0f} mm')
    print(f'Huong camera cu: quay {"trai" if lech0 > 0 else "phai"} {abs(lech0):.2f}, chuc {chuc0:+.2f}, nghieng '
          f'{nghieng0:+.2f} do')
    print(f'Huong camera moi: quay {"trai" if lech > 0 else "phai"} {abs(lech):.2f}, chuc {chuc:+.2f}, nghieng '
          f'{nghieng:+.2f} do   (khac nhau {d_goc:.2f} do)')
    print(f'Tinh tien sau neo: t = [{t_neo[0]:.6f}, {t_neo[1]:.6f}, {t_neo[2]:.6f}] m (truoc neo {t[0]:.4f}, '
          f'{t[1]:.4f}, {t[2]:.4f}, cu {t0[0]:.4f}, {t0[1]:.4f}, {t0[2]:.4f})')
    print('\nMo hinh moi so voi mo hinh dang dung, cung mot diem camera (mm, moi - cu). Duong: x xa hon, y trai, '
          'z cao hon:')
    print('   diem (x, y, z cu)        dx      dy      dz')
    for x in (0.310, 0.333, 0.355):
        for z in (0.160, 0.175, 0.190, 0.205):
            for y in ((0.0,) if x != 0.333 else (-0.045, 0.0, 0.045)):
                p = np.array([x, y, z])
                d = (moi(R, t_neo, p) - p) * 1000
                print(f'   ({x * 1000:.0f}, {y * 1000:+3.0f}, {z * 1000:.0f})   {d[0]:+7.2f} {d[1]:+7.2f} {d[2]:+7.2f}')
    p = np.array([0.480, 0.0, 0.130])
    d = (moi_cung(R, t_neo, p) - p) * 1000                       # marker tram: khong bu theo do cao
    print(f'   (480,  +0, 130) marker tram {d[0]:+7.2f} {d[1]:+7.2f} {d[2]:+7.2f}  (dock, khong bu do cao)')
    if bu is None:
        print('Doi chieu 24/12: o be C (z 190) mo hinh cu gap LO ra xa khoang 10 mm. dx o z 190 la phan mo hinh moi '
              'keo ve (am = keo ve gan xe). Phan con lai la loi tay mo hinh cung khong theo kip.')
    else:
        print('Doi chieu 24/12: o be C (z 190) mo hinh cu gap LO ra xa khoang 10 mm. dx o z 190 (da gom bu do cao) la '
              'luong mo hinh moi keo ve, nen gan -10 mm neu calib dung.')

    cu['model_a'] = {'R': [[round(float(v), 6) for v in r] for r in R],
                     't': [round(float(v), 6) for v in t_neo]}
    cu.pop('bu_cao', None)
    if bu is not None:
        cu['bu_cao'] = {'kx': round(float(bu['kx']), 5), 'ky': round(float(bu['ky']), 5), 'z_ref': bu['z_ref']}
        print(f'Bu theo do cao cho hop: x {bu["kx"] * 30:+.2f} mm, y {bu["ky"] * 30:+.2f} mm moi 30 mm cao hon '
              f'{bu["z_ref"] * 1000:.0f} mm (da gom trong bang tren)')
    ra = os.path.join(os.path.expanduser(a.thu_muc), 'camera_arm_calib_moi.yaml')
    with open(ra, 'w') as g:
        g.write(f'# Ngoai tham camera -> he tay may cho dock_vision.py. TAO BOI calib_ngoai_tham.py '
                f'{datetime.datetime.now():%Y-%m-%d %H:%M}:\n'
                f'#   R tu bang ChArUco tren gia ({a.thu_muc}), t NEO vao be A theo mo hinh cu ({f_cu}),\n'
                f'#   diem neo {a.neo_diem} m. z van hieu la MAT DAT HOP nhu mo hinh cu.\n'
                f'#   KHONG chay calib_sync.py --ghi sau khi chep file nay (se ghi de bang mo hinh cua nhom).\n'
                f'#   p_arm = R * p_cam + t (m)\n')
        yaml.safe_dump(cu, g, sort_keys=False, default_flow_style=None, allow_unicode=True)
    print(f'\nDa ghi {ra}')
    print('Dua vao xe (sao luu truoc):')
    print(f'  cp {f_cu} {f_cu}.truoc_charuco && cp {ra} {f_cu}')


def main():
    ap = argparse.ArgumentParser(description='Calib camera -> tay may bang bang ChArUco tren gia')
    ap.add_argument('--o_mm', type=float, default=18.0)
    ap.add_argument('--marker_mm', type=float, default=13.0)
    ap.add_argument('--vung_rong_mm', type=float, default=126.0, help='chieu ngang vung o do that')
    ap.add_argument('--vung_cao_mm', type=float, default=90.5, help='chieu doc vung o do that (25/12: 90.5)')
    sub = ap.add_subparsers(dest='lenh', required=True)
    m = sub.add_parser('mau', help='tao file vi tri mau tu ban ve')
    m.add_argument('file')
    m.add_argument('--ghi_de', action='store_true')
    m.add_argument('--chon', default='', help='so vi tri trong ban ve can dung, theo THU TU CHUP, vd 1,2,3,7,8,9')
    c = sub.add_parser('chup', help='chup cac vi tri')
    c.add_argument('thu_muc')
    c.add_argument('--dev', default='/dev/video0')
    c.add_argument('--web', type=int, default=8080)
    c.add_argument('--so_khung', type=int, default=30)
    g = sub.add_parser('giai', help='giai R, t')
    g.add_argument('thu_muc')
    g.add_argument('vi_tri')
    g.add_argument('--noi_tham', default='', help='file camera_info (mac dinh: file amm_vision dang dung)')
    g.add_argument('--so_voi', default='~/ros2_ws/src/amm_base_description/config/camera_arm_calib.yaml',
                   help='mo hinh dang dung tren xe (de so sanh va de neo)')
    g.add_argument('--khong_neo', action='store_true', help='khong neo: t tuyet doi theo vi tri do that so voi J1')
    g.add_argument('--neo_diem', default='0.310,0.0,0.160',
                   help='diem neo (m, he tay theo nghia cu): vi tri marker hop o be A luc gap')
    a = ap.parse_args()
    {'mau': lenh_mau, 'chup': lenh_chup, 'giai': lenh_giai}[a.lenh](a)


if __name__ == '__main__':
    main()
