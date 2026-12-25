#!/usr/bin/env python3
"""HIEU CHUAN NOI THAM CAMERA bang bang ChArUco (25/12/2026).

Tim ma tran noi K (fx, fy, cx, cy) va he so meo D (k1, k2, p1, p2, k3) cua camera.
Bang: 7 x 5 o, o 18 mm, marker 13 mm, DICT_5X5_100 (ID 0-16), file charuco-7x5-18mm.pdf.
Chay duoc tren OpenCV 4.6 (Pi, Ubuntu 24.04) va OpenCV >= 4.7.

CACH DUNG (tren Pi, truoc do tat camera cua T1 de giai phong /dev/video0):
  ros2 service call /cam_manager/off std_srvs/srv/Trigger
  python3 calib_noi_tham.py
  python3 calib_noi_tham.py --o_mm 18.0 --marker_mm 13.0      (nhap canh o, marker do that sau khi in)
  python3 calib_noi_tham.py --anh ~/calib_noi_tham_<ngay>     (tinh lai tu anh da chup, khong mo camera)
  python3 calib_noi_tham.py --anh ~/calib_noi_tham_<ngay> --fx_bang_fy   (ep fx = fy)
  python3 calib_noi_tham.py --kiem                            (kiem tra doi bang 100 mm, so file moi voi file cu)

KHONG CO MAN HINH (SSH): tu chuyen sang che do web neu khong co DISPLAY. Mo trinh duyet o may ao:
  http://<ip Pi>:8080   (xem anh truc tiep), bam phim NGAY TRONG TERMINAL SSH.
  Ep che do: --web 8080 (luon web) hoac --web 0 (luon cua so).

PHIM (bam khi cua so anh dang duoc chon, hoac trong terminal o che do web):
  Space  chup 1 anh (chi nhan khi thay >= --goc_min goc o)
  u      xoa anh vua chup
  Enter  tinh noi tham (nen du 40 anh)
  q, Esc thoat khong tinh

CACH CHUP:
  - Cam bang o khoang cach 15-45 cm, nghieng 20-40 do theo nhieu huong (trai, phai, len, xuong).
  - Dua bang toi ca 4 goc va mep tren, mep duoi cua khung hinh. O luoi xanh tren anh la vung da co goc.
  - Giu yen khi bam Space. Anh nhoe se bi bao (do net thap).

KET QUA:
  - In fx, fy, cx, cy, D va sai so tai chieu RMS, kem do lech chuan cua tung thong so.
  - Ghi <thu muc anh>/astra_rgb_calibration.yaml dung dinh dang file cua nhom
    (amm_vision/config/astra_rgb_calibration.yaml). KHONG tu ghi de file cua nhom.
"""

import argparse
import datetime
import glob
import os
import select
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# Bang ChArUco theo file charuco-7x5-18mm.pdf
SO_O_NGANG, SO_O_DOC = 7, 5
TU_DIEN = cv2.aruco.DICT_5X5_100

# OpenCV 4.7 doi API aruco. Tren 4.6, cv2.aruco.DetectorParameters() goi duoc nhung tra ve doi tuong hong
# (cham vao la SIGSEGV, ghi chu cua nhom trong amm_vision/aruco_detector.py), nen phai do theo ArucoDetector
API_MOI = hasattr(cv2.aruco, 'ArucoDetector') and hasattr(cv2.aruco, 'CharucoDetector')


class BoDoBang:
    """Do goc o ChArUco tren anh xam, tra ve (goc Nx2, id N) hoac (None, None)."""

    def __init__(self, o_m, marker_m, sx=1.0, sy=1.0):
        tu_dien = cv2.aruco.getPredefinedDictionary(TU_DIEN)
        if API_MOI:
            self.bang = cv2.aruco.CharucoBoard((SO_O_NGANG, SO_O_DOC), o_m, marker_m, tu_dien)
            self.bo_do = cv2.aruco.CharucoDetector(self.bang)
            self.goc_3d = np.asarray(self.bang.getChessboardCorners(), np.float32)
        else:
            self.bang = cv2.aruco.CharucoBoard_create(SO_O_NGANG, SO_O_DOC, o_m, marker_m, tu_dien)
            self.tu_dien = tu_dien
            self.tham_so = cv2.aruco.DetectorParameters_create()
            self.goc_3d = np.asarray(self.bang.chessboardCorners, np.float32)
        # 25/12/2026: may in co the phong ngang, doc khac nhau (lech 0.5-1 %). Noi tham khong phu thuoc ti le chung cua
        # bang, nhung LECH TI LE ngang / doc thi bi hieu nham thanh fx khac fy. Nhan theo vung o do that
        self.goc_3d = self.goc_3d.copy()
        self.goc_3d[:, 0] *= sx
        self.goc_3d[:, 1] *= sy
        self.tam = np.array([3.5 * o_m * sx, 2.5 * o_m * sy, 0.0])      # tam vung o trong he bang

    def do(self, xam):
        if API_MOI:
            goc, ids, _, _ = self.bo_do.detectBoard(xam)
        else:
            mk, mk_ids, _ = cv2.aruco.detectMarkers(xam, self.tu_dien, parameters=self.tham_so)
            if mk_ids is None or len(mk_ids) == 0:
                return None, None
            n, goc, ids = cv2.aruco.interpolateCornersCharuco(mk, mk_ids, xam, self.bang)
            if not n:
                return None, None
        if ids is None or len(ids) == 0:
            return None, None
        return goc.reshape(-1, 2).astype(np.float32), ids.ravel().astype(int)


def mo_camera(dev, rong, cao, fps):
    """Mo camera dung che do nhu usb_cam tren xe: MJPG, rong x cao. Kiem tra kich thuoc khung that."""
    if sys.platform.startswith('linux'):
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    else:
        cap = cv2.VideoCapture(int(dev) if str(dev).isdigit() else dev)
    if not cap.isOpened():
        sys.exit(f'Khong mo duoc camera {dev}. Camera dang bi T1 giu? Chay: '
                 f'ros2 service call /cam_manager/off std_srvs/srv/Trigger')
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, rong)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cao)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(10):                      # bo vai khung dau (camera dang chinh sang)
        ok, khung = cap.read()
    if not ok:
        sys.exit('Camera mo duoc nhung khong doc duoc khung')
    h, w = khung.shape[:2]
    if (w, h) != (rong, cao):
        sys.exit(f'Camera tra ve {w}x{h}, khong phai {rong}x{cao}. Noi tham chi dung cho dung do phan giai '
                 f'khi chay that, dung lai')
    fcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    fcc_s = ''.join(chr((fcc >> 8 * i) & 0xFF) for i in range(4))
    print(f'Camera {dev}: {w}x{h}, dinh dang {fcc_s}, {cap.get(cv2.CAP_PROP_FPS):.0f} fps')
    if fcc_s != 'MJPG':
        print('  CANH BAO: khong phai MJPG nhu usb_cam tren xe. Mot so camera doi vung cam bien theo dinh dang')
    return cap


def do_net(xam):
    """Do net = phuong sai Laplacian. Anh nhoe cho so nho."""
    return float(cv2.Laplacian(xam, cv2.CV_64F).var())


def ve_luoi_phu(anh, cac_goc, so_cot=8, so_hang=5):
    """Ve luoi phu len anh: o xanh dam = nhieu goc da chup roi vao, o do = chua co. Tra ve so o da phu."""
    h, w = anh.shape[:2]
    dem = np.zeros((so_hang, so_cot), int)
    for g in cac_goc:
        c = np.clip((g[:, 0] / w * so_cot).astype(int), 0, so_cot - 1)
        r = np.clip((g[:, 1] / h * so_hang).astype(int), 0, so_hang - 1)
        np.add.at(dem, (r, c), 1)
    lop = anh.copy()
    for r in range(so_hang):
        for c in range(so_cot):
            x0, y0 = c * w // so_cot, r * h // so_hang
            x1, y1 = (c + 1) * w // so_cot, (r + 1) * h // so_hang
            # 25/12: int() vi OpenCV 5 khong nhan so numpy trong mau (loi Scalar khi chup anh dau tien)
            mau = (0, int(min(255, 60 + int(dem[r, c]) * 8)), 0) if dem[r, c] else (0, 0, 160)
            cv2.rectangle(lop, (x0, y0), (x1, y1), mau, -1)
    cv2.addWeighted(lop, 0.25, anh, 0.75, 0, anh)
    for c in range(1, so_cot):
        cv2.line(anh, (c * w // so_cot, 0), (c * w // so_cot, h), (90, 90, 90), 1)
    for r in range(1, so_hang):
        cv2.line(anh, (0, r * h // so_hang), (w, r * h // so_hang), (90, 90, 90), 1)
    return int((dem > 0).sum()), so_cot * so_hang


def giai(bo_do, mau, kich_thuoc, co_k3, loai_xau, vuong=False):
    """Giai noi tham tu danh sach (goc, ids). Loai anh sai so cao (> 2 lan trung vi va > 1 px) roi giai lai 1 lan.
    vuong (25/12): ep fx = fy (diem anh vuong, CALIB_FIX_ASPECT_RATIO), bot 1 an khi bang nho so voi khung hinh."""
    flags = 0 if co_k3 else cv2.CALIB_FIX_K3
    K0 = None
    if vuong:
        flags |= cv2.CALIB_FIX_ASPECT_RATIO      # ti so fx/fy lay tu K0 (khong dung gia tri), K0 = I nen fx = fy
        K0 = np.eye(3)

    def mot_lan(ds):
        obj = [bo_do.goc_3d[ids].reshape(-1, 1, 3) for _, ids, _ in ds]
        img = [g.reshape(-1, 1, 2) for g, _, _ in ds]
        rms, K, D, rv, tv, sd_in, _, loi = cv2.calibrateCameraExtended(
            obj, img, kich_thuoc, None if K0 is None else K0.copy(), None, flags=flags,
            criteria=(cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-9))
        return rms, K, D, sd_in.ravel(), loi.ravel(), rv, tv

    ds = list(mau)
    rms, K, D, sd, loi, rv, tv = mot_lan(ds)
    bo = []
    if loai_xau and len(ds) > 15:
        nguong = max(1.0, 2.0 * float(np.median(loi)))
        bo = [ds[i][2] for i in range(len(ds)) if loi[i] > nguong]
        if bo:
            ds = [ds[i] for i in range(len(ds)) if loi[i] <= nguong]
            rms, K, D, sd, loi, rv, tv = mot_lan(ds)
    return rms, K, D, sd, loi, ds, bo, rv, tv


def ghi_yaml(duong_dan, K, D, P, w, h, ghi_chu):
    k = ', '.join(f'{v:.6f}' for v in K.ravel())
    d = ', '.join(f'{v:.6f}' for v in D.ravel()[:5])
    p = np.hstack([P, np.zeros((3, 1))])
    p = ', '.join(f'{v:.6f}' for v in p.ravel())
    with open(duong_dan, 'w') as f:
        f.write(ghi_chu)
        f.write(f'image_width: {w}\nimage_height: {h}\ncamera_name: astra_rgb\n'
                f'camera_matrix:\n  rows: 3\n  cols: 3\n  data: [{k}]\n'
                f'distortion_model: plumb_bob\n'
                f'distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: [{d}]\n'
                f'rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n'
                f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: [{p}]\n')


def doc_noi_tham_cu(duong_dan):
    try:
        import yaml
        d = yaml.safe_load(open(os.path.expanduser(duong_dan)))
        return np.array(d['camera_matrix']['data'], float).reshape(3, 3), np.array(d['distortion_coefficients']['data'])
    except Exception:
        return None, None


class XemWeb:
    """25/12/2026: xem anh qua trinh duyet khi chay qua SSH (khong co man hinh). MJPEG tai /stream."""

    def __init__(self, cong):
        self.jpg, self.khoa = None, threading.Lock()
        xem = self

        class XuLy(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path.startswith('/stream'):
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=khung')
                    self.end_headers()
                    try:
                        while True:
                            with xem.khoa:
                                jpg = xem.jpg
                            if jpg is not None:
                                self.wfile.write(b'--khung\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                                 + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                            threading.Event().wait(0.12)
                    except (BrokenPipeError, ConnectionResetError):
                        return
                else:
                    trang = (b'<html><body style="margin:0;background:#222"><img src="/stream" '
                             b'style="width:100%"><p style="color:#ccc;font:16px sans-serif;padding:8px">'
                             b'Bam phim trong terminal SSH: Space chup, u xoa, Enter tinh, q thoat</p></body></html>')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html')
                    self.end_headers()
                    self.wfile.write(trang)

        self.sv = ThreadingHTTPServer(('0.0.0.0', cong), XuLy)
        self.sv.daemon_threads = True
        threading.Thread(target=self.sv.serve_forever, daemon=True).start()
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(('10.255.255.255', 1))
            ip = s.getsockname()[0]
            s.close()
        except OSError:
            ip = '<ip Pi>'
        print(f'XEM ANH: mo trinh duyet http://{ip}:{cong}   (bam phim trong terminal nay)')

    def gui(self, anh):
        ok, buf = cv2.imencode('.jpg', anh, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.khoa:
                self.jpg = buf.tobytes()


class PhimTerminal:
    """Doc 1 phim tu terminal khong can Enter (che do cbreak). Tra ve ma phim giong cv2.waitKey, -1 neu khong co."""

    def __init__(self):
        import termios
        import tty
        self.fd = sys.stdin.fileno()
        self.cu = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

    def doc(self, cho_s=0.0):
        r, _, _ = select.select([sys.stdin], [], [], cho_s)
        if not r:
            return -1
        c = sys.stdin.read(1)
        return 13 if c in ('\n', '\r') else ord(c)

    def tra_lai(self):
        import termios
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.cu)


def kiem_doi_100(a, bo_do):
    """25/12/2026: KIEM TRA TI LE DO SAU. Dat bang tren 1 khoi truot doc thuoc, huong THANG RA XA camera (doc truc
    quang), khong xoay bang. Moi vi tri bam Space (trung binh --khung_tb khung). Moi file noi tham in khoang cach tam
    bang so voi lan do truoc va lan dau. Dung thi buoc 100 mm phai ra 100 ± 1 mm.
    Vi sao phai doi theo DO SAU: doi ngang thi X = x_px * L / l_px, khong phu thuoc tieu cu, nen khong kiem duoc fx."""
    ds_file = list(a.kiem)
    if not ds_file:
        moi = sorted(glob.glob(os.path.expanduser('~/calib_noi_tham_*/astra_rgb_calibration.yaml')), key=os.path.getmtime)
        ds_file = ([moi[-1]] if moi else []) + [a.so_sanh]
    bo = []
    for f in ds_file:
        K, D = doc_noi_tham_cu(f)
        if K is None:
            print(f'Bo qua {f}: khong doc duoc')
            continue
        bo.append((f, K, D))
        print(f'Noi tham [{len(bo)}] {f}: fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}')
    if not bo:
        sys.exit('Khong co file noi tham nao doc duoc')
    tam = bo_do.tam
    cap = mo_camera(a.dev, a.rong, a.cao, a.fps)
    cong = a.web if a.web >= 0 else (0 if os.environ.get('DISPLAY') or not sys.platform.startswith('linux') else 8080)
    web = phim_tm = None
    ten_cs = 'Kiem tra doi 100 mm: Space do | q thoat'
    if cong:
        web, phim_tm = XemWeb(cong), PhimTerminal()
        import atexit
        atexit.register(phim_tm.tra_lai)
    else:
        cv2.namedWindow(ten_cs, cv2.WINDOW_NORMAL)
    print('Dat bang o vi tri 1, giu yen, bam Space. Truot bang RA XA dung 100 mm theo thuoc (khong xoay), bam Space ...')
    lan = []                                   # moi lan: [tam bang theo tung file noi tham]
    while True:
        ok, khung = cap.read()
        if not ok:
            continue
        xam = cv2.cvtColor(khung, cv2.COLOR_BGR2GRAY)
        g, ids = bo_do.do(xam)
        n = 0 if ids is None else len(ids)
        hien = khung.copy()
        if g is not None:
            for p in g:
                cv2.circle(hien, (int(p[0]), int(p[1])), 5, (0, 255, 255), 2)
        cv2.putText(hien, f'Lan do: {len(lan)}   Goc thay: {n}/24', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 255, 0) if n >= a.goc_min else (0, 0, 255), 2)
        if web:
            web.gui(cv2.resize(hien, None, fx=a.hien, fy=a.hien, interpolation=cv2.INTER_AREA))
            phim = phim_tm.doc(0.0)
        else:
            cv2.imshow(ten_cs, hien)
            phim = cv2.waitKey(1) & 0xFF
        if phim in (ord('q'), 27):
            break
        if phim != ord(' '):
            continue
        # Gom --khung_tb khung, trung binh tung goc theo id
        gom = {}
        for _ in range(a.khung_tb):
            ok, kh = cap.read()
            if not ok:
                continue
            g2, i2 = bo_do.do(cv2.cvtColor(kh, cv2.COLOR_BGR2GRAY))
            if g2 is None:
                continue
            for i, p in zip(i2, g2):
                gom.setdefault(int(i), []).append(p)
        ids_tb = sorted(i for i, v in gom.items() if len(v) >= max(2, a.khung_tb // 2))
        if len(ids_tb) < a.goc_min:
            print(f'  Lan do bi bo: chi on dinh {len(ids_tb)} goc')
            continue
        anh = np.array([np.mean(gom[i], axis=0) for i in ids_tb], np.float64)
        obj = bo_do.goc_3d[ids_tb].astype(np.float64)
        cac_tam = []
        for f, K, D in bo:
            _, rv, tv = cv2.solvePnP(obj, anh, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
            R = cv2.Rodrigues(rv)[0]
            cac_tam.append(R @ tam + tv.ravel())
        lan.append(cac_tam)
        print(f'\n  Lan do {len(lan)} ({len(ids_tb)} goc):')
        for j, (f, K, D) in enumerate(bo):
            c = cac_tam[j] * 1000
            dong = f'    [{j + 1}] tam bang cach camera {np.linalg.norm(c):7.1f} mm (z {c[2]:7.1f})'
            if len(lan) >= 2:
                buoc = np.linalg.norm(lan[-1][j] - lan[-2][j]) * 1000
                tong = np.linalg.norm(lan[-1][j] - lan[0][j]) * 1000
                dong += f' | so voi lan truoc {buoc:6.1f} mm | so voi lan 1 {tong:6.1f} mm'
            print(dong)
    cap.release()
    if phim_tm:
        phim_tm.tra_lai()
    else:
        cv2.destroyAllWindows()
    if len(lan) >= 2:
        print('\nTom tat (buoc dung 100 mm thi phai ra 100 ± 1 mm):')
        for j, (f, K, D) in enumerate(bo):
            buoc = [np.linalg.norm(lan[i][j] - lan[i - 1][j]) * 1000 for i in range(1, len(lan))]
            print(f'  [{j + 1}] {os.path.basename(os.path.dirname(f))}: cac buoc ' + ', '.join(f'{b:.1f}' for b in buoc))


def main():
    ap = argparse.ArgumentParser(description='Hieu chuan noi tham camera bang bang ChArUco 7x5')
    ap.add_argument('--dev', default='/dev/video0', help='thiet bi camera (Windows: 0, 1, ...)')
    ap.add_argument('--rong', type=int, default=1280)
    ap.add_argument('--cao', type=int, default=720)
    ap.add_argument('--fps', type=int, default=15)
    ap.add_argument('--o_mm', type=float, default=18.0, help='canh o do THAT sau khi in (vung o 126 mm / 7)')
    ap.add_argument('--marker_mm', type=float, default=13.0, help='canh marker do that')
    ap.add_argument('--vung_rong_mm', type=float, default=0.0,
                    help='(25/12) chieu NGANG vung o do that (thiet ke 126). Khac thiet ke thi bu lech ti le may in')
    ap.add_argument('--vung_cao_mm', type=float, default=0.0, help='(25/12) chieu DOC vung o do that (thiet ke 90)')
    ap.add_argument('--so_anh', type=int, default=40, help='so anh muc tieu')
    ap.add_argument('--goc_min', type=int, default=12, help='so goc o toi thieu de nhan 1 anh (toi da 24)')
    ap.add_argument('--net_min', type=float, default=60.0, help='do net toi thieu (phuong sai Laplacian)')
    ap.add_argument('--hien', type=float, default=0.75, help='ti le cua so xem (VNC cham thi giam, vd 0.5)')
    ap.add_argument('--web', type=int, default=-1,
                    help='cong xem anh qua trinh duyet. -1: tu chon (khong co DISPLAY thi 8080), 0: luon cua so')
    ap.add_argument('--k3', action='store_true', help='giai ca k3 (mac dinh co dinh k3 = 0 nhu file cu)')
    ap.add_argument('--fx_bang_fy', action='store_true',
                    help='(25/12) ep fx = fy (diem anh vuong). Dung khi fx, fy lech nhau qua do lech chuan')
    ap.add_argument('--kiem', nargs='*', default=None,
                    help='(25/12) KIEM TRA DOI 100 mm: so sanh cac file noi tham. Khong ghi ten file thi lay file '
                         'moi nhat ~/calib_noi_tham_*/astra_rgb_calibration.yaml va file --so_sanh')
    ap.add_argument('--khung_tb', type=int, default=10, help='(--kiem) so khung trung binh moi lan do')
    ap.add_argument('--khong_loai', action='store_true', help='khong tu loai anh sai so cao')
    ap.add_argument('--anh', default='', help='thu muc anh da chup: tinh lai, khong mo camera')
    ap.add_argument('--ra', default='', help='thu muc luu anh (mac dinh ~/calib_noi_tham_<ngay gio>)')
    ap.add_argument('--so_sanh', default='~/ros2_ws/src/amm_vision/config/astra_rgb_calibration.yaml',
                    help='file noi tham cu de so sanh')
    a = ap.parse_args()

    print(f'OpenCV {cv2.__version__} ({"API >= 4.7" if API_MOI else "API cu 4.6"})')
    sx = a.vung_rong_mm / (SO_O_NGANG * a.o_mm) if a.vung_rong_mm > 0 else 1.0
    sy = a.vung_cao_mm / (SO_O_DOC * a.o_mm) if a.vung_cao_mm > 0 else 1.0
    if sx != 1.0 or sy != 1.0:
        print(f'Bu ti le may in: ngang x{sx:.4f}, doc x{sy:.4f} (lech ngang / doc {(sx / sy - 1) * 100:+.2f} %)')
    bo_do = BoDoBang(a.o_mm / 1000.0, a.marker_mm / 1000.0, sx, sy)
    mau = []                                   # (goc, ids, ten anh)
    if a.kiem is not None:
        kiem_doi_100(a, bo_do)
        return

    if a.anh:
        # Tinh lai tu anh da luu
        thu_muc = os.path.expanduser(a.anh)
        ds = sorted(glob.glob(os.path.join(thu_muc, 'anh_*.png')))
        if not ds:
            sys.exit(f'Khong co anh_*.png trong {thu_muc}')
        kich_thuoc = None
        for f in ds:
            xam = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            kich_thuoc = (xam.shape[1], xam.shape[0])
            g, ids = bo_do.do(xam)
            if g is not None and len(ids) >= a.goc_min:
                mau.append((g, ids, os.path.basename(f)))
            else:
                print(f'  Bo {os.path.basename(f)}: chi thay {0 if ids is None else len(ids)} goc')
        print(f'Doc {len(ds)} anh, dung duoc {len(mau)}')
    else:
        thu_muc = os.path.expanduser(a.ra or f'~/calib_noi_tham_{datetime.datetime.now():%m%d_%H%M}')
        os.makedirs(thu_muc, exist_ok=True)
        cap = mo_camera(a.dev, a.rong, a.cao, a.fps)
        kich_thuoc = (a.rong, a.cao)
        ten_cs = 'Noi tham: Space chup | u xoa | Enter tinh | q thoat'
        cong = a.web if a.web >= 0 else (0 if os.environ.get('DISPLAY') or not sys.platform.startswith('linux')
                                         else 8080)
        web = phim_tm = None
        if cong:
            web, phim_tm = XemWeb(cong), PhimTerminal()
            import atexit
            atexit.register(phim_tm.tra_lai)          # Ctrl+C hay loi giua chung van tra terminal ve binh thuong
        else:
            cv2.namedWindow(ten_cs, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(ten_cs, int(a.rong * a.hien), int(a.cao * a.hien))
        print(f'Luu anh vao {thu_muc}. Space de chup, Enter khi du {a.so_anh} anh.')
        thong_bao, han_tb = '', 0
        while True:
            ok, khung = cap.read()
            if not ok:
                print('Mat khung camera, thu lai ...')
                continue
            xam = cv2.cvtColor(khung, cv2.COLOR_BGR2GRAY)
            g, ids = bo_do.do(xam)
            n_goc = 0 if ids is None else len(ids)
            hien = khung.copy()
            o_phu, o_tong = ve_luoi_phu(hien, [m[0] for m in mau])
            if g is not None:
                for p in g:
                    cv2.circle(hien, (int(p[0]), int(p[1])), 5, (0, 255, 255), 2)
            mau_chu = (0, 255, 0) if n_goc >= a.goc_min else (0, 0, 255)
            cv2.putText(hien, f'Anh {len(mau)}/{a.so_anh}   Goc thay: {n_goc}/24   Vung phu: {o_phu}/{o_tong}',
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, mau_chu, 2)
            if thong_bao and cv2.getTickCount() < han_tb:
                cv2.putText(hien, thong_bao, (20, 85), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
            if web:
                web.gui(cv2.resize(hien, None, fx=a.hien, fy=a.hien, interpolation=cv2.INTER_AREA))
                phim = phim_tm.doc(0.0)
            else:
                cv2.imshow(ten_cs, hien)
                phim = cv2.waitKey(1) & 0xFF
            han = cv2.getTickCount() + 2 * cv2.getTickFrequency()
            if phim == ord(' '):
                net = do_net(xam)
                if n_goc < a.goc_min:
                    thong_bao, han_tb = f'BO: chi thay {n_goc} goc (can >= {a.goc_min})', han
                elif net < a.net_min:
                    thong_bao, han_tb = f'BO: anh nhoe (do net {net:.0f} < {a.net_min:.0f}), giu yen bang', han
                else:
                    ten = f'anh_{len(mau) + 1:02d}.png'
                    cv2.imwrite(os.path.join(thu_muc, ten), khung)
                    mau.append((g, ids, ten))
                    thong_bao, han_tb = f'Da chup {ten}: {n_goc} goc, do net {net:.0f}', han
                    print(f'  {ten}: {n_goc} goc, do net {net:.0f}')
                    if len(mau) == a.so_anh:
                        print(f'  Du {a.so_anh} anh. Bam Enter de tinh (hoac chup them).')
            elif phim == ord('u') and mau:
                g0, i0, ten = mau.pop()
                try:
                    os.remove(os.path.join(thu_muc, ten))
                except OSError:
                    pass
                thong_bao, han_tb = f'Da xoa {ten}', han
                print(f'  Xoa {ten}')
            elif phim in (13, 10):
                if len(mau) < 10:
                    thong_bao, han_tb = f'Can it nhat 10 anh (dang co {len(mau)})', han
                    continue
                break
            elif phim in (ord('q'), 27):
                print('Thoat, khong tinh. Anh da chup van con trong', thu_muc)
                cap.release()
                if phim_tm:
                    phim_tm.tra_lai()
                else:
                    cv2.destroyAllWindows()
                return
        cap.release()
        if phim_tm:
            phim_tm.tra_lai()
        else:
            cv2.destroyAllWindows()

    if len(mau) < 10:
        sys.exit(f'Chi co {len(mau)} anh dung duoc, can it nhat 10')
    if len(mau) < a.so_anh:
        print(f'CANH BAO: chi {len(mau)} anh (muc tieu {a.so_anh}), ket qua kem tin cay hon')

    print(f'\nDang giai noi tham tu {len(mau)} anh ...')
    rms, K, D, sd, loi, ds, bo, _, _ = giai(bo_do, mau, kich_thuoc, a.k3, not a.khong_loai, a.fx_bang_fy)
    if bo:
        print(f'Da loai {len(bo)} anh sai so cao: {", ".join(bo)}')
    w, h = kich_thuoc
    P, _ = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 0.0, (w, h))
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    d = D.ravel()

    print('\n================ KET QUA NOI THAM ================')
    print(f'So anh dung: {len(ds)}   Sai so tai chieu RMS: {rms:.3f} px   (tot: < 0.5 px)')
    print(f'fx = {fx:9.3f} ' + ('(= fy, ep diem anh vuong)' if a.fx_bang_fy else f'± {sd[0]:.3f} px'))
    print(f'fy = {fy:9.3f} ± {sd[1]:.3f} px')
    print(f'cx = {cx:9.3f} ± {sd[2]:.3f} px')
    print(f'cy = {cy:9.3f} ± {sd[3]:.3f} px')
    ten_d = ['k1', 'k2', 'p1', 'p2', 'k3']
    for i in range(5):
        co_dinh = ' (co dinh)' if i == 4 and not a.k3 else f' ± {sd[4 + i]:.5f}'
        print(f'{ten_d[i]} = {d[i]: .6f}{co_dinh}')
    print('K =\n', np.array2string(K, precision=3, suppress_small=True))
    print('D =', np.array2string(d[:5], precision=6))
    print(f'Sai so tung anh (px): nho nhat {loi.min():.3f}, trung vi {np.median(loi):.3f}, lon nhat {loi.max():.3f}')
    xau = sorted(zip(loi, [m[2] for m in ds]), reverse=True)[:3]
    print('  3 anh sai so lon nhat:', ', '.join(f'{t} {e:.2f}' for e, t in xau))

    K_cu, D_cu = doc_noi_tham_cu(a.so_sanh)
    if K_cu is not None:
        print('\nSo voi file cu:')
        print(f'  fx {K_cu[0, 0]:.2f} → {fx:.2f} ({(fx / K_cu[0, 0] - 1) * 100:+.2f} %)'
              f'   fy {K_cu[1, 1]:.2f} → {fy:.2f} ({(fy / K_cu[1, 1] - 1) * 100:+.2f} %)')
        print(f'  cx {K_cu[0, 2]:.2f} → {cx:.2f} ({cx - K_cu[0, 2]:+.2f} px)'
              f'   cy {K_cu[1, 2]:.2f} → {cy:.2f} ({cy - K_cu[1, 2]:+.2f} px)')
        print(f'  Doi tieu cu 1 % thi do sau sai khoang 1 % (khoang 1,7 mm o vi tri gap, hop cach camera 170 mm)')

    ra = os.path.join(thu_muc, 'astra_rgb_calibration.yaml')
    ghi_chu = (f'# Thong so noi cua kenh anh mau Orbbec Astra Pro, do phan giai {w}x{h}.\n'
               f'# Hieu chinh ngay {datetime.date.today()} bang calib_noi_tham.py: bang ChArUco 7x5,\n'
               f'# o {a.o_mm:.2f} mm, marker {a.marker_mm:.2f} mm, DICT_5X5_100. {len(ds)} anh'
               f'{f", loai {len(bo)} anh" if bo else ""}, RMS = {rms:.3f} px.\n'
               f'# k3 {"duoc giai" if a.k3 else "co dinh 0"}{", fx = fy" if a.fx_bang_fy else ""}. CHI DUNG CHO {w}x{h}.\n'
               f'# camera_name phai trung voi tham so camera_name cua usb_cam.\n')
    ghi_yaml(ra, K, D, P, w, h, ghi_chu)
    print(f'\nDa ghi {ra}')
    print('Chua thay file cua nhom. Kiem tra (thu doi bang 100 mm) truoc, roi moi chep de:')
    print(f'  cp {ra} ~/ros2_ws/src/amm_vision/config/astra_rgb_calibration.yaml')


if __name__ == '__main__':
    main()
