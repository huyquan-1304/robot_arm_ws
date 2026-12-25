#!/usr/bin/env python3
"""Loi thi giac cho DOCK (khong import rclpy, test duoc khong can ROS).

Mot lan do marker cho ca hai loai:
  - Marker TRAM dan o mat dung phia truoc be. Hai kieu (tham so station_pairs):
      1 marker giua be  'A:10;B:12'        (dang dung tu 05/12/2026, marker 60 mm)
      2 marker trai/phai 'A:10,11;B:12,13' (goc be chinh xac hon, xem ghi chu TRAM ben duoi)
  - Marker HOP  (canh 28.5 mm, ID trong object_table.yaml cua amm_vision: 0, 1, 2).
Buoc do marker (detectMarkers) khong phu thuoc co marker. Co marker chi dung o buoc tinh vi tri,
nen do MOT lan roi tinh vi tri theo dung co cua tung ID.

Dung lai loi cua nhom (amm_vision): ArucoDetector (do + tinh vi tri IPPE_SQUARE + du phong
ITERATIVE + co nhap nhang), MarkerIdFilter (whitelist + N khung lien tiep), CameraModel.
Khong sua gi trong amm_vision.

CAT ANH (roi_top): chi xu ly tu hang roi_top xuong day anh. Marker tram (cao 13.5 cm) va marker hop
(tam cao khoang 19.5 cm, camera 18.67 cm) deu khong len toi phan tren anh. Ma tran camera duoc doi
cy -= roi_top, nen vi tri tinh ra van dung nhu tren anh day du.

HE TOA DO
  cam  : camera_optical_frame (z ra truoc, x sang phai, y xuong)
  arm  : he tay may cua m6_track ('world' URDF tay may): goc o SAN duoi truc J1, x ra truoc, y trai, z len
  base : base_footprint cua xe = arm + (j1_x, j1_y, 0). Gia thiet truc x tay may song song truc x xe
Ngoai tham camera lay theo mot trong hai nguon:
  calib: mo hinh A (Kabsch) do m6_track.py calib-solve giai: p_arm = R p_cam + t (9 diem, sai so 2.1 mm)
  urdf : TF base_footprint <- camera_optical_frame tu URDF xe (so CAD)

TRAM kieu 1 marker: tam mat be = tam marker. Goc be = phap tuyen marker. Khi nhap nhang thi chon nghiem
PnP cho goc nho hon (xem single_marker_yaw). Anh tong hop 30 cm: sai goc 0.5 den 1.5 do (marker 40 mm).
TRAM kieu 2 marker: tam mat be = trung diem 2 tam marker. Goc be = huong doan noi 2 tam marker
(dai 20 cm). Anh tong hop 30 cm: sai goc duoi 0.3 do. Khong bi nhap nhang huong (aruco_detector.py cua nhom).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from amm_vision.aruco_detector import ArucoDetector, MarkerDetection
from amm_vision.camera_model import CameraModel
from amm_vision.marker_id_filter import MarkerIdFilter

# Mep truoc tam lidar (URDF lidar_plate_x_max). Khe ho bao cao = tam mat be x - so nay
LIDAR_PLATE_X = 0.2147


@dataclass
class StationPair:
    name: str
    left_id: int      # marker ben TRAI khi nhin tu xe (kieu 1 marker: chinh marker do)
    right_id: int     # marker ben PHAI (kieu 1 marker: trung left_id)
    spacing_m: float = 0.20   # khoang cach 2 tam marker (do bang thuoc sau khi dan)

    @property
    def single(self) -> bool:
        return self.left_id == self.right_id


def parse_pairs(text: str, spacing_m: float = 0.20) -> List[StationPair]:
    """'A:10;B:12' (1 marker giua be) hoac 'A:10,11;B:12,13' (2 marker trai, phai)."""
    out = []
    for part in text.split(';'):
        part = part.strip()
        if not part:
            continue
        name, ids = part.split(':')
        vals = [int(v) for v in ids.split(',')]
        left, right = (vals[0], vals[0]) if len(vals) == 1 else (vals[0], vals[1])
        out.append(StationPair(name.strip(), left, right, spacing_m))
    return out


class Extrinsic:
    """Bien doi diem va vector tu khung camera sang he tay may (arm) va he xe (base)."""

    def __init__(self, R_arm_cam: np.ndarray, t_arm_cam: np.ndarray, j1_xy: Tuple[float, float], source: str,
                 bu_cao: Optional[dict] = None):
        self.R = np.asarray(R_arm_cam, float).reshape(3, 3)
        self.t = np.asarray(t_arm_cam, float).reshape(3)
        self.j1 = np.array([j1_xy[0], j1_xy[1], 0.0])
        self.source = source
        # 25/12/2026: bu theo do cao CHO HOP (calib_2_muc.py giai): x += kx (z - z_ref), y += ky (z - z_ref).
        # Phan loi tay (co khi, IK) doi theo do cao ma phep bien doi cung khong theo duoc. Khong co: khong bu.
        self.bu = None
        if bu_cao:
            self.bu = (float(bu_cao.get('kx', 0.0)), float(bu_cao.get('ky', 0.0)), float(bu_cao.get('z_ref', 0.16)))

    @classmethod
    def from_calib(cls, model_a: dict, j1_xy, bu_cao: Optional[dict] = None) -> 'Extrinsic':
        return cls(np.array(model_a['R'], float), np.array(model_a['t'], float), j1_xy, 'calib', bu_cao)

    def bu_hop(self, p_arm) -> np.ndarray:
        """Vi tri marker HOP sau bu theo do cao (chi dung cho hop, khong cho marker tram)."""
        p = np.asarray(p_arm, float).copy()
        if self.bu is not None:
            kx, ky, zr = self.bu
            p[0] += kx * (p[2] - zr)
            p[1] += ky * (p[2] - zr)
        return p

    @classmethod
    def from_base_tf(cls, R_base_cam, t_base_cam, j1_xy) -> 'Extrinsic':
        # arm = base - j1 (cung huong)
        t = np.asarray(t_base_cam, float).reshape(3) - np.array([j1_xy[0], j1_xy[1], 0.0])
        return cls(np.asarray(R_base_cam, float), t, j1_xy, 'urdf')

    def point_arm(self, p_cam) -> np.ndarray:
        return self.R @ np.asarray(p_cam, float).reshape(3) + self.t

    def vec_arm(self, v_cam) -> np.ndarray:
        return self.R @ np.asarray(v_cam, float).reshape(3)

    def arm_to_base(self, p_arm) -> np.ndarray:
        return np.asarray(p_arm, float) + self.j1

    def camera_yaw_deg(self) -> float:
        """Huong nhin cua camera (truc z quang hoc) so voi truc x tay may, do. Duong = lech trai."""
        z = self.R[:, 2]
        return math.degrees(math.atan2(z[1], z[0]))

    def camera_pitch_deg(self) -> float:
        """Goc chuc xuong cua camera, do. Duong = nhin xuong."""
        z = self.R[:, 2]
        return math.degrees(math.atan2(-z[2], math.hypot(z[0], z[1])))


@dataclass
class MarkerObs:
    """Mot marker sau khi tinh vi tri, quy ve he tay may."""
    marker_id: int
    kind: str                     # 'tram' | 'hop'
    p_arm: np.ndarray             # tam marker, he tay may (m)
    n_arm: np.ndarray             # phap tuyen mat marker HUONG VE camera, he tay may
    n_alt_arm: Optional[np.ndarray]   # phap tuyen cua nghiem PnP thu hai (neu co)
    dist_m: float
    reproj_px: Optional[float]
    ambiguous: bool
    side_px: float


@dataclass
class StationObs:
    name: str
    both: bool                    # kieu 2 marker: thay du ca 2. Kieu 1 marker: luon False
    center_arm: np.ndarray        # tam mat be (giua 2 marker), he tay may
    yaw_rad: float                # goc xe phai xoay de vuong goc voi be (0 = dang vuong goc, duong = xoay trai)
    spacing_m: Optional[float]    # khoang cach 2 tam marker do duoc (kiem tra cheo voi thuoc)
    ids: Tuple[int, ...]
    ambiguous: bool = False       # goc lay tu 1 marker dang nhap nhang huong (kem tin cay)
    yaw_alt_rad: Optional[float] = None   # nghiem goc con lai khi nhap nhang (dock_cam chon theo huong da biet)


@dataclass
class BoxObs:
    marker_id: int
    center_arm: np.ndarray        # tam hop (xy) he tay may
    face_rad: float               # goc xoay mat hop (0 = mat marker vuong goc truc x tay may)
    marker_arm: np.ndarray
    ambiguous: bool
    dist_m: float


@dataclass
class FrameResult:
    markers: List[MarkerObs] = field(default_factory=list)
    stations: List[StationObs] = field(default_factory=list)
    boxes: List[BoxObs] = field(default_factory=list)
    unknown_ids: List[int] = field(default_factory=list)
    t_ms: float = 0.0


def box_pose(m_xy, n_xy, depth_m):
    """Tam hop va goc mat hop tu tam marker va phap tuyen (ngang) huong ve robot.
    Cung cong thuc voi box_pose() trong m6_track.py cua nhom (de tam hop xe tinh = tam hop tay tinh)."""
    n = np.asarray(n_xy, float)
    n = n / max(float(np.linalg.norm(n)), 1e-9)
    face = math.atan2(-n[1], -n[0])
    center = np.asarray(m_xy, float) - n * depth_m / 2.0
    return center, face


class DockVision:
    """Do marker tram va marker hop trong mot khung anh xam (da cat tu hang roi_top)."""

    def __init__(self, K: np.ndarray, D: np.ndarray, image_size: Tuple[int, int], roi_top: int,
                 extrinsic: Extrinsic, pairs: Sequence[StationPair], box_ids: Sequence[int],
                 station_marker_m: float = 0.040, box_marker_m: float = 0.0285,
                 box_depth_m: float = 0.060, confirm_frames: int = 3):
        self.roi_top = int(roi_top)
        K_roi = np.array(K, float).reshape(3, 3).copy()
        K_roi[1, 2] -= self.roi_top
        w, h = image_size
        cam = CameraModel(K_roi, np.asarray(D, float).reshape(1, -1), (int(w), int(h) - self.roi_top))
        self.image_size = (int(w), int(h))
        self.ext = extrinsic
        self.pairs = list(pairs)
        self.station_ids = {p.left_id for p in self.pairs} | {p.right_id for p in self.pairs}
        self.box_ids = set(int(i) for i in box_ids)
        if self.station_ids & self.box_ids:
            raise ValueError(f'ID tram trung ID hop: {sorted(self.station_ids & self.box_ids)}')
        # Hai bo tinh vi tri cung mot camera, khac co marker. Bo tram kiem luon viec do marker.
        self.det_station = ArucoDetector(station_marker_m, cam)
        self.det_box = ArucoDetector(box_marker_m, cam)
        self.box_depth_m = float(box_depth_m)
        self.filter = MarkerIdFilter(self.station_ids | self.box_ids, confirm_frames)

    # ------------------------------------------------------------------
    def gray_from_rgb(self, img: np.ndarray, encoding: str = 'rgb8') -> np.ndarray:
        """Anh day du (h, w, 3) -> anh xam da cat. Cat truoc roi moi doi xam."""
        roi = img[self.roi_top:]
        if encoding == 'mono8':
            return roi if roi.ndim == 2 else roi[:, :, 0]
        code = cv2.COLOR_RGB2GRAY if encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(np.ascontiguousarray(roi), code)

    def process(self, gray_roi: np.ndarray) -> FrameResult:
        t0 = cv2.getTickCount()
        res = FrameResult()
        dets = self.det_station.detect(gray_roi, estimate_pose=False)
        filt = self.filter.update(dets)
        res.unknown_ids = list(filt.unknown_ids)
        for det in filt.confirmed:
            obs = self._pose(det)
            if obs is not None:
                res.markers.append(obs)
        res.stations = self._stations(res.markers)
        res.boxes = self._boxes(res.markers)
        res.t_ms = (cv2.getTickCount() - t0) * 1000.0 / cv2.getTickFrequency()
        return res

    # ------------------------------------------------------------------
    def _pose(self, det: MarkerDetection) -> Optional[MarkerObs]:
        is_station = det.marker_id in self.station_ids
        # _estimate_pose la ham noi bo cua ArucoDetector (nhom). Goi truc tiep de dung DUNG logic
        # IPPE_SQUARE + du phong ITERATIVE + co nhap nhang, chi khac co marker.
        (self.det_station if is_station else self.det_box)._estimate_pose(det)
        if det.tvec is None:
            return None
        p_cam = det.tvec.reshape(3)
        R_cm, _ = cv2.Rodrigues(det.rvec)
        n_cam = R_cm[:, 2]
        if float(n_cam @ p_cam) > 0:     # phap tuyen phai huong VE camera
            n_cam = -n_cam
        n_alt = None
        if det.rvec_alt is not None:
            R_alt, _ = cv2.Rodrigues(det.rvec_alt)
            n_alt = R_alt[:, 2]
            if float(n_alt @ p_cam) > 0:
                n_alt = -n_alt
            n_alt = self.ext.vec_arm(n_alt)
        return MarkerObs(det.marker_id, 'tram' if is_station else 'hop',
                         self.ext.point_arm(p_cam), self.ext.vec_arm(n_cam), n_alt,
                         float(np.linalg.norm(p_cam)), det.reproj_error_px, det.is_ambiguous, det.side_px)

    def _stations(self, markers: List[MarkerObs]) -> List[StationObs]:
        by_id: Dict[int, MarkerObs] = {}
        for m in markers:
            if m.kind == 'tram':
                # Mot ID tram chi co mot marker. Neu thay 2 (doc nham), lay cai gan nhat
                if m.marker_id not in by_id or m.dist_m < by_id[m.marker_id].dist_m:
                    by_id[m.marker_id] = m
        out = []
        for pr in self.pairs:
            if pr.single:
                m = by_id.get(pr.left_id)
                if m is not None:
                    yaw, alt = self.single_marker_yaw_pair(m)
                    out.append(StationObs(pr.name, False, m.p_arm.copy(), yaw, None, (m.marker_id,), m.ambiguous, alt))
                continue
            L, Rm = by_id.get(pr.left_id), by_id.get(pr.right_id)
            if L is not None and Rm is not None:
                v = L.p_arm[:2] - Rm.p_arm[:2]            # tu marker phai sang marker trai
                yaw = math.atan2(-v[0], v[1])             # huong xe can quay toi, 0 = vuong goc
                c = (L.p_arm + Rm.p_arm) / 2.0
                out.append(StationObs(pr.name, True, c, yaw, float(np.linalg.norm(v)), (pr.left_id, pr.right_id)))
            elif L is not None or Rm is not None:
                # Chi thay mot marker: goc lay tu phap tuyen cua chinh no (kem tin cay hon),
                # tam be suy ra bang cach di doc mat be them nua khoang cach 2 marker
                m = L if L is not None else Rm
                yaw = self.single_marker_yaw(m)
                tang_left = np.array([-math.sin(yaw), math.cos(yaw)])   # huong sang trai doc mat be
                sign = -1.0 if m is L else 1.0
                c = m.p_arm.copy()
                c[:2] = m.p_arm[:2] + sign * tang_left * pr.spacing_m / 2.0
                out.append(StationObs(pr.name, False, c, yaw, None, (m.marker_id,), m.ambiguous))
        return out

    @staticmethod
    def single_marker_yaw_pair(m: MarkerObs) -> Tuple[float, Optional[float]]:
        """(goc chon, goc con lai). Goc con lai chi co khi nhap nhang. Hai nghiem PnP cua MOT marker gan nhu
        doi xung qua tia nhin: xe lech 6 do so voi be thi 2 nghiem la khoang +6 va -6 do, chon theo |goc|
        nho hon chi la tung dong xu (do tren xe 05/12/2026: xe lac qua lai o tram A). Nen dua ca 2 ra,
        dock_cam chon nghiem gan huong be da biet (khung odom)."""
        yaw = DockVision.single_marker_yaw(m)
        if not (m.ambiguous and m.n_alt_arm is not None):
            return yaw, None
        a = math.atan2(-m.n_arm[1], -m.n_arm[0])
        b = math.atan2(-m.n_alt_arm[1], -m.n_alt_arm[0])
        return yaw, (b if yaw == a else a)

    @staticmethod
    def single_marker_yaw(m: MarkerObs) -> float:
        """Goc be tu phap tuyen MOT marker. Khi nhap nhang (hai nghiem PnP gan bang nhau), chon nghiem
        cho goc nho hon: be luon dat gan vuong goc voi xe (|goc| vai do), con nghiem sai thuong lech
        lon (nhom do duoc 39 do). Gioi han: be lech that qua lon thi cach chon nay co the sai."""
        def yaw_of(n):
            return math.atan2(-n[1], -n[0])
        yaw = yaw_of(m.n_arm)
        if m.ambiguous and m.n_alt_arm is not None:
            alt = yaw_of(m.n_alt_arm)
            if abs(alt) < abs(yaw):
                yaw = alt
        return yaw

    def _boxes(self, markers: List[MarkerObs]) -> List[BoxObs]:
        out = []
        for m in markers:
            if m.kind != 'hop':
                continue
            pa = self.ext.bu_hop(m.p_arm)          # 25/12: bu theo do cao (neu co bu_cao trong file calib)
            center, face = box_pose(pa[:2], m.n_arm[:2], self.box_depth_m)
            out.append(BoxObs(m.marker_id, center, face, pa, m.ambiguous, m.dist_m))
        return out


def frame_to_dict(res: FrameResult, ext: Extrinsic) -> dict:
    """Ket qua mot khung -> dict (JSON). Toa do m, goc do."""
    def r(v, k=4):
        return round(float(v), k)
    tram = []
    for s in res.stations:
        cb = ext.arm_to_base(s.center_arm)
        tram.append({'ten': s.name, 'du_2': s.both, 'ids': list(s.ids), 'mot_marker': len(s.ids) == 1,
                     'nhap_nhang': bool(s.ambiguous),
                     'yaw_alt_deg': None if s.yaw_alt_rad is None else r(math.degrees(s.yaw_alt_rad), 2),
                     'x': r(cb[0]), 'y': r(cb[1]), 'z': r(cb[2]),
                     'yaw_deg': r(math.degrees(s.yaw_rad), 2),
                     'khe_lidar_m': r(cb[0] - LIDAR_PLATE_X),
                     'cach_2_marker_m': None if s.spacing_m is None else r(s.spacing_m)})
    hop = []
    for b in res.boxes:
        cb = ext.arm_to_base(np.array([b.center_arm[0], b.center_arm[1], 0.0]))
        hop.append({'id': b.marker_id, 'x_j1': r(b.center_arm[0]), 'y_j1': r(b.center_arm[1]), 'z': r(b.marker_arm[2]),
                    'x': r(cb[0]), 'y': r(cb[1]), 'xoay_deg': r(math.degrees(b.face_rad), 1),
                    'nhap_nhang': bool(b.ambiguous), 'kc_m': r(b.dist_m, 3)})
    mk = [{'id': m.marker_id, 'loai': m.kind, 'x_j1': r(m.p_arm[0]), 'y_j1': r(m.p_arm[1]), 'z': r(m.p_arm[2]),
           'kc_m': r(m.dist_m, 3), 'reproj_px': None if m.reproj_px is None else r(m.reproj_px, 2),
           'canh_px': r(m.side_px, 1), 'nhap_nhang': bool(m.ambiguous)} for m in res.markers]
    return {'ngoai_tham': ext.source, 'tram': tram, 'hop': hop, 'marker': mk,
            'id_la': res.unknown_ids, 't_ms': r(res.t_ms, 1)}
