"""Tinh vi tri tram tu 2 diem click tren ban do (dung cho station_save.py --rviz). Khong phu thuoc ROS.

  p1: diem click TREN TRU (vat o tram)          p2: diem click PHIA XE SE DUNG
  1. Do tren tia p2 → p1 tim o CO VAT dau tien = MAT TRU (buoc 5 mm, ban do o 5 cm nen sai so ±2.5 cm).
  2. Lay cac o bien cua tru quanh mat (ban kinh 12 cm), khop duong thang (PCA) → phap tuyen mat tru.
     Huong xe = phap tuyen (vuong goc mat tru) neu lech huong click <= 30°, khong thi giu huong click.
  3. Tam xe = mat tru − (gap + front) · huong. front = mui xe tinh tu tam (safety_zones.yaml, 0.22 m).
  4. Kiem tra khoang trong: tam xe toi vat gan nhat (de xoay), diem cho va diem lui (de Nav2 toi duoc).
"""

import math

import numpy as np


class Grid:
    """Ban do chiem cho: data[row, col], row 0 = y nho nhat (thu tu OccupancyGrid)."""

    def __init__(self, data, res, ox, oy):
        self.d = np.asarray(data, dtype=np.int16)
        self.res, self.ox, self.oy = res, ox, oy
        self.h, self.w = self.d.shape

    def rc(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def occ(self, x, y):
        r, c = self.rc(x, y)
        if not (0 <= r < self.h and 0 <= c < self.w):
            return True
        return self.d[r, c] >= 50

    def free(self, x, y):
        r, c = self.rc(x, y)
        return 0 <= r < self.h and 0 <= c < self.w and 0 <= self.d[r, c] < 50

    def nearest_occ(self, x, y, radius=1.0):
        """Khoang cach tu (x, y) toi tam o co vat gan nhat trong ban kinh radius (m)."""
        r0, c0 = self.rc(x, y)
        n = int(radius / self.res) + 1
        rs, cs = slice(max(0, r0 - n), min(self.h, r0 + n + 1)), slice(max(0, c0 - n), min(self.w, c0 + n + 1))
        rr, cc = np.nonzero(self.d[rs, cs] >= 50)
        if rr.size == 0:
            return float('inf')
        xs = self.ox + (cc + cs.start + 0.5) * self.res
        ys = self.oy + (rr + rs.start + 0.5) * self.res
        return float(np.min(np.hypot(xs - x, ys - y)))


def face_normal(g, fx, fy, d, radius=0.12):
    """Phap tuyen mat tru tai (fx, fy) tu cac o bien (co vat, ke o trong). Huong vao tru (cung chieu d)."""
    r0, c0 = g.rc(fx, fy)
    n = int(radius / g.res) + 1
    pts = []
    for r in range(max(1, r0 - n), min(g.h - 1, r0 + n + 1)):
        for c in range(max(1, c0 - n), min(g.w - 1, c0 + n + 1)):
            if g.d[r, c] < 50:
                continue
            nb = g.d[r - 1:r + 2, c - 1:c + 2]
            if not np.any((nb >= 0) & (nb < 50)):
                continue
            x, y = g.ox + (c + 0.5) * g.res, g.oy + (r + 0.5) * g.res
            if math.hypot(x - fx, y - fy) <= radius:
                pts.append((x, y))
    if len(pts) < 3:
        return None, len(pts)
    p = np.array(pts) - np.mean(pts, axis=0)
    w, v = np.linalg.eigh(p.T @ p)
    t = v[:, np.argmax(w)]                     # tiep tuyen mat tru
    nrm = np.array([-t[1], t[0]])
    if nrm @ np.asarray(d) < 0:
        nrm = -nrm
    return nrm / np.linalg.norm(nrm), len(pts)


def pick_station(g, p1, p2, gap=0.15, front=0.22, align=True, max_align_deg=30.0):
    d = np.array([p1[0] - p2[0], p1[1] - p2[1]], dtype=float)
    L = float(np.linalg.norm(d))
    if L < 0.05:
        raise ValueError('2 diem click qua gan nhau (< 5 cm)')
    d /= L
    if g.occ(*p2):
        raise ValueError('Diem click thu 2 (phia xe) nam trong vat. Click vao vung trong truoc tru')
    s, step, face = 0.0, 0.005, None
    while s <= L + 0.6:
        x, y = p2[0] + d[0] * s, p2[1] + d[1] * s
        if g.occ(x, y):
            face = (p2[0] + d[0] * (s - step / 2), p2[1] + d[1] * (s - step / 2))
            break
        s += step
    if face is None:
        raise ValueError('Khong tim thay vat tren duong tu diem 2 qua diem 1 (+0.6 m). Click lai dung vao tru')
    heading, note = d.copy(), 'huong theo click'
    nrm, npts = face_normal(g, face[0], face[1], d) if align else (None, 0)
    if nrm is not None:
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(nrm @ d)))))
        if ang <= max_align_deg:
            heading, note = nrm, f'vuong goc mat tru ({npts} o bien, lech click {ang:.1f}°)'
        else:
            note = f'giu huong click (phap tuyen lech {ang:.1f}° > {max_align_deg:.0f}°)'
    cx = face[0] - (gap + front) * heading[0]
    cy = face[1] - (gap + front) * heading[1]
    yaw = math.atan2(heading[1], heading[0])
    return {'x': float(cx), 'y': float(cy), 'yaw': float(yaw), 'face': (float(face[0]), float(face[1])),
            'note': note, 'clear_center': g.nearest_occ(cx, cy)}


def check_points(g, st, approach_pts):
    """Kiem tra cac diem cho / diem lui: (ten, x, y) → [(ten, trong?, khoang cach toi vat)]."""
    out = []
    for name, x, y in approach_pts:
        out.append((name, g.free(x, y), g.nearest_occ(x, y)))
    return out
