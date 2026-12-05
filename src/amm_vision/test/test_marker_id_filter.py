"""Test tự động cho amm_vision.marker_id_filter (D13).

Chạy:  cd src/amm_vision && python3 -m pytest -q

Các test dưới đây không cần ảnh. Bộ lọc chỉ nhìn marker_id, nên dựng
MarkerDetection giả là đủ, và mỗi kịch bản viết được dưới dạng một chuỗi khung.
"""

import os

import numpy as np
import pytest

from amm_vision.aruco_detector import MarkerDetection
from amm_vision.marker_id_filter import MarkerIdFilter
from amm_vision.object_table import ObjectTable

N = 5
ALLOWED = [0, 1, 2]


def det(marker_id: int) -> MarkerDetection:
    """Detection giả, chỉ có ID là có nghĩa."""
    return MarkerDetection(
        marker_id=marker_id,
        corners=np.zeros((4, 2), np.float32),
        center=(0.0, 0.0),
        side_px=100.0,
    )


def run(f: MarkerIdFilter, frames):
    """Chạy một chuỗi khung. Mỗi khung là danh sách ID. Trả về kết quả từng khung."""
    return [f.update([det(i) for i in ids]) for ids in frames]


# --------------------------------------------------------------- lớp 1: whitelist
def test_id_la_bi_loai_ngay_ca_khi_on_dinh():
    """ID 17 không có trong bảng thì không bao giờ được xác nhận, dù thấy mãi."""
    f = MarkerIdFilter(ALLOWED, N)
    results = run(f, [[17]] * 20)
    assert all(r.confirmed == [] for r in results)
    assert all(r.unknown_ids == [17] for r in results)
    assert f.unknown_counts[17] == 20


def test_tai_hien_lan_doc_sai_id_17():
    """Tái hiện quan sát 2026-10-10: ID 17 lóe lên một khung giữa ID 0, 1, 2.

    Kết quả mong muốn: ID 17 bị loại và được đếm, ID thật không bị ảnh hưởng.
    """
    f = MarkerIdFilter(ALLOWED, N)
    frames = [[0, 1, 2]] * 6 + [[0, 1, 2, 17]] + [[0, 1, 2]] * 3
    results = run(f, frames)
    assert results[6].confirmed_ids == [0, 1, 2]
    assert results[6].unknown_ids == [17]
    assert 17 not in results[-1].confirmed_ids
    assert f.unknown_total == 1


# --------------------------------------------------------------- lớp 2: N khung
def test_chua_du_n_khung_thi_chua_xac_nhan():
    f = MarkerIdFilter(ALLOWED, N)
    results = run(f, [[1]] * N)
    for k in range(N - 1):
        assert results[k].confirmed == [], f"khung {k + 1} đã xác nhận sớm"
        assert results[k].pending_ids == [1]
    assert results[N - 1].confirmed_ids == [1]
    assert results[N - 1].newly_confirmed_ids == [1]


def test_doc_nham_giua_hai_id_trong_bang_bi_chan():
    """Trường hợp whitelist bỏ lọt: marker 0 đọc nhầm thành 1 trong 2 khung.

    ID 1 có trong bảng nhưng chỉ xuất hiện 2 khung, nên không được xác nhận.
    """
    f = MarkerIdFilter(ALLOWED, N)
    frames = [[0]] * 6 + [[1], [1]] + [[0]] * 6
    results = run(f, frames)
    assert all(1 not in r.confirmed_ids for r in results)
    assert f.short_streak_counts[1] == 1


def test_mat_mot_khung_thi_dem_lai():
    """Quy tắc của phương án B: phải LIỀN NHAU. Mất một khung là đếm lại từ đầu."""
    f = MarkerIdFilter(ALLOWED, N)
    frames = [[2]] * (N - 1) + [[]] + [[2]] * (N - 1)
    results = run(f, frames)
    assert all(r.confirmed == [] for r in results)
    assert f.short_streak_counts[2] == 1


def test_mat_marker_sau_khi_xac_nhan_thi_bao_lost():
    f = MarkerIdFilter(ALLOWED, N)
    results = run(f, [[0]] * N + [[]])
    assert results[-1].confirmed == []
    assert results[-1].lost_ids == [0]
    # Chuỗi đã đủ N rồi mới mất thì KHÔNG tính là chuỗi ngắn
    assert f.short_streak_counts[0] == 0


def test_newly_confirmed_chi_bao_mot_lan():
    f = MarkerIdFilter(ALLOWED, N)
    results = run(f, [[0]] * (N + 5))
    flags = [r.newly_confirmed_ids for r in results]
    assert flags.count([0]) == 1


def test_hai_marker_cung_id_tinh_mot_lan_nhung_tra_ca_hai():
    """Giới hạn đã ghi trong docstring: bộ lọc đếm theo ID, không theo vật."""
    f = MarkerIdFilter(ALLOWED, N)
    results = run(f, [[1, 1]] * N)
    assert len(results[-1].confirmed) == 2
    assert results[-1].confirmed_ids == [1]
    assert f.seen_counts[1] == N


def test_reset_xoa_chuoi_giu_thong_ke():
    f = MarkerIdFilter(ALLOWED, N)
    run(f, [[0]] * N + [[17]])
    f.reset()
    r = f.update([det(0)])
    assert r.confirmed == []
    assert f.unknown_total == 1 and f.frames == N + 2


def test_n_bang_1_la_chi_con_whitelist():
    f = MarkerIdFilter(ALLOWED, confirm_frames=1)
    r = f.update([det(0), det(17)])
    assert r.confirmed_ids == [0]


def test_confirm_frames_khong_hop_le():
    with pytest.raises(ValueError):
        MarkerIdFilter(ALLOWED, confirm_frames=0)


def test_summary_khong_loi_va_co_so_lieu():
    f = MarkerIdFilter(ALLOWED, N)
    run(f, [[0, 17]] * 10)
    s = f.summary()
    assert "ID la" in s and "17" in s and "ID 0" in s


# --------------------------------------------------------------- bảng tra thật
TABLE_PATH = os.path.join(os.path.dirname(__file__), "..", "config", "object_table.yaml")


def test_bang_tra_nam_trong_package_va_doc_duoc():
    """Bảng O2 phải nằm ở src/amm_vision/config để colcon cài kèm.

    Test này bắt lỗi khi ai đó dời bảng đi chỗ khác mà quên sửa node.
    """
    table = ObjectTable.from_yaml(TABLE_PATH)
    assert len(table) > 0
    assert all(0 <= i <= 49 for i in table.ids())


# --------------------------------------------------------------- hiển thị
def test_streak_dem_dung_de_hien_thi():
    f = MarkerIdFilter(ALLOWED, N)
    run(f, [[0]] * 3)
    assert f.streak(0) == 3 and f.streak(1) == 0


def test_ve_overlay_khong_sua_anh_goc_va_dung_mau():
    """Ảnh debug phải là bản sao, và khung marker bị loại phải có màu đỏ."""
    from amm_vision.visualization import RED, GREEN, draw_filter_overlay

    f = MarkerIdFilter(ALLOWED, 1)
    d_ok, d_bad = det(0), det(17)
    d_ok.corners = np.array([[100, 300], [200, 300], [200, 400], [100, 400]], np.float32)
    d_bad.corners = np.array([[600, 300], [700, 300], [700, 400], [600, 400]], np.float32)
    d_ok.center, d_bad.center = (150.0, 350.0), (650.0, 350.0)
    result = f.update([d_ok, d_bad])

    frame = np.full((720, 1280, 3), 200, np.uint8)
    out = draw_filter_overlay(frame, [d_ok, d_bad], result, f)
    assert out.shape == frame.shape
    assert (frame == 200).all(), "ảnh gốc bị vẽ đè"
    assert tuple(out[350, 600]) == RED       # cạnh trái khung ID 17
    assert tuple(out[350, 100]) == GREEN     # cạnh trái khung ID 0
