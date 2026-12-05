"""Test tự động cho amm_vision.aruco_detector.

Chạy:  cd prototype && pytest -v

Vì sao dùng pytest thay vì một script in kết quả ra màn hình: ROS 2 cũng dùng
pytest, nên toàn bộ file này giữ nguyên khi package chuyển sang src/. Lúc đó
chỉ cần `colcon test` là chạy lại được, không phải viết lại bộ kiểm chứng.
"""

import numpy as np
import pytest

from amm_vision.aruco_detector import ArucoDetector
from synthetic import angle_between_deg, make_case, synthetic_camera

import cv2

MARKER_MM = 50.0

# (marker_id, z_mm, dx_mm, dy_mm, rx_deg, ry_deg)
NORMAL_CASES = [
    (1, 300, 50, -30, 20, 0),
    (2, 500, -80, 40, 0, -25),
    (3, 800, 0, 0, 15, 15),
    (5, 400, 30, 20, 3, -2),
]


def _detector(camera):
    return ArucoDetector(marker_length_m=MARKER_MM / 1000.0, camera=camera)


# --------------------------------------------------------------------- phát hiện
def test_phat_hien_dung_id():
    """Marker dựng với ID nào thì phải đọc ra đúng ID đó."""
    for marker_id in (0, 7, 23, 49):
        scene, _, _, camera = make_case(marker_id, 400, 0, 0, 15, 10, MARKER_MM)
        dets = _detector(camera).detect(scene)
        assert len(dets) == 1, f"ID {marker_id}: phát hiện được {len(dets)} marker thay vì 1"
        assert dets[0].marker_id == marker_id


def test_anh_trong_khong_co_marker():
    """Ảnh không có marker phải trả về danh sách rỗng, không được ném lỗi."""
    camera = synthetic_camera()
    blank = np.full((camera.image_size[1], camera.image_size[0], 3), 200, np.uint8)
    assert _detector(camera).detect(blank) == []


def test_khong_co_camera_thi_khong_co_pose():
    """Chưa hiệu chỉnh camera thì vẫn đọc được ID nhưng không được bịa ra pose."""
    scene, _, _, camera = make_case(1, 400, 0, 0, 15, 10, MARKER_MM)
    dets = ArucoDetector(marker_length_m=MARKER_MM / 1000.0, camera=None).detect(scene)
    assert len(dets) == 1
    assert dets[0].marker_id == 1
    assert not dets[0].has_pose


def test_marker_length_khong_hop_le():
    with pytest.raises(ValueError):
        ArucoDetector(marker_length_m=0.0)


# --------------------------------------------------------------------- pose
@pytest.mark.parametrize("marker_id,z_mm,dx,dy,rx,ry", NORMAL_CASES)
def test_sai_so_vi_tri(marker_id, z_mm, dx, dy, rx, ry):
    """Sai số vị trí trên ảnh tổng hợp phải dưới 3 mm.

    Ngưỡng này KHÔNG phải chỉ tiêu của hệ thống thật. Trên ảnh tổng hợp, ảnh
    hoàn toàn sắc nét và thông số camera chính xác tuyệt đối, nên sai số duy
    nhất còn lại là sai số số học. Sai số thật trên C270 sẽ lớn hơn nhiều.
    """
    scene, rvec_true, tvec_true, camera = make_case(marker_id, z_mm, dx, dy, rx, ry, MARKER_MM)
    det = _detector(camera).detect(scene)[0]
    err_mm = float(np.linalg.norm(det.tvec - tvec_true)) * 1000.0
    assert err_mm < 3.0, f"sai số vị trí {err_mm:.2f} mm ở khoảng cách {z_mm} mm"


@pytest.mark.parametrize("marker_id,z_mm,dx,dy,rx,ry", NORMAL_CASES)
def test_sai_so_huong_khi_khong_nhap_nhang(marker_id, z_mm, dx, dy, rx, ry):
    """Khi hai nghiệm PnP phân biệt được, hướng phải đúng trong 3 độ."""
    scene, rvec_true, tvec_true, camera = make_case(marker_id, z_mm, dx, dy, rx, ry, MARKER_MM)
    det = _detector(camera).detect(scene)[0]
    if det.is_ambiguous:
        pytest.skip("trường hợp nhập nhằng, đã có test riêng")
    err_deg = angle_between_deg(cv2.Rodrigues(rvec_true)[0], det.rotation_matrix())
    assert err_deg < 3.0, f"sai số hướng {err_deg:.2f} độ"


def test_sai_so_tai_chieu_nho():
    """Sai số tái chiếu trên ảnh tổng hợp phải dưới 1 pixel."""
    scene, _, _, camera = make_case(2, 500, -80, 40, 0, -25, MARKER_MM)
    det = _detector(camera).detect(scene)[0]
    assert det.reproj_error_px < 1.0


# --------------------------------------------------------------------- suy biến
def test_du_phong_khi_chinh_dien_tuyet_doi():
    """Ở tư thế chính diện tuyệt đối, IPPE_SQUARE suy biến trên OpenCV 5.0.0.

    Test này khoá lại hành vi dự phòng: pipeline phải tự chuyển sang ITERATIVE
    và vẫn cho kết quả đúng, thay vì trả nghiệm rác một cách im lặng.
    """
    scene, rvec_true, tvec_true, camera = make_case(0, 300, 0, 0, 0, 0, MARKER_MM)
    det = _detector(camera).detect(scene)[0]
    assert det.reproj_error_px < 1.0, "cơ chế dự phòng không hoạt động"
    err_mm = float(np.linalg.norm(det.tvec - tvec_true)) * 1000.0
    assert err_mm < 3.0


def test_co_canh_bao_nhap_nhang():
    """Marker ở xa và nghiêng vừa phải là ca dễ nhập nhằng.

    Không khẳng định thuật toán phải chọn đúng nghiệm, vì nó không làm được.
    Chỉ khẳng định hệ thống PHẢI cảnh báo khi không phân biệt nổi hai nghiệm.
    """
    scene, rvec_true, _, camera = make_case(4, 1000, 120, 60, -20, 20, MARKER_MM)
    det = _detector(camera).detect(scene)[0]
    err_deg = angle_between_deg(cv2.Rodrigues(rvec_true)[0], det.rotation_matrix())
    if err_deg > 10.0:
        assert det.is_ambiguous, (
            f"chọn sai nghiệm (lệch {err_deg:.1f} độ) mà không bật cờ is_ambiguous.\n"
            f"ambiguity_ratio đo được = {det.ambiguity_ratio:.3f}, "
            f"ngưỡng = {type(det).AMBIGUITY_THRESHOLD}\n"
            f"OpenCV đang chạy: {cv2.__version__}\n"
            f"NẾU BÀI NÀY HỎNG VÌ CHẠY TRÊN PHIÊN BẢN OPENCV KHÁC: ngưỡng "
            f"AMBIGUITY_THRESHOLD được hiệu chỉnh trên 5.0.0. Bước tinh chỉnh "
            f"góc của các bản khác cho sai số tái chiếu khác, nên tỉ số cũng "
            f"khác. Đây không phải lỗi code — đây là lý do pyproject.toml ghim "
            f"chính xác một phiên bản OpenCV. Sửa môi trường, đừng sửa ngưỡng.")


def test_vi_tri_van_dung_duoc_khi_huong_nhap_nhang():
    """Điểm mấu chốt: nhập nhằng làm hỏng HƯỚNG chứ không làm hỏng VỊ TRÍ."""
    scene, _, tvec_true, camera = make_case(4, 1000, 120, 60, -20, 20, MARKER_MM)
    det = _detector(camera).detect(scene)[0]
    err_mm = float(np.linalg.norm(det.tvec - tvec_true)) * 1000.0
    assert err_mm < 15.0, f"sai số vị trí {err_mm:.2f} mm, lớn hơn mong đợi"


# --------------------------------------------------------------------- độ nét
def test_chi_so_do_net_giam_khi_lam_mo():
    """Chỉ số sharpness phải phản ứng đúng chiều khi ảnh bị làm mờ.

    Đây là chỉ số dùng để đo vùng lấy nét của C270 (SPEC H6, rủi ro R13), nên
    phải chắc chắn nó đo đúng cái cần đo.
    """
    scene, _, _, camera = make_case(1, 400, 0, 0, 15, 10, MARKER_MM)
    blurred = cv2.GaussianBlur(scene, (11, 11), 0)
    det_sharp = _detector(camera).detect(scene)[0]
    det_blur = _detector(camera).detect(blurred)[0]
    assert det_blur.sharpness < det_sharp.sharpness


# ---------------------------------------------------------------- chuyển ảnh
class _FakeImageMsg:
    """Giả lập sensor_msgs/Image để test mà không cần cài ROS 2."""

    def __init__(self, height, width, encoding, data):
        self.height, self.width = height, width
        self.encoding, self.data = encoding, data


def test_chuyen_anh_bgr8_giu_nguyen_pixel():
    from amm_vision.image_convert import image_msg_to_bgr
    src = np.random.randint(0, 255, (4, 6, 3), dtype=np.uint8)
    out = image_msg_to_bgr(_FakeImageMsg(4, 6, "bgr8", src.tobytes()))
    assert np.array_equal(out, src)


def test_chuyen_anh_rgb8_doi_dung_thu_tu_kenh():
    from amm_vision.image_convert import image_msg_to_bgr
    src = np.random.randint(0, 255, (4, 6, 3), dtype=np.uint8)
    out = image_msg_to_bgr(_FakeImageMsg(4, 6, "rgb8", src.tobytes()))
    assert np.array_equal(out, src[:, :, ::-1])


def test_chuyen_anh_mono8_tra_ve_hai_chieu():
    from amm_vision.image_convert import image_msg_to_bgr
    src = np.random.randint(0, 255, (4, 6), dtype=np.uint8)
    out = image_msg_to_bgr(_FakeImageMsg(4, 6, "mono8", src.tobytes()))
    assert out.shape == (4, 6) and np.array_equal(out, src)


def test_chuyen_anh_bao_loi_khi_ma_hoa_la():
    from amm_vision.image_convert import image_msg_to_bgr
    with pytest.raises(ValueError, match="Chưa hỗ trợ mã hoá"):
        image_msg_to_bgr(_FakeImageMsg(4, 6, "yuv422", b"\x00" * 48))


def test_chuyen_anh_bao_loi_khi_lech_so_byte():
    from amm_vision.image_convert import image_msg_to_bgr
    with pytest.raises(ValueError, match="Số byte không khớp"):
        image_msg_to_bgr(_FakeImageMsg(4, 6, "bgr8", b"\x00" * 10))
