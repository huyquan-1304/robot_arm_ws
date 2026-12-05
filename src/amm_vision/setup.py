"""setup.py cho goi ROS 2 kieu ament_python.

File nay noi cho colcon biet:
  - File Python nao thuoc goi (packages)
  - File du lieu nao phai cai dat kem (data_files): launch, config, resource
  - Lenh nao nguoi dung go duoc bang `ros2 run` (entry_points)

Doi ten node o entry_points nghia la doi lenh `ros2 run`. Giu ten on dinh.
"""

import os
from glob import glob

from setuptools import find_packages, setup

package_name = "amm_vision"

setup(
    name=package_name,
    version="0.1.0",
    # find_packages tu tim thu muc co __init__.py. Loai tru test de khong cai
    # bo test vao he thong.
    packages=find_packages(exclude=["test"]),
    data_files=[
        # File danh dau bat buoc, de ROS 2 biet goi nay ton tai
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # Launch va config phai khai bao o day, neu khong thi sau khi build
        # chung KHONG duoc cai vao install/ va `ros2 launch` se khong thay.
        # Day la loi hay gap nhat voi nguoi moi.
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Tran Quang Thang",
    maintainer_email="quangthangtran1905@gmail.com",
    description="Phan he thi giac: phat hien marker ArUco va uoc luong tu the",
    license="MIT",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            # dang:  ten_lenh = goi.module:ham
            # go:    ros2 run amm_vision aruco_detector_node
            "aruco_detector_node = amm_vision.aruco_detector_node:main",
        ],
    },
)
