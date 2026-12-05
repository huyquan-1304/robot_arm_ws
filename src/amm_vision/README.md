# amm_vision — package ROS 2 của phân hệ thị giác

Phát hiện marker ArUco, đọc ID và ước lượng tư thế marker trong hệ toạ độ camera.

Chạy (trên Pi 5, sau khi `colcon build` và `source install/setup.bash`):

```bash
ros2 launch amm_vision vision.launch.py
```

| File | Vai trò |
|---|---|
| `package.xml` | Khai báo gói này là gì và cần gói nào |
| `setup.py` | Khai báo file nào thuộc gói, lệnh `ros2 run` nào tồn tại |
| `setup.cfg` | Nói cho setuptools biết đặt script chạy ở đâu |
| `resource/amm_vision` | File rỗng bắt buộc, để ROS 2 biết gói tồn tại |
| `amm_vision/` | Lõi xử lý (không `import rclpy`) và lớp vỏ ROS 2 `aruco_detector_node.py` |
| `launch/vision.launch.py` | Khởi động driver camera `usb_cam` và node phát hiện marker cùng lúc |
| `config/astra_rgb_usb_cam.yaml` | Tham số driver camera Astra Pro (SPEC H6, D17) |
| `test/` | Bộ test, chạy bằng `python3 -m pytest -q` trong thư mục gói |

Quy tắc: không file nào trong `amm_vision/` ngoài `aruco_detector_node.py` được
`import rclpy`. Lõi vẫn dùng được trên Windows qua `prototype/tools/`.
