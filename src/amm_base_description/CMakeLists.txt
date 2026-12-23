cmake_minimum_required(VERSION 3.8)
project(amm_base_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    launch
    meshes
    rviz
    urdf
    worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/amm_teleop_key.py
    scripts/manual.py
    scripts/imu_bias_calibrator.py
    scripts/odom_error_monitor.py
    scripts/base_bridge_node.py
    scripts/odom_check.py
    scripts/wit_imu_node.py
    scripts/wit_imu_config.py
    scripts/rung_imu.py
    scripts/heading_hold_node.py
    scripts/goto_test.py
    scripts/kinematics_report.py
    scripts/scan_check.py
    scripts/safety_test.py
    scripts/rplidar_guard.py
    scripts/lift_home.py
    scripts/lift_monitor.py
    scripts/nav_goal.py
    scripts/dock_goal.py
    scripts/mission.py
    scripts/station_save.py
    scripts/station_pick.py
    scripts/dock_vision_core.py
    scripts/dock_vision.py
    scripts/dock_vision_check.py
    scripts/dock_cam.py
    scripts/vung_cam.py
    scripts/stm32_mux.py
    scripts/calib_sync.py
    scripts/cam_manager.py
    scripts/arm_fast_proxy.py
    scripts/dong_bo_tay.py
    scripts/khoi_dong.py
    scripts/hoc_tram.py
    scripts/thoat_ket.py
    scripts/tach_ban_do.py
    scripts/sim_ghe.py
    scripts/do_chang.py
    scripts/loc_scan_tay.py
    scripts/trang_thai_slam.py
    scripts/xuat_anh_ban_do.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
