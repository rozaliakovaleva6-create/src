cmake_minimum_required(VERSION 3.0.2)
project(stereo_usb)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  cv_bridge
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/stereo_usb_node.py
  scripts/trash_stereo_sbs.py
  scripts/imu_stereo_fusion.py
  scripts/imu_odometry.py
  scripts/depth_processor.py
  scripts/camera_buffer_cleaner.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)