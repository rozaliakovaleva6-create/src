cmake_minimum_required(VERSION 3.0.2)
project(stereo_usb_ros)

# This is mandatory for catkin_tools / catkin build
find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  cv_bridge
)

# Python-only package → nothing to declare here really,
# but catkin_package() must still be called
catkin_package()

# Install the Python script
catkin_install_python(PROGRAMS src/stereo_splitter.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})