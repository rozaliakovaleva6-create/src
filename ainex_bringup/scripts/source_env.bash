#!/bin/bash
# Источники ROS и workspace для systemd-сервисов
source /opt/ros/noetic/setup.bash
source /home/ubuntu/ros_ws/devel/setup.bash
exec "$@"
