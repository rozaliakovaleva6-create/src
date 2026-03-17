#!/usr/bin/env python3
# encoding: utf-8
# Date:2023/07/10
import time
import rospy
from ainex_kinematics.gait_manager import GaitManager

rospy.init_node('simple_gait_control_demo')
gait_manager = GaitManager()
time.sleep(0.2)

# 控制机器人行走(Control the robot to walk)
gait_manager.move(2,0.01, 0.00, 10)
time.sleep(10)
gait_manager.stop()



gait_manager.stop()
