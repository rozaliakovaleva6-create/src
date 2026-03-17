#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
depth_processor.py — Отдельный процессор для глубины
Подписывается на /stereo/disparity_raw и /stereo/left/camera_info
Выдаёт /stereo/depth (32FC1, метры)
С защитой от нулевого базиса и обрезкой по дальности
"""

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo


class DepthProcessor:
    def __init__(self):
        rospy.init_node('depth_processor', anonymous=False)
        self.bridge = CvBridge()

        # Параметры
        self.max_range_m = rospy.get_param("~max_range", 2.0)
        self.default_baseline = rospy.get_param("~default_baseline", 0.085)  # 85 мм по умолчанию

        # Паблишер
        self.pub_depth = rospy.Publisher("/stereo/depth", Image, queue_size=1)

        # Буферы
        self.disparity = None
        self.left_info = None

        # Подписки
        rospy.Subscriber("/stereo/disparity_raw", Image, self.disparity_callback)
        rospy.Subscriber("/stereo/left/camera_info", CameraInfo, self.info_callback)

        rospy.loginfo(f"DepthProcessor запущен | max_range={self.max_range_m}m | default_baseline={self.default_baseline*1000:.1f} мм")

    def disparity_callback(self, msg):
        if self.left_info is None:
            return  # Ждём калибровку

        try:
            disp = self.bridge.imgmsg_to_cv2(msg, "32FC1")
        except Exception as e:
            rospy.logerr(f"Ошибка в disparity: {e}")
            return

        # Базис из калибровки
        fx = self.left_info.P[0]
        baseline = -self.left_info.P[3] / fx  # обычно отрицательный для left P[3] = -fx*baseline
        baseline = abs(baseline)

        if baseline < 1e-5:
            rospy.logwarn("Базис нулевой — использую default")
            baseline = self.default_baseline

        # Глубина
        depth = np.zeros_like(disp, dtype=np.float32)
        valid_disp = disp > 0.5
        if np.any(valid_disp):
            depth[valid_disp] = (fx * baseline) / disp[valid_disp]

        # Обрезка
        if self.max_range_m > 0:
            depth[depth > self.max_range_m] = 0.0
        depth[depth < 0.05] = 0.0  # мин дальность
        depth[~np.isfinite(depth)] = 0.0

        # Публикация
        depth_msg = self.bridge.cv2_to_imgmsg(depth, "32FC1")
        depth_msg.header = msg.header
        depth_msg.header.frame_id = "left_optical"
        self.pub_depth.publish(depth_msg)

    def info_callback(self, msg):
        self.left_info = msg


if __name__ == '__main__':
    try:
        DepthProcessor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass