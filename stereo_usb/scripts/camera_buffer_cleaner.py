#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
camera_buffer_cleaner.py — с красивыми и 100% видимыми логами
"""

import rospy
import cv2
import subprocess
from sensor_msgs.msg import Image


class CameraBufferCleaner:
    def __init__(self):
        rospy.init_node('camera_buffer_cleaner', anonymous=True)

        self.device = rospy.get_param("~camera_device", "/dev/video0")
        self.interval = rospy.get_param("~interval", 8.0)
        self.verbose = rospy.get_param("~verbose", True)

        self.monitored_topics = rospy.get_param("~monitored_topics", [
            "/stereo/left/image_raw",
            "/stereo/right/image_raw",
            "/stereo/left/image_rect_color",
            "/stereo/right/image_rect_color",
            "/stereo/disparity",
            "/usb_cam/image_raw",
            "/camera/image_raw",
        ])

        rospy.loginfo("CameraBufferCleaner запущен")
        rospy.Timer(rospy.Duration(self.interval), self.clean_callback)

    def flush_v4l2_buffer(self):
        success = False

        # Способ 1: v4l2-ctl — работает даже если камера уже открыта
        try:
            subprocess.run(["v4l2-ctl", "--device", self.device, "--stream-count=0"],
                           check=True, timeout=3, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            success = True
        except:
            pass

        # Способ 2: OpenCV — дополнительно
        try:
            cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                ret, _ = cap.read()
                if ret:
                    success = True
                cap.release()
        except:
            pass

        return success

    def check_unused_topics(self):
        unused = []
        topic_list = rospy.get_published_topics()
        image_topics = {t for t, tt in topic_list if tt == 'sensor_msgs/Image'}

        for topic in self.monitored_topics:
            if topic not in image_topics:
                continue
            pub = rospy.Publisher(topic, Image, queue_size=1)
            rospy.sleep(0.15)  # важно подождать, иначе get_num_connections() может дать 0
            if pub.get_num_connections() == 0:
                unused.append(topic)
            pub.unregister()

        return unused

    def clean_callback(self, event):
        # === 1. Очистка буфера ===
        buffer_ok = self.flush_v4l2_buffer()

        # === 2. Проверка мёртвых топиков ===
        dead_topics = self.check_unused_topics()

        # === КРАСИВЫЙ ВЫВОД В ТЕРМИНАЛ ===
        if buffer_ok:
            rospy.loginfo("\033[92m[УСПЕШНО] Буфер V4L2 очищен\033[0m")
        else:
            rospy.logwarn("\033[93m[ПРЕДУПРЕЖДЕНИЕ] Не удалось полностью очистить буфер камеры\033[0m")

        if dead_topics:
            rospy.logerr(f"\033[91m[ОШИБКА] Найдено {len(dead_topics)} мёртвых image-топиков (никто не читает!)\033[0m")
            for t in dead_topics:
                rospy.logerr(f"    → {t}")
        else:
            rospy.loginfo("\033[92m[ОК] Все image-топики имеют подписчиков\033[0m")

        # Финальная строчка-разделитель (чтобы в терминале было видно каждую итерацию)
        rospy.loginfo("\033[90m—\033[0m" * 50 + "\n")


if __name__ == '__main__':
    try:
        cleaner = CameraBufferCleaner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass