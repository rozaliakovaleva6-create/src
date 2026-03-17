#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
stereo_usb_node.py
Официальная нода для твоей SBS стереокамеры
— Единственная нода, которая открывает /dev/video0
— Публикует сырой side-by-side кадр → /stereo/sbs_image_raw
— Автоматически чистит буфер V4L2 каждые N секунд
— Никаких конфликтов с rqt_image_view, rviz, SLAM и т.д.
"""

import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class StereoUSBNode:
    def __init__(self):
        rospy.init_node('stereo_usb_node', anonymous=False)

        self.bridge = CvBridge()

        # === Параметры ===
        self.device         = rospy.get_param("~camera_device", "/dev/video0")
        self.fps            = rospy.get_param("~fps", 30.0)
        self.clean_interval = rospy.get_param("~clean_interval", 8.0)   # 0 = отключить очистку

        self.pub_sbs = rospy.Publisher("/stereo/sbs_image_raw", Image, queue_size=1)

        # === Открываем камеру (единожды!) ===
        self.cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  2560)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.cap.set(cv2.CAP_PROP_FPS,          self.fps)
        self.cap.set(cv2.CAP_PROP_FOURCC,       cv2.VideoWriter_fourcc(*'YUY2'))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE,   1)   # минимальная задержка

        if not self.cap.isOpened():
            rospy.logerr(f"Не удалось открыть камеру {self.device}!")
            rospy.signal_shutdown("Camera open failed")
            return

        rospy.loginfo("stereo_usb_node запущен")
        rospy.loginfo(f"→ Публикация: /stereo/sbs_image_raw ({2560}x{720} @ {self.fps} FPS)")
        if self.clean_interval > 0:
            rospy.loginfo(f"→ Очистка буфера каждые {self.clean_interval} сек")

        # Публикация кадров с нужной частотой
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.fps), self.publish_frame)

        # Периодическая очистка буфера
        if self.clean_interval > 0:
            rospy.Timer(rospy.Duration(self.clean_interval), self.clean_buffer)

    def publish_frame(self, event=None):
        ret, frame = self.cap.read()
        if not ret:
            rospy.logwarn_throttle(5.0, "Не удалось прочитать кадр с камеры")
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "stereo_camera"
        self.pub_sbs.publish(msg)

    def clean_buffer(self, event=None):
        # Один лишний read() полностью сбрасывает внутренний буфер V4L2
        self.cap.read()
        rospy.loginfo("\033[92m[ОК] Буфер камеры очищен\033[0m")

    def shutdown(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        rospy.loginfo("stereo_usb_node остановлен")


if __name__ == '__main__':
    try:
        node = StereoUSBNode()
        rospy.on_shutdown(node.shutdown)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass