#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class USBCameraNode:
    def __init__(self):
        rospy.init_node('usb_camera_node', anonymous=False)

        # Параметры (можно менять через roslaunch или rosparam)
        self.camera_id = rospy.get_param("~camera_id", 0)          # номер камеры /dev/videoX
        self.fps       = rospy.get_param("~fps", 30.0)             # желаемый FPS
        self.width     = rospy.get_param("~frame_width", 640)
        self.height    = rospy.get_param("~frame_height", 480)
        self.topic     = rospy.get_param("~image_topic", "/camera/image_raw")

        # Паблишер
        self.image_pub = rospy.Publisher(self.topic, Image, queue_size=1)

        # CvBridge
        self.bridge = CvBridge()

        # Открываем камеру
        self.cap = cv2.VideoCapture(self.camera_id)
        if not self.cap.isOpened():
            rospy.logerr(f"Не удалось открыть камеру /dev/video{self.camera_id}")
            rospy.signal_shutdown("Camera open failed")
            return

        # Настраиваем разрешение и FPS (не все камеры поддерживают)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)

        # Таймер для фиксированного FPS
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.fps), self.timer_callback)

        rospy.loginfo(f"USB камера нода запущена: {self.width}x{self.height} @ {self.fps} FPS -> {self.topic}")

    def timer_callback(self, event):
        ret, frame = self.cap.read()
        if not ret:
            rospy.logwarn("Не удалось получить кадр с камеры")
            return

        # Конвертируем OpenCV изображение (BGR) в ROS Image сообщение
        try:
            # Можно использовать "bgr8" или "rgb8"
            ros_image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            ros_image.header.stamp = rospy.Time.now()
            ros_image.header.frame_id = "camera_frame"
            self.image_pub.publish(ros_image)
        except CvBridgeError as e:
            rospy.logerr(e)

    def spin(self):
        rospy.spin()
        # При завершении освобождаем ресурсы
        self.cap.release()
        self.timer.shutdown()
        rospy.loginfo("Нода usb_camera_node завершена")

if __name__ == '__main__':
    try:
        node = USBCameraNode()
        node.spin()
    except rospy.ROSInterruptException:
        pass