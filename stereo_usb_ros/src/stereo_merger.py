#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class StereoMergerNode:
    def __init__(self):
        rospy.init_node('stereo_merger', anonymous=False)

        # Параметры
        self.left_topic  = rospy.get_param("~left_topic",  "/stereo/left/image_raw")
        self.right_topic = rospy.get_param("~right_topic", "/stereo/right/image_raw")
        self.merged_topic = rospy.get_param("~merged_topic", "/camera/image_raw")

        self.flip_right = rospy.get_param("~flip_right", True)  # так же, как в сплиттере

        self.bridge = CvBridge()
        self.pub = rospy.Publisher(self.merged_topic, Image, queue_size=1)

        # Буферы для синхронизации (примерно, если кадры приходят с небольшой разницей)
        self.left_frame = None
        self.right_frame = None
        self.left_stamp = None
        self.right_stamp = None

        # Подписки (с точной синхронизацией не обязательно — у нас один источник)
        rospy.Subscriber(self.left_topic,  Image, self.left_cb, queue_size=1)
        rospy.Subscriber(self.right_topic, Image, self.right_cb, queue_size=1)

        rospy.loginfo("Stereo merger запущен:")
        rospy.loginfo(f"  {self.left_topic}  +  {self.right_topic}")
        rospy.loginfo(f"            ↓")
        rospy.loginfo(f"  {self.merged_topic}")

    def left_cb(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as e:
            rospy.logerr(e)
            return

        self.left_frame = cv_img
        self.left_stamp = msg.header.stamp
        self.try_merge()

    def right_cb(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            if self.flip_right:
                cv_img = cv2.flip(cv_img, 1)  # зеркалим правую, как в сплиттере
        except CvBridgeError as e:
            rospy.logerr(e)
            return

        self.right_frame = cv_img
        self.right_stamp = msg.header.stamp
        self.try_merge()

    def try_merge(self):
        if self.left_frame is None or self.right_frame is None:
            return

        # Проверяем, что размеры совпадают
        if self.left_frame.shape != self.right_frame.shape:
            rospy.logwarn_throttle(5, "Размеры левого и правого кадров не совпадают!")
            return

        # Склеиваем side-by-side: left | right
        merged = np.hstack((self.left_frame, self.right_frame))

        try:
            ros_img = self.bridge.cv2_to_imgmsg(merged, encoding="bgr8")
            # Берём более позднюю метку времени
            ros_img.header.stamp = max(self.left_stamp, self.right_stamp)
            ros_img.header.frame_id = "camera_frame"
            self.pub.publish(ros_img)
        except CvBridgeError as e:
            rospy.logerr(e)

        # Сбрасываем буферы (чтобы не публиковать старые кадры)
        self.left_frame = None
        self.right_frame = None

    def spin(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        node = StereoMergerNode()
        node.spin()
    except rospy.ROSInterruptException:
        pass