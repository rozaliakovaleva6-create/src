#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState, Image
from cv_bridge import CvBridge
import cv2
import os
import csv
import rospkg

class DataCollector:
    def __init__(self):
        rospy.init_node('data_collector', anonymous=True)

        # Путь к папке с данными
        self.data_dir = rospy.get_param("~data_dir", os.path.join(rospkg.RosPack().get_path("proverka_nod"), "data"))
        self.image_dir = os.path.join(self.data_dir, "images")
        self.log_file = os.path.join(self.data_dir, "logs/data.csv")

        # Создаем директории, если они не существуют
        os.makedirs(self.image_dir, exist_ok=True)
        os.makedirs(os.path.dirname(self.log_file), exist_ok=True)

        # Подписчики
        rospy.Subscriber("/joint_states", JointState, self.joint_callback)
        rospy.Subscriber("/camera/image_raw", Image, self.image_callback)

        # CV Bridge
        self.bridge = CvBridge()

        # CSV логгер
        self.csv_file = open(self.log_file, 'w')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "timestamp",
            "image_filename",
            "joint_positions"
        ])

        self.counter = 0

    def joint_callback(self, msg):
        self.joint_data = msg.position  # список углов сервоприводов

    def image_callback(self, msg):
        try:
            # Преобразуем сообщение Image в OpenCV изображение
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

            # Сохраняем изображение
            filename = f"image_{self.counter:06d}.jpg"
            cv2.imwrite(os.path.join(self.image_dir, filename), cv_image)

            # Сохраняем данные в CSV
            timestamp = rospy.Time.now().to_sec()
            self.csv_writer.writerow([
                timestamp,
                filename,
                str(self.joint_data)
            ])
            self.counter += 1
        except Exception as e:
            rospy.logerr(f"Error processing image: {e}")

    def shutdown(self):
        self.csv_file.close()
        rospy.loginfo("Data collection stopped. Dataset saved.")

if __name__ == "__main__":
    collector = DataCollector()
    rospy.on_shutdown(collector.shutdown)
    rospy.spin()
