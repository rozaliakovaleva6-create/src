#!/usr/bin/env python3
import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

def callback(msg):
    try:
        # Автоматически определяет encoding (bgr8, mono8, rgb8 и т.д.)
        frame = CvBridge().imgmsg_to_cv2(msg)
    except Exception as e:
        print(e)
        return

    cv2.imshow("ROS Camera", frame)
    cv2.waitKey(1)  # обязательно, иначе окно не обновится

rospy.init_node('image_viewer', anonymous=True)
topic = rospy.get_param("~topic", "/camera/image_raw")  # можно задать при запуске
rospy.Subscriber(topic, Image, callback, queue_size=1)

print(f"Смотрю топик: {topic}")
print("Нажми Ctrl+C для выхода")

rospy.spin()
cv2.destroyAllWindows()