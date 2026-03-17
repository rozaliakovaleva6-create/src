#!/usr/bin/env python3
# encoding: utf-8
# @Author: Aiden
# @Date: 2023/06/12
# 板载资源(onboard resource)
import os
import math
import rospy
import threading
from ainex_sdk import VL53L0X
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from ainex_sdk import button, led
from sensor_msgs.msg import Range
from std_srvs.srv import Empty, EmptyRequest, EmptyResponse

class Sensor:
    led_path = '/home/ubuntu/share/src/.led.txt'
    def __init__(self, name):
        self.name = name
        rospy.init_node(self.name)
        self.tof_thread = None
        self.enable_button = True
       
        self.frame = rospy.get_param("~frame_id", "range_finder")
        rospy.Service('/sensor/button/enable', SetBool, self.set_button_enable)
        rospy.Subscriber('/sensor/led/set_led_state', Bool, self.set_led_state_callback)
        button_pub = rospy.Publisher('/sensor/button/get_button_state', Bool, queue_size=1)
        self.tof_pub = rospy.Publisher("/sensor/tof/range", Range, queue_size=10)
        rospy.sleep(0.2)
       
        self.tof = VL53L0X.VL53L0X()
        self.start_ranging()

        led.set_value(0)
        freq = rospy.get_param('~freq', 50)
        rate = rospy.Rate(freq)
        try:
            while not rospy.is_shutdown():
                led_value = os.popen('cat ' + self.led_path).read()
                if led_value != '':
                    led.set_value(int(led_value))
                    with open(self.led_path, 'w') as f:
                        f.write('')
                if self.enable_button:
                    button_pub.publish(button.get_button_status())
                rate.sleep()
        except KeyboardInterrupt:
            rospy.loginfo("Shutting down")

    def set_button_enable(self, msg):
        self.enable_button = msg.data

        return [True, 'set_button_enable']

    def set_led_state_callback(self, msg):
        if msg.data:
            led.set_value(1)
        else:
            led.set_value(0)

    def start_ranging(self):
        self.tof.start_ranging(VL53L0X.VL53L0X_BETTER_ACCURACY_MODE)
        timing = self.tof.get_timing()
        if (timing < 20000):
            timing = 20000
         
        period = rospy.Duration(timing / 1e+6)
        rospy.loginfo("polling at " + repr(period.nsecs / 1e+9) + "s")
        self.tof_thread = rospy.Timer(period, self.pub_tof_data)

    def pub_tof_data(self, evt):
        msg = Range()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(25.0)
        msg.min_range = 0.005
        msg.max_range = 2.0

        msg.range = self.tof.get_distance() / 1000.0

        self.tof_pub.publish(msg)

if __name__ == '__main__':
    Sensor('sensor')
