#!/usr/bin/env python3
# encoding: utf-8
# @Author: Grok
# @Date: 2025/11/23
# ROS node for IMU-based odometry.
# Subscribes to /ros_robot_controller/imu_raw, integrates IMU data to estimate position, velocity, and orientation.
# Publishes /imu_odometry as nav_msgs/Odometry.
# Uses simple integration with gravity compensation; note: prone to drift over time.
# For better accuracy, consider fusing with other sensors (e.g., stereo VO) using EKF.

import rospy
import numpy as np
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Vector3

class IMUOdometry:
    def __init__(self):
        rospy.init_node('imu_odometry', anonymous=True)
        
        # Subscriber to IMU raw data from ros_robot_controller
        self.imu_sub = rospy.Subscriber('/ros_robot_controller/imu_raw', Imu, self.imu_callback)
        
        # Publisher for Odometry
        self.odom_pub = rospy.Publisher('/imu_odometry', Odometry, queue_size=1)
        
        # Initial states
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.orientation = Rotation.identity()  # Identity rotation
        self.last_time = None
        
        # Gravity (assuming z-up)
        self.gravity = np.array([0.0, 0.0, 9.80665])
        
        # Covariances (placeholders; tune based on sensor noise)
        self.pose_cov = np.diag([0.1, 0.1, 0.1, 0.01, 0.01, 0.01]).ravel().tolist()  # 36 elements
        self.twist_cov = np.diag([0.05, 0.05, 0.05, 0.02, 0.02, 0.02]).ravel().tolist()  # 36 elements
        
        rospy.loginfo("IMU Odometry node initialized. Publishing to /imu_odometry")
        
        rospy.spin()

    def imu_callback(self, msg):
        current_time = rospy.Time.now().to_sec()
        
        if self.last_time is None:
            self.last_time = current_time
            return
        
        dt = current_time - self.last_time
        self.last_time = current_time
        
        # Extract data
        accel_body = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        gyro = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        
        # Update orientation from gyro (exponential map integration)
        delta_rot = Rotation.from_rotvec(gyro * dt)
        self.orientation = delta_rot * self.orientation
        
        # Transform acceleration to world frame and subtract gravity
        rot_matrix = self.orientation.as_matrix()
        accel_world = rot_matrix.dot(accel_body) - self.gravity
        
        # Integrate velocity and position (trapezoidal rule for velocity)
        delta_vel = accel_world * dt
        self.position += self.velocity * dt + 0.5 * delta_vel * dt
        self.velocity += delta_vel
        
        # Create and publish Odometry message
        odom = Odometry()
        odom.header.stamp = rospy.Time.now()
        odom.header.frame_id = 'odom'  # Fixed frame
        odom.child_frame_id = 'base_link'  # Moving frame
        
        # Pose
        quat = self.orientation.as_quat()
        odom.pose.pose.position.x = self.position[0]
        odom.pose.pose.position.y = self.position[1]
        odom.pose.pose.position.z = self.position[2]
        odom.pose.pose.orientation = Quaternion(*quat)
        odom.pose.covariance = self.pose_cov
        
        # Twist (current velocity and angular velocity)
        odom.twist.twist.linear = Vector3(*self.velocity)
        odom.twist.twist.angular = Vector3(*gyro)
        odom.twist.covariance = self.twist_cov
        
        self.odom_pub.publish(odom)
        
        rospy.logdebug(f"Odometry: Pos ({self.position[0]:.2f}, {self.position[1]:.2f}, {self.position[2]:.2f}), "
                       f"Vel ({self.velocity[0]:.2f}, {self.velocity[1]:.2f}, {self.velocity[2]:.2f})")

if __name__ == '__main__':
    try:
        IMUOdometry()
    except rospy.ROSInterruptException:
        pass