#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Vector3

class RockSolidIMU:
    def __init__(self):
        rospy.init_node('imu_odometry_rock_solid', anonymous=True)
        self.pub = rospy.Publisher('/imu_odometry', Odometry, queue_size=10)
        self.sub = rospy.Subscriber('/ros_robot_controller/imu_raw', Imu, self.cb)

        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

        self.bias = np.zeros(3)
        self.calibrating = True
        self.raw_samples = []
        self.last_t = None

        rospy.logwarn("ROCK-SOLID IMU Калибровка 8 секунд — положи робота на ТВЁРДЫЙ СТОЛ и НЕ ТРОГАЙ НИЧЕГО!")

    def cb(self, msg):
        t = msg.header.stamp.to_sec()
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])

        # === УЛЬТРА-ЖЁСТКАЯ КАЛИБРОВКА ===
        if self.calibrating:
            self.raw_samples.append(a)
            if len(self.raw_samples) >= 800:  # 8 секунд при 100 Гц
                arr = np.array(self.raw_samples)
                # Отбрасываем выбросы (всё, что отличается больше чем на 1 м/с² от медианы)
                med = np.median(arr, axis=0)
                good = np.all(np.abs(arr - med) < 1.0, axis=1)
                clean = arr[good]

                if len(clean) < 300:
                    rospy.logerr("Слишком много шума при калибровке! Положи робота на твёрдую поверхность!")
                    return

                mean = np.mean(clean, axis=0)
                gravity_magnitude = np.linalg.norm(mean)
                if not 8.0 < gravity_magnitude < 11.0:
                    rospy.logerr(f"Калибровка провалена! |g| = {gravity_magnitude:.2f} м/с²")
                    return

                # Находим ось с максимальной проекцией гравитации
                axis = np.argmax(np.abs(mean))
                sign = 1 if mean[axis] > 0 else -1

                self.bias = mean.copy()
                self.bias[axis] -= sign * 9.80665

                rospy.logwarn("Калибровка УСПЕШНА!")
                rospy.logwarn(f"Гравитация по оси {['X','Y','Z'][axis]} ({sign:+}9.81)")
                rospy.loginfo(f"Финальный bias: {self.bias.round(4)}")
                rospy.loginfo(f"Использовано {len(clean)}/{len(arr)} чистых сэмплов")
                self.calibrating = False
            return

        if self.last_t is None:
            self.last_t = t
            return

        dt = t - self.last_t
        if dt <= 0 or dt > 0.1:
            self.last_t = t
            return
        self.last_t = t

        a_body = a - self.bias

        # Обновление ориентации
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        norm_w = np.linalg.norm(w)
        if w_w > 1e-8:
            angle = w_w * dt
            dq = np.array([np.cos(angle/2), *(w/w_w * np.sin(angle/2))])
            self.q = self.quat_mul(self.q, dq)
            self.q /= np.linalg.norm(self.q)

        # В мир
        R = self.quat_to_matrix(self.q)
        a_world = R @ a_body
        a_world[2] -= 9.80665  # Z-up навсегда

        # Интеграция с лёгким демпингом скорости (0.5% в секунду — убирает дрейф)
        self.vel = self.vel * 0.995 + a_world * dt
        self.pos += self.vel * dt

        # Публикация
        odom = Odometry()
        odom.header.stamp = rospy.Time.now()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = self.pos
        odom.pose.pose.orientation = Quaternion(x=self.q[1], y=self.q[2], z=self.q[3], w=self.q[0])
        odom.twist.twist.linear = Vector3(*self.vel)
        self.pub.publish(odom)

        if int(t) != int(t - dt):
            rospy.loginfo(f"Pos: X={self.pos[0]:6.3f} Y={self.pos[1]:6.3f} Z={self.pos[2]:6.3f} м | V={np.linalg.norm(self.vel):4.2f} м/с")

    def quat_mul(self, q1, q2):
        w1,x1,y1,z1 = q1
        w2,x2,y2,z2 = q2
        return np.array([w1*w2-x1*x2-y1*y2-z1*z2,
                         w1*x2+x1*w2+y1*z2-z1*y2,
                         w1*y2-x1*z2+y1*w2+z1*x2,
                         w1*z2+x1*y2-y1*x2+z1*w2])

    def quat_to_matrix(self, q):
        w,x,y,z = q
        return np.array([
            [1-2*(y*y+z*z),  2*(x*y-w*z),    2*(x*z+w*y)],
            [2*(x*y+w*z),    1-2*(x*x+z*z),  2*(y*z-w*x)],
            [2*(x*z-w*y),    2*(y*z+w*x),    1-2*(x*x+y*y)]])

if __name__ == '__main__':
    try:
        RockSolidIMU()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass